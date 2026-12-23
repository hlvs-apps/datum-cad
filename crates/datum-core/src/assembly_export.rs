//! The ASSEMBLED STEP export (`datum assembly <path> -o out.step`).
//!
//! Writes ONE STEP file holding every assembly member at its SOLVED pose as a
//! separate, NAMED, coloured solid, plus every bolted fastener as its simplified norm
//! ENVELOPE (shank + head — a space claim, not a thread), under a top assembly
//! product. The geometry is exactly what the checks measured: members come from the
//! same [`lower_with_placements_with_warnings`] the collision / insertion / retention checks use.
//!
//! - **Names** — a member is named by its source binding in `assembly(a, b, …)`
//!   ([`crate::assembly::member_display_names`]: `base`, `br/a`, else `part-<i>`,
//!   de-duplicated `-2`, `-3`); a fastener by its norm designation
//!   (`ISO 4762 M2x6`, then `-2`, `-3` …).
//! - **Colours** — a deterministic palette by member index (the soft hues the shaded
//!   drawings use); fasteners steel grey.
//! - **Fastener pose** — a LOCATED bolt's screw lies on its mate axis (the base
//!   side's frame `+Z` points toward the head), its head bearing on the second
//!   operand's outer face: the highest material within the annular footprint of its
//!   washer, or of the head itself. A legacy (un-located) bolt sits on
//!   the `+Z` stack axis with its head on top of the stack — the same head seat the
//!   accessibility check assumes.
//! - **Determinism** — fixed member/connector order, a fixed palette, and the
//!   backend pins the STEP header (time stamp, author, name), so the same design
//!   writes byte-identical files.
//!
//! - **Panel nuts** — a `panel_mount(hole, part, nut)`'s nut is its own named solid
//!   (`ISO 4032 M8`, or `<part> nut` for a custom nut solid), coaxial with the hole,
//!   its top on the panel's far side ([`place_panel_nut`]).
//! - **Springs** — each mounted spring body has a `spring-<n>` instance in seat A's
//!   frame at the operating length of this emit. A named printed coil's product uses its
//!   part name.
//!
//! Refusals are localized diagnostics, never a silently partial file: a member with
//! no derived pose (`E0503`), a fastener envelope that cannot be placed (`E0504`), a
//! panel nut that cannot be placed (`E0507`), a kernel / writer failure (`E0502`).

use crate::assembly::Transform;
use crate::assembly::{member_display_names, world_interface_frame, AssemblyGraph, SolveResult};
use crate::diag::Diagnostic;
use crate::geom::{
    lower_envelope, lower_shape_to, lower_standard_part, lower_with_placements_with_warnings,
    placement_of, AssemblyStepItem, BBox, GeometryBackend, GeometryError, GeometryResult, Handle,
    Lowered,
};
use crate::ir::{
    ConnectorKind, Design, Envelope, NutRef, PanelNut, Quantity, ShapeId, StandardPartKind,
};
use crate::span::Span;
use crate::spring::SpringBindings;
use crate::spring_pose::{pose_geometry, resolve_finished_poses, ElementPose, GeneralPose};

/// The member colour palette (linear RGB), indexed by member order — the same soft
/// hues `datum draw --color` uses for its per-part shading.
pub const MEMBER_PALETTE: [[f64; 3]; 6] = [
    [0.62, 0.71, 0.86],
    [0.86, 0.71, 0.62],
    [0.70, 0.84, 0.66],
    [0.86, 0.66, 0.72],
    [0.80, 0.78, 0.60],
    [0.72, 0.66, 0.84],
];

/// The colour of every fastener envelope (steel grey).
pub const FASTENER_RGB: [f64; 3] = [0.55, 0.57, 0.60];

/// What an assembled export contains.
#[derive(Clone, Debug, PartialEq)]
pub struct ExportPlan {
    /// The components, in order: members (member order), then fasteners (connector
    /// order), then panel nuts (connector order), then springs (site order).
    pub items: Vec<AssemblyStepItem>,
    /// How many of `items` are assembly members.
    pub members: usize,
    /// How many are fastener envelopes.
    pub fasteners: usize,
    /// How many are panel nuts (`panel_mount(hole, part, nut)`).
    pub nuts: usize,
    /// How many are springs at their operating poses.
    pub springs: usize,
    /// The site of each of those springs, in item order.
    pub spring_sites: Vec<crate::spring::SpringSiteId>,
}

impl ExportPlan {
    /// The same placed bodies as a single drawing or mesh operand.
    pub fn compound(&self, backend: &mut impl GeometryBackend) -> GeometryResult<Handle> {
        let handles: Vec<_> = self.items.iter().map(|item| item.handle).collect();
        backend.compound(&handles)
    }
}

/// One stand-alone spring product in an assembled export.
#[derive(Clone, Debug, PartialEq)]
pub struct NamedSpring {
    /// The distinct instance name in the assembly.
    pub name: String,
    /// The registered part name when assigned to a printed coil.
    pub product: Option<String>,
    pub pose: SpringBody,
}

/// The exact local shape and placement shared by the assembled export targets.
#[derive(Clone, Debug, PartialEq)]
pub enum SpringBody {
    Compression(Box<ElementPose>),
    General(Box<GeneralPose>),
}

impl SpringBody {
    pub fn site(&self) -> crate::spring::SpringSiteId {
        match self {
            Self::Compression(p) => p.site,
            Self::General(p) => p.site,
        }
    }

    pub fn frame(&self) -> Transform {
        match self {
            Self::Compression(p) => p.mount_frames[0],
            Self::General(p) => p.frame,
        }
    }

    pub fn deformation(&self) -> (f64, &'static str) {
        match self {
            Self::Compression(p) => (p.length(), "mm"),
            Self::General(p) => (
                p.length,
                if matches!(p.effort, crate::spring_pose::Effort::Torque(_)) {
                    "rad"
                } else {
                    "mm"
                },
            ),
        }
    }

    pub fn span(&self, design: &Design) -> crate::span::Span {
        design
            .spring_sites
            .get(self.site().0)
            .map(|s| s.span)
            .unwrap_or(crate::span::Span::new(0, 0))
    }

    fn diagnostic(&self, design: &Design, message: String, code: &str) -> Diagnostic {
        match self {
            Self::Compression(p) => p.diagnostic(design, message, code),
            Self::General(p) => p.diagnostic(design, message, code),
        }
    }
}

/// The graph of this emit if it has a spring application to export.
pub fn spring_assembly_graph(design: &Design, root: ShapeId) -> Option<AssemblyGraph> {
    if design.spring_sites.is_empty() {
        return None;
    }
    let graph = crate::assembly::build_graph_for(design, root);
    let bindings = SpringBindings::new(design, &graph);
    design
        .spring_sites
        .iter()
        .any(|site| !matches!(bindings.resolve(site), Ok(None)))
        .then_some(graph)
}

/// Finished leaf hosts in their member-local frames for exact-body exporters.
pub fn lower_working_leaf_hosts(
    design: &Design,
    root: ShapeId,
    backend: &mut impl GeometryBackend,
) -> Result<Vec<(ShapeId, Handle)>, Vec<Diagnostic>> {
    if design.printed_leaves.is_empty() {
        return Ok(Vec::new());
    }
    let scoped = design.scoped_to(root);
    let graph = crate::assembly::build_graph_for(&scoped, root);
    let solved = crate::assembly::solve(&scoped, &graph);
    let (_, placements) = lower_shape_to(&scoped, backend, root)?;
    let members: Vec<_> = graph
        .parts
        .iter()
        .map(|p| placement_of(&placements, p.shape))
        .collect();
    let poses = resolve_finished_poses(&scoped, &graph, &solved, &members, backend);
    if !poses.diagnostics.is_empty() {
        return Err(poses.diagnostics);
    }
    crate::spring_pose::printed::leaf_views(
        &scoped,
        &solved.placements,
        &poses.general,
        &members,
        backend,
    )
    .map_err(|d| vec![d])?
    .into_iter()
    .map(|view| {
        let frame = solved.placement(view.member).ok_or_else(|| {
            vec![
                Diagnostic::error("working leaf host is unplaced", view.host_span)
                    .with_code("E0845"),
            ]
        })?;
        let local = place(backend, view.working, &frame.inverse())
            .map_err(|e| vec![Diagnostic::error(e.message, view.host_span).with_code("E0845")])?;
        Ok((view.host, local))
    })
    .collect()
}

/// Resolve the springs at the supplied placements, reserving names already used by
/// members, nested assembly groups, named parts' products and other hardware.
pub fn plan_springs<'a>(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    used_names: impl IntoIterator<Item = &'a str>,
    placements: &crate::geom::Placements,
    backend: &mut impl GeometryBackend,
) -> Result<Vec<NamedSpring>, Vec<Diagnostic>> {
    if design.spring_sites.is_empty() {
        return Ok(Vec::new());
    }
    let members: Vec<_> = graph
        .parts
        .iter()
        .map(|p| placement_of(placements, p.shape))
        .collect();
    let poses = resolve_finished_poses(design, graph, solved, &members, backend);
    let mut diagnostics = poses.diagnostics;
    diagnostics.extend(
        poses
            .elements
            .iter()
            .filter_map(|p| p.proof.diagnostic.clone()),
    );
    if !diagnostics.is_empty() {
        return Err(diagnostics);
    }
    if poses.elements.is_empty() && poses.general.is_empty() {
        return Ok(Vec::new());
    }
    // A spring's STEP name is both its product and its instance name, so it must
    // differ from every member's top-level instance name AND from every named
    // part's product name (`<product>\t<member>`, LANGUAGE.md §7.5): a part named
    // `spring-1` beside a spring would otherwise give two different products the
    // same name.
    let mut used: Vec<String> = Vec::new();
    for name in used_names {
        let (product, member) = match name.split_once('\t') {
            Some((product, member)) => (Some(product), member),
            None => (None, name),
        };
        let instance = member.split_once('/').map_or(member, |(group, _)| group);
        for n in product.into_iter().chain([instance]) {
            if !used.iter().any(|u| u == n) {
                used.push(n.to_string());
            }
        }
    }
    let mut bodies: Vec<_> = poses
        .elements
        .into_iter()
        .map(|p| SpringBody::Compression(Box::new(p)))
        .chain(
            poses
                .general
                .into_iter()
                .filter(|p| !crate::spring_pose::printed::is_leaf(p))
                .map(|p| SpringBody::General(Box::new(p))),
        )
        .collect();
    bodies.sort_by_key(SpringBody::site);
    let named_product = |pose: &SpringBody| {
        let site = design.spring_sites.get(pose.site().0)?;
        design.coil_names.get(&site.spring).map(|name| &name.name)
    };
    for name in bodies.iter().filter_map(named_product) {
        if !used.contains(name) {
            used.push(name.clone());
        }
    }
    Ok(bodies
        .into_iter()
        .map(|pose| {
            let label = if design
                .spring_sites
                .get(pose.site().0)
                .is_some_and(|s| matches!(s.mount, crate::spring::SpringMount::Flexure { .. }))
            {
                "living-hinge-web"
            } else {
                "spring"
            };
            NamedSpring {
                name: unique_name(&mut used, format!("{label}-{}", pose.site().0 + 1)),
                product: named_product(&pose).cloned(),
                pose,
            }
        })
        .collect())
}

/// Build one valid operating coil in seat A's local frame. Both STEP and
/// parametric export lower the same scratch IR as the pose proofs.
pub fn lower_spring_body(
    design: &Design,
    pose: &SpringBody,
    backend: &mut impl GeometryBackend,
) -> Result<Handle, Vec<Diagnostic>> {
    let pose = match pose {
        SpringBody::Compression(pose) => pose,
        SpringBody::General(pose) => return pose.lower_local(design, backend).map_err(|d| vec![d]),
    };
    let fail = |why: String| vec![pose.diagnostic(design, why, "E0845")];
    let mut scratch = Design::default();
    let shape = pose_geometry(&mut scratch, pose).map_err(|d| fail(d.message))?;
    let (body, _) = lower_shape_to(&scratch, backend, shape).map_err(|diags| {
        fail(
            diags
                .first()
                .map_or_else(|| "coil lowering failed".into(), |d| d.message.clone()),
        )
    })?;
    if !backend
        .valid_single_solid(body)
        .map_err(|e| fail(e.message))?
    {
        return Err(fail("ground coil is not one valid solid".into()));
    }
    Ok(body)
}

/// A `panel_mount(hole, part, nut)` whose nut must be placed: which edge, which
/// members, and the nut (see [`panel_nut_sites`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NutSite {
    /// The connector (index into [`Design::connectors`]).
    pub connector: usize,
    /// The PANEL member (the hole side — the connector's first operand).
    pub panel: usize,
    /// The panel-mounted PART member (the nut is threaded onto it).
    pub part: usize,
    /// The nut and the panel thickness it clamps.
    pub nut: PanelNut,
}

/// Every panel nut of the assembly, in connector (edge) order — deterministic.
pub fn panel_nut_sites(design: &Design, graph: &AssemblyGraph) -> Vec<NutSite> {
    graph
        .edges
        .iter()
        .filter_map(|e| {
            let conn = design.connectors.get(e.connector)?;
            if conn.kind != ConnectorKind::PanelMount {
                return None;
            }
            Some(NutSite {
                connector: e.connector,
                panel: e.a,
                part: e.b,
                nut: conn.panel_nut?,
            })
        })
        .collect()
}

/// The display name of a panel nut (not yet de-duplicated): a norm nut by its
/// designation (`ISO 4032 M8`), a custom nut solid as `<part member> nut`.
pub fn panel_nut_name(design: &Design, graph: &AssemblyGraph, site: &NutSite) -> String {
    match site.nut.nut {
        NutRef::Standard(i) => match design.standard_parts.get(i) {
            Some(p) => format!("{} {}", p.kind.norm_reference(), p.designation),
            None => "panel nut".to_string(),
        },
        NutRef::Solid(_) => {
            let names = member_display_names(design, graph);
            match names.get(site.part) {
                Some(n) => format!("{n} nut"),
                None => "panel nut".to_string(),
            }
        }
    }
}

/// Place one panel nut at its SOLVED pose: lowered in its own local frame (a norm
/// nut's envelope, or the custom nut solid), then put COAXIAL with the hole's world
/// mate frame `W` with its TOP (local max `Z`, measured) on the panel's far side —
/// the plane `−panel_t` of `W`: `pose = W ∘ T(0, 0, −panel_t − zmax)`. The hole frame's
/// `+Z` points out of the panel toward the part, so the nut hangs below the panel,
/// exactly where it clamps. `Err` carries the reason (the caller localizes it).
pub fn place_panel_nut(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    site: &NutSite,
    backend: &mut impl GeometryBackend,
) -> Result<Handle, String> {
    let (local, pose) = panel_nut_pose(design, graph, solved, site, backend)?;
    place(backend, local, &pose).map_err(|e| e.message)
}

/// The nut of `site` lowered in its own local frame (a norm nut's envelope, or the custom
/// nut solid) and its SOLVED pose ([`place_panel_nut`]: coaxial with the hole's world mate
/// frame `W`, its top on the panel's far side, `W ∘ T(0, 0, −panel_t − zmax)`). The one pose
/// the assembled STEPs and the parametric export place a panel nut at.
pub fn panel_nut_pose(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    site: &NutSite,
    backend: &mut impl GeometryBackend,
) -> Result<(Handle, Transform), String> {
    let conn = design
        .connectors
        .get(site.connector)
        .ok_or_else(|| "its connector is missing".to_string())?;
    let w = world_interface_frame(design, graph, solved, conn.a, site.panel)
        .ok_or_else(|| "the panel hole's mate frame could not be derived".to_string())?;
    let local = match site.nut.nut {
        NutRef::Standard(i) => {
            let part = design
                .standard_parts
                .get(i)
                .ok_or_else(|| "the nut standard part is missing".to_string())?;
            lower_standard_part(part, backend).map_err(|e| e.message)?
        }
        NutRef::Solid(id) => match crate::geom::lower_shape_to(design, backend, id) {
            Ok((h, _)) => h,
            Err(diags) => {
                return Err(diags
                    .first()
                    .map(|d| d.message.clone())
                    .unwrap_or_else(|| "the nut solid did not build".to_string()))
            }
        },
    };
    let zmax = backend.measure_bbox(local).map_err(|e| e.message)?.max[2];
    let off = -site.nut.panel_t - zmax;
    if !off.is_finite() {
        return Err("the nut's extent is not finite".to_string());
    }
    let d = w.z_axis();
    let pose = Transform {
        rot: w.rot,
        trans: [
            w.trans[0] + d[0] * off,
            w.trans[1] + d[1] * off,
            w.trans[2] + d[2] * off,
        ],
    };
    Ok((local, pose))
}

/// Plan the assembled export's placed members, hardware and operating springs.
pub fn plan_assembly_export(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
) -> Result<ExportPlan, Vec<Diagnostic>> {
    if graph.parts.is_empty() {
        return Err(vec![Diagnostic::error(
            "nothing to export: the design has no assembly members",
            Span::new(0, 0),
        )
        .with_code("E0503")]);
    }
    if !solved.disconnected.is_empty() {
        let names = member_display_names(design, graph);
        let list: Vec<String> = solved
            .disconnected
            .iter()
            .map(|&m| format!("#{m} `{}`", names.get(m).map(String::as_str).unwrap_or("?")))
            .collect();
        let span = solved
            .disconnected
            .first()
            .and_then(|&m| graph.parts.get(m))
            .and_then(|p| design.shapes.get(p.shape.0))
            .map(|s| s.span)
            .unwrap_or(Span::new(0, 0));
        return Err(vec![Diagnostic::error(
            format!(
                "cannot write the assembled STEP: part(s) {} have no connector path to ground, \
                 so they have no derived pose — connect them first",
                list.join(", ")
            ),
            span,
        )
        .with_code("E0503")]);
    }
    plan_assembly_with_warnings(design, graph, solved, None, backend).map(|(plan, _)| plan)
}

/// The assembly view used by build and draw when this emit includes a spring.
pub fn plan_spring_assembly(
    design: &Design,
    root: ShapeId,
    backend: &mut impl GeometryBackend,
) -> Result<Option<(ExportPlan, Vec<Diagnostic>)>, Vec<Diagnostic>> {
    let Some(graph) = spring_assembly_graph(design, root) else {
        return Ok(None);
    };
    let solved = crate::assembly::solve(design, &graph);
    plan_assembly_with_warnings(design, &graph, &solved, Some(root), backend).map(Some)
}

/// One emitted deliverable with every body at its solved place: what the viewer shows.
#[derive(Clone, Debug)]
pub struct DeliverablePlan {
    /// Its connector graph; member `i` is item `i` of the plan.
    pub graph: AssemblyGraph,
    pub solved: SolveResult,
    pub plan: ExportPlan,
    /// The lowering's non-fatal warnings.
    pub warnings: Vec<Diagnostic>,
    /// Why `plan` holds the members alone, as they lower, and no hardware or springs: what
    /// failed after every body was built. Empty for a whole plan.
    pub unplaced: Vec<Diagnostic>,
}

/// Plan deliverable `root` for the viewer: the bodies [`plan_assembly_export`] writes, for
/// any emitted shape. A member no connector reaches stays where it was built, as `datum
/// draw` shows it, instead of being refused, and a bolt or spring that cannot be placed
/// leaves the parts to look at ([`DeliverablePlan::unplaced`]). A body that does not build is
/// an error.
pub fn plan_deliverable(
    design: &Design,
    root: ShapeId,
    backend: &mut impl GeometryBackend,
) -> Result<DeliverablePlan, Vec<Diagnostic>> {
    let graph = crate::assembly::build_graph_for(design, root);
    let solved = crate::assembly::solve(design, &graph);
    let Lowered {
        placements,
        warnings,
        ..
    } = crate::geom::lower_shape_to_with_warnings(design, backend, root)?;
    let (plan, unplaced) = match plan_placed(design, &graph, &solved, placements.clone(), backend) {
        Ok(plan) => (plan, Vec::new()),
        Err(why) => {
            let items = member_items(design, &graph, &placements)?;
            let alone = ExportPlan {
                members: items.len(),
                items,
                fasteners: 0,
                nuts: 0,
                springs: 0,
                spring_sites: Vec::new(),
            };
            (alone, why)
        }
    };
    Ok(DeliverablePlan {
        graph,
        solved,
        plan,
        warnings,
        unplaced,
    })
}

fn plan_assembly_with_warnings(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    root: Option<ShapeId>,
    backend: &mut impl GeometryBackend,
) -> Result<(ExportPlan, Vec<Diagnostic>), Vec<Diagnostic>> {
    let Lowered {
        placements,
        warnings,
        ..
    } = match root {
        Some(root) => crate::geom::lower_shape_to_with_warnings(design, backend, root)?,
        None => lower_with_placements_with_warnings(design, backend)?,
    };
    Ok((
        plan_placed(design, graph, solved, placements, backend)?,
        warnings,
    ))
}

/// The members at their placed handles, in member order.
fn member_items(
    design: &Design,
    graph: &AssemblyGraph,
    placements: &crate::geom::Placements,
) -> Result<Vec<AssemblyStepItem>, Vec<Diagnostic>> {
    // A named part's product is its name, its instance the member's (LANGUAGE.md §7.5).
    let step_names = crate::assembly::member_step_names(design, graph);
    let mut items: Vec<AssemblyStepItem> = Vec::new();
    for (i, part) in graph.parts.iter().enumerate() {
        let Some(handle) = placement_of(placements, part.shape) else {
            return Err(vec![Diagnostic::error(
                format!("cannot write the assembled STEP: part #{i} did not build to a solid"),
                design
                    .shapes
                    .get(part.shape.0)
                    .map(|s| s.span)
                    .unwrap_or(Span::new(0, 0)),
            )
            .with_code("E0503")]);
        };
        items.push(AssemblyStepItem {
            handle,
            name: step_names[i].clone(),
            rgb: MEMBER_PALETTE[i % MEMBER_PALETTE.len()],
        });
    }
    Ok(items)
}

/// The plan of the lowered members: each at its working shape, the hardware and the springs.
fn plan_placed(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    mut placements: crate::geom::Placements,
    backend: &mut impl GeometryBackend,
) -> Result<ExportPlan, Vec<Diagnostic>> {
    let names = member_display_names(design, graph);
    let relaxed = (!design.printed_leaves.is_empty()).then(|| placements.clone());
    crate::spring_pose::printed::apply_working_members(
        design,
        graph,
        solved,
        &mut placements,
        true,
        backend,
    )
    .map_err(|d| vec![d])?;
    let mut items = member_items(design, graph, &placements)?;
    let members = items.len();
    let (fasteners, nuts) = place_hardware(design, graph, solved, &placements, names, backend)?;
    let (n_fasteners, n_nuts) = (fasteners.len(), nuts.len());
    items.extend(fasteners);
    items.extend(nuts);
    let springs = plan_springs(
        design,
        graph,
        solved,
        items.iter().map(|i| i.name.as_str()),
        relaxed.as_ref().unwrap_or(&placements),
        backend,
    )?;
    let n_springs = springs.len();
    let spring_sites = springs.iter().map(|s| s.pose.site()).collect();
    for spring in springs {
        let local = lower_spring_body(design, &spring.pose, backend)?;
        let handle = place(backend, local, &spring.pose.frame())
            .map_err(|e| vec![spring.pose.diagnostic(design, e.message, "E0845")])?;
        items.push(AssemblyStepItem {
            handle,
            name: match spring.product {
                Some(product) => format!("{product}\t{}", spring.name),
                None => spring.name,
            },
            rgb: FASTENER_RGB,
        });
    }
    Ok(ExportPlan {
        items,
        members,
        fasteners: n_fasteners,
        nuts: n_nuts,
        springs: n_springs,
        spring_sites,
    })
}

/// The SOLVED pose of the envelope of fastener `part` on the bolted `e`: the transform from
/// the envelope's local frame (shank along `+Z` from 0 to its length, head above) to the
/// assembly's. A LOCATED bolt lies on its mate axis (the base side's frame `+Z` toward the
/// head) with its head bearing on the clamped part or the washer. The bearing height is
/// measured in the mate frame on `clamped` (member `e.b`'s placed solid), within the footprint
/// of the washer or of the head itself: a head in a counterbore, or on a low foot beside a
/// wall, sits where the material under it ends, not on the part's highest point. (On a part
/// with an STL in it a head without a washer sits on the highest point.) A legacy (un-located) bolt sits on the `+Z`
/// stack axis with its head on top of the stack. The one pose both assembled STEPs and the
/// parametric export place a fastener at. `Err` carries the reason (the caller localizes it, `E0504`).
pub fn fastener_pose(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    e: &crate::assembly::AssemblyEdge,
    part: &crate::ir::StandardPart,
    clamped: Option<Handle>,
    backend: &mut impl GeometryBackend,
) -> Result<Transform, String> {
    let conn = design
        .connectors
        .get(e.connector)
        .ok_or_else(|| "its connector is missing".to_string())?;
    // The pose of the screw's local frame (shank along +Z from 0 to L, head above).
    let length = part
        .dimensions
        .get("length")
        .map(|q| q.value)
        .unwrap_or(0.0);
    let shank_offset = if part.kind == StandardPartKind::CapScrew {
        length - conn.washer_thickness(design)
    } else {
        // A washer's local base is already the bearing face of the plate.
        0.0
    };
    let pose = if crate::assembly::connector_is_located(design, conn) {
        let Some(w) = world_interface_frame(design, graph, solved, conn.a, e.a) else {
            return Err("its mate frame could not be derived".into());
        };
        let Some(b_handle) = clamped else {
            return Err("the clamped part did not build".into());
        };
        let seat = bearing_face(design, conn, &w, b_handle, backend)?;
        let d = w.z_axis();
        let off = seat - shank_offset;
        Transform {
            rot: w.rot,
            trans: [
                w.trans[0] + d[0] * off,
                w.trans[1] + d[1] * off,
                w.trans[2] + d[2] * off,
            ],
        }
    } else {
        let top = |m: usize| -> Option<f64> {
            let tf = solved.placement(m)?;
            let h = graph
                .parts
                .get(m)
                .and_then(|p| crate::history::shape_height(design, p.shape))
                .unwrap_or(0.0);
            Some(tf.trans[2] + h)
        };
        let head_z = match (top(e.a), top(e.b)) {
            (Some(x), Some(y)) => x.max(y),
            (Some(x), None) | (None, Some(x)) => x,
            (None, None) => return Err("the clamped parts have no pose".into()),
        };
        Transform::translation(0.0, 0.0, head_z - shank_offset)
    };
    Ok(pose)
}

/// How far out along the `+Z` of its mate frame `w` a LOCATED bolt's head — or the washer
/// under it — bears on the clamped part, whose placed solid is `clamped` (mm): the outermost
/// material under its bearing annulus, so a head in a counterbore sits in it. A head with no
/// material under it (a hole wider than the head) keeps the part's outermost face, and so does
/// one on a part with a mesh (an STL) in it.
pub(crate) fn bearing_face(
    design: &Design,
    conn: &crate::ir::Connector,
    w: &Transform,
    clamped: Handle,
    backend: &mut impl GeometryBackend,
) -> Result<f64, String> {
    let local = place(backend, clamped, &w.inverse()).map_err(|e| e.message)?;
    let bounds = backend.measure_bbox(local).map_err(|e| e.message)?;
    let seat = if let Some(washer) = conn.washer() {
        let ring = design
            .standard_parts
            .get(washer)
            .ok_or("its washer is missing")?;
        annulus_seat(backend, local, &bounds, &ring.envelope)
            .map_err(|e| e.message)?
            .ok_or("no clamped material under the washer's bearing annulus")?
    } else {
        let top = bounds.max[2];
        let ring = conn
            .fastener()
            .and_then(|i| design.standard_parts.get(i))
            .and_then(|p| {
                let dimension = |k: &str| p.dimensions.get(k).copied();
                let outer_diameter = dimension("head_diameter")?;
                Some(Envelope::AnnularRing {
                    outer_diameter,
                    bore: dimension("nominal")?,
                    width: outer_diameter,
                })
            });
        let under_head = match ring.map(|r| annulus_seat(backend, local, &bounds, &r)) {
            // (A mesh is no solid the kernel could cut.)
            Some(Err(_)) if has_mesh(backend, local) => None,
            seat => seat.transpose().map_err(|e| e.message)?.flatten(),
        };
        // (The two measures of a plain outer face agree to the kernel's tolerance.)
        under_head.filter(|&z| z < top - 1e-6).unwrap_or(top)
    };
    if seat.is_finite() {
        Ok(seat)
    } else {
        Err("the clamped part's extent is not finite".into())
    }
}

/// Whether faces of `h` belong to no solid, as those of an STL. (`false` where that is not known.)
fn has_mesh(backend: &mut impl GeometryBackend, h: Handle) -> bool {
    let mut count = || -> GeometryResult<bool> {
        let all = backend.survey(h)?;
        let mut of_solids = 0;
        for solid in backend.solids_of(h)? {
            of_solids += backend.face_count(solid)?;
        }
        Ok(all.solids == 0 || all.faces > of_solids)
    };
    count().unwrap_or(false)
}

/// Height of the clamped material under a bearing annulus (a washer's, a screw head's) in the
/// mate frame; `None`: there is none. What the kernel cannot measure is an error, never `None`.
fn annulus_seat(
    backend: &mut impl GeometryBackend,
    clamped: Handle,
    bounds: &BBox,
    bearing: &Envelope,
) -> GeometryResult<Option<f64>> {
    let Envelope::AnnularRing {
        outer_diameter,
        bore,
        ..
    } = bearing
    else {
        return Err(GeometryError::new(
            "the head washer has no annular envelope",
        ));
    };
    // Extend the tool beyond both ends so the boolean's end planes cannot set the seat.
    let bottom = bounds.min[2] - 1.;
    let footprint = Envelope::AnnularRing {
        outer_diameter: *outer_diameter,
        bore: *bore,
        width: Quantity::mm(bounds.max[2] + 1. - bottom),
    };
    let column = lower_envelope(&footprint, backend)?;
    let column = backend.translate(column, 0., 0., bottom)?;
    let support = backend.intersect(clamped, column)?;
    let volume = backend.volume(support)?;
    if !volume.is_finite() {
        return Err(GeometryError::new(
            "the clamped material under a bearing annulus has no finite volume",
        ));
    }
    if volume <= 0. {
        return Ok(None);
    }
    Ok(Some(backend.measure_bbox_tight(support)?.max[2]))
}

/// Build a bolt's standard part (screw or head washer) at its seated pose.
pub(crate) fn placed_fastener(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    e: &crate::assembly::AssemblyEdge,
    part: &crate::ir::StandardPart,
    placements: &crate::geom::Placements,
    backend: &mut impl GeometryBackend,
) -> Result<Handle, String> {
    let clamped = graph
        .parts
        .get(e.b)
        .and_then(|p| placement_of(placements, p.shape));
    let pose = fastener_pose(design, graph, solved, e, part, clamped, backend)?;
    let envelope = lower_standard_part(part, backend).map_err(|e| e.message)?;
    place(backend, envelope, &pose).map_err(|e| e.message)
}

/// The HARDWARE of an assembly at its solved pose: every bolted fastener's norm envelope
/// (connector order) and every `panel_mount`'s nut (connector order), each named — a
/// fastener by its designation, a nut by [`panel_nut_name`] — and de-duplicated (`-2`, `-3`
/// …) against `used` (the members' names) and each other, steel grey. The one placement both
/// assembled STEPs write ([`plan_assembly_export`], [`write_named_assembly`]). A fastener that
/// cannot be placed is `E0504`, a nut `E0507`.
pub fn place_hardware(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placements: &crate::geom::Placements,
    used: Vec<String>,
    backend: &mut impl GeometryBackend,
) -> Result<(Vec<AssemblyStepItem>, Vec<AssemblyStepItem>), Vec<Diagnostic>> {
    let named = hardware(design, graph, used);
    let mut fasteners: Vec<AssemblyStepItem> = Vec::new();
    for f in named.fasteners {
        let (e, part, name) = (&graph.edges[f.edge], &design.standard_parts[f.part], f.name);
        let conn = &design.connectors[e.connector];
        let fail = |why: String| {
            vec![Diagnostic::error(
                format!(
                    "cannot place the `{}` fastener envelope in the assembled STEP: {why}",
                    part.designation
                ),
                conn.span,
            )
            .with_code("E0504")]
        };
        let placed =
            placed_fastener(design, graph, solved, e, part, placements, backend).map_err(fail)?;
        fasteners.push(AssemblyStepItem {
            handle: placed,
            name,
            rgb: FASTENER_RGB,
        });
    }
    let mut nuts: Vec<AssemblyStepItem> = Vec::new();
    // Every panel mount's own nut, as its own named solid (connector order).
    for n in named.nuts {
        let span = design
            .connectors
            .get(n.site.connector)
            .map(|c| c.span)
            .unwrap_or(Span::new(0, 0));
        let placed = place_panel_nut(design, graph, solved, &n.site, backend).map_err(|why| {
            vec![Diagnostic::error(
                format!(
                    "cannot place the panel nut `{}` in the assembled STEP: {why}",
                    n.base
                ),
                span,
            )
            .with_code("E0507")]
        })?;
        nuts.push(AssemblyStepItem {
            handle: placed,
            name: n.name,
            rgb: FASTENER_RGB,
        });
    }
    Ok((fasteners, nuts))
}

/// One bolted fastener of an assembly ([`hardware`]).
#[derive(Clone, Debug, PartialEq)]
pub struct NamedFastener {
    /// Its edge (index into `graph.edges`).
    pub edge: usize,
    /// The fastener (index into [`Design::standard_parts`]).
    pub part: usize,
    /// Its unique name (`ISO 4762 M8x40`, then `-2`, …).
    pub name: String,
}

/// One `panel_mount` nut of an assembly ([`hardware`]).
#[derive(Clone, Debug, PartialEq)]
pub struct NamedNut {
    pub site: NutSite,
    /// Its name before de-duplication ([`panel_nut_name`]).
    pub base: String,
    /// Its unique name.
    pub name: String,
}

/// The hardware of an assembly, named.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NamedHardware {
    /// Every bolted fastener, in edge (connector) order.
    pub fasteners: Vec<NamedFastener>,
    /// Every panel nut, in connector order.
    pub nuts: Vec<NamedNut>,
}

/// The HARDWARE an assembled STEP places, NAMED: every bolted fastener (a fastener by its
/// norm and designation, `ISO 4762 M8x40`) then every `panel_mount` nut
/// ([`panel_nut_name`]), each de-duplicated (`-2`, `-3`, …) against `used` (the members'
/// display names) and every name before it. The one naming both assembled STEPs and the
/// parametric export use.
pub fn hardware(design: &Design, graph: &AssemblyGraph, mut used: Vec<String>) -> NamedHardware {
    let mut out = NamedHardware::default();
    for (edge, e) in graph.edges.iter().enumerate() {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        for index in conn.fastener().into_iter().chain(conn.washer()) {
            let Some(part) = design.standard_parts.get(index) else {
                continue;
            };
            let name = unique_name(
                &mut used,
                format!("{} {}", part.kind.norm_reference(), part.designation),
            );
            out.fasteners.push(NamedFastener {
                edge,
                part: index,
                name,
            });
        }
    }
    for site in panel_nut_sites(design, graph) {
        let base = panel_nut_name(design, graph, &site);
        let name = unique_name(&mut used, base.clone());
        out.nuts.push(NamedNut { site, base, name });
    }
    out
}

fn unique_name(used: &mut Vec<String>, base: String) -> String {
    let mut name = base.clone();
    let mut k = 2;
    while used.contains(&name) {
        name = format!("{base}-{k}");
        k += 1;
    }
    used.push(name.clone());
    name
}

/// Plan the export and WRITE it to `path` as one STEP whose top product is
/// `top_name`. Returns the plan (for the CLI's summary line).
pub fn write_assembly_step(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    top_name: &str,
    path: &std::path::Path,
    backend: &mut impl GeometryBackend,
) -> Result<ExportPlan, Vec<Diagnostic>> {
    let plan = plan_assembly_export(design, graph, solved, backend)?;
    backend
        .write_step_assembly(&plan.items, top_name, path)
        .map_err(|e| {
            vec![Diagnostic::error(
                format!(
                    "could not write the assembled STEP `{}`: {}",
                    path.display(),
                    e.message
                ),
                Span::new(0, 0),
            )
            .with_code("E0502")]
        })?;
    Ok(plan)
}

/// Canonicalize the PRESENTATION (colour) block of an ISO-10303-21 text so the file
/// is byte-deterministic.
///
/// The XCAF STEP writer emits the colour styles in an order taken from an internal
/// shape map keyed by memory address, so two writes of the same assembly can list the
/// `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION` groups (and the shared
/// `COLOUR_RGB`s) in a different order. Everything before that block (the geometry
/// and product structure) is already deterministic. This rewrites ONLY the trailing
/// style block: its groups are sorted by the (deterministic) geometry entities they
/// reference, then the block's entities are renumbered in a depth-first walk of the
/// sorted groups (reusing exactly the same id set), each written on one line.
///
/// Conservative: if the text has no style block, or any entity OUTSIDE the block
/// references one inside it (not the shape this writer produces), the input is
/// returned unchanged. Pure text processing — no kernel.
pub fn canonicalize_step_styles(text: &str) -> String {
    const ROOT: &str = "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION";
    let Some(data_start) = text.find("\nDATA;\n").map(|i| i + "\nDATA;\n".len()) else {
        return text.to_string();
    };
    let Some(data_len) = text[data_start..].find("\nENDSEC;") else {
        return text.to_string();
    };
    let data = &text[data_start..data_start + data_len + 1];
    // Records: `#id = body;` (a body may span lines; it ends with `;` at a line end).
    // Kept as (id, one-line body, original raw text).
    let mut records: Vec<(u64, String)> = Vec::new();
    let mut raws: Vec<String> = Vec::new();
    let mut cur: Option<(u64, String, String)> = None;
    for line in data.lines() {
        if cur.is_none() {
            let Some(rest) = line.strip_prefix('#') else {
                return text.to_string();
            };
            let Some(eq) = rest.find(" = ") else {
                return text.to_string();
            };
            let Ok(id) = rest[..eq].parse::<u64>() else {
                return text.to_string();
            };
            cur = Some((id, rest[eq + 3..].to_string(), format!("{line}\n")));
        } else if let Some((_, body, raw)) = cur.as_mut() {
            body.push_str(line.trim_start());
            raw.push_str(line);
            raw.push('\n');
        }
        if line.ends_with(';') {
            if let Some((id, body, raw)) = cur.take() {
                records.push((id, body));
                raws.push(raw);
            }
        }
    }
    if cur.is_some() {
        return text.to_string();
    }
    // The NEXT_ASSEMBLY_USAGE_OCCURRENCE ids come from a PROCESS-global counter in
    // the writer (a second export in the same process continues at 9, 10, …):
    // renumber them 1, 2, … in file order, each record on one line.
    const NAUO: &str = "NEXT_ASSEMBLY_USAGE_OCCURRENCE('";
    let mut nauo = 0usize;
    for (k, (id, body)) in records.iter_mut().enumerate() {
        if let Some(rest) = body.strip_prefix(NAUO) {
            if let Some(q) = rest.find('\'') {
                nauo += 1;
                *body = format!("{NAUO}{nauo}{}", &rest[q..]);
                raws[k] = format!("#{id} = {body}\n");
            }
        }
    }
    let Some(first) = records.iter().position(|(_, b)| b.starts_with(ROOT)) else {
        // No style block: still emit the NAUO-normalized records.
        let mut out = String::with_capacity(text.len());
        out.push_str(&text[..data_start]);
        for raw in &raws {
            out.push_str(raw);
        }
        out.push_str(&text[data_start + data_len + 1..]);
        return out;
    };
    let region_ids: Vec<u64> = records[first..].iter().map(|(id, _)| *id).collect();
    let in_region = |id: u64| region_ids.binary_search(&id).is_ok();
    if region_ids.windows(2).any(|w| w[0] >= w[1]) {
        return text.to_string();
    }
    // No entity before the block may point into it.
    if records[..first]
        .iter()
        .any(|(_, b)| refs(b).into_iter().any(in_region))
    {
        return text.to_string();
    }
    let body_of = |id: u64| -> Option<&str> {
        records[first..]
            .iter()
            .find(|(i, _)| *i == id)
            .map(|(_, b)| b.as_str())
    };
    // Group roots, sorted by the geometry they style (out-of-block references, in
    // depth-first order), then by their own text with block references blanked.
    let mut roots: Vec<(Vec<u64>, u64)> = Vec::new();
    for (id, body) in &records[first..] {
        if !body.starts_with(ROOT) {
            continue;
        }
        let mut key = Vec::new();
        let mut seen = Vec::new();
        let mut stack = vec![*id];
        while let Some(n) = stack.pop() {
            if seen.contains(&n) {
                continue;
            }
            seen.push(n);
            let Some(b) = body_of(n) else { continue };
            let mut inner = Vec::new();
            for r in refs(b) {
                if in_region(r) {
                    inner.push(r);
                } else {
                    key.push(r);
                }
            }
            stack.extend(inner.into_iter().rev());
        }
        roots.push((key, *id));
    }
    roots.sort();
    // Depth-first renumbering over the sorted groups.
    let mut order: Vec<u64> = Vec::new();
    for (_, root) in &roots {
        let mut stack = vec![*root];
        while let Some(n) = stack.pop() {
            if order.contains(&n) || !in_region(n) {
                continue;
            }
            order.push(n);
            if let Some(b) = body_of(n) {
                let inner: Vec<u64> = refs(b).into_iter().filter(|&r| in_region(r)).collect();
                stack.extend(inner.into_iter().rev());
            }
        }
    }
    for &id in &region_ids {
        if !order.contains(&id) {
            order.push(id);
        }
    }
    let new_id = |old: u64| -> u64 {
        order
            .iter()
            .position(|&o| o == old)
            .map(|p| region_ids[p])
            .unwrap_or(old)
    };
    let mut out = String::with_capacity(text.len());
    out.push_str(&text[..data_start]);
    // The prefix records as they appeared (already deterministic, NAUO ids
    // normalized above).
    for raw in &raws[..first] {
        out.push_str(raw);
    }
    for (pos, &old) in order.iter().enumerate() {
        let body = body_of(old).unwrap_or("");
        out.push_str(&format!(
            "#{} = {}\n",
            region_ids[pos],
            renumber(body, &new_id, &in_region)
        ));
    }
    out.push_str(&text[data_start + data_len + 1..]);
    out
}

/// The `#n` entity references in a STEP record body, in textual order, skipping
/// quoted strings.
fn refs(body: &str) -> Vec<u64> {
    let mut out = Vec::new();
    let bytes = body.as_bytes();
    let mut i = 0;
    let mut in_str = false;
    while i < bytes.len() {
        let c = bytes[i];
        if c == b'\'' {
            in_str = !in_str;
        } else if !in_str && c == b'#' {
            let start = i + 1;
            let mut j = start;
            while j < bytes.len() && bytes[j].is_ascii_digit() {
                j += 1;
            }
            if let Ok(n) = body[start..j].parse::<u64>() {
                out.push(n);
            }
            i = j;
            continue;
        }
        i += 1;
    }
    out
}

/// `body` with every in-block `#n` reference replaced by its new id.
fn renumber(body: &str, new_id: &impl Fn(u64) -> u64, in_region: &impl Fn(u64) -> bool) -> String {
    let mut out = String::with_capacity(body.len());
    let mut in_str = false;
    let mut chars = body.char_indices().peekable();
    while let Some((i, c)) = chars.next() {
        if c == '\'' {
            in_str = !in_str;
        }
        if !in_str && c == '#' {
            let start = i + 1;
            let mut end = start;
            while let Some(&(j, d)) = chars.peek() {
                if d.is_ascii_digit() {
                    end = j + 1;
                    chars.next();
                } else {
                    break;
                }
            }
            match body[start..end].parse::<u64>() {
                Ok(n) => {
                    let m = if in_region(n) { new_id(n) } else { n };
                    out.push_str(&format!("#{m}"));
                }
                Err(_) => out.push('#'),
            }
            continue;
        }
        out.push(c);
    }
    out
}

/// Apply a rigid [`Transform`] to a handle: the rotation (as an axis-angle `rotate`
/// about the origin), then the translation.
fn place(backend: &mut impl GeometryBackend, h: Handle, tf: &Transform) -> GeometryResult<Handle> {
    let rotated = match tf.axis_angle() {
        Some((_, a)) if a.abs() <= 1e-12 => h,
        Some(([x, y, z], a)) => backend.rotate(h, x, y, z, a)?,
        None => {
            return Err(crate::geom::GeometryError::new(
                "not a rigid rotation (non-orthonormal matrix)",
            ))
        }
    };
    let [dx, dy, dz] = tf.trans;
    if dx == 0.0 && dy == 0.0 && dz == 0.0 {
        return Ok(rotated);
    }
    backend.translate(rotated, dx, dy, dz)
}

/// The GLOBAL STEP of a mechanism or spring assembly (`datum export`): every member at its SOLVED
/// pose with its REAL geometry (threads included), named by its source binding, grouped
/// by the `/` of nested assemblies, identical parts ONE product placed several times
/// (`write_step_named`) — then its HARDWARE ([`place_hardware`]: every bolted fastener's
/// envelope and every `panel_mount` nut, the same placement and names as
/// [`plan_assembly_export`]), so a custom nut exported as its own print file is in the
/// machine too. Returns the number of members written (the hardware comes on top).
pub fn write_named_assembly(
    design: &Design,
    graph: &AssemblyGraph,
    top_name: &str,
    path: &std::path::Path,
    backend: &mut impl GeometryBackend,
) -> Result<usize, Vec<Diagnostic>> {
    let plan = plan_named_assembly(design, graph, backend)?;
    write_named_plan(&plan, top_name, path, backend)?;
    Ok(plan.members)
}

/// The plan [`write_named_assembly`] writes — every member lowered at its solved pose, the
/// hardware and the operating springs — built through `backend` WITHOUT writing anything (the
/// export plans it while its pre-write gate runs and writes it with [`write_named_plan`], on
/// the same backend, only once the gate admitted the design).
pub fn plan_named_assembly(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> Result<ExportPlan, Vec<Diagnostic>> {
    let solved = crate::assembly::solve(design, graph);
    // Per-part export accepts manually positioned members of a compound even
    // when the solver has no connector path to them.
    plan_assembly_with_warnings(design, graph, &solved, None, backend).map(|(plan, _)| plan)
}

/// Write a previously lowered assembly plan as a named, grouped STEP.
pub fn write_named_plan(
    plan: &ExportPlan,
    top_name: &str,
    path: &std::path::Path,
    backend: &mut impl GeometryBackend,
) -> Result<(), Vec<Diagnostic>> {
    // A trie of the names' `/` groups, in member order.
    #[derive(Default)]
    struct Group {
        name: String,
        leaves: Vec<(String, Handle)>,
        groups: Vec<Group>,
        order: Vec<(bool, usize)>, // (is_group, index)
    }
    let mut root = Group {
        name: top_name.to_string(),
        ..Group::default()
    };
    for item in plan.items.iter().take(plan.members) {
        let (product, path) = match item.name.split_once('\t') {
            Some((product, path)) => (Some(product), path),
            None => (None, item.name.as_str()),
        };
        let mut segs = path.rsplitn(2, '/');
        let leaf = segs.next().unwrap_or(path);
        let groups = segs.next();
        let mut g = &mut root;
        if let Some(groups) = groups {
            for seg in groups.split('/') {
                let idx = match g.groups.iter().position(|c| c.name == seg) {
                    Some(i) => i,
                    None => {
                        let i = g.groups.len();
                        g.groups.push(Group {
                            name: seg.to_string(),
                            ..Group::default()
                        });
                        g.order.push((true, i));
                        i
                    }
                };
                g = g.groups.get_mut(idx).ok_or_else(|| {
                    vec![
                        Diagnostic::error("assembly STEP group is missing", Span::new(0, 0))
                            .with_code("E0502"),
                    ]
                })?;
            }
        };
        // A named part (LANGUAGE.md §7.5): its product is its name, the instance the
        // member's (`<name>\t<member>`, split by the writer).
        g.leaves.push((
            match product {
                Some(n) => format!("{n}\t{leaf}"),
                None => leaf.to_string(),
            },
            item.handle,
        ));
        let i = g.leaves.len() - 1;
        g.order.push((false, i));
    }
    // Hardware and spring products keep their full names at the top assembly.
    for item in plan.items.iter().skip(plan.members) {
        root.leaves.push((item.name.clone(), item.handle));
        root.order.push((false, root.leaves.len() - 1));
    }
    fn build(
        g: &Group,
        backend: &mut impl GeometryBackend,
    ) -> crate::geom::GeometryResult<(Handle, crate::step_names::NamedNode)> {
        let mut handles = Vec::new();
        let mut children = Vec::new();
        for &(is_group, i) in &g.order {
            if is_group {
                let group = g.groups.get(i).ok_or_else(|| {
                    crate::geom::GeometryError::new("assembly STEP group is missing")
                })?;
                let (h, n) = build(group, backend)?;
                handles.push(h);
                children.push(n);
            } else {
                let (name, h) = g.leaves.get(i).ok_or_else(|| {
                    crate::geom::GeometryError::new("assembly STEP member is missing")
                })?;
                handles.push(*h);
                children.push(crate::step_names::NamedNode {
                    name: name.clone(),
                    children: Vec::new(),
                });
            }
        }
        let h = backend.compound(&handles)?;
        Ok((
            h,
            crate::step_names::NamedNode {
                name: g.name.clone(),
                children,
            },
        ))
    }
    let (h, tree) = build(&root, backend).map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;
    backend.write_step_named(h, &tree, path).map_err(|e| {
        vec![Diagnostic::error(
            format!(
                "could not write the assembled STEP `{}`: {}",
                path.display(),
                e.message
            ),
            Span::new(0, 0),
        )
        .with_code("E0502")]
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::{build_graph, solve};
    use crate::geom::StubBackend;
    use crate::pipeline::compile;

    #[test]
    fn a_disconnected_member_refuses_the_export_e0503() {
        let src = r#"
            fn main() { emit a(); }
            fn a() -> Part {
                let x = box(10.0mm, 10.0mm, 2.0mm);
                let y = box(10.0mm, 10.0mm, 2.0mm);
                return assembly(x, y);
            }
        "#;
        let r = compile(src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let err = plan_assembly_export(&d, &g, &s, &mut StubBackend::new()).unwrap_err();
        assert_eq!(err[0].code.as_deref(), Some("E0503"));
        assert!(err[0].message.contains("#1 `y`"), "{}", err[0].message);
    }

    /// Two writes of the same assembly whose style groups (and the shared colour)
    /// came out in a different order canonicalize to the SAME bytes.
    #[test]
    fn style_blocks_in_any_order_canonicalize_identically() {
        let head = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = SOLID('a');\n#2 = SOLID('b');\n";
        let tail = "ENDSEC;\nEND-ISO-10303-21;\n";
        let a = format!(
            "{head}#3 = MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(\n    #4),#1);\n\
             #4 = STYLED_ITEM('color',(#5),#1);\n#5 = COLOUR_RGB('',0.5,0.5,0.5);\n\
             #6 = MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(#7),#2);\n\
             #7 = STYLED_ITEM('color',(#5),#2);\n{tail}"
        );
        let b = format!(
            "{head}#3 = MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(#4),#2);\n\
             #4 = STYLED_ITEM('color',(#5),#2);\n#5 = COLOUR_RGB('',0.5,0.5,0.5);\n\
             #6 = MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(\n    #7),#1);\n\
             #7 = STYLED_ITEM('color',(#5),#1);\n{tail}"
        );
        let ca = canonicalize_step_styles(&a);
        let cb = canonicalize_step_styles(&b);
        assert_eq!(ca, cb);
        assert!(ca.starts_with(head));
        assert!(ca.ends_with(tail));
        assert!(ca.contains(
            "#3 = MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(#4),#1);\n\
             #4 = STYLED_ITEM('color',(#5),#1);\n#5 = COLOUR_RGB('',0.5,0.5,0.5);\n"
        ));
        // Idempotent, and a text without a style block is untouched.
        assert_eq!(canonicalize_step_styles(&ca), ca);
        let plain = format!("{head}{tail}");
        assert_eq!(canonicalize_step_styles(&plain), plain);
        // Process-global NAUO ids are renumbered 1, 2, … in file order (one line each).
        let second_run = format!(
            "{head}#3 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('9','a','',#1,\n  #2,$);\n\
             #4 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('10','b','',#1,#2,$);\n{tail}"
        );
        let c = canonicalize_step_styles(&second_run);
        assert!(
            c.contains("#3 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','a','',#1,#2,$);\n"),
            "{c}"
        );
        assert!(
            c.contains("#4 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','b','',#1,#2,$);\n"),
            "{c}"
        );
    }

    #[test]
    fn the_stub_cannot_write_an_assembled_step_e0502() {
        let src = r#"
            fn main() { emit a(); }
            fn a() -> Part { return assembly(box(10.0mm, 10.0mm, 2.0mm)); }
        "#;
        let d = compile(src).design.unwrap();
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let path = std::env::temp_dir().join("datum_stub_assembly.step");
        let err = write_assembly_step(&d, &g, &s, "a", &path, &mut StubBackend::new()).unwrap_err();
        assert_eq!(err[0].code.as_deref(), Some("E0502"));
    }
}
