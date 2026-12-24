//! [`lower_deliverable`]: a deliverable — the part function's returned solid or part — as
//! the model's component tree, by datum's own assembly rules.
//!
//! - **Members**: the deliverable's leaf members and their connector graph are the ones
//!   `datum assembly` solves ([`datum_core::assembly::build_graph_for`]); every member is an
//!   [`crate::model::Occurrence`] at its SOLVED pose (exactly what `datum assembly -o`
//!   writes), named by its display name ([`datum_core::assembly::member_display_names`]:
//!   the `assembly(a, b, …)` binding). A nested name `br/a` is the occurrence path `br` →
//!   `a`: `br` is a SUB-ASSEMBLY component (placed at the identity, as the lowering places
//!   a nested union) holding `a` at its solved pose.
//! - **Copies**: one component per DISTINCT part — `datum export`'s distinct-print rule
//!   ([`datum_core::part_plan::PrintKeys`]: the same geometry made and printed the same
//!   way) AND the same parametric bindings (the same expression for every number, so a
//!   change of a parameter moves every copy alike); identical copies are occurrences of
//!   it, the component named by the first copy's name without group path and copy number
//!   ([`datum_core::part_plan::base_name`]). Each component is filled by
//!   [`super::part::lower_part`] from its first copy, in the part's own modeling frame.
//! - **Hardware**: every bolted fastener and every `panel_mount` nut is placed and named
//!   exactly as the assembled STEP places and names it
//!   ([`datum_core::assembly_export::hardware`], [`datum_core::assembly_export::fastener_pose`],
//!   [`datum_core::assembly_export::panel_nut_pose`]). A fastener or norm nut is a
//!   `Purchased` component (its envelope a frozen body, one component per distinct
//!   standard part); a custom nut solid is a made part like any other.
//! - **Environment** geometry (`reference(…)`, an imported part) is a `Reference`
//!   component. Nothing is dropped.
//! - **Connectors** stay data ([`crate::model::Connector`]): datum's kind, the two member
//!   occurrences, their mate frames in each member's own frame (the located interfaces'
//!   frames; an un-located connector has none and says so in its note), the freedoms it
//!   leaves.
//! - **Joints** ([`super::joints`]): the connector that placed each member, every fastener
//!   and panel nut, as a [`crate::model::Joint`] whose frames are expressions; the poses the
//!   joints give at moved parameters are checked against the design re-run there
//!   ([`super::joints::check_poses`]: a pose that does not follow is a `W0920` and a
//!   [`crate::model::FixedNumber`]). [`pose_dependence`] lists which planned poses move at
//!   all.

use std::collections::{BTreeMap, BTreeSet};

use datum_core::assembly::{build_graph_for, member_display_names, Transform};
use datum_core::assembly_export::{fastener_pose, hardware, panel_nut_pose};
use datum_core::diag::Diagnostic;
use datum_core::geom::{GeometryBackend, Handle};
use datum_core::ir::{ConnectorKind, Design, NutRef, ShapeId};
use datum_core::param::check::DependencyReport;
use datum_core::param::slots::{object_numbers, Slot};
use datum_core::param::{Binding, ExprId as DatumExprId, Sym};
use datum_core::part_plan::{base_name, PrintKey, PrintKeys};
use datum_core::span::Span;
use datum_core::units::{Dimension, Quantity};

use super::cx::{subtree_objects, LowerCx};
use super::joints::MovedPlan;
use super::part::{lower_part, lower_spring};
use crate::model::{
    ComponentId, ComponentRole, Connector, Dof, ExprId, FeatureKind, Frozen, FrozenRef, MateFrame,
    OccPath, Placement, Rotation,
};

/// What a planned component is built from.
#[derive(Clone, Debug, PartialEq)]
pub enum Source {
    /// A made part (or a custom nut solid): its first copy's shape.
    Made(ShapeId),
    /// A printed host at its solved deflection (one fused body).
    LeafHost(ShapeId),
    /// Environment geometry (`reference(…)`, an import): placed, never fabricated.
    Reference(ShapeId),
    /// A purchased standard part: `Design::standard_parts[i]`, its envelope frozen.
    Purchased(usize),
    /// A spring in its seat A frame at the operating length.
    DeformedElement(Box<datum_core::assembly_export::SpringBody>),
}

/// One component of the plan (a sub-assembly is not planned: it follows from the paths).
#[derive(Clone, Debug, PartialEq)]
pub struct PlannedComponent {
    /// Its name, unique in the plan.
    pub name: String,
    pub source: Source,
}

/// What an occurrence places.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Placed {
    /// Assembly member `i` (index into the graph's parts).
    Member(usize),
    /// The fastener of connector `i` (a bolt).
    Fastener(usize),
    /// The panel nut of connector `i`.
    Nut(usize),
    /// The stable source application index.
    Spring(datum_core::spring::SpringSiteId),
}

/// One occurrence of the plan.
#[derive(Clone, Debug, PartialEq)]
pub struct PlannedOccurrence {
    /// Its member path: the assembled STEP's name split at `/` (`br/a` → `["br", "a"]`).
    pub path: Vec<String>,
    /// Its component (index into [`AssemblyPlan::components`]).
    pub component: usize,
    /// Its SOLVED pose in the deliverable's frame.
    pub pose: Transform,
    pub placed: Placed,
}

/// The component tree of one deliverable (see the module docs), before any part is lowered.
#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyPlan {
    /// The deliverable's root shape.
    pub root: ShapeId,
    /// The leaf members' shapes, in member order (the graph's parts).
    pub members: Vec<ShapeId>,
    /// Whether the deliverable is ONE part (no assembly): its single occurrence is at the
    /// identity, named by the model.
    pub single: bool,
    /// The distinct components, in first-use order.
    pub components: Vec<PlannedComponent>,
    /// Every occurrence in the assembled STEP's order: members (member order), fasteners
    /// (connector order), panel nuts (connector order), springs (site order).
    pub occurrences: Vec<PlannedOccurrence>,
    /// The graph's connector edges between two members, by connector index, with the two
    /// members' occurrence indices.
    pub connectors: Vec<(usize, usize, usize)>,
}

impl AssemblyPlan {
    /// The sub-assemblies its member paths name, in the order the lowering creates them
    /// (first use, member order): `(path key, component name)` — the key the `/`-joined
    /// prefix (`br`, `br/x`), the name its last segment made unique against every planned
    /// component and earlier sub-assembly ([`lower_deliverable`] names them so).
    pub fn sub_assemblies(&self) -> Vec<(String, String)> {
        let mut taken: BTreeSet<String> = self.components.iter().map(|c| c.name.clone()).collect();
        let mut out: Vec<(String, String)> = Vec::new();
        for occ in &self.occurrences {
            let prefix = occ.path.split_last().map_or(&[][..], |(_, p)| p);
            for depth in 0..prefix.len() {
                let key = prefix[..=depth].join("/");
                if out.iter().all(|(k, _)| *k != key) {
                    let name = unique(&mut taken, &prefix[depth]);
                    out.push((key, name));
                }
            }
        }
        out
    }

    /// The planned components a `--part <want>` export covers, BEFORE anything is lowered
    /// (the names the lowered model will carry): a component by name; a sub-assembly by its
    /// name — every component under it; a member by its `/`-joined path (`br/a`) — its
    /// component. `None`: `want` names nothing.
    pub fn part_scope(&self, want: &str) -> Option<Vec<usize>> {
        if let Some(c) = self.components.iter().position(|c| c.name == want) {
            return Some(vec![c]);
        }
        if let Some((key, _)) = self.sub_assemblies().into_iter().find(|(_, n)| n == want) {
            let segs: Vec<&str> = key.split('/').collect();
            let mut out: Vec<usize> = Vec::new();
            for occ in &self.occurrences {
                let under =
                    occ.path.len() > segs.len() && occ.path.iter().zip(&segs).all(|(a, b)| a == b);
                if under && !out.contains(&occ.component) {
                    out.push(occ.component);
                }
            }
            return Some(out);
        }
        self.occurrences
            .iter()
            .find(|o| o.path.join("/") == want)
            .map(|o| vec![o.component])
    }

    /// Every name [`AssemblyPlan::part_scope`] accepts as a component: the components',
    /// then the sub-assemblies'.
    pub fn component_names(&self) -> Vec<String> {
        let mut out: Vec<String> = self.components.iter().map(|c| c.name.clone()).collect();
        out.extend(self.sub_assemblies().into_iter().map(|(_, n)| n));
        out
    }
}

/// How every number of a subtree is bound ([`signature`]).
type Signature = Vec<(u8, Option<DatumExprId>, Vec<String>)>;

/// The `E0921` refusal of a pose that cannot be derived.
fn no_pose(message: String, span: Span) -> Diagnostic {
    Diagnostic::error(message, span).with_code("E0921")
}

/// The parametric SIGNATURE of the subtree `root`: how every number under it is bound
/// (its expression node, constant, or untracked with the parameters it moved with), in
/// object order — equal for two copies whose numbers follow the parameters alike.
fn signature(
    design: &Design,
    bindings: &BTreeMap<&Slot, &Binding>,
    frozen: &BTreeMap<&Slot, &Vec<String>>,
    root: ShapeId,
) -> Signature {
    let mut out = Vec::new();
    for obj in subtree_objects(design, root) {
        for (slot, _) in object_numbers(design, obj) {
            let deps = frozen.get(&slot).map(|d| (*d).clone()).unwrap_or_default();
            out.push(match bindings.get(&slot).map(|b| b.sym) {
                Some(Sym::Tracked(e)) => (0, Some(e), deps),
                Some(Sym::Const) => (1, None, deps),
                Some(Sym::Untracked | Sym::WithLetters(_)) | None => (2, None, deps),
            });
        }
    }
    out
}

/// A component name unique in `taken` (`base`, `base_2`, …; an empty base is `part`).
fn unique(taken: &mut BTreeSet<String>, base: &str) -> String {
    let base = if base.is_empty() { "part" } else { base };
    let mut name = base.to_string();
    let mut k = 2;
    while taken.contains(&name) {
        name = format!("{base}_{k}");
        k += 1;
    }
    taken.insert(name.clone());
    name
}

/// A member path from a display name: `/`-separated, an empty segment is `_`.
fn path_of(name: &str) -> Vec<String> {
    name.split('/')
        .map(|s| if s.is_empty() { "_" } else { s }.to_string())
        .collect()
}

/// Plan the deliverable `root` of `design` (see the module docs): its components, its
/// occurrences at their solved poses and its connectors. `report` (the perturbation check
/// of the same compile) separates copies that follow the parameters differently; without
/// it copies are grouped by the distinct-print rule alone. `model_name` names a single
/// part's occurrence. The backend measures what the hardware poses need (a located bolt's
/// seat, a panel nut's height).
pub fn plan_deliverable<B: GeometryBackend>(
    design: &Design,
    report: Option<&DependencyReport>,
    root: ShapeId,
    model_name: &str,
    backend: &mut B,
) -> Result<AssemblyPlan, Vec<Diagnostic>> {
    plan_deliverable_impl(design, report, root, model_name, backend, true)
}

/// The re-solved occurrences used by pose and motion checks. Components are not
/// observed at these points, so skip print keys and component deduplication.
pub(crate) fn plan_poses<B: GeometryBackend>(
    design: &Design,
    root: ShapeId,
    model_name: &str,
    backend: &mut B,
) -> Result<AssemblyPlan, Vec<Diagnostic>> {
    plan_deliverable_impl(design, None, root, model_name, backend, false)
}

fn plan_deliverable_impl<B: GeometryBackend>(
    design: &Design,
    report: Option<&DependencyReport>,
    root: ShapeId,
    model_name: &str,
    backend: &mut B,
    group_prints: bool,
) -> Result<AssemblyPlan, Vec<Diagnostic>> {
    let span_of = |s: ShapeId| {
        design
            .shapes
            .get(s.0)
            .map(|s| s.span)
            .unwrap_or(Span::new(0, 0))
    };
    let graph = build_graph_for(design, root);
    let mut taken: BTreeSet<String> = BTreeSet::new();
    let mut plan = AssemblyPlan {
        root,
        members: graph.parts.iter().map(|p| p.shape).collect(),
        single: false,
        components: Vec::new(),
        occurrences: Vec::new(),
        connectors: Vec::new(),
    };
    let members: Vec<ShapeId> = graph.parts.iter().map(|p| p.shape).collect();
    if members == [root] || members.is_empty() {
        // One part: one component, one occurrence at the identity.
        let source = if design.is_reference(root) {
            Source::Reference(root)
        } else {
            Source::Made(root)
        };
        plan.single = true;
        plan.members = vec![root];
        plan.components.push(PlannedComponent {
            name: unique(&mut taken, model_name),
            source,
        });
        plan.occurrences.push(PlannedOccurrence {
            path: vec![model_name.to_string()],
            component: 0,
            pose: Transform::IDENTITY,
            placed: Placed::Member(0),
        });
        return Ok(plan);
    }
    // The checks the lowering of a union makes before it places anything.
    let mut refused = datum_core::assembly::gear_train_diagnostics(design, &graph);
    let solved = datum_core::assembly::solve(design, &graph);
    refused.extend(datum_core::assembly::frame_diagnostics(
        design, &graph, &solved,
    ));
    if !refused.is_empty() {
        return Err(refused);
    }
    let names = member_display_names(design, &graph);
    if !solved.disconnected.is_empty() {
        let list: Vec<String> = solved
            .disconnected
            .iter()
            .map(|&m| format!("`{}`", names.get(m).map(String::as_str).unwrap_or("?")))
            .collect();
        let first = graph.parts[solved.disconnected[0]].shape;
        return Err(vec![no_pose(
            format!(
                "cannot export the assembly: member{} {} {} no connector path to ground, so \
                 no solved pose — connect {} first",
                if list.len() == 1 { "" } else { "s" },
                list.join(", "),
                if list.len() == 1 { "has" } else { "have" },
                if list.len() == 1 { "it" } else { "them" }
            ),
            span_of(first),
        )]);
    }
    // Made / reference parts: one component per distinct print with equal bindings.
    let keys = group_prints.then(|| PrintKeys::new(design));
    let bindings = keys
        .as_ref()
        .and(design.param.as_ref())
        .map(|record| record.binding_map());
    let frozen = report
        .map(|r| r.frozen.iter().map(|f| (&f.slot, &f.depends_on)).collect())
        .unwrap_or_default();
    let mut by_shape: BTreeMap<ShapeId, usize> = BTreeMap::new();
    let mut by_digest: BTreeMap<_, Vec<(PrintKey, Signature, bool, usize)>> = BTreeMap::new();
    let mut component_of = |shape: ShapeId,
                            name: &str,
                            plan: &mut AssemblyPlan,
                            taken: &mut BTreeSet<String>|
     -> usize {
        if let Some(&c) = by_shape.get(&shape) {
            return c;
        }
        let key = keys.as_ref().and_then(|keys| keys.key(shape));
        let reference = design.is_reference(shape);
        let group = key.map(|key| {
            let sig = bindings
                .as_ref()
                .map(|bindings| signature(design, bindings, &frozen, shape))
                .unwrap_or_default();
            (key, sig, by_digest.entry(key.0).or_default())
        });
        if let Some((key, sig, group)) = &group {
            if let Some((.., c)) = group
                .iter()
                .find(|(k, s, r, _)| k == key && s == sig && *r == reference)
            {
                by_shape.insert(shape, *c);
                return *c;
            }
        }
        let c = plan.components.len();
        // A NAMED part's component — its Fusion document — carries its name (LANGUAGE.md
        // §7.5); the occurrences keep the member paths.
        let label = if group_prints {
            design
                .part_name(shape)
                .map(str::to_string)
                .unwrap_or_else(|| base_name(name))
        } else {
            name.to_string()
        };
        plan.components.push(PlannedComponent {
            name: unique(taken, &label),
            source: if reference {
                Source::Reference(shape)
            } else {
                Source::Made(shape)
            },
        });
        if let Some((key, sig, group)) = group {
            group.push((key, sig, reference, c));
        }
        by_shape.insert(shape, c);
        c
    };
    let mut leaf_hosts = BTreeSet::new();
    let mut spring_products = BTreeSet::new();
    if !design.printed_leaves.is_empty() || !design.coil_names.is_empty() {
        let bindings = datum_core::spring::SpringBindings::new(design, &graph);
        for site in &design.spring_sites {
            let leaf = site.mount == datum_core::spring::SpringMount::Leaf;
            let name = design.coil_names.get(&site.spring);
            if leaf || name.is_some() {
                if let Some(host) = bindings.resolve(site).map_err(|d| vec![d])? {
                    if leaf {
                        leaf_hosts.insert(host.a);
                    }
                    if let Some(name) = name {
                        spring_products.insert(name.name.clone());
                    }
                }
            }
        }
        // Reserve explicitly named documents before assigning member-derived names.
        taken.extend(spring_products.iter().cloned());
    }
    let mut member_occ: Vec<usize> = Vec::with_capacity(members.len());
    for (i, (shape, name)) in members.iter().zip(&names).enumerate() {
        let component = if leaf_hosts.contains(&i) {
            let c = plan.components.len();
            // Named like every other made part: its part name when set (§7.5).
            let label = design
                .part_name(*shape)
                .map(str::to_string)
                .unwrap_or_else(|| base_name(name));
            plan.components.push(PlannedComponent {
                name: unique(&mut taken, &label),
                source: Source::LeafHost(*shape),
            });
            c
        } else {
            component_of(*shape, name, &mut plan, &mut taken)
        };
        let pose = solved.placement(i).ok_or_else(|| {
            vec![no_pose(
                format!("member `{name}` has no solved pose"),
                span_of(*shape),
            )]
        })?;
        member_occ.push(plan.occurrences.len());
        plan.occurrences.push(PlannedOccurrence {
            path: path_of(name),
            component,
            pose,
            placed: Placed::Member(i),
        });
    }
    // The hardware, named and placed exactly like the assembled STEP's.
    let named = hardware(design, &graph, names.clone());
    let located_bolt = named.fasteners.iter().any(|f| {
        datum_core::assembly::connector_is_located(
            design,
            &design.connectors[graph.edges[f.edge].connector],
        )
    });
    // Measure located bolts and springs on the finished members at their solved poses.
    let placements = if located_bolt
        || datum_core::assembly_export::spring_assembly_graph(design, root).is_some()
    {
        datum_core::geom::measure_deliverable(design, backend, root)?
    } else {
        Vec::new()
    };
    let mut placed_handles = BTreeMap::new();
    for &(shape, handle) in &placements {
        placed_handles.entry(shape).or_insert(handle);
    }
    let mut purchased: Vec<(String, usize)> = Vec::new();
    let mut purchased_component =
        |part: usize, plan: &mut AssemblyPlan, taken: &mut BTreeSet<String>| -> usize {
            let p = &design.standard_parts[part];
            let key = format!("{:?}|{}|{:?}", p.kind, p.designation, p.envelope);
            if let Some((_, c)) = purchased.iter().find(|(k, _)| *k == key) {
                return *c;
            }
            let c = plan.components.len();
            plan.components.push(PlannedComponent {
                name: unique(
                    taken,
                    &format!("{} {}", p.kind.norm_reference(), p.designation),
                ),
                source: Source::Purchased(part),
            });
            purchased.push((key, c));
            c
        };
    for f in &named.fasteners {
        let e = &graph.edges[f.edge];
        let conn = &design.connectors[e.connector];
        let solids: [Option<Handle>; 2] = [e.a, e.b].map(|m| {
            let part = graph.parts.get(m);
            part.and_then(|p| placed_handles.get(&p.shape).copied())
        });
        let pose = fastener_pose(
            design,
            &graph,
            &solved,
            e,
            &design.standard_parts[f.part],
            solids,
            backend,
        )
        .map_err(|why| {
            vec![no_pose(
                format!("cannot place the fastener `{}`: {why}", f.name),
                conn.span,
            )]
        })?;
        let component = purchased_component(f.part, &mut plan, &mut taken);
        plan.occurrences.push(PlannedOccurrence {
            path: vec![f.name.replace('/', "_")],
            component,
            pose,
            placed: Placed::Fastener(e.connector),
        });
    }
    for n in &named.nuts {
        let conn = &design.connectors[n.site.connector];
        let (_, pose) =
            panel_nut_pose(design, &graph, &solved, &n.site, backend).map_err(|why| {
                vec![no_pose(
                    format!("cannot place the panel nut `{}`: {why}", n.name),
                    conn.span,
                )]
            })?;
        let component = match n.site.nut.nut {
            NutRef::Standard(i) => purchased_component(i, &mut plan, &mut taken),
            NutRef::Solid(s) => component_of(s, &n.name, &mut plan, &mut taken),
        };
        plan.occurrences.push(PlannedOccurrence {
            path: path_of(&n.name),
            component,
            pose,
            placed: Placed::Nut(n.site.connector),
        });
    }
    let springs = datum_core::assembly_export::plan_springs(
        design,
        &graph,
        &solved,
        names
            .iter()
            .map(String::as_str)
            .chain(named.fasteners.iter().map(|f| f.name.as_str()))
            .chain(named.nuts.iter().map(|n| n.name.as_str())),
        &placements,
        backend,
    )?;
    // A spring whose operating body is EXACTLY that of an earlier one of the same part name (one
    // spec at the same gap: three springs round three legs) is one more occurrence of that
    // component, as a part's equal copies are — one document, placed at each seat.
    let mut shared: Vec<(Option<String>, datum_core::geom::BrepDesc, usize)> = Vec::new();
    for spring in springs {
        let pose = spring.pose.frame();
        let site = spring.pose.site();
        let body = if group_prints {
            let h = datum_core::assembly_export::lower_spring_body(design, &spring.pose, backend)?;
            let body = backend.describe_brep(h).map_err(|e| {
                vec![Diagnostic::error(
                    format!(
                        "cannot extract exact B-rep of `{}`: {}",
                        spring.name, e.message
                    ),
                    design
                        .spring_sites
                        .get(site.0)
                        .map_or(Span::new(0, 0), |s| s.span),
                )
                .with_code("E0845")]
            })?;
            if let Some(&(_, _, component)) = shared
                .iter()
                .find(|(p, b, _)| *p == spring.product && *b == body)
            {
                plan.occurrences.push(PlannedOccurrence {
                    path: vec![spring.name],
                    component,
                    pose,
                    placed: Placed::Spring(site),
                });
                continue;
            }
            Some(body)
        } else {
            None
        };
        let component = plan.components.len();
        if let Some(body) = body {
            shared.push((spring.product.clone(), body, component));
        }
        let name = match spring.product {
            Some(product) if spring_products.remove(&product) => product,
            Some(product) => unique(&mut taken, &product),
            None => unique(&mut taken, &spring.name),
        };
        plan.components.push(PlannedComponent {
            name,
            source: Source::DeformedElement(Box::new(spring.pose)),
        });
        plan.occurrences.push(PlannedOccurrence {
            path: vec![spring.name],
            component,
            pose,
            placed: Placed::Spring(site),
        });
    }
    for e in &graph.edges {
        plan.connectors
            .push((e.connector, member_occ[e.a], member_occ[e.b]));
    }
    Ok(plan)
}

/// `a` and `b` agree within the perturbation check's tolerance.
fn close(a: f64, b: f64) -> bool {
    let d = (a - b).abs();
    d <= datum_core::param::check::ABS_FLOOR
        || d <= datum_core::param::check::REL_TOL * a.abs().max(b.abs())
}

fn same_pose(a: &Transform, b: &Transform) -> bool {
    a.rot
        .iter()
        .flatten()
        .zip(b.rot.iter().flatten())
        .chain(a.trans.iter().zip(b.trans.iter()))
        .all(|(x, y)| close(*x, *y))
}

/// Which occurrences' poses MOVE with which parameters: `base` against `moved` — the plans
/// of the same deliverable re-run with one parameter moved each (`(parameter, plan)`, in
/// declaration order). A moved plan of another structure (other occurrences) is skipped
/// (its parameter is structural, reported as such). Index-aligned with
/// `base.occurrences`; each list in the order of `moved`.
pub fn pose_dependence(base: &AssemblyPlan, moved: &[(String, AssemblyPlan)]) -> Vec<Vec<String>> {
    let mut out = vec![Vec::new(); base.occurrences.len()];
    for (param, plan) in moved {
        let same_structure = plan.occurrences.len() == base.occurrences.len()
            && plan
                .occurrences
                .iter()
                .zip(&base.occurrences)
                .all(|(a, b)| a.path == b.path && a.placed == b.placed);
        if !same_structure {
            continue;
        }
        for (i, (a, b)) in base.occurrences.iter().zip(&plan.occurrences).enumerate() {
            if !same_pose(&a.pose, &b.pose) && !out[i].contains(param) {
                out[i].push(param.clone());
            }
        }
    }
    out
}

/// What [`lower_deliverable`] built.
#[derive(Clone, Debug, PartialEq)]
pub struct LoweredDeliverable {
    /// The model component of each planned component (index-aligned with
    /// `plan.components`).
    pub components: Vec<ComponentId>,
    /// The sub-assembly components, by member path prefix (`br`, `br/inner`).
    pub sub_assemblies: Vec<(String, ComponentId)>,
    /// The occurrence path of each planned occurrence (index-aligned with
    /// `plan.occurrences`).
    pub paths: Vec<OccPath>,
}

/// How [`lower_deliverable`] builds the parts.
#[derive(Clone, Debug, Default)]
pub struct DeliverableOptions {
    /// Components (by name) to build as ONE frozen body each instead of by
    /// [`lower_part`] (a target could not build one of their features).
    pub freeze: BTreeSet<String>,
    /// The deliverable re-run with each free parameter moved (datum's solved poses there):
    /// every joint pose that does not follow is `W0920` ([`super::joints::check_poses`]);
    /// empty = not checked.
    pub moved: Vec<MovedPlan>,
    /// The deliverable re-run at the MOTION check points (a parameter that drives a
    /// mechanism joint at other values): each becomes a [`crate::model::MotionCheck`].
    pub motions: Vec<MovedPlan>,
}

fn translation(
    cx: &mut LowerCx<'_, impl GeometryBackend>,
    t: [f64; 3],
) -> Result<[ExprId; 3], Diagnostic> {
    Ok([
        cx.constant(Quantity::mm(t[0]))?,
        cx.constant(Quantity::mm(t[1]))?,
        cx.constant(Quantity::mm(t[2]))?,
    ])
}

fn scalar3(
    cx: &mut LowerCx<'_, impl GeometryBackend>,
    v: [f64; 3],
) -> Result<[ExprId; 3], Diagnostic> {
    let s = |x: f64| Quantity::new(x, Dimension::Dimensionless);
    Ok([
        cx.constant(s(v[0]))?,
        cx.constant(s(v[1]))?,
        cx.constant(s(v[2]))?,
    ])
}

/// A pose as a model placement of constants (`Identity` when the rotation is exactly the
/// identity).
fn placement(
    cx: &mut LowerCx<'_, impl GeometryBackend>,
    t: &Transform,
) -> Result<Placement, Diagnostic> {
    let rotation = if t.rot == Transform::IDENTITY.rot {
        Rotation::Identity
    } else {
        let col = |c: usize| [t.rot[0][c], t.rot[1][c], t.rot[2][c]];
        Rotation::Basis {
            x: scalar3(cx, col(0))?,
            y: scalar3(cx, col(1))?,
            z: scalar3(cx, col(2))?,
        }
    };
    Ok(Placement {
        rotation,
        translation: translation(cx, t.trans)?,
    })
}

/// The mate frame of interface `iface` in the frame of member shape `member` (`None`:
/// un-located), as expressions ([`super::joints::iface_frame`]: its frame slots — tracked
/// through its locator — carried through the member's `move` / `rotate` chain). A frame datum
/// cannot carry into the member is `E0921` (datum's `E0364`).
fn mate_frame(
    cx: &mut LowerCx<'_, impl GeometryBackend>,
    iface: usize,
    member: ShapeId,
    site: &str,
) -> Result<Option<MateFrame>, Diagnostic> {
    let design = cx.design();
    let Some(i) = design.interfaces.get(iface) else {
        return Ok(None);
    };
    if i.frame.is_none() {
        return Ok(None);
    }
    match super::joints::iface_frame(cx, iface, member)? {
        Some(f) => Ok(Some(MateFrame {
            origin: f.origin,
            z: [f.rot[0][2], f.rot[1][2], f.rot[2][2]],
            x: [f.rot[0][0], f.rot[1][0], f.rot[2][0]],
        })),
        None => {
            let why = datum_core::assembly::interface_member_frame(design, iface, member)
                .err()
                .unwrap_or_else(|| "its frame cannot be carried into the member".to_string());
            Err(no_pose(format!("{site}: {why}"), i.span))
        }
    }
}

/// Freeze the envelope of purchased standard part `part` into `component`.
fn freeze_envelope<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    component: ComponentId,
    part: usize,
    name: &str,
) -> Result<(), Vec<Diagnostic>> {
    let design = cx.design();
    let p = &design.standard_parts[part];
    let handle = datum_core::geom::lower_standard_part(p, &mut *cx.backend)
        .map_err(|e| vec![e.into_diagnostic(p.span)])?;
    let desc = cx
        .backend
        .describe_brep(handle)
        .map_err(|e| vec![e.into_diagnostic(p.span)])?;
    let expect = cx.measure_handle(handle);
    cx.builder.expect(component, expect);
    let body_name = cx.unique_name(component, name, false);
    let body = cx.builder.body(component, &body_name);
    let feature = cx.unique_name(component, &format!("envelope_{body_name}"), true);
    cx.builder.feature(
        component,
        &feature,
        FeatureKind::Frozen(Frozen {
            body,
            geometry: FrozenRef {
                id: format!("{} {} envelope", p.kind.norm_reference(), p.designation),
                brep: Some(Box::new(desc)),
            },
            ignores: Vec::new(),
            reason: "a purchased part's envelope (no feature history)".to_string(),
        }),
    );
    Ok(())
}

/// The connector's kind name, the freedoms it leaves and its note.
fn connector_data(design: &Design, connector: usize) -> (String, Vec<Dof>, String) {
    let conn = &design.connectors[connector];
    let free = conn
        .intended_free
        .iter()
        .map(|d| match d {
            datum_core::ir::Dof::Tx => Dof::Tx,
            datum_core::ir::Dof::Ty => Dof::Ty,
            datum_core::ir::Dof::Tz => Dof::Tz,
            datum_core::ir::Dof::Rx => Dof::Rx,
            datum_core::ir::Dof::Ry => Dof::Ry,
            datum_core::ir::Dof::Rz => Dof::Rz,
        })
        .collect();
    let mut note = Vec::new();
    match conn.kind {
        ConnectorKind::Bolted { fastener } | ConnectorKind::BoltedWithWasher { fastener, .. } => {
            if let Some(washer) = conn.washer().and_then(|i| design.standard_parts.get(i)) {
                note.push(format!(
                    "head washer {} {}",
                    washer.kind.norm_reference(),
                    washer.designation
                ));
            }
            if let Some(p) = design.standard_parts.get(fastener) {
                note.push(format!(
                    "fastener {} {}",
                    p.kind.norm_reference(),
                    p.designation
                ));
            }
        }
        ConnectorKind::Bayonet { lock_angle } => {
            note.push(format!("lock angle {} rad", lock_angle))
        }
        _ => {}
    }
    if let Some(cd) = conn.cd_override {
        note.push(format!("center distance {cd} mm"));
    }
    if let Some(nut) = conn.panel_nut {
        note.push(format!("panel thickness {} mm", nut.panel_t));
    }
    if !datum_core::assembly::connector_is_located(design, conn) {
        note.push("un-located (the legacy +Z stack): its frames are the members' origins".into());
    }
    (conn.kind.name().to_string(), free, note.join("; "))
}

/// Build the planned deliverable into `cx`'s model (see the module docs): every component
/// (a made / reference part by [`lower_part`], or frozen whole when `opts.freeze` names
/// it; a purchased one as its frozen envelope), the sub-assemblies its member paths name,
/// every occurrence at its fixed pose (a `W0920` and a fixed number for each pose that
/// moves with a parameter, `opts.pose_moves`) and every connector as data.
pub fn lower_deliverable<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    plan: &AssemblyPlan,
    opts: &DeliverableOptions,
) -> Result<LoweredDeliverable, Vec<Diagnostic>> {
    let design = cx.design();
    let mut components = Vec::with_capacity(plan.components.len());
    let mut spring_dependencies: Option<Vec<String>> = None;
    let mut leaf_handles = None;
    let manufacturing = design.manufacturing_resolver();
    for pc in &plan.components {
        let id = match &pc.source {
            Source::Made(root) | Source::Reference(root) => {
                let settings = manufacturing.part(*root);
                let role = if matches!(pc.source, Source::Reference(_)) {
                    ComponentRole::Reference
                } else if let Some(kerf) = settings.laser_kerf {
                    ComponentRole::LaserCut {
                        kerf_mm: kerf.value,
                        sheet_normal: settings.print_up,
                    }
                } else {
                    ComponentRole::Made
                };
                let id = cx.builder.component(&pc.name, role);
                if opts.freeze.contains(&pc.name) {
                    cx.freeze(id, *root, &pc.name)?;
                } else {
                    lower_part(cx, id, *root)?;
                }
                if cx.measure_references || !matches!(pc.source, Source::Reference(_)) {
                    let expect = cx.measure_shape(*root);
                    cx.builder.expect(id, expect);
                } else {
                    // Keep the normal build and external asset validation even though this
                    // reference's optional measurements will not be exported.
                    let _ = cx.build_shape(*root);
                }
                id
            }
            Source::LeafHost(root) => {
                let span = design
                    .shapes
                    .get(root.0)
                    .map_or(Span::new(0, 0), |s| s.span);
                let handles = match leaf_handles.as_ref() {
                    Some(handles) => handles,
                    None => {
                        leaf_handles.insert(datum_core::assembly_export::lower_working_leaf_hosts(
                            design, plan.root, cx.backend,
                        )?)
                    }
                };
                let handle = handles
                    .iter()
                    .find(|(shape, _)| shape == root)
                    .map(|(_, h)| *h)
                    .ok_or_else(|| {
                        vec![super::cx::internal(
                            "the working leaf host was not built",
                            span,
                        )]
                    })?;
                let geom = cx
                    .backend
                    .describe_brep(handle)
                    .map_err(|e| vec![e.into_diagnostic(span)])?;
                let depends = match &spring_dependencies {
                    Some(deps) => deps,
                    None => spring_dependencies.insert(cx.guard_spring_parameters(span)?),
                };
                let id = cx.builder.component(&pc.name, ComponentRole::Made);
                cx.diagnostics.push(Diagnostic::warning(
                    format!("`{}` is exported as an exact frozen host with its integral leaf deflected", pc.name),
                    span,
                ).with_code("W0910"));
                cx.add_frozen_body(
                    id,
                    &pc.name,
                    FrozenRef {
                        id: format!("{} operating leaf host", pc.name),
                        brep: Some(Box::new(geom)),
                    },
                    depends.clone(),
                    "the host is exported with its integral leaf deflected to the solved working pose",
                );
                id
            }
            Source::Purchased(part) => {
                let p = &design.standard_parts[*part];
                let id = cx.builder.component(
                    &pc.name,
                    ComponentRole::Purchased {
                        designation: format!("{} {}", p.kind.norm_reference(), p.designation),
                    },
                );
                freeze_envelope(cx, id, *part, &pc.name)?;
                id
            }
            Source::DeformedElement(pose) => {
                let span = design
                    .spring_sites
                    .get(pose.site().0)
                    .map(|site| site.span)
                    .ok_or_else(|| {
                        vec![super::cx::internal(
                            "missing spring application",
                            pose.span(design),
                        )]
                    })?;
                let depends_on = match &spring_dependencies {
                    Some(deps) => deps,
                    None => spring_dependencies.insert(cx.guard_spring_parameters(span)?),
                };
                let id = cx.builder.component(
                    &pc.name,
                    ComponentRole::DeformedElement {
                        depends_on: depends_on.clone(),
                    },
                );
                lower_spring(cx, id, &pc.name, pose, span, depends_on)?;
                id
            }
        };
        components.push(id);
    }
    // The sub-assemblies, created at first use (member order), named by their segment
    // (`AssemblyPlan::sub_assemblies`, the names `--part` resolves against).
    let sub_names: BTreeMap<String, String> = plan.sub_assemblies().into_iter().collect();
    let mut sub_assemblies: Vec<(String, ComponentId)> = Vec::new();
    // Each parent's next child index: the root is `None`.
    let mut children: BTreeMap<Option<usize>, usize> = BTreeMap::new();
    // Each sub-assembly's occurrence path.
    let mut sub_paths: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    let identity = Placement {
        rotation: Rotation::Identity,
        translation: translation(cx, [0.0; 3]).map_err(|d| vec![d])?,
    };
    let mut paths = Vec::with_capacity(plan.occurrences.len());
    for occ in &plan.occurrences {
        let (leaf, prefix) = occ
            .path
            .split_last()
            .map(|(l, p)| (l.clone(), p.to_vec()))
            .unwrap_or_else(|| ("part".to_string(), Vec::new()));
        // Walk / create the sub-assembly chain.
        let mut parent: Option<usize> = None; // index into sub_assemblies
        let mut path: Vec<usize> = Vec::new();
        for depth in 0..prefix.len() {
            let key = prefix[..=depth].join("/");
            if let Some(p) = sub_paths.get(&key) {
                path = p.clone();
                parent = sub_assemblies.iter().position(|(k, _)| *k == key);
                continue;
            }
            let name = sub_names
                .get(&key)
                .cloned()
                .unwrap_or_else(|| prefix[depth].clone());
            let id = cx.builder.component(&name, ComponentRole::Made);
            let slot = children.entry(parent).or_insert(0);
            path.push(*slot);
            *slot += 1;
            let parent_id = parent.map(|p| sub_assemblies[p].1);
            cx.builder
                .occurrence(parent_id, &prefix[depth], id, identity);
            sub_assemblies.push((key.clone(), id));
            sub_paths.insert(key, path.clone());
            parent = Some(sub_assemblies.len() - 1);
        }
        let mut placement = placement(cx, &occ.pose).map_err(|d| vec![d])?;
        if plan.single {
            placement = identity;
        }
        let slot = children.entry(parent).or_insert(0);
        path.push(*slot);
        *slot += 1;
        let parent_id = parent.map(|p| sub_assemblies[p].1);
        cx.builder
            .occurrence(parent_id, &leaf, components[occ.component], placement);
        paths.push(OccPath(path));
    }
    // Connectors as data, between the two members' occurrences.
    for (k, &(connector, a, b)) in plan.connectors.iter().enumerate() {
        let conn = &design.connectors[connector];
        let site = format!("connector[{k}] {}", conn.kind.name());
        let member = |occ: usize| match plan.occurrences[occ].placed {
            Placed::Member(m) => plan.members.get(m).copied(),
            _ => None,
        };
        let (Some(sa), Some(sb)) = (member(a), member(b)) else {
            continue;
        };
        let origin = |cx: &mut LowerCx<'_, B>| -> Result<MateFrame, Diagnostic> {
            Ok(MateFrame {
                origin: translation(cx, [0.0; 3])?,
                z: scalar3(cx, [0.0, 0.0, 1.0])?,
                x: scalar3(cx, [1.0, 0.0, 0.0])?,
            })
        };
        let fa = mate_frame(cx, conn.a, sa, &format!("{site} frame_a")).map_err(|d| vec![d])?;
        let fb = mate_frame(cx, conn.b, sb, &format!("{site} frame_b")).map_err(|d| vec![d])?;
        let (fa, fb) = match (fa, fb) {
            (Some(a), Some(b)) => (a, b),
            _ => (
                origin(cx).map_err(|d| vec![d])?,
                origin(cx).map_err(|d| vec![d])?,
            ),
        };
        let (kind, free, note) = connector_data(design, connector);
        cx.builder.connector(Connector {
            kind,
            a: paths[a].clone(),
            b: paths[b].clone(),
            frame_a: fa,
            frame_b: fb,
            free,
            note,
        });
    }
    // The joints that place the occurrences, and the check that their poses follow the
    // parameters like datum's solve.
    super::joints::lower_joints(cx, plan, &paths)?;
    super::joints::check_poses(cx, plan, &paths, &opts.moved)?;
    super::joints::motion_checks(cx, plan, &paths, &opts.motions)?;
    Ok(LoweredDeliverable {
        components,
        sub_assemblies,
        paths,
    })
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use datum_core::assembly::{build_graph_for, solve, Transform};
    use datum_core::pipeline::CompileInput;

    use super::super::tests::Describing;
    use super::*;
    use crate::export::{lower, prepare, LowerOptions};
    use crate::model::{walk_occurrences, ComponentRole, Rotation, MAX_OCCURRENCES};

    /// `examples/<name>` of the repository.
    fn example(name: &str) -> std::path::PathBuf {
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples")
            .join(name)
    }

    fn paths(plan: &AssemblyPlan) -> Vec<String> {
        plan.occurrences.iter().map(|o| o.path.join("/")).collect()
    }

    /// The constant pose a model placement holds.
    fn pose_of(m: &crate::model::ParamModel, p: &crate::model::Placement) -> Transform {
        let v = |id| m.arena.value(id).expect("a value").value;
        let rot = match p.rotation {
            Rotation::Identity => Transform::IDENTITY.rot,
            Rotation::Basis { x, y, z } => {
                let x = [v(x[0]), v(x[1]), v(x[2])];
                let y = [v(y[0]), v(y[1]), v(y[2])];
                let z = [v(z[0]), v(z[1]), v(z[2])];
                [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
            }
            Rotation::AxisAngle { .. } => panic!("solved poses are bases"),
        };
        Transform {
            rot,
            trans: [
                v(p.translation[0]),
                v(p.translation[1]),
                v(p.translation[2]),
            ],
        }
    }

    // Value: protects=copies share one component, nesting is a sub-assembly, the fasteners
    // are purchased and named like the assembled STEP, every member sits at datum's solved
    // pose; fails_when=the distinct-part rule, the member names or the poses drift from datum
    // assembly's; why_new=first assembly lowering; seam=the stub backend (un-located bolts are
    // kernel-free); no_claim=the frozen bodies' geometry (the Fusion acceptance)
    // Value: protects=a named part's component (its Fusion document) carries its name, a
    // named root names the model; fails_when=the lowering names components by member again;
    // why_new=part names (LANGUAGE.md §7.5); seam=the stub backend; no_claim=Fusion itself
    #[test]
    fn a_named_part_names_its_component_and_a_named_root_the_model() {
        let src = std::fs::read_to_string(example("sub_assembly.datum"))
            .expect("read the example")
            .replacen(
                "    return body;\n}\n\nfn bracket",
                "    body.name = \"3-BS-A-2001_Platte\";\n    return body;\n}\n\nfn bracket",
                1,
            )
            .replace(
                "    return assembly(br, cover);",
                "    let p = assembly(br, cover);\n    p.name = \"1-BS-D-2000_Produkt\";\n    return p;",
            );
        let prepared =
            prepare(CompileInput::Source(&src), None, &BTreeMap::new()).expect("prepared");
        assert_eq!(prepared.model_name(), "1-BS-D-2000_Produkt");
        let mut b = Describing::default();
        let plan = plan_deliverable(
            prepared.design(),
            Some(&prepared.report),
            prepared.root(),
            &prepared.model_name(),
            &mut b,
        )
        .expect("plan");
        let names: Vec<&str> = plan.components.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["3-BS-A-2001_Platte", "ISO 4762 M8x40"]);
        // The occurrences keep the member paths.
        assert_eq!(&paths(&plan)[..3], ["br/a", "br/b", "cover"]);
    }

    #[test]
    fn a_nested_assembly_with_copies_and_fasteners() {
        let file = example("sub_assembly.datum");
        let input = CompileInput::Path(&file);
        let prepared = prepare(input, None, &BTreeMap::new()).expect("prepared");
        let design = prepared.design();
        let root = prepared.root();
        let mut b = Describing::default();
        let plan = plan_deliverable(design, Some(&prepared.report), root, "product", &mut b)
            .expect("plan");
        assert!(!plan.single);
        assert_eq!(
            paths(&plan),
            [
                "br/a",
                "br/b",
                "cover",
                "ISO 4762 M8x40",
                "ISO 4762 M8x40-2",
                "ISO 4762 M8x40-3",
                "ISO 4762 M8x40-4"
            ]
        );
        // The three plates (the lid is the same plate) are ONE component; the four screws
        // one purchased component.
        let names: Vec<&str> = plan.components.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["a", "ISO 4762 M8x40"]);
        let comps: Vec<usize> = plan.occurrences.iter().map(|o| o.component).collect();
        assert_eq!(comps, [0, 0, 0, 1, 1, 1, 1]);
        assert!(matches!(plan.components[1].source, Source::Purchased(_)));
        // Every member at datum's solved pose.
        let graph = build_graph_for(design, root);
        let solved = solve(design, &graph);
        for (i, occ) in plan.occurrences.iter().take(3).enumerate() {
            assert_eq!(occ.placed, Placed::Member(i));
            assert_eq!(
                Some(occ.pose),
                solved.placement(i),
                "{}",
                occ.path.join("/")
            );
        }
        assert_eq!(plan.occurrences[2].pose.trans, [0.0, 0.0, 12.0]);
        // The legacy bolts sit on the +Z stack with the head on top (shank 40 mm down).
        let screw_z: Vec<f64> = plan.occurrences[3..]
            .iter()
            .map(|o| o.pose.trans[2])
            .collect();
        assert_eq!(screw_z, [-28.0, -28.0, -22.0, -22.0]);
        assert_eq!(plan.connectors.len(), 4);

        // The model: the sub-assembly `br` holds two occurrences of the plate.
        let mut b = Describing::default();
        let lowered = lower(&prepared, &mut b, &LowerOptions::default()).expect("lowered");
        let m = &lowered.model;
        let comp_names: Vec<&str> = m.components.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(comp_names, ["a", "ISO 4762 M8x40", "br"]);
        assert_eq!(m.components[0].role, ComponentRole::Made);
        assert_eq!(
            m.components[1].role,
            ComponentRole::Purchased {
                designation: "ISO 4762 M8x40".into()
            }
        );
        assert_eq!(m.components[2].occurrences.len(), 2);
        let walked: Vec<(Vec<usize>, String)> = walk_occurrences(m, MAX_OCCURRENCES)
            .into_iter()
            .map(|(p, n, _)| (p.0, n))
            .collect();
        assert_eq!(walked[0], (vec![0], "br".to_string()));
        assert_eq!(walked[1], (vec![0, 0], "br/a".to_string()));
        assert_eq!(walked[2], (vec![0, 1], "br/b".to_string()));
        assert_eq!(walked[3], (vec![1], "cover".to_string()));
        assert_eq!(walked.len(), 8);
        // Each occurrence's placement is its planned pose.
        for (path, occ) in lowered.deliverable.paths.iter().zip(&plan.occurrences) {
            let o = m.occurrence(path).expect("occurrence");
            assert_eq!(pose_of(m, &o.placement), occ.pose, "{}", occ.path.join("/"));
        }
        // Connectors between the members' occurrences; an un-located one says so.
        assert_eq!(m.connectors.len(), 4);
        assert_eq!(m.connectors[0].kind, "bolted");
        assert_eq!(m.connectors[0].a.0, vec![0, 0]);
        assert_eq!(m.connectors[0].b.0, vec![0, 1]);
        let note = &m.connectors[0].note;
        assert!(note.contains("ISO 4762 M8x40"), "{note}");
        assert!(note.contains("un-located"), "{note}");
        // No pose of this design moves with its one parameter (`plate_d` is unused).
        assert!(
            !lowered
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("W0920")),
            "{:?}",
            lowered.diagnostics
        );
    }

    const PEGBOARD: &str = include_str!("../../tests/acceptance/pegboard.datum");

    // Value: protects=the located glue joints of the pegboard place the pegs by EXPRESSIONS
    // of the base's parameters (`w / 4`, `d / 2`, `t`), so no pose is fixed (no W0920) and
    // the model's poses at a moved point equal datum's re-solve; fails_when=the frames stay
    // untracked, a joint is missing or points the wrong way; why_new=Phase 6 joints;
    // seam=stub backend; no_claim=real Fusion (the acceptance runs)
    #[test]
    fn located_joints_follow_the_parameters() {
        let prepared =
            prepare(CompileInput::Source(PEGBOARD), None, &BTreeMap::new()).expect("prepared");
        let mut b = Describing::default();
        let lowered = lower(&prepared, &mut b, &LowerOptions::default()).expect("lowered");
        let codes: Vec<&str> = lowered
            .diagnostics
            .iter()
            .filter_map(|d| d.code.as_deref())
            .filter(|c| *c == "W0920" || *c == "W0901")
            .collect();
        assert!(codes.is_empty(), "{:?}", lowered.diagnostics);
        let m = &lowered.model;
        assert_eq!(m.components.len(), 2);
        let tx: Vec<f64> = m
            .occurrences
            .iter()
            .map(|o| pose_of(m, &o.placement).trans[0])
            .collect();
        assert_eq!(tx, [0.0, 15.0, 45.0]);
        // One rigid joint per peg, on the base (the ground), its base frame `w / 4` along x.
        assert_eq!(m.joints.len(), 2, "{:#?}", m.joints);
        let j = &m.joints[0];
        assert_eq!(j.kind, crate::model::JointKind::Rigid);
        assert_eq!((j.base.0.clone(), j.placed.0.clone()), (vec![0], vec![1]));
        assert_eq!(m.arena.display(j.frame_base.origin[0]), "w / 4");
        assert_eq!(m.arena.display(j.frame_base.origin[2]), "t");
        // At w = 80 mm the model puts the pegs where datum's re-solve does.
        let mut moved = m.default_point();
        moved.insert("w".into(), Quantity::mm(80.0));
        let ev = m.evaluate(&moved);
        assert!(ev.issues.is_empty(), "{:?}", ev.issues);
        let x: Vec<f64> = ev.poses.iter().map(|p| p.pose.trans[0]).collect();
        assert_eq!(x, [0.0, 20.0, 60.0]);

        let sample = prepared
            .at_pins(&BTreeMap::from([("w".into(), Quantity::mm(80.0))]))
            .expect("prepared at the parameter-check value");
        let checked = crate::export::lower_for_parameter_check(&sample, &mut b, false)
            .expect("lowered for parameter check");
        assert_eq!(checked.evaluate(&BTreeMap::new()).poses, ev.poses);
    }

    // Value: protects=a pose whose frame no expression records (a locator moved by `hypot`)
    // is still a W0920 naming the parameter and a fixed number — the check compares the
    // joints with datum's re-solve, never trusts them; the ground's is never one;
    // fails_when=the moved-point check is dropped; why_new=W0920 is now "the joint does not
    // follow"; seam=stub backend; no_claim=-
    #[test]
    fn a_pose_the_joint_cannot_follow_is_reported_fixed() {
        let src = r#"
            struct Seat { d: Length }
            fn main() { process fdm; emit rig(); }
            fn rig(w: Length = 40mm) -> Part {
                let b = box(w, 20mm, 5mm);
                provide(b.s1, Seat { d: 6mm }, move(cylinder(6mm, 1mm, datum_z()), hypot(w, 0mm) / 4, 10mm, 5mm));
                let p = cylinder(6mm, 10mm, datum_z());
                provide(p.foot, Seat { d: 6mm }, p);
                glue(b.s1, p.foot);
                return assembly(b, p);
            }
        "#;
        let prepared =
            prepare(CompileInput::Source(src), None, &BTreeMap::new()).expect("prepared");
        let mut b = Describing::default();
        let lowered = lower(&prepared, &mut b, &LowerOptions::default()).expect("lowered");
        let w0920: Vec<&str> = lowered
            .diagnostics
            .iter()
            .filter(|d| d.code.as_deref() == Some("W0920"))
            .map(|d| d.message.as_str())
            .collect();
        assert_eq!(w0920.len(), 1, "{w0920:?}");
        assert!(
            w0920[0].contains("`p`") && w0920[0].contains("`w`") && w0920[0].contains("`b`"),
            "{}",
            w0920[0]
        );
        let fixed: Vec<&str> = lowered
            .model
            .fixed
            .iter()
            .map(|f| f.site.as_str())
            .collect();
        assert!(fixed.contains(&"occurrence p"), "{fixed:?}");
        assert!(!fixed.contains(&"occurrence b"));
        // Without the check, nothing is reported.
        let mut b = Describing::default();
        let quiet = lower(
            &prepared,
            &mut b,
            &LowerOptions {
                check_poses: false,
                ..LowerOptions::default()
            },
        )
        .expect("lowered");
        assert!(!quiet
            .diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("W0920")));
    }

    const TWINS: &str = r#"
        struct Seat { d: Length }
        fn main() { process fdm; emit rig(); }
        fn block(w: Length, h: Length) -> Solid {
            let body = box(w, 10mm, h);
            provide(body.top, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm, h));
            provide(body.foot, Seat { d: 1mm }, body);
            return body;
        }
        fn rig(w: Length = 10mm, w2: Length = 10mm, h: Length = 4mm) -> Part {
            let a = block(w, h);
            let b = block(w, h);
            let c = block(w2, h);
            glue(a.top, b.foot);
            glue(b.top, c.foot);
            return assembly(a, b, c);
        }
    "#;

    // Value: protects=two parts identical at the default point but following different
    // parameters are separate components (a change of one must not move the other);
    // identical copies share one; fails_when=the parametric signature is dropped from the
    // identity; why_new=the parametric half of the distinct-part rule; seam=none; no_claim=-
    #[test]
    fn copies_share_a_component_only_when_they_follow_the_parameters_alike() {
        let prepared =
            prepare(CompileInput::Source(TWINS), None, &BTreeMap::new()).expect("prepared");
        let mut b = Describing::default();
        let plan = plan_deliverable(
            prepared.design(),
            Some(&prepared.report),
            prepared.root(),
            "rig",
            &mut b,
        )
        .expect("plan");
        let comps: Vec<usize> = plan.occurrences.iter().map(|o| o.component).collect();
        assert_eq!(comps, [0, 0, 1], "{plan:#?}");
        let names: Vec<&str> = plan.components.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["a", "c"]);
        // Without the bindings (no parametric record) the distinct-print rule alone merges
        // all three.
        let mut plain = prepared.design().clone();
        plain.param = None;
        let plan = plan_deliverable(&plain, None, prepared.root(), "rig", &mut b).expect("plan");
        let comps: Vec<usize> = plan.occurrences.iter().map(|o| o.component).collect();
        assert_eq!(comps, [0, 0, 0]);
    }

    // Value: protects=a single part is one component, one identity occurrence named by the
    // model (the writer builds it in the root); fails_when=a lone part grows an assembly
    // level; why_new=first single-part lowering; seam=none; no_claim=-
    #[test]
    fn a_single_part_is_one_component_at_the_identity() {
        let src = "fn main() { emit plate(); }\n\
                   fn plate(w: Length = 40mm) -> Solid { return box(w, 20mm, 5mm); }";
        let prepared =
            prepare(CompileInput::Source(src), None, &BTreeMap::new()).expect("prepared");
        let mut b = Describing::default();
        let lowered = lower(&prepared, &mut b, &LowerOptions::default()).expect("lowered");
        assert!(lowered.plan.single);
        let m = &lowered.model;
        assert_eq!(m.name, "plate");
        assert_eq!(m.components.len(), 1);
        assert_eq!(m.components[0].name, "plate");
        assert_eq!(m.occurrences.len(), 1);
        assert_eq!(m.occurrences[0].name, "plate");
        assert_eq!(m.occurrences[0].placement.rotation, Rotation::Identity);
        assert!(m.connectors.is_empty());
    }

    // Value: protects=a member with no connector path to ground refuses the export (E0921)
    // instead of a made-up pose; fails_when=a disconnected member is placed at identity;
    // why_new=E0921; seam=none; no_claim=-
    #[test]
    fn a_loose_member_has_no_pose() {
        let src = r#"
            fn main() { emit rig(); }
            fn rig() -> Part {
                let a = box(10mm, 10mm, 4mm);
                let b = box(10mm, 10mm, 4mm);
                return assembly(a, b);
            }
        "#;
        let prepared =
            prepare(CompileInput::Source(src), None, &BTreeMap::new()).expect("prepared");
        let mut b = Describing::default();
        let e =
            plan_deliverable(prepared.design(), None, prepared.root(), "rig", &mut b).unwrap_err();
        assert_eq!(e[0].code.as_deref(), Some("E0921"), "{e:?}");
        assert!(e[0].message.contains("`b`"), "{}", e[0].message);
    }

    // Value: protects=pose_dependence skips a re-run of another structure and reports a moved
    // pose once per parameter; fails_when=the comparison aligns other occurrences;
    // why_new=pure helper; seam=none; no_claim=-
    #[test]
    fn pose_dependence_compares_like_structures_only() {
        let occ = |x: f64| PlannedOccurrence {
            path: vec!["p".into()],
            component: 0,
            pose: Transform::translation(x, 0.0, 0.0),
            placed: Placed::Member(0),
        };
        let plan = |xs: &[f64]| AssemblyPlan {
            root: ShapeId(0),
            members: Vec::new(),
            single: false,
            components: Vec::new(),
            occurrences: xs.iter().map(|x| occ(*x)).collect(),
            connectors: Vec::new(),
        };
        let base = plan(&[1.0]);
        let moved = vec![
            ("a".to_string(), plan(&[1.0 + 1e-15])),
            ("b".to_string(), plan(&[1.5])),
            ("c".to_string(), plan(&[2.0, 3.0])),
        ];
        assert_eq!(pose_dependence(&base, &moved), vec![vec!["b".to_string()]]);
    }
}
