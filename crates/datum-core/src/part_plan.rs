//! Per-part naming, distinct-print rules, and the shared export and BOM print plan.
//!
//! - **File stems** ([`file_stems`]): a part name with every character outside
//!   `[A-Za-z0-9_-]` replaced by `_` (`br/a` → `br_a`), capped at [`MAX_STEM`] bytes, a
//!   Windows device name (`con`, `nul`, `com1`, …) suffixed with `_`, then de-duplicated
//!   CASE-INSENSITIVELY (collision-free on every file system) in order by appending `-2`,
//!   `-3`, … — deterministic.
//! - **Distinct prints** ([`PrintKeys`]): two parts are ONE print when their geometry has the
//!   same content digest ([`crate::geom::memo::shape_digests`]) AND their whole RESOLVED
//!   manufacturing is equal — the `print_up` that decides the STL's frame, the process and
//!   its settings, the material. A part without a digest is a print of its own.
//! - **Print names** ([`base_name`]): the one file (or component) all copies share is named
//!   by the first copy's member name without its group path and copy number (`hebel/hebel
//!   12` → `hebel`).
//! - **Print sets** ([`PlannedPrintSet`]): the 3-D PRINTED parts ([`PlannedPart::printed`])
//!   of one `emit` deliverable, together — the export's `<stem>.3mf` for the slicer.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::{build_graph_for, member_display_names};
use crate::assembly_export::{panel_nut_name, panel_nut_sites};
use crate::eval::EmittedDeliverable;

use crate::geom::memo::GeomDigest;
use crate::ir::{Design, ManufacturingResolver, NutRef, PartManufacturing, ShapeId};

/// The longest file stem (bytes, ASCII after sanitizing) — far below every file system's
/// name limit even with a `-<n>` de-duplication suffix and the extension.
pub const MAX_STEM: usize = 96;

/// What makes two parts ONE print: their geometry's content digest and their whole
/// RESOLVED manufacturing — the `print_up` that decides the STL's frame, the process and
/// its settings, the material — so parts made or printed differently are separate prints.
pub type PrintKey = (GeomDigest, PartManufacturing);

/// The [`PrintKey`] of every shape of one design: its content digests (computed once) and
/// its manufacturing resolver.
pub struct PrintKeys<'d> {
    digests: Vec<Option<GeomDigest>>,
    resolver: ManufacturingResolver<'d>,
}

impl<'d> PrintKeys<'d> {
    /// The keys of `design`'s shapes.
    pub fn new(design: &'d Design) -> Self {
        PrintKeys {
            digests: crate::geom::memo::shape_digests(design),
            resolver: design.manufacturing_resolver(),
        }
    }

    /// The print key of part `shape`; `None` when its geometry has no content digest (it is
    /// then a print of its own — never merged with another part).
    pub fn key(&self, shape: ShapeId) -> Option<PrintKey> {
        self.digests
            .get(shape.0)
            .copied()
            .flatten()
            .map(|d| (d, self.resolver.part(shape)))
    }

    /// The design's manufacturing resolver (a part's `print_up`, process, material).
    pub fn resolver(&self) -> &ManufacturingResolver<'d> {
        &self.resolver
    }

    fn same_hinge(&self, a: &HingePrint, b: &HingePrint) -> bool {
        a.hinge == b.hinge
            && a.frames == b.frames
            && a.shapes
                .into_iter()
                .zip(b.shapes)
                .all(|(x, y)| x == y || self.key(x).is_some_and(|k| Some(k) == self.key(y)))
    }
}

/// A distinct pair of member occurrences joined into one relaxed print.
/// The frames map each root to its own member's modeling frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HingePrint {
    pub site: crate::spring::SpringSiteId,
    pub members: crate::spring::SpringMembers,
    pub shapes: [ShapeId; 2],
    pub frames: [crate::assembly::Transform; 2],
    pub hinge: crate::spring::flexure::Hinge,
}

pub fn hinge_prints(design: &Design, graph: &crate::assembly::AssemblyGraph) -> Vec<HingePrint> {
    use crate::spring::{SpringBindings, SpringEnd, SpringKind, SpringMount, SpringSiteId};
    if !design
        .spring_sites
        .iter()
        .any(|s| matches!(s.mount, SpringMount::Flexure { .. }))
    {
        return Vec::new();
    }
    let bindings = SpringBindings::new(design, graph);
    design
        .spring_sites
        .iter()
        .enumerate()
        .filter_map(|(i, site)| {
            let SpringKind::Flexure(hinge) = design.springs.get(site.spring.0)?.kind else {
                return None;
            };
            let members = bindings.resolve(site).ok()??;
            let shapes = [
                bindings.member_shape(members.a)?,
                bindings.member_shape(members.b)?,
            ];
            let SpringEnd::Located(a) = site.a;
            let [fa, fb] = [a, site.b].map(|root| root.interface);
            let frame = |iface, shape| {
                crate::assembly::interface_member_frame(design, iface, shape)
                    .ok()
                    .flatten()
            };
            Some(HingePrint {
                site: SpringSiteId(i),
                members,
                shapes,
                frames: [frame(fa, shapes[0])?, frame(fb, shapes[1])?],
                hinge,
            })
        })
        .collect()
}

impl HingePrint {
    /// Lower the two finished halves and the straight web in A's modeling frame.
    pub fn lower_relaxed(
        self,
        design: &Design,
        backend: &mut impl crate::geom::GeometryBackend,
    ) -> Result<crate::geom::Lowered, Vec<crate::diag::Diagnostic>> {
        use crate::geom::{lower_shape_to, lower_shape_to_with_warnings};
        use crate::mechanism::place;
        let site = design.spring_sites.get(self.site.0).ok_or_else(|| {
            vec![crate::diag::Diagnostic::error(
                "living-hinge site is missing",
                crate::span::Span::new(0, 0),
            )
            .with_code("E0831")]
        })?;
        let fail = |why: String, code| vec![site.diagnostic(design, why, code)];
        let measure = |e: crate::geom::GeometryError| fail(e.message, "W0831");
        let [a, b] = self.shapes;
        let mut a = lower_shape_to_with_warnings(design, backend, a)?;
        let b = lower_shape_to_with_warnings(design, backend, b)?;
        let [fa, fb] = self.frames;
        let target = fa.compose(&self.hinge.motion(0.0));
        let b_handle = place(backend, b.handle, &target.compose(&fb.inverse())).map_err(measure)?;
        let mut scratch = Design::default();
        let web_id = self.hinge.geometry(&mut scratch, 0.0, site.span);
        let (web, _) = lower_shape_to(&scratch, backend, web_id)?;
        let web = place(backend, web, &fa).map_err(measure)?;
        let halves = [a.handle, b_handle];
        self.hinge
            .prove_roots(site, design, [fa, target], web, halves, backend)
            .map_err(|d| vec![d])?;
        for (u, v) in [(halves[0], halves[1]), (halves[0], web), (halves[1], web)] {
            if backend.common_volume(u, v).map_err(measure)?
                > crate::assembly_collision::SPRING_OVERLAP_EPS
            {
                return Err(fail(
                    "living-hinge halves and web interfere in the relaxed print".into(),
                    "E0839",
                ));
            }
        }
        let extended = self.hinge.relaxed_with_overlap(&mut scratch, site.span);
        let (extended, _) = lower_shape_to(&scratch, backend, extended)?;
        let extended = place(backend, extended, &fa).map_err(measure)?;
        let print = backend
            .fuse_many(&[halves[0], extended, halves[1]])
            .map_err(measure)?;
        if !backend.valid_single_solid(print).map_err(measure)? {
            return Err(fail(
                "the relaxed living hinge and its halves must fuse into one solid".into(),
                "E0740",
            ));
        }
        a.handle = print;
        a.warnings.extend(b.warnings);
        Ok(a)
    }
}

/// One part the export will write.
#[derive(Clone, Debug, PartialEq)]
pub struct PlannedPart {
    /// The part's name (the deliverable's, a member's display name, or `<part> nut`).
    pub name: String,
    /// The `emit` deliverable the part belongs to.
    pub deliverable: String,
    /// The part's geometry, lowered on its own (its modeling frame).
    pub shape: ShapeId,
    /// A derived print built at the coil's free length.
    pub coil: Option<crate::spring::printed::Coil>,
    pub hinge: Option<HingePrint>,
    /// The collision-free file stem (`<stem>.step` / `<stem>.stl`).
    pub stem: String,
    /// The part's resolved print orientation (its build direction, part-local): the
    /// STL is turned so it points `+Z` (see the module docs).
    pub print_up: [f64; 3],
    /// Full cut width for a fabricated laser plate, in mm.
    pub laser_kerf_mm: Option<f64>,
    /// How many identical copies the deliverable holds (mechanism assemblies group
    /// identical parts made and printed the same way into one file; 1 otherwise).
    pub count: usize,
    /// For a NAMED part (LANGUAGE.md §7.5, then [`Self::name`] is its name): the member
    /// (or deliverable) name of its first copy, shown beside it.
    pub member: Option<String>,
    /// Whether the part is 3-D PRINTED, so it belongs in its deliverable's 3MF
    /// ([`PlannedPrintSet`]): a printed coil or living hinge always; any other part unless it
    /// is environment geometry (`reference(…)`, an import), a laser-cut plate, or its
    /// resolved process is not an additive one (CNC milling, turning, casting). A part whose
    /// design names no process is printed — its STL is already the print file.
    pub printed: bool,
}

/// Whether a part made by `process` is 3-D printed (no process named counts as printed).
fn printed_by(process: Option<crate::process::BuiltinProcess>) -> bool {
    use crate::process::BuiltinProcess;
    match process {
        None | Some(BuiltinProcess::Fdm) | Some(BuiltinProcess::Sla) => true,
        Some(
            BuiltinProcess::CncMill
            | BuiltinProcess::Turning
            | BuiltinProcess::Casting
            | BuiltinProcess::LaserCut,
        ) => false,
    }
}

/// One 3MF print file: every 3-D printed part ([`PlannedPart::printed`]) of one `emit`
/// deliverable, each with its copy count — what the slicer loads to fill its beds. A print the
/// plan shares between deliverables (a living hinge of two machines, the same machine in
/// another pose) belongs to the deliverable that plans it first, with all its copies, so the
/// sets together are exactly the print list.
#[derive(Clone, Debug, PartialEq)]
pub struct PlannedPrintSet {
    /// The deliverable's name: its part name (`part.name`, LANGUAGE.md §7.5), else its
    /// `emit`'s.
    pub name: String,
    /// The `emit` deliverable it holds the prints of.
    pub deliverable: String,
    /// Its file stem (`<stem>.3mf`), collision-free among the print sets (no other export
    /// file ends in `.3mf`).
    pub stem: String,
    /// Indices into [`PartPlan::parts`] of its printed parts, in plan order.
    pub parts: Vec<usize>,
}

/// One mechanism deliverable's counted rigid and hinge prints, including how
/// many rigid prints have no digest.
struct MachinePrints {
    digested: Vec<(PrintKey, usize)>,
    undigested: usize,
    hinges: Vec<(HingePrint, usize)>,
}

/// Whether two deliverables are the SAME machine (another pose of it): the same digested
/// prints, each as often, and as many prints without a digest. Those cannot be compared, so
/// a matching pose still plans them again (an extra file rather than a lost part).
fn same_machine(keys: &PrintKeys<'_>, a: &MachinePrints, b: &MachinePrints) -> bool {
    a.undigested == b.undigested
        && a.digested.len() == b.digested.len()
        && b.digested
            .iter()
            .all(|(k, n)| a.digested.iter().any(|(ka, na)| ka == k && na == n))
        && a.hinges.len() == b.hinges.len()
        && b.hinges.iter().all(|(hinge, n)| {
            a.hinges
                .iter()
                .any(|(other, count)| keys.same_hinge(hinge, other) && n == count)
        })
}

/// The global STEP of a mechanism or spring assembly, written as `<stem>.step`
/// with each member and installed spring at its solved pose.
#[derive(Clone, Debug, PartialEq)]
pub struct PlannedAssembly {
    /// The `emit` deliverable's name (the STEP's top product).
    pub name: String,
    /// The deliverable's shape (the design is scoped to it for the write).
    pub root: ShapeId,
    /// Its collision-free file stem, planned together with every part's: never a part's
    /// stem (nor another assembly's), whatever the case or the sanitizing.
    pub stem: String,
}

/// Everything the export writes, plus the purchased deliverables it skips.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PartPlan {
    /// The parts, in emit order, then member order.
    pub parts: Vec<PlannedPart>,
    /// The mechanism and spring assemblies' global STEPs, in emit order.
    pub assemblies: Vec<PlannedAssembly>,
    /// The 3MF print sets: one per deliverable with a printed part, in emit order.
    pub print_sets: Vec<PlannedPrintSet>,
    /// The names of PURCHASED deliverables (bare standard parts) — not fabricated, so not
    /// exported.
    pub purchased: Vec<String>,
}

/// Enumerate the parts of `emits` (see the module docs), with their file stems.
///
/// Each emitted shape gets its own connector graph ([`build_graph_for`]) — the very
/// graph the assembled STEP is planned from — so the members, their names
/// ([`member_display_names`]: the binding, else `part-<i>`) and the panel nuts are
/// exactly the assembled STEP's. A nut shared by two mounts is counted once per
/// mount. Mechanism poses share their machine's print counts. Distinct machines
/// contribute their own copies, with identical hinges sharing a file.
pub fn plan_parts(design: &Design, emits: &[EmittedDeliverable]) -> PartPlan {
    let emits: Vec<_> = emits.iter().map(|e| (e.name.as_str(), e.shape)).collect();
    plan_named_parts(design, &emits)
}

pub(crate) fn plan_named_parts(design: &Design, emits: &[(&str, Option<ShapeId>)]) -> PartPlan {
    let mut plan = PartPlan::default();
    let mut named: Vec<(String, String, ShapeId)> = Vec::new();
    // The copy count of each `named` entry (index-aligned).
    let mut counts: Vec<usize> = Vec::new();
    // The prints of every mechanism deliverable planned so far (one per distinct machine).
    let mut machines: Vec<MachinePrints> = Vec::new();
    let resolver = design.manufacturing_resolver();
    let mut seen: BTreeSet<ShapeId> = BTreeSet::new();
    let mut keys = None;
    let mut hinges = Vec::<(HingePrint, String, String, usize)>::new();
    for &(deliverable, root) in emits {
        let Some(root) = root else {
            plan.purchased.push(deliverable.to_owned());
            continue;
        };
        let graph = build_graph_for(design, root);
        let members: Vec<ShapeId> = graph.parts.iter().map(|p| p.shape).collect();
        if members == [root] {
            // A single-part deliverable is named by its `emit`. In a mechanism design
            // environment geometry (`reference(…)`, imports) is never printed — emitted on its
            // own no more than as an assembly member.
            if crate::mounting::applies(design) && design.is_reference(root) {
                continue;
            }
            if seen.insert(root) {
                named.push((deliverable.to_owned(), deliverable.to_owned(), root));
                counts.push(1);
            }
            continue;
        }
        let names = member_display_names(design, &graph);
        if crate::mounting::applies(design) {
            // A mechanism assembly: one file per DISTINCT print (identical geometry by its
            // content digest AND the same resolved manufacturing — `print_up`, process,
            // material; named by its source name without the copy number), counted;
            // environment geometry (`reference(…)`, imports) is not printed.
            let keys = keys.get_or_insert_with(|| PrintKeys::new(design));
            let hinge_groups = hinge_prints(design, &graph);
            let mut here_hinges = Vec::<(HingePrint, usize)>::new();
            for hinge in &hinge_groups {
                if let Some((_, count)) = here_hinges
                    .iter_mut()
                    .find(|(other, _)| keys.same_hinge(hinge, other))
                {
                    *count += 1;
                } else {
                    here_hinges.push((*hinge, 1));
                }
            }
            // The custom nut SOLIDS of its `panel_mount`s are printed too (`<part> nut`, the
            // part without its copy number): grouped exactly like the parts, so identical
            // nuts — and the nuts of another pose — are one counted file as well.
            let nuts: Vec<(ShapeId, String)> = panel_nut_sites(design, &graph)
                .into_iter()
                .filter_map(|site| match site.nut.nut {
                    NutRef::Solid(nut) => Some((
                        nut,
                        match names.get(site.part) {
                            Some(n) => format!("{} nut", base_name(n)),
                            None => "panel nut".to_string(),
                        },
                    )),
                    NutRef::Standard(_) => None,
                })
                .collect();
            let parts = members
                .into_iter()
                .enumerate()
                .zip(names.iter().map(|n| base_name(n)))
                .filter(|((i, shape), _)| {
                    !design.is_reference(*shape)
                        && !hinge_groups
                            .iter()
                            .any(|h| *i == h.members.a || *i == h.members.b)
                })
                .map(|((_, shape), name)| (shape, name));
            let mut groups: Vec<(Option<PrintKey>, String, ShapeId, usize)> = Vec::new();
            // The shapes this deliverable placed so far: a nut shared by two mounts is placed
            // under each (the assembled STEP holds both), so every occurrence is a copy.
            let mut here: BTreeSet<ShapeId> = BTreeSet::new();
            for (shape, name) in parts.chain(nuts) {
                let already_planned = !seen.insert(shape);
                if hinge_groups.is_empty() && already_planned && !here.contains(&shape) {
                    // A legacy mechanism shares shapes already planned by another
                    // deliverable. Compare the full inventory for hinge machines.
                    continue;
                }
                here.insert(shape);
                // One print file = the same geometry made and printed the same way: identical
                // geometry with another `print_up` (turned differently in its STL), process or
                // material is another file (without a digest a part is always its own file —
                // the same shape again is that file's next copy).
                let key = keys.key(shape);
                match groups
                    .iter_mut()
                    .find(|(k, _, s, _)| (k.is_some() && *k == key) || *s == shape)
                {
                    Some(g) => g.3 += 1,
                    None => groups.push((key, name, shape, 1)),
                }
            }
            // The SAME machine in another pose (an earlier `emit` with exactly these digested
            // prints, each as often, and as many without a digest) is already counted: its
            // digested prints get no file again; a print without a digest cannot be proven
            // the same part, so it is planned again (its own file, never lost). A different
            // machine is counted in full, its prints shared with another machine its own files.
            let prints = MachinePrints {
                digested: groups
                    .iter()
                    .filter_map(|(k, _, _, n)| k.map(|k| (k, *n)))
                    .collect(),
                undigested: groups.iter().filter(|(k, ..)| k.is_none()).count(),
                hinges: here_hinges,
            };
            let same_pose = machines.iter().any(|m| same_machine(keys, m, &prints));
            if !same_pose {
                for (hinge, count) in &prints.hinges {
                    if let Some((_, _, _, total)) = hinges
                        .iter_mut()
                        .find(|(other, ..)| keys.same_hinge(hinge, other))
                    {
                        *total += count;
                    } else {
                        let name = |i| {
                            names
                                .get(i)
                                .map_or_else(|| "part".into(), |n: &String| base_name(n))
                        };
                        let name = format!(
                            "{}-{}-living-hinge",
                            name(hinge.members.a),
                            name(hinge.members.b)
                        );
                        hinges.push((*hinge, name, deliverable.to_owned(), *count));
                    }
                }
                machines.push(prints);
            }
            for (key, name, shape, n) in groups {
                if same_pose && key.is_some() {
                    continue;
                }
                named.push((name, deliverable.to_owned(), shape));
                counts.push(n);
            }
            continue;
        }
        // The entry (index into `named`) of every shape this deliverable placed so far.
        let mut here: BTreeMap<ShapeId, usize> = BTreeMap::new();
        for (shape, name) in members.into_iter().zip(names) {
            if seen.insert(shape) {
                here.insert(shape, named.len());
                named.push((name, deliverable.to_owned(), shape));
                counts.push(1);
            }
        }
        push_panel_nuts(
            design,
            &graph,
            deliverable,
            (&mut seen, &mut here),
            &mut named,
            &mut counts,
        );
    }
    // NAMED parts (LANGUAGE.md §7.5): the file is named by the part's name and holds every
    // copy (one name is one distinct part, `datum check` proves it), the member name kept
    // beside it; a named part claims its name as its stem before any unnamed part does.
    let mut members: Vec<Option<String>> = Vec::with_capacity(named.len());
    {
        let mut merged: Vec<(String, String, ShapeId)> = Vec::with_capacity(named.len());
        let mut merged_counts: Vec<usize> = Vec::with_capacity(named.len());
        for ((name, deliverable, shape), n) in named.into_iter().zip(counts) {
            match design.part_name(shape) {
                Some(pn) => {
                    if let Some(k) = merged
                        .iter()
                        .zip(&members)
                        .position(|((m, _, _), mem)| mem.is_some() && m == pn)
                    {
                        merged_counts[k] += n;
                        continue;
                    }
                    merged.push((pn.to_string(), deliverable, shape));
                    merged_counts.push(n);
                    members.push(Some(name));
                }
                None => {
                    merged.push((name, deliverable, shape));
                    merged_counts.push(n);
                    members.push(None);
                }
            }
        }
        named = merged;
        counts = merged_counts;
    }
    struct CoilPrint<'a> {
        coil: crate::spring::printed::Coil,
        deliverable: String,
        root: ShapeId,
        count: usize,
        name: Option<&'a crate::ir::PartName>,
    }
    let mut coils = Vec::<CoilPrint<'_>>::new();
    let mut sites = BTreeSet::new();
    if design
        .springs
        .iter()
        .any(|s| matches!(s.kind, crate::spring::SpringKind::PrintedCoil(_)))
    {
        for &(deliverable, root) in emits {
            let Some(root) = root else {
                continue;
            };
            let graph = build_graph_for(design, root);
            let bindings = crate::spring::SpringBindings::new(design, &graph);
            for (i, site) in design.spring_sites.iter().enumerate() {
                let Some(crate::spring::SpringKind::PrintedCoil(coil)) =
                    design.springs.get(site.spring.0).map(|s| s.kind)
                else {
                    continue;
                };
                if !matches!(bindings.resolve(site), Ok(Some(_))) || !sites.insert(i) {
                    continue;
                }
                let name = design.coil_names.get(&site.spring);
                if let Some(print) = coils
                    .iter_mut()
                    .find(|p| p.coil == coil && p.name.map(|n| &n.name) == name.map(|n| &n.name))
                {
                    print.count += 1;
                } else {
                    coils.push(CoilPrint {
                        coil,
                        deliverable: deliverable.to_owned(),
                        root,
                        count: 1,
                        name,
                    });
                }
            }
        }
    }
    let mut names: Vec<String> = named.iter().map(|(n, _, _)| n.clone()).collect();
    names.extend(coils.iter().enumerate().map(|(i, print)| {
        print.name.map_or_else(
            || format!("printed-coil-{}", i + 1),
            |name| name.name.clone(),
        )
    }));
    names.extend(hinges.iter().map(|(_, name, ..)| name.clone()));
    // A mechanism assembly also gets its GLOBAL STEP, named by its `emit` — `<emit>_assembly`
    // when that is already a part's name. ONE `file_stems` call over the parts' and the
    // assemblies' names makes every stem distinct (parts first, so theirs are unchanged).
    let assemblies = assembly_targets(design, emits);
    let part_stems: BTreeSet<String> = names
        .iter()
        .map(|n| sanitize(n).to_ascii_lowercase())
        .collect();
    for (_, file, _) in &assemblies {
        if part_stems.contains(&sanitize(file).to_ascii_lowercase()) {
            names.push(format!("{file}_assembly"));
        } else {
            names.push(file.clone());
        }
    }
    // Named parts first (their stems are exactly their names), then the rest in order.
    let order: Vec<usize> = (0..named.len())
        .filter(|&k| members[k].is_some())
        .chain(
            coils
                .iter()
                .enumerate()
                .filter(|(_, print)| print.name.is_some())
                .map(|(i, _)| named.len() + i),
        )
        .chain((0..named.len()).filter(|&k| members[k].is_none()))
        .chain(
            coils
                .iter()
                .enumerate()
                .filter(|(_, print)| print.name.is_none())
                .map(|(i, _)| named.len() + i),
        )
        .chain(named.len() + coils.len()..names.len())
        .collect();
    let reordered: Vec<String> = order.iter().map(|&k| names[k].clone()).collect();
    let mut stems = vec![String::new(); names.len()];
    for (k, stem) in order.iter().zip(file_stems(&reordered)) {
        stems[*k] = stem;
    }
    let assembly_stems = stems.split_off(named.len() + coils.len() + hinges.len());
    let hinge_stems = stems.split_off(named.len() + coils.len());
    let coil_stems = stems.split_off(named.len());
    plan.assemblies = assemblies
        .into_iter()
        .zip(assembly_stems)
        .map(|((name, _, root), stem)| PlannedAssembly { name, root, stem })
        .collect();
    // The leaves the design holds ONLY inside `reference(…)` compounds: environment geometry
    // although the leaf itself carries no mark (`reference(union(a, b))` marks the union, the
    // export flattens it). A leaf any emit also holds outside a reference — emitted on its own,
    // or a plain member somewhere — is made, whichever emit plans it first.
    let (mut under, mut plain) = (BTreeSet::new(), BTreeSet::new());
    for &(_, root) in emits {
        if let Some(root) = root {
            reference_leaves(
                design,
                root,
                false,
                &mut BTreeSet::new(),
                &mut under,
                &mut plain,
            );
        }
    }
    let reference_only: BTreeSet<ShapeId> = under.difference(&plain).copied().collect();
    for (k, ((name, deliverable, shape), stem)) in named.into_iter().zip(stems).enumerate() {
        let manufacturing = resolver.part(shape);
        let reference = design.is_reference(shape);
        let laser_kerf_mm = manufacturing
            .laser_kerf
            .filter(|_| !reference)
            .map(|kerf| kerf.value);
        // Environment geometry is never printed: a reference, a leaf held only inside a
        // reference compound, or an imported assembly (a purchased one, as `import_assembly`
        // loads it).
        let environment = reference
            || reference_only.contains(&shape)
            || matches!(
                design
                    .shapes
                    .get(crate::history::strip_rigid_transforms(design, shape).0)
                    .map(|s| &s.kind),
                Some(crate::ir::ShapeKind::ImportedAssembly { .. })
            );
        plan.parts.push(PlannedPart {
            name,
            deliverable,
            shape,
            coil: None,
            hinge: None,
            stem,
            print_up: manufacturing.print_up,
            laser_kerf_mm,
            count: counts.get(k).copied().unwrap_or(1),
            member: members.get(k).cloned().flatten(),
            printed: !environment && laser_kerf_mm.is_none() && printed_by(manufacturing.process),
        });
    }
    for (print, stem) in coils.into_iter().zip(coil_stems) {
        let member = print
            .name
            .and_then(|name| name.sites.first())
            .map(|site| site.binding.clone());
        plan.parts.push(PlannedPart {
            name: stem.clone(),
            deliverable: print.deliverable,
            shape: print.root,
            coil: Some(print.coil),
            hinge: None,
            stem,
            print_up: print.coil.print_up,
            laser_kerf_mm: None,
            count: print.count,
            member,
            printed: true,
        });
    }
    for ((hinge, _, deliverable, count), stem) in hinges.into_iter().zip(hinge_stems) {
        let [shape, _] = hinge.shapes;
        plan.parts.push(PlannedPart {
            name: stem.clone(),
            deliverable,
            shape,
            coil: None,
            hinge: Some(hinge),
            stem,
            print_up: resolver.part(shape).print_up,
            laser_kerf_mm: None,
            count,
            member: None,
            printed: true,
        });
    }
    plan.print_sets = print_sets(design, emits, &plan.parts);
    plan
}

/// Sort the leaf members (as [`crate::assembly::leaf_members`] flattens a `union`) of `shape`
/// by where they occur: inside a `reference(…)` compound (`under`, once an enclosing union is
/// one) or not (`plain`) — a leaf can be both. `seen` (shape, inside) guards a cyclic IR and a
/// shared sub-union.
fn reference_leaves(
    design: &Design,
    shape: ShapeId,
    inside: bool,
    seen: &mut BTreeSet<(ShapeId, bool)>,
    under: &mut BTreeSet<ShapeId>,
    plain: &mut BTreeSet<ShapeId>,
) {
    let inside = inside || design.is_reference(shape);
    if !seen.insert((shape, inside)) {
        return;
    }
    match design.shapes.get(shape.0) {
        Some(s) if matches!(s.kind, crate::ir::ShapeKind::Union) => {
            for &input in &s.inputs {
                reference_leaves(design, input, inside, seen, under, plain);
            }
        }
        _ if inside => {
            under.insert(shape);
        }
        _ => {
            plain.insert(shape);
        }
    }
}

/// The 3MF print sets of `parts` ([`PlannedPrintSet`]): per `emit` (in emit order) its printed
/// parts, named by the deliverable's part name, else its emit's; a deliverable without a
/// printed part has none.
fn print_sets(
    design: &Design,
    emits: &[(&str, Option<ShapeId>)],
    parts: &[PlannedPart],
) -> Vec<PlannedPrintSet> {
    let mut sets: Vec<PlannedPrintSet> = Vec::new();
    for &(deliverable, root) in emits {
        if sets.iter().any(|s| s.deliverable == deliverable) {
            continue;
        }
        let members: Vec<usize> = parts
            .iter()
            .enumerate()
            .filter(|(_, p)| p.printed && p.deliverable == deliverable)
            .map(|(k, _)| k)
            .collect();
        if members.is_empty() {
            continue;
        }
        let name = root
            .and_then(|root| design.part_name(root))
            .map_or_else(|| deliverable.to_owned(), str::to_owned);
        sets.push(PlannedPrintSet {
            name,
            deliverable: deliverable.to_owned(),
            stem: String::new(),
            parts: members,
        });
    }
    let names: Vec<String> = sets.iter().map(|s| s.name.clone()).collect();
    for (set, stem) in sets.iter_mut().zip(file_stems(&names)) {
        set.stem = stem;
    }
    sets
}

/// The emits that get a global STEP (`name`, file name, `root`), in emit order. Metal
/// springs appear here as operating bodies only. The print plan above still enumerates the
/// rigid members.
fn assembly_targets(
    design: &Design,
    emits: &[(&str, Option<ShapeId>)],
) -> Vec<(String, String, ShapeId)> {
    let mechanism = crate::mounting::applies(design);
    if !mechanism && design.spring_sites.is_empty() {
        return Vec::new();
    }
    // (name, the emit's name, root, named): a named assembly's STEP carries its name
    // (LANGUAGE.md §7.5); an unnamed one its emit's.
    let found: Vec<(String, String, ShapeId, bool)> = emits
        .iter()
        .filter_map(|&(name, root)| root.map(|root| (name, root)))
        .filter(|(_, root)| {
            (mechanism && build_graph_for(design, *root).parts.len() >= 2)
                || crate::assembly_export::spring_assembly_graph(design, *root).is_some()
        })
        .map(|(emit, root)| match design.part_name(root) {
            Some(name) => (name.to_string(), emit.to_owned(), root, true),
            None => (emit.to_owned(), emit.to_owned(), root, false),
        })
        .collect();
    // The FILE name: one assembly emitted in several poses (the same NAMED assembly twice) gets
    // the part of its emit's name the others do not share (`verschalung_komplett_fuehrung` /
    // `…_freigabe` → `<name>_fuehrung.step` / `<name>_freigabe.step`), never a bare `-2`.
    // Unnamed assemblies are distinct emits, never poses of one another (not even when their
    // emit names differ only in case): they keep their emit's name. Collisions with parts and
    // with other assemblies are resolved by the caller's ONE `file_stems` over every name.
    let key = |n: &str| sanitize(n).to_ascii_lowercase();
    found
        .iter()
        .map(|(name, emit, root, named)| {
            let group: Vec<&str> = found
                .iter()
                .filter(|(n, _, _, other)| *named && *other && key(n) == key(name))
                .map(|(_, e, _, _)| e.as_str())
                .collect();
            let file = if group.len() < 2 {
                name.clone()
            } else {
                format!("{name}_{}", distinct_suffix(emit, &group))
            };
            (name.clone(), file, *root)
        })
        .collect()
}

/// The part of `emit` after the longest `_`-separated prefix it shares with every name of
/// `group` (`verschalung_komplett_fuehrung` among `…_freigabe` → `fuehrung`); the whole name
/// when nothing is left.
fn distinct_suffix(emit: &str, group: &[&str]) -> String {
    let words: Vec<&str> = emit.split('_').collect();
    let mut shared = words.len();
    for other in group {
        let theirs: Vec<&str> = other.split('_').collect();
        let common = words
            .iter()
            .zip(&theirs)
            .take_while(|(a, b)| a == b)
            .count();
        shared = shared.min(common);
    }
    let rest = words[shared..].join("_");
    if rest.is_empty() {
        emit.to_string()
    } else {
        rest
    }
}

/// A custom nut SOLID of a `panel_mount(hole, part, nut)` is fabricated too (the assembled
/// STEP's `<part> nut`); a norm nut is purchased. Every deliverable kind but a mechanism
/// assembly (which groups its nuts with its parts by content digest) plans its nuts here.
/// One nut shape shared by several mounts is one file holding a copy per mount (the
/// assembled STEP places it under each); a shape an earlier deliverable planned is skipped.
/// `here` maps each shape this deliverable placed so far to its entry in `named`.
fn push_panel_nuts(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    deliverable: &str,
    (seen, here): (&mut BTreeSet<ShapeId>, &mut BTreeMap<ShapeId, usize>),
    named: &mut Vec<(String, String, ShapeId)>,
    counts: &mut Vec<usize>,
) {
    for site in panel_nut_sites(design, graph) {
        if let NutRef::Solid(nut) = site.nut.nut {
            if let Some(&k) = here.get(&nut) {
                if let Some(c) = counts.get_mut(k) {
                    *c += 1;
                }
            } else if seen.insert(nut) {
                let name = panel_nut_name(design, graph, &site);
                here.insert(nut, named.len());
                named.push((name, deliverable.to_string(), nut));
                counts.push(1);
            }
        }
    }
}

/// A member's display name without its copy number and group path: `hebel/hebel 12` →
/// `hebel` (the name of the one file all copies share).
pub fn base_name(name: &str) -> String {
    let leaf = name.rsplit('/').next().unwrap_or(name);
    let trimmed = match leaf.rsplit_once(' ') {
        Some((head, tail)) if !head.is_empty() && tail.chars().all(|c| c.is_ascii_digit()) => head,
        _ => leaf,
    };
    trimmed.to_string()
}

/// Collision-free, file-system-safe stems for `names`, in order (see the module docs).
pub fn file_stems(names: &[String]) -> Vec<String> {
    let mut used: BTreeSet<String> = BTreeSet::new();
    let mut out = Vec::with_capacity(names.len());
    for name in names {
        let base = sanitize(name);
        let mut stem = base.clone();
        let mut k = 2;
        while used.contains(&stem.to_ascii_lowercase()) {
            stem = format!("{base}-{k}");
            k += 1;
        }
        used.insert(stem.to_ascii_lowercase());
        out.push(stem);
    }
    out
}

/// One name as a portable file stem: `[A-Za-z0-9_-]` only, at most [`MAX_STEM`] bytes,
/// never empty, never a Windows device name.
pub fn sanitize(name: &str) -> String {
    let mut s: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .take(MAX_STEM)
        .collect();
    if s.is_empty() {
        s.push_str("part");
    }
    const DEVICES: [&str; 22] = [
        "con", "prn", "aux", "nul", "com1", "com2", "com3", "com4", "com5", "com6", "com7", "com8",
        "com9", "lpt1", "lpt2", "lpt3", "lpt4", "lpt5", "lpt6", "lpt7", "lpt8", "lpt9",
    ];
    if DEVICES.contains(&s.to_ascii_lowercase().as_str()) {
        s.push('_');
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=one named assembly emitted in several poses gets readable file names
    // (`<name>_fuehrung` / `<name>_freigabe`), not `<name>` / `<name>-2`; fails_when=the suffix
    // keeps the shared prefix or is empty; why_new=the Verschalung's two pose STEPs.
    #[test]
    fn a_pose_suffix_is_the_part_of_the_emit_name_the_others_do_not_share() {
        let group = [
            "verschalung_komplett_fuehrung",
            "verschalung_komplett_freigabe",
        ];
        assert_eq!(super::distinct_suffix(group[0], &group), "fuehrung");
        assert_eq!(super::distinct_suffix(group[1], &group), "freigabe");
        // nothing distinct left (one name a prefix of the other) → the whole emit name
        let nested = ["pose", "pose_lifted"];
        assert_eq!(super::distinct_suffix(nested[0], &nested), "pose");
        assert_eq!(super::distinct_suffix(nested[1], &nested), "lifted");
        let three = ["a_x_1", "a_y_1", "a_x_2"];
        assert_eq!(super::distinct_suffix(three[0], &three), "x_1");
    }

    fn names(v: &[&str]) -> Vec<String> {
        v.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn stems_are_sanitized_and_portable() {
        assert_eq!(
            file_stems(&names(&[
                "base",
                "br/a",
                "lid cover",
                "x.y",
                "Ünï",
                "",
                "con"
            ])),
            ["base", "br_a", "lid_cover", "x_y", "_n_", "part", "con_"]
        );
        let long = "a".repeat(300);
        assert_eq!(file_stems(&[long])[0].len(), MAX_STEM);
    }

    #[test]
    fn collisions_resolve_deterministically_and_case_insensitively() {
        // Exact duplicates, a sanitized clash (`br/a` vs `br_a`), a case clash (`Link` vs
        // `link`) and a suffix that would itself clash (`plate-2` already taken).
        let input = names(&[
            "plate", "plate", "plate-2", "br/a", "br_a", "Link", "link", "LINK",
        ]);
        let stems = file_stems(&input);
        assert_eq!(
            stems,
            [
                "plate",
                "plate-2",
                "plate-2-2",
                "br_a",
                "br_a-2",
                "Link",
                "link-2",
                "LINK-3"
            ]
        );
        // Collision-free on a case-insensitive file system.
        let lower: BTreeSet<String> = stems.iter().map(|s| s.to_ascii_lowercase()).collect();
        assert_eq!(lower.len(), stems.len());
        // Stable: the same input always yields the same stems.
        assert_eq!(file_stems(&input), stems);
    }

    #[test]
    fn a_print_is_named_without_its_group_path_and_copy_number() {
        assert_eq!(base_name("hebel/hebel 12"), "hebel");
        assert_eq!(base_name("br/a"), "a");
        assert_eq!(base_name("plate"), "plate");
        assert_eq!(base_name("lid 2b"), "lid 2b");
        assert_eq!(base_name(" 3"), " 3");
    }

    #[test]
    fn identical_parts_share_a_print_key_and_different_ones_do_not() {
        let r = crate::pipeline::compile(
            r#"
            fn rig() -> Part {
                let a = box(10mm, 10mm, 4mm);
                let b = box(10mm, 10mm, 4mm);
                let c = box(10mm, 10mm, 5mm);
                let d = box(10mm, 10mm, 4mm);
                d.process = cnc_mill;
                return assembly(a, b, c, d);
            }
            fn main() { process fdm; emit rig(); }
        "#,
        );
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("ir");
        let root = r.emits[0].shape.expect("a shape");
        let members = crate::assembly::leaf_members(&design, root);
        let keys = PrintKeys::new(&design);
        let k: Vec<Option<PrintKey>> = members.iter().map(|m| keys.key(*m)).collect();
        assert!(k.iter().all(Option::is_some));
        assert_eq!(k[0], k[1], "identical geometry made the same way");
        assert_ne!(k[0], k[2], "other geometry");
        assert_ne!(k[0], k[3], "made another way");
    }

    // Value: protects=which parts go into a deliverable's 3MF and what the print sets are
    // named — no process / fdm / sla parts are printed, turned / cast / milled / laser-cut /
    // reference parts are not; a deliverable with no printed part gets NO set; one set per
    // deliverable, named by its emit; fails_when=`printed_by` maps a
    // subtractive process to printed (or sla to not), a reference or laser plate enters the
    // slicer file, or an all-milled deliverable gets an empty 3MF;
    // why_new=the CLI test covers fdm/cnc_mill/laser/reference only, never sla/turning/casting
    // nor an all-subtractive deliverable; seam=none (plan_parts is the export's own planner);
    // no_claim=the 3MF bytes (cli_export_3mf) or part-name-based set names.
    #[test]
    fn print_sets_hold_only_additive_parts_and_skip_deliverables_without_any() {
        let r = crate::pipeline::compile(
            r#"
            fn rig() -> Part {
                let a = box(10mm, 10mm, 4mm);
                let s = box(11mm, 10mm, 4mm);
                s.process = sla;
                let t = box(12mm, 10mm, 4mm);
                t.process = turning;
                let c = box(13mm, 10mm, 4mm);
                c.process = casting;
                let m = box(14mm, 10mm, 4mm);
                m.process = cnc_mill;
                let l = box(15mm, 10mm, 2mm);
                l.process = laser_cut { kerf: 0.2mm };
                let e = reference(box(16mm, 10mm, 4mm));
                return assembly(a, s, t, c, m, l, e);
            }
            fn milled() -> Part {
                let b = box(20mm, 10mm, 4mm);
                b.process = cnc_mill;
                return b;
            }
            fn main() { process fdm; emit rig(); emit milled(); }
        "#,
        );
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("ir");
        let plan = plan_parts(&design, &r.emits);
        let printed: Vec<(&str, bool)> = plan
            .parts
            .iter()
            .filter(|p| p.deliverable == "rig")
            .map(|p| (p.name.as_str(), p.printed))
            .collect();
        assert_eq!(
            printed.iter().filter(|(_, p)| *p).count(),
            2,
            "only the fdm and sla boxes are printed: {printed:?}"
        );
        assert!(
            plan.parts
                .iter()
                .all(|p| p.deliverable != "milled" || !p.printed),
            "a milled part is not printed"
        );
        let sets: Vec<(&str, &str, usize)> = plan
            .print_sets
            .iter()
            .map(|s| (s.name.as_str(), s.stem.as_str(), s.parts.len()))
            .collect();
        // `milled` has no printed part, so no set.
        assert_eq!(sets.len(), 1, "{sets:?}");
        assert_eq!(sets[0].0, "rig");
        assert_eq!(sets[0].2, 2);
        for &k in &plan.print_sets[0].parts {
            assert!(plan.parts[k].printed && plan.parts[k].deliverable == "rig");
        }
    }

    // Value: protects=a print set is named by its deliverable's PART name (`x.name`,
    // LANGUAGE.md §7.5), else its emit's, and print sets whose names collide (a part name
    // equal to another, unnamed emit's) get distinct stems so no `.3mf` overwrites another;
    // fails_when=`print_sets` names a set by its emit although the root is named, or stems
    // are not run through `file_stems` (two sets share `c.3mf`);
    // why_new=the other print-set test only covers unnamed emits with one set; seam=none;
    // no_claim=the 3MF bytes or stems of non-3MF exports.
    #[test]
    fn print_sets_take_the_part_name_and_get_distinct_stems() {
        let r = crate::pipeline::compile(
            r#"
            fn one(w: Length) -> Part { return box(w, 10mm, 4mm); }
            fn main() {
                process fdm;
                let a = one(10mm);
                a.name = "Frame";
                let b = one(11mm);
                b.name = "c";
                let c = one(12mm);
                emit a;
                emit b;
                emit c;
            }
        "#,
        );
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("ir");
        let plan = plan_parts(&design, &r.emits);
        let sets: Vec<(&str, &str)> = plan
            .print_sets
            .iter()
            .map(|s| (s.name.as_str(), s.stem.as_str()))
            .collect();
        assert_eq!(sets.len(), 3, "{sets:?}");
        assert_eq!(sets[0].0, "Frame", "named by the part name: {sets:?}");
        assert_eq!(sets[1].0, "c", "named by the part name: {sets:?}");
        assert_eq!(
            sets[2].0, "c",
            "an unnamed root is named by its emit: {sets:?}"
        );
        let lower: BTreeSet<String> = sets.iter().map(|s| s.1.to_ascii_lowercase()).collect();
        assert_eq!(lower.len(), 3, "stems collide: {sets:?}");
    }

    // Value: protects=a printed living hinge (a `flexure_joint` web) lands in its
    // deliverable's print set beside the rigid prints; fails_when=hinge parts are planned with
    // `printed: false` or skipped by `print_sets`, so the slicer file lacks the hinge;
    // why_new=spring_flexure tests check hinge STEPs, nothing checks the 3MF print set;
    // seam=none; no_claim=the hinge mesh itself or coil prints.
    #[test]
    fn a_printed_living_hinge_is_in_its_deliverables_print_set() {
        let r = crate::pipeline::compile(
            r#"
            struct WebEnd { w: Length }
            fn main() {
                process fdm;
                let base = move(box(24mm, 7mm, 8mm), -24mm, -3.5mm, 0mm);
                let lid = move(box(22mm, 7mm, 8mm), 0mm, -3.5mm, 0mm);
                base.material = petg;
                lid.material = petg;
                let root = move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm, 4mm);
                let a = provide(base.web, WebEnd { w: 8mm }, root);
                let b = provide(lid.web, WebEnd { w: 8mm }, root);
                let web = living_hinge(12mm, 8mm, 1mm, petg);
                let hinge = flexure_joint(a, b, web, 0deg, 20deg, 10deg);
                emit assembly(base, lid);
            }
        "#,
        );
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("ir");
        let plan = plan_parts(&design, &r.emits);
        let hinges: Vec<usize> = (0..plan.parts.len())
            .filter(|&k| plan.parts[k].hinge.is_some())
            .collect();
        assert!(
            !hinges.is_empty(),
            "a hinge print is planned: {:?}",
            plan.parts
        );
        assert_eq!(plan.print_sets.len(), 1);
        for k in hinges {
            assert!(plan.parts[k].printed, "a hinge is printed");
            assert!(
                plan.print_sets[0].parts.contains(&k),
                "the hinge is in the 3MF set"
            );
        }
    }

    // Value: protects=the leaves of a `reference(…)` compound are environment geometry, so they
    // never land in a 3MF print set — emitted on their own or nested in an assembly;
    // fails_when=only the union root's mark is checked and its flattened leaves are printed;
    // why_new=outside review found `reference(union(a, b))` printed; seam=none;
    // no_claim=their STEP / STL files (still exported, as before).
    #[test]
    fn the_leaves_of_a_reference_compound_are_not_printed() {
        let r = crate::pipeline::compile(
            r#"
            fn main() {
                process fdm;
                let a = box(10mm, 10mm, 10mm);
                let b = move(box(10mm, 10mm, 10mm), 30mm, 0mm, 0mm);
                let room = reference(union(a, b));
                emit room;
                let c = box(10mm, 10mm, 10mm);
                let d = move(box(10mm, 10mm, 10mm), 30mm, 0mm, 0mm);
                let table = move(box(50mm, 50mm, 5mm), 0mm, 60mm, 0mm);
                emit union(table, reference(union(c, d)));
            }
        "#,
        );
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("ir");
        let plan = plan_parts(&design, &r.emits);
        let printed: Vec<&str> = plan
            .parts
            .iter()
            .filter(|p| p.printed)
            .map(|p| p.name.as_str())
            .collect();
        assert_eq!(printed, ["table"], "{:?}", plan.parts);
        assert_eq!(plan.print_sets.len(), 1, "{:?}", plan.print_sets);
    }

    // Value: protects=a part emitted on its own stays printed — and a laser plate keeps its
    // cut files — although another emit shows it inside a `reference(…)` compound, in either
    // emit order; fails_when=one design-wide reference set drops the plate's kerf (no SVG /
    // DXF) or the part from its 3MF, or the result depends on which emit plans the part first;
    // why_new=final review found the design-wide set, then its order dependence; seam=none.
    #[test]
    fn a_part_shown_as_a_reference_elsewhere_is_still_made_where_it_is_emitted() {
        for reference_first in [false, true] {
            let solo = "emit plate; emit knob;";
            let shown = "emit union(base, reference(union(plate, knob, wall)));";
            let (first, second) = if reference_first {
                (shown, solo)
            } else {
                (solo, shown)
            };
            let src = format!(
                r#"
            fn main() {{
                process fdm;
                let plate = box(30mm, 20mm, 3mm);
                plate.process = laser_cut {{ kerf: 0.2mm }};
                let knob = move(sphere(5mm), 0mm, 40mm, 0mm);
                let wall = move(box(5mm, 50mm, 50mm), 60mm, 0mm, 0mm);
                let base = move(box(40mm, 40mm, 4mm), 0mm, 0mm, -20mm);
                {first}
                {second}
            }}
        "#
            );
            a_part_shown_as_a_reference_elsewhere_case(&src);
        }
    }

    fn a_part_shown_as_a_reference_elsewhere_case(src: &str) {
        let r = crate::pipeline::compile(src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("ir");
        let plan = plan_parts(&design, &r.emits);
        let plate = plan
            .parts
            .iter()
            .find(|p| p.name == "plate")
            .expect("plate");
        assert_eq!(
            plate.laser_kerf_mm,
            Some(0.2),
            "the plate keeps its cut files"
        );
        let knob = plan.parts.iter().find(|p| p.name == "knob").expect("knob");
        assert!(knob.printed, "the knob is printed where it is emitted");
        assert!(
            plan.parts.iter().any(|p| p.name == "base" && p.printed),
            "{:?}",
            plan.parts
        );
        assert!(
            !plan.parts.iter().any(|p| p.name == "wall" && p.printed),
            "{:?}",
            plan.parts
        );
    }
}
