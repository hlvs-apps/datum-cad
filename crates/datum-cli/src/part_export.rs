//! PER-PART EXPORT — `datum export <PATH> -o <DIR>` (plan W3, task T6).
//!
//! Writes EVERY fabricated part of the design as its own pair of files in `<DIR>`:
//! `<stem>.step` (the B-rep solid — the CAD deliverable) and `<stem>.stl` (the mesh, for
//! printing). What counts as a part:
//!
//! - a **single-part deliverable** (an `emit` of a solid / leaf part) is one part, named
//!   by the deliverable (`machined_housing`) — in a mechanism design not when it is
//!   environment geometry (`reference(…)`, an import), which is never printed;
//! - an **assembly deliverable** (`assembly(...)` / `union(...)`) contributes each of its
//!   LEAF members — a nested sub-assembly is flattened exactly the way the connector
//!   graph flattens it (`assembly::leaf_members`) — named exactly like the assembled
//!   STEP's products (`assembly::member_display_names`: the source binding `base` /
//!   `br/a`, else `part-<i>`), plus every custom nut SOLID of a
//!   `panel_mount(hole, part, nut)` (named `<part> nut`, like the assembled STEP; one nut
//!   shape shared by several mounts is one file counted once per mount);
//! - a **purchased deliverable** (a bare standard part) is not fabricated: it is SKIPPED
//!   with a note (order it — `datum bom`; `datum build -o` writes its envelope). A design
//!   with nothing to fabricate is `E0509`.
//!
//! Each part is lowered in its OWN modeling frame — never its assembled pose — which is
//! the frame it was designed in; `datum assembly -o` is the assembled picture.
//!
//! **Print orientation (W7 B7).** Every STL is written ALREADY IN PRINT ORIENTATION: a
//! part whose resolved `print_up` (`part.print_up = (0, 0, -1);`, or inherited from an
//! enclosing assembly) is not its `+Z` is turned by the smallest rotation about its
//! origin that brings that direction to `+Z` ([`datum_core::process::print_rotation`]) —
//! the slicer only drops it onto the bed. The STEP stays in the modeling frame (the B-rep
//! CAD deliverable, byte-identical to `datum build -o <stem>.step`). A part printed in its
//! own `+Z` is written exactly as before.
//!
//! **File names** ([`file_stems`]): the part name with every character outside
//! `[A-Za-z0-9_-]` replaced by `_` (`br/a` → `br_a`), capped at [`datum_core::part_plan::MAX_STEM`] bytes, a
//! Windows device name (`con`, `nul`, `com1`, …) suffixed with `_`, then de-duplicated
//! CASE-INSENSITIVELY (so the set is collision-free on every file system) in part order by
//! appending `-2`, `-3`, … — deterministic for a given source.
//!
//! **Determinism.** The STEP writer pins its header and names the product after the file
//! stem, so a part's STEP is byte-identical to `datum build -o <stem>.step` of the same
//! solid; STL meshing is deterministic for a fixed deflection. Every STEP is written
//! BEFORE any STL, so each is taken from the unmeshed solid, exactly as `build -o` does.
//!
//! **Mechanism assemblies** (printed screws / mechanism joints) also get one GLOBAL STEP per
//! assembly deliverable ([`PlannedAssembly`]: every member at its solved pose, real
//! threads), named by the `emit` (`<emit>_assembly` when a part already has that name).
//! Its stem is planned in the SAME [`file_stems`] call as the parts' (after them), so it
//! never overwrites a part's file or another assembly's, whatever the case or sanitizing.
//!
//! **Nothing half-written, nothing lost.** Every part is lowered BEFORE anything touches
//! the disk (a build failure writes nothing); every file — the assemblies' STEPs included —
//! is then written by [`write_part_files`], the one writer, which first passes the shared
//! pre-write gate ([`crate::pre_write_gate`] — where the D13 joint proofs will run), stages
//! all files in a uniquely named temporary directory and only then moves them into place
//! ([`commit_staged`]: preflight, move replaced files aside, roll back on failure). A
//! failure (`E0510`) keeps nothing from the export and leaves the user's previous files
//! as they were.

use datum_core::assembly::{build_graph_for, member_display_names};
use datum_core::assembly_export::{panel_nut_name, panel_nut_sites};
use datum_core::eval::EmittedDeliverable;
use datum_core::ir::{Design, NutRef, ShapeId};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

// The naming and distinct-print rules live in `datum_core::part_plan`, shared with the
// parametric export (`datum export --target …`).
use datum_core::part_plan::{base_name, file_stems, sanitize, PrintKey, PrintKeys};

/// One part the export will write.
#[derive(Clone, Debug, PartialEq)]
pub struct PlannedPart {
    /// The part's name (the deliverable's, a member's display name, or `<part> nut`).
    pub name: String,
    /// The `emit` deliverable the part belongs to.
    pub deliverable: String,
    /// The part's geometry, lowered on its own (its modeling frame).
    pub shape: ShapeId,
    /// The collision-free file stem (`<stem>.step` / `<stem>.stl`).
    pub stem: String,
    /// The part's resolved print orientation (its build direction, part-local): the
    /// STL is turned so it points `+Z` (see the module docs).
    pub print_up: [f64; 3],
    pub laser_kerf_mm: Option<f64>,
    /// How many identical copies the deliverable holds (mechanism assemblies group
    /// identical parts made and printed the same way into one file; 1 otherwise).
    pub count: usize,
    /// For a NAMED part (LANGUAGE.md §7.5, then [`Self::name`] is its name): the member
    /// (or deliverable) name of its first copy, shown beside it.
    pub member: Option<String>,
}

/// One mechanism deliverable's prints: each distinct DIGESTED print (its key) with how many
/// copies the machine holds, and how many prints have no digest (each a file of its own).
struct MachinePrints {
    digested: Vec<(PrintKey, usize)>,
    undigested: usize,
}

/// Whether two deliverables are the SAME machine (another pose of it): the same digested
/// prints, each as often, and as many prints without a digest. Those cannot be compared, so
/// a matching pose still plans them again (an extra file rather than a lost part).
fn same_machine(a: &MachinePrints, b: &MachinePrints) -> bool {
    a.undigested == b.undigested
        && a.digested.len() == b.digested.len()
        && b.digested
            .iter()
            .all(|(k, n)| a.digested.iter().any(|(ka, na)| ka == k && na == n))
}

/// The GLOBAL STEP of one mechanism assembly deliverable (printed screws / mechanism
/// joints, [`datum_core::mounting::applies`]): every member at its solved pose with its real
/// geometry, written as `<stem>.step` in the same transaction as the parts.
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
    /// The mechanism assemblies' global STEPs, in emit order (empty for any other design).
    pub assemblies: Vec<PlannedAssembly>,
    /// The names of PURCHASED deliverables (bare standard parts) — not fabricated, so not
    /// exported.
    pub purchased: Vec<String>,
}

/// Enumerate the parts of `emits` (see the module docs), with their file stems.
///
/// Each emitted shape gets its own connector graph ([`build_graph_for`]) — the very
/// graph the assembled STEP is planned from — so the members, their names
/// ([`member_display_names`]: the binding, else `part-<i>`) and the panel nuts are
/// exactly the assembled STEP's. A shape reached twice is exported once, under its first
/// name: reached again by a later emit it adds nothing, while a nut shared by two mounts of
/// one deliverable is one file counted once per mount (each mount places its own copy).
pub fn plan_parts(design: &Design, emits: &[EmittedDeliverable]) -> PartPlan {
    let mut plan = PartPlan::default();
    let mut named: Vec<(String, String, ShapeId)> = Vec::new();
    // The copy count of each `named` entry (index-aligned).
    let mut counts: Vec<usize> = Vec::new();
    // The prints of every mechanism deliverable planned so far (one per distinct machine).
    let mut machines: Vec<MachinePrints> = Vec::new();
    let resolver = design.manufacturing_resolver();
    let mut seen: BTreeSet<ShapeId> = BTreeSet::new();
    for emit in emits {
        let Some(root) = emit.shape else {
            plan.purchased.push(emit.name.clone());
            continue;
        };
        let graph = build_graph_for(design, root);
        let members: Vec<ShapeId> = graph.parts.iter().map(|p| p.shape).collect();
        if members == [root] {
            // A single-part deliverable is named by its `emit`. In a mechanism design
            // environment geometry (`reference(…)`, imports) is never printed — emitted on its
            // own no more than as an assembly member.
            if datum_core::mounting::applies(design) && design.is_reference(root) {
                continue;
            }
            if seen.insert(root) {
                named.push((emit.name.clone(), emit.name.clone(), root));
                counts.push(1);
            }
            continue;
        }
        let names = member_display_names(design, &graph);
        if datum_core::mounting::applies(design) {
            // A mechanism assembly: one file per DISTINCT print (identical geometry by its
            // content digest AND the same resolved manufacturing — `print_up`, process,
            // material; named by its source name without the copy number), counted;
            // environment geometry (`reference(…)`, imports) is not printed.
            let keys = PrintKeys::new(design);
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
                .zip(names.iter().map(|n| base_name(n)))
                .filter(|(shape, _)| !design.is_reference(*shape));
            let mut groups: Vec<(Option<PrintKey>, String, ShapeId, usize)> = Vec::new();
            // The shapes this deliverable placed so far: a nut shared by two mounts is placed
            // under each (the assembled STEP holds both), so every occurrence is a copy.
            let mut here: BTreeSet<ShapeId> = BTreeSet::new();
            for (shape, name) in parts.chain(nuts) {
                if !here.contains(&shape) && !seen.insert(shape) {
                    // planned by an earlier deliverable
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
            };
            let same_pose = machines.iter().any(|m| same_machine(m, &prints));
            if !same_pose {
                machines.push(prints);
            }
            for (key, name, shape, n) in groups {
                if same_pose && key.is_some() {
                    continue;
                }
                named.push((name, emit.name.clone(), shape));
                counts.push(n);
            }
            continue;
        }
        // The entry (index into `named`) of every shape this deliverable placed so far.
        let mut here: BTreeMap<ShapeId, usize> = BTreeMap::new();
        for (shape, name) in members.into_iter().zip(names) {
            if seen.insert(shape) {
                here.insert(shape, named.len());
                named.push((name, emit.name.clone(), shape));
                counts.push(1);
            }
        }
        push_panel_nuts(
            design,
            &graph,
            &emit.name,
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
    let mut names: Vec<String> = named.iter().map(|(n, _, _)| n.clone()).collect();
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
        .chain((0..named.len()).filter(|&k| members[k].is_none()))
        .chain(named.len()..names.len())
        .collect();
    let reordered: Vec<String> = order.iter().map(|&k| names[k].clone()).collect();
    let mut stems = vec![String::new(); names.len()];
    for (k, stem) in order.iter().zip(file_stems(&reordered)) {
        stems[*k] = stem;
    }
    let assembly_stems = stems.split_off(named.len());
    plan.assemblies = assemblies
        .into_iter()
        .zip(assembly_stems)
        .map(|((name, _, root), stem)| PlannedAssembly { name, root, stem })
        .collect();
    for (k, ((name, deliverable, shape), stem)) in named.into_iter().zip(stems).enumerate() {
        let manufacturing = resolver.part(shape);
        plan.parts.push(PlannedPart {
            name,
            deliverable,
            shape,
            stem,
            print_up: manufacturing.print_up,
            laser_kerf_mm: manufacturing
                .laser_kerf
                .filter(|_| !design.is_reference(shape))
                .map(|k| k.value),
            count: counts.get(k).copied().unwrap_or(1),
            member: members.get(k).cloned().flatten(),
        });
    }
    plan
}

/// The emits that get a mechanism assembly's global STEP (`name`, `root`), in emit order:
/// in a mechanism design ([`datum_core::mounting::applies`]) every emitted deliverable
/// whose own graph (the design scoped to it) has at least two parts.
fn assembly_targets(
    design: &Design,
    emits: &[EmittedDeliverable],
) -> Vec<(String, String, ShapeId)> {
    if !datum_core::mounting::applies(design) {
        return Vec::new();
    }
    // (name, the emit's name, root, named): a named assembly's STEP carries its name
    // (LANGUAGE.md §7.5); an unnamed one its emit's.
    let found: Vec<(String, String, ShapeId, bool)> = emits
        .iter()
        .filter_map(|e| e.shape.map(|root| (e, root)))
        .filter(|(_, root)| {
            let scoped = design.scoped_to(*root);
            build_graph_for(&scoped, *root).parts.len() >= 2
        })
        .map(|(e, root)| match design.part_name(root) {
            Some(name) => (name.to_string(), e.name.clone(), root, true),
            None => (e.name.clone(), e.name.clone(), root, false),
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
    graph: &datum_core::assembly::AssemblyGraph,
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

/// The paths of one part's two files in `dir`.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub fn part_paths(dir: &Path, stem: &str) -> (PathBuf, PathBuf) {
    (
        dir.join(format!("{stem}.step")),
        dir.join(format!("{stem}.stl")),
    )
}

/// A refused / failed export: what to print and the exit code.
pub struct ExportError {
    /// Localized diagnostics to render (may be empty).
    pub diags: Vec<datum_core::Diagnostic>,
    /// The closing `error: …` / `[E05xx] Error: …` line.
    pub message: String,
    /// The process exit code.
    pub code: std::process::ExitCode,
}

/// One written part.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub struct WrittenPart {
    /// The part's name.
    pub name: String,
    /// Its deliverable.
    pub deliverable: String,
    /// The STEP file.
    pub step: PathBuf,
    /// The STL file.
    pub stl: PathBuf,
    /// The STL's triangle count.
    pub triangles: usize,
    /// SVG and DXF centerlines, plus measured sheet thickness in mm.
    pub cut: Option<(PathBuf, PathBuf, f64)>,
    /// The print orientation the STL was turned to (`None`: printed in its own `+Z`,
    /// written as modelled).
    pub print_up: Option<[f64; 3]>,
    /// How many copies to print from this file ([`PlannedPart::count`]) — carried with the
    /// file itself, since two mechanism files can share a part name (`brett`, `brett-2`).
    pub count: usize,
    /// A named part's member name ([`PlannedPart::member`]).
    pub member: Option<String>,
}

/// One written mechanism assembly STEP.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub struct WrittenAssembly {
    /// The deliverable's name.
    pub name: String,
    /// The STEP file.
    pub step: PathBuf,
    /// How many members it places.
    pub members: usize,
}

/// A successful export: the written parts and the lowering's non-fatal warnings.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub struct Exported {
    /// Every written part, in plan order.
    pub parts: Vec<WrittenPart>,
    /// Every written mechanism assembly STEP, in plan order.
    pub assemblies: Vec<WrittenAssembly>,
    /// Non-fatal lowering warnings (`W0491`), rendered by the caller.
    pub warnings: Vec<datum_core::Diagnostic>,
}

/// Lower every planned part (nothing is written if one fails), then write them all
/// through [`write_part_files`].
#[cfg(feature = "occt")]
pub fn export_parts(
    design: &Design,
    roots: &[ShapeId],
    source: &datum_core::diag::SourceMap,
    plan: &PartPlan,
    dir: &Path,
    deflection: f64,
) -> Result<Exported, ExportError> {
    use datum_core::geom::lower_shape_to_with_warnings;
    use datum_occt::OcctBackend;

    let mut backend = OcctBackend::new();
    let mut lowered = Vec::with_capacity(plan.parts.len());
    let mut warnings = Vec::new();
    // Structurally IDENTICAL parts (the same construction — `joint::Canon`: same kinds,
    // parameters, profiles and inputs; 34 identical chain links) are lowered ONCE and every
    // copy is written from that solid: a part is lowered in its own frame, so identical
    // constructions are identical solids and their files are byte-identical to separate
    // builds (each STEP still names its own product). Warnings repeat per part, as before.
    let canon = datum_core::joint::Canon::new(design);
    let mut built_once: std::collections::BTreeMap<
        usize,
        (datum_core::geom::Handle, Vec<datum_core::Diagnostic>),
    > = std::collections::BTreeMap::new();
    for part in &plan.parts {
        let key = canon.id(part.shape);
        if let Some((h, w)) = key.and_then(|k| built_once.get(&k)) {
            warnings.extend(w.iter().cloned());
            lowered.push((part, *h));
            continue;
        }
        let t0 = std::time::Instant::now();
        let built = lower_shape_to_with_warnings(design, &mut backend, part.shape);
        export_profile(&format!("lower part `{}`", part.name), t0);
        match built {
            Ok(l) => {
                if let Some(k) = key {
                    built_once.insert(k, (l.handle, l.warnings.clone()));
                }
                warnings.extend(l.warnings);
                lowered.push((part, l.handle));
            }
            Err(diags) => {
                return Err(ExportError {
                    diags,
                    message: format!(
                        "error: geometry build failed for part `{}` — nothing was written",
                        part.name
                    ),
                    code: std::process::ExitCode::FAILURE,
                })
            }
        }
    }
    let (parts, assemblies) = write_part_files(
        &mut backend,
        design,
        roots,
        source,
        (&lowered, &plan.assemblies),
        dir,
        deflection,
    )?;
    Ok(Exported {
        parts,
        assemblies,
        warnings,
    })
}

/// `DATUM_EXPORT_PROFILE=1`: print how long each export step took (stderr; a diagnostic
/// knob, never part of the deterministic output).
pub fn export_profile(what: &str, t0: std::time::Instant) {
    if std::env::var("DATUM_EXPORT_PROFILE").is_ok_and(|v| v == "1") {
        eprintln!(
            "[export-profile] {what}: {:.3}s",
            t0.elapsed().as_secs_f64()
        );
    }
}

/// Without the `occt` feature there is no kernel to build with (mirrors `build -o`).
#[cfg(not(feature = "occt"))]
pub fn export_parts(
    _design: &Design,
    _roots: &[ShapeId],
    _source: &datum_core::diag::SourceMap,
    _plan: &PartPlan,
    _dir: &Path,
    _deflection: f64,
) -> Result<Exported, ExportError> {
    Err(ExportError {
        diags: Vec::new(),
        message: "error: this `datum` was built without OCCT (--no-default-features); \
                  `export` needs the `occt` feature — nothing was written"
            .to_string(),
        code: std::process::ExitCode::FAILURE,
    })
}

/// THE writer of the per-part export: every file `datum export` produces is written
/// here and nowhere else.
///
/// 1. The shared PRE-WRITE GATE ([`crate::pre_write_gate`]) — the single place the D13
///    joint proofs will refuse a design — runs before anything touches the disk.
/// 2. `dir` is created if missing (`E0508` if it cannot be).
/// 3. Every part's STEP, then STL, then every mechanism assembly's global STEP
///    ([`PlannedAssembly`]) is written into a fresh, uniquely named staging directory
///    inside `dir` (`tempfile`; same file system), under its FINAL file name — so the STEP
///    header / product name is exactly what `build -o <stem>.step` writes.
/// 4. [`commit_staged`] moves them ALL into place in one transaction: every target is
///    preflighted first (absent or a plain file), a file it replaces is first moved aside
///    into the staging directory, and on any failure everything is rolled back.
///
/// A failure is `E0510`, exit 1 (an assembly STEP that cannot be written carries its own
/// diagnostics): nothing from this export is kept, the user's previous files in `dir` are
/// left (or put back) exactly as they were, and a `dir` this call created is removed again
/// when left empty.
#[cfg(feature = "occt")]
fn write_part_files(
    backend: &mut impl datum_core::geom::GeometryBackend,
    design: &Design,
    roots: &[ShapeId],
    source: &datum_core::diag::SourceMap,
    (lowered, assemblies): (
        &[(&PlannedPart, datum_core::geom::Handle)],
        &[PlannedAssembly],
    ),
    dir: &Path,
    deflection: f64,
) -> Result<(Vec<WrittenPart>, Vec<WrittenAssembly>), ExportError> {
    // D13 — nothing may be written before the gate admits the design.
    let t0 = std::time::Instant::now();
    let gate = crate::pre_write_gate(design, roots, source);
    export_profile("pre-write gate (joint proofs + insertion)", t0);
    gate.map_err(|code| ExportError {
        diags: Vec::new(),
        message: "error: the design was refused before writing — nothing was written".into(),
        code,
    })?;
    let created = !dir.exists();
    std::fs::create_dir_all(dir).map_err(|e| ExportError {
        diags: Vec::new(),
        message: format!(
            "[E0508] Error: cannot create the export directory `{}`: {e}",
            dir.display()
        ),
        code: std::process::ExitCode::from(2),
    })?;
    let stage_error = |e: StageError| ExportError {
        diags: e.diags,
        message: format!("[{}] Error: {}", e.code, e.why),
        code: std::process::ExitCode::FAILURE,
    };
    let result =
        stage_and_commit(backend, design, (lowered, assemblies), dir, deflection).map_err(stage_error);
    if result.is_err() && created {
        // Only succeeds when the directory is empty again — never removes user files.
        let _ = std::fs::remove_dir(dir);
    }
    result
}

/// Why staging / committing the export failed: the E0510 reason, plus the diagnostics of an
/// assembly STEP that could not be written (empty otherwise).
#[cfg(feature = "occt")]
struct StageError {
    code: &'static str,
    why: String,
    diags: Vec<datum_core::Diagnostic>,
}

#[cfg(feature = "occt")]
impl From<String> for StageError {
    fn from(why: String) -> Self {
        StageError {
            code: "E0510",
            why,
            diags: Vec::new(),
        }
    }
}

/// Stage every file — each part's STEP + STL, then each mechanism assembly's global STEP —
/// in a fresh staging directory, then [`commit_staged`] them all at once. `Err` carries the
/// E0510 reason. The staging directory is removed on return (the `TempDir` drop), unless a
/// rollback could not put a user's file back — then it is kept and named.
#[cfg(feature = "occt")]
fn stage_and_commit(
    backend: &mut impl datum_core::geom::GeometryBackend,
    design: &Design,
    (lowered, assemblies): (
        &[(&PlannedPart, datum_core::geom::Handle)],
        &[PlannedAssembly],
    ),
    dir: &Path,
    deflection: f64,
) -> Result<(Vec<WrittenPart>, Vec<WrittenAssembly>), StageError> {
    let staging = Staging::new(dir)?;
    let new_dir = staging.new_dir.clone();
    let untouched = || format!("nothing was written to `{}`", dir.display());
    // ALL STEPs first, from the still-unmeshed solids (meshing for an STL adds a
    // triangulation to the shape in place, and two parts may share kernel geometry).
    for (part, handle) in lowered {
        let (step, _) = part_paths(&new_dir, &part.stem);
        let t0 = std::time::Instant::now();
        // A union deliverable (an assembled layout) is written as a named, grouped STEP:
        // one sub-assembly per nested union, one named component per member.
        let written = match datum_core::step_names::named_tree(design, part.shape, &part.stem) {
            Some(tree) => backend.write_step_named(*handle, &tree, &step),
            None => backend.write_step(*handle, &step),
        };
        export_profile(&format!("STEP `{}`", part.name), t0);
        written.map_err(|e| {
            format!(
                "could not write the STEP of part `{}`: {} — {}",
                part.name,
                e.message,
                untouched()
            )
        })?;
    }
    let mut parts = Vec::with_capacity(lowered.len());
    for (part, handle) in lowered {
        let (_, stl) = part_paths(&new_dir, &part.stem);
        // The STL is the PRINT file: turned into the part's print orientation.
        let rotation = datum_core::process::print_rotation(part.print_up);
        let mesh = match rotation {
            Some((axis, angle)) => backend
                .rotate(*handle, axis[0], axis[1], axis[2], angle)
                .map_err(|e| {
                    format!(
                        "could not turn part `{}` into its print orientation: {} — {}",
                        part.name,
                        e.message,
                        untouched()
                    )
                })?,
            None => *handle,
        };
        let cut = if let Some(kerf) = part.laser_kerf_mm {
            let profile = backend.laser_profile(mesh, kerf).map_err(|e| StageError {
                code: "E0512",
                why: format!("invalid laser plate `{}`", part.name),
                diags: vec![e
                    .with_code("E0512")
                    .into_diagnostic(design.shapes[part.shape.0].span)],
            })?;
            let svg = format!("{}.svg", part.stem);
            let dxf = format!("{}.dxf", part.stem);
            for (file, content) in [(&svg, profile.svg()), (&dxf, profile.dxf())] {
                std::fs::write(new_dir.join(file), content)
                    .map_err(|e| format!("could not stage `{file}`: {e}"))?;
            }
            Some((dir.join(svg), dir.join(dxf), profile.thickness_mm))
        } else {
            None
        };
        let t0 = std::time::Instant::now();
        let triangles = backend.write_stl(mesh, &stl, deflection);
        export_profile(&format!("STL `{}`", part.name), t0);
        let triangles = triangles.map_err(|e| {
            format!(
                "could not write the STL of part `{}`: {} — {}",
                part.name,
                e.message,
                untouched()
            )
        })?;
        let (step, stl) = part_paths(dir, &part.stem);
        parts.push(WrittenPart {
            name: part.name.clone(),
            deliverable: part.deliverable.clone(),
            step,
            stl,
            triangles,
            cut,
            print_up: rotation.map(|_| part.print_up),
            count: part.count,
            member: part.member.clone(),
        });
    }
    // Each mechanism assembly's global STEP: its own fresh backend (as before), the design
    // scoped to the deliverable, staged under its planned stem like a part's STEP.
    let mut written_assemblies = Vec::with_capacity(assemblies.len());
    for a in assemblies {
        let staged = new_dir.join(format!("{}.step", a.stem));
        let scoped = design.scoped_to(a.root);
        let graph = build_graph_for(&scoped, a.root);
        let t0 = std::time::Instant::now();
        let written = crate::named_assembly_step(&scoped, &graph, &a.name, &staged);
        export_profile(&format!("assembly STEP `{}`", a.name), t0);
        let members = written.map_err(|diags| StageError {
            code: "E0510",
            why: format!(
                "could not write the assembled STEP of `{}` — {}",
                a.name,
                untouched()
            ),
            diags,
        })?;
        written_assemblies.push(WrittenAssembly {
            name: a.name.clone(),
            step: dir.join(format!("{}.step", a.stem)),
            members,
        });
    }
    let targets: Vec<PathBuf> = parts
        .iter()
        .flat_map(|p| [p.step.clone(), p.stl.clone()])
        .chain(
            parts
                .iter()
                .filter_map(|p| p.cut.as_ref())
                .flat_map(|(svg, dxf, _)| [svg.clone(), dxf.clone()]),
        )
        .chain(written_assemblies.iter().map(|a| a.step.clone()))
        .collect();
    staging.commit(&targets)?;
    Ok((parts, written_assemblies))
}

/// A fresh, uniquely named staging directory inside an export directory (same file system):
/// files are written under their FINAL names into `new_dir`, then [`Staging::commit`] moves
/// them all into place at once ([`commit_staged`]). Removed on drop, unless a rollback could
/// not put a user's file back — then it is kept and named.
pub(crate) struct Staging {
    dir: PathBuf,
    staging: tempfile::TempDir,
    /// Where the files are staged.
    pub(crate) new_dir: PathBuf,
    old_dir: PathBuf,
}

impl Staging {
    /// A staging directory in `dir` (which must exist). `Err`: the E0510 reason.
    pub(crate) fn new(dir: &Path) -> Result<Staging, String> {
        let staging = tempfile::Builder::new()
            .prefix(".datum-export-")
            .tempdir_in(dir)
            .map_err(|e| {
                format!(
                    "could not create a staging directory in `{}`: {e}",
                    dir.display()
                )
            })?;
        let new_dir = staging.path().join("new");
        let old_dir = staging.path().join("old");
        for d in [&new_dir, &old_dir] {
            std::fs::create_dir(d)
                .map_err(|e| format!("could not create `{}`: {e}", d.display()))?;
        }
        Ok(Staging {
            dir: dir.to_path_buf(),
            staging,
            new_dir,
            old_dir,
        })
    }

    /// Move every staged file onto its target in `dir` (one per target, by file name) in one
    /// transaction. `Err`: the E0510 reason (nothing from the export kept; the previous files
    /// unchanged or, should a restore fail, kept in the staging directory, which is named).
    pub(crate) fn commit(self, targets: &[PathBuf]) -> Result<(), String> {
        self.commit_removing(targets, &[])
    }

    /// [`Self::commit`] that also REMOVES the files `removed` (stale files of an earlier
    /// export the new set does not contain) in the same transaction: a failure puts them
    /// back with the replaced ones.
    pub(crate) fn commit_removing(
        self,
        targets: &[PathBuf],
        removed: &[PathBuf],
    ) -> Result<(), String> {
        let untouched = || format!("nothing was written to `{}`", self.dir.display());
        match commit_staged(&self.new_dir, &self.old_dir, targets, removed) {
            Ok(()) => Ok(()),
            Err(CommitError::Refused(why)) => Err(format!("{why} — {}", untouched())),
            Err(CommitError::RolledBack(why)) => Err(format!(
                "{why} — rolled back: nothing from this export was kept and the previous files \
                 in `{}` are unchanged",
                self.dir.display()
            )),
            Err(CommitError::RestoreFailed(why)) => {
                // Keep the staging directory: it holds the user's original files.
                let kept = self.staging.keep();
                Err(format!(
                    "{why} — and some of the previous files could not be put back; they are \
                     kept in `{}`",
                    kept.join("old").display()
                ))
            }
        }
    }
}

/// Write `files` (`(file name, contents)`) into the export directory `dir` with the same
/// discipline as the per-part export: `dir` created if missing (`E0508`, exit 2, if it cannot
/// be), every file staged, then all moved into place at once ([`Staging`]) — and every file
/// of `dir` that `stale` picks (by file name) and `files` does not contain REMOVED in the same
/// transaction (an earlier export's files this one no longer writes); a failure is `E0510`
/// (exit 1) — nothing from this export is kept, the previous files in `dir` are left as they
/// were and a `dir` this call created is removed again when left empty. Returns the written
/// paths, in order, and the removed ones. The caller runs the pre-write gate first.
pub(crate) fn write_files(
    dir: &Path,
    files: &[(String, &[u8])],
    stale: &dyn Fn(&str) -> bool,
) -> Result<(Vec<PathBuf>, Vec<PathBuf>), ExportError> {
    let created = !dir.exists();
    std::fs::create_dir_all(dir).map_err(|e| ExportError {
        diags: Vec::new(),
        message: format!(
            "[E0508] Error: cannot create the export directory `{}`: {e}",
            dir.display()
        ),
        code: std::process::ExitCode::from(2),
    })?;
    let staged = || -> Result<(Vec<PathBuf>, Vec<PathBuf>), String> {
        let staging = Staging::new(dir)?;
        for (name, contents) in files {
            let p = staging.new_dir.join(name);
            std::fs::write(&p, contents).map_err(|e| {
                format!(
                    "could not write `{name}`: {e} — nothing was written to `{}`",
                    dir.display()
                )
            })?;
        }
        let targets: Vec<PathBuf> = files.iter().map(|(n, _)| dir.join(n)).collect();
        let entries = std::fs::read_dir(dir)
            .map_err(|e| format!("could not list `{}`: {e}", dir.display()))?;
        let mut removed: Vec<PathBuf> = Vec::new();
        for entry in entries {
            let entry = entry.map_err(|e| format!("could not list `{}`: {e}", dir.display()))?;
            let name = entry.file_name();
            let Some(name) = name.to_str() else { continue };
            if !files.iter().any(|(n, _)| n == name) && stale(name) {
                removed.push(entry.path());
            }
        }
        removed.sort();
        staging.commit_removing(&targets, &removed)?;
        Ok((targets, removed))
    };
    let result = staged().map_err(|why| ExportError {
        diags: Vec::new(),
        message: format!("[E0510] Error: {why}"),
        code: std::process::ExitCode::FAILURE,
    });
    if result.is_err() && created {
        // Only succeeds when the directory is empty again — never removes user files.
        let _ = std::fs::remove_dir(dir);
    }
    result
}

/// Why [`commit_staged`] did not complete.
#[derive(Debug, PartialEq)]
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
enum CommitError {
    /// The preflight refused a target: nothing was touched.
    Refused(String),
    /// A move failed and everything was rolled back.
    RolledBack(String),
    /// A move failed AND a replaced file could not be put back (it stays in `old_dir`).
    RestoreFailed(String),
}

/// Move the staged files (`new_dir/<name>`, one per target) onto their `targets`, and
/// remove the files `removed` (none of them a target).
///
/// Preflight first: every target must be absent or a plain file / symlink, every removed
/// path a plain file / symlink — anything else (a directory in the way) refuses BEFORE
/// anything is touched. Then every existing target and every removed file is moved aside
/// into `old_dir`, and the staged files are renamed into place. If any move fails, the
/// files already placed are removed and every moved-aside file is renamed back, so the
/// user's previous files are never lost.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn commit_staged(
    new_dir: &Path,
    old_dir: &Path,
    targets: &[PathBuf],
    removed: &[PathBuf],
) -> Result<(), CommitError> {
    for gone in removed {
        match std::fs::symlink_metadata(gone) {
            Ok(m) if m.is_file() || m.file_type().is_symlink() => {}
            _ => {
                return Err(CommitError::Refused(format!(
                    "`{}` (a file of an earlier export) is not a plain file",
                    gone.display()
                )))
            }
        }
    }
    for target in targets {
        match std::fs::symlink_metadata(target) {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Ok(m) if m.is_file() || m.file_type().is_symlink() => {}
            Ok(_) => {
                return Err(CommitError::Refused(format!(
                    "`{}` exists and is not a plain file",
                    target.display()
                )))
            }
            Err(e) => {
                return Err(CommitError::Refused(format!(
                    "cannot inspect `{}`: {e}",
                    target.display()
                )))
            }
        }
    }
    let name_of = |t: &Path| t.file_name().map(PathBuf::from).unwrap_or_default();
    let mut aside: Vec<(PathBuf, PathBuf)> = Vec::new();
    let mut placed: Vec<PathBuf> = Vec::new();
    let mut failure: Option<String> = None;
    for target in targets.iter().chain(removed) {
        if std::fs::symlink_metadata(target).is_ok() {
            let backup = old_dir.join(name_of(target));
            if let Err(e) = std::fs::rename(target, &backup) {
                failure = Some(format!("could not move `{}` aside: {e}", target.display()));
                break;
            }
            aside.push((target.clone(), backup));
        }
    }
    if failure.is_none() {
        for target in targets {
            if let Err(e) = std::fs::rename(new_dir.join(name_of(target)), target) {
                failure = Some(format!(
                    "could not move `{}` into place: {e}",
                    target.display()
                ));
                break;
            }
            placed.push(target.clone());
        }
    }
    let Some(why) = failure else {
        return Ok(());
    };
    for path in &placed {
        let _ = std::fs::remove_file(path);
    }
    let mut restored = true;
    for (target, backup) in &aside {
        if std::fs::rename(backup, target).is_err() {
            restored = false;
        }
    }
    Err(if restored {
        CommitError::RolledBack(why)
    } else {
        CommitError::RestoreFailed(why)
    })
}

#[cfg(test)]
mod tests {

    // Value: protects=one named assembly emitted in several poses gets readable file names
    // (`<name>_fuehrung` / `<name>_freigabe`), not `<name>` / `<name>-2`; fails_when=the suffix
    // keeps the shared prefix or is empty; why_new=the Verschalung's two pose STEPs.
    #[test]
    fn a_pose_suffix_is_the_part_of_the_emit_name_the_others_do_not_share() {
        let group = ["verschalung_komplett_fuehrung", "verschalung_komplett_freigabe"];
        assert_eq!(super::distinct_suffix(group[0], &group), "fuehrung");
        assert_eq!(super::distinct_suffix(group[1], &group), "freigabe");
        // nothing distinct left (one name a prefix of the other) → the whole emit name
        let nested = ["pose", "pose_lifted"];
        assert_eq!(super::distinct_suffix(nested[0], &nested), "pose");
        assert_eq!(super::distinct_suffix(nested[1], &nested), "lifted");
        let three = ["a_x_1", "a_y_1", "a_x_2"];
        assert_eq!(super::distinct_suffix(three[0], &three), "x_1");
    }
    use super::*;

    // The stem rules' own tests live with them (`datum_core::part_plan`).

    fn plan_of(src: &str) -> PartPlan {
        let r = datum_core::pipeline::compile(src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        plan_parts(r.design.as_ref().expect("ir"), &r.emits)
    }

    #[test]
    fn an_assembly_contributes_its_flattened_leaf_members() {
        let plan = plan_of(
            r#"
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(40.0mm, 6.0mm, axis);
            }
            fn inner() -> Part {
                let a = plate();
                let b = plate();
                return assembly(a, b);
            }
            fn outer() -> Part {
                let br = inner();
                let lid = plate();
                return assembly(br, lid);
            }
            fn main() { emit outer(); }
        "#,
        );
        let got: Vec<(&str, &str, &str)> = plan
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.deliverable.as_str(), p.stem.as_str()))
            .collect();
        assert_eq!(
            got,
            [
                ("br/a", "outer", "br_a"),
                ("br/b", "outer", "br_b"),
                ("lid", "outer", "lid")
            ]
        );
        assert!(plan.purchased.is_empty());
    }

    #[test]
    fn single_parts_are_named_by_their_deliverable_and_purchased_ones_are_skipped() {
        let plan = plan_of(
            r#"
            fn main() {
                let axis: Axis = datum_z();
                let housing = cylinder(40.0mm, 20.0mm, axis);
                emit housing;
                emit cap_screw(M8, 40);
            }
        "#,
        );
        assert_eq!(plan.parts.len(), 1);
        assert_eq!(plan.parts[0].name, "housing");
        assert_eq!(plan.parts[0].stem, "housing");
        assert_eq!(plan.purchased.len(), 1);
    }

    #[test]
    fn unnamed_members_are_named_exactly_like_the_assembled_step() {
        // An unbound member's fallback is the assembled STEP's `part-<i>` (one shared
        // naming function), not an export-only variant.
        let src = r#"
            fn main() {
                let axis: Axis = datum_z();
                emit union(cylinder(10.0mm, 5.0mm, axis), cylinder(12.0mm, 5.0mm, axis));
            }
        "#;
        let plan = plan_of(src);
        let names: Vec<&str> = plan.parts.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["part-0", "part-1"]);
        let r = datum_core::pipeline::compile(src);
        let d = r.design.expect("ir");
        let step_names =
            datum_core::assembly::member_display_names(&d, &datum_core::assembly::build_graph(&d));
        assert_eq!(names, step_names);
    }

    #[test]
    fn a_custom_panel_nut_solid_is_a_part_and_a_shared_one_is_exported_once() {
        // `panel_mount(hole, part, nut)` with a custom nut SOLID: the nut is fabricated, so
        // it is a part (`<part> nut`, as in the assembled STEP); two mounts sharing ONE nut
        // shape export it once, counted twice. A norm `hex_nut(M8)` is purchased and is not
        // a part.
        let plan = plan_of(
            r#"
            struct Panel { d: Length, t: Length }
            fn stud() -> Solid {
                let z: Axis = datum_z();
                let s = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(8.0mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
                provide(s.flange, Panel { d: 8.4mm, t: 2.0mm }, cylinder(14.0mm, 1.5mm, z));
                return s;
            }
            fn rig() -> Part {
                let z: Axis = datum_z();
                let one = cut(box(80.0mm, 40.0mm, 2.0mm), move(cylinder(8.4mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
                let plate = cut(one, move(cylinder(8.4mm, 4.0mm, z), 60.0mm, 20.0mm, -1.0mm));
                provide(plate.hole, Panel { d: 8.4mm, t: 2.0mm }, move(cylinder(8.4mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
                provide(plate.hole2, Panel { d: 8.4mm, t: 2.0mm }, move(cylinder(8.4mm, 1.0mm, z), 60.0mm, 20.0mm, 2.0mm));
                let left = stud();
                let right = stud();
                let nut = cylinder(14.0mm, 5.0mm, z);
                panel_mount(plate.hole, left.flange, nut);
                panel_mount(plate.hole2, right.flange, nut);
                return assembly(plate, left, right);
            }
            fn main() { emit rig(); }
        "#,
        );
        let names: Vec<&str> = plan.parts.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["plate", "left", "right", "left nut"]);
        let stems: Vec<&str> = plan.parts.iter().map(|p| p.stem.as_str()).collect();
        assert_eq!(stems, ["plate", "left", "right", "left_nut"]);
        let shapes: BTreeSet<ShapeId> = plan.parts.iter().map(|p| p.shape).collect();
        assert_eq!(shapes.len(), plan.parts.len(), "no shape exported twice");
        // One file, but the assembled STEP places that nut under BOTH mounts: two to print.
        let counts: Vec<usize> = plan.parts.iter().map(|p| p.count).collect();
        assert_eq!(counts, [1, 1, 1, 2], "{plan:#?}");
    }

    // Value: protects=a custom nut SOLID shared by two `panel_mount`s of a mechanism is counted
    // once per mount — the assembled STEP places it under each — digested or not, while a
    // second pose of the machine still adds nothing; fails_when=the planner skips a shape it
    // already holds before counting it (`left nut` × 1 for two physical nuts); why_new=the
    // mechanism nut test gave every mount its own nut shape; seam=none; no_claim=the files
    // written (cli_export covers writing).
    #[test]
    fn a_mechanism_counts_a_nut_shared_by_two_mounts_twice() {
        let src = |nut: &str| {
            format!(
                r#"
            struct Panel {{ d: Length, t: Length }}
            struct S {{ d: Length }}
            fn stud() -> Solid {{
                let z: Axis = datum_z();
                let s = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(8.0mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
                provide(s.flange, Panel {{ d: 8.4mm, t: 2.0mm }}, cylinder(14.0mm, 1.5mm, z));
                return s;
            }}
            fn rig() -> Part {{
                let z: Axis = datum_z();
                let one = cut(box(80.0mm, 40.0mm, 2.0mm), move(cylinder(8.4mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
                let plate = cut(one, move(cylinder(8.4mm, 4.0mm, z), 60.0mm, 20.0mm, -1.0mm));
                provide(plate.hole, Panel {{ d: 8.4mm, t: 2.0mm }}, move(cylinder(8.4mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
                provide(plate.hole2, Panel {{ d: 8.4mm, t: 2.0mm }}, move(cylinder(8.4mm, 1.0mm, z), 60.0mm, 20.0mm, 2.0mm));
                let left = stud();
                let right = stud();
                let nut = {nut};
                panel_mount(plate.hole, left.flange, nut);
                panel_mount(plate.hole2, right.flange, nut);
                let table = box(100.0mm, 100.0mm, 5.0mm);
                rest(provide(table.top, S {{ d: 1mm }}, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(plate.foot, S {{ d: 1mm }}, cylinder(1mm, 0.2mm, z)));
                return assembly(table, plate, left, right);
            }}
            fn main() {{
                process fdm;
                let a = rig();
                let b = rig();
                emit a;
                emit b;
            }}
        "#
            )
        };
        // A digested nut, then one without a digest (`cut_opt`): each its own print file.
        let digested = plan_of(&src("cylinder(14.0mm, 5.0mm, z)"));
        let got: Vec<(&str, &str, usize)> = digested
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.deliverable.as_str(), p.count))
            .collect();
        assert_eq!(
            got,
            [
                ("table", "a", 1),
                ("plate", "a", 1),
                ("left", "a", 2),
                ("left nut", "a", 2)
            ],
            "{digested:#?}"
        );
        let undigested = plan_of(&src(
            "cut_opt(cylinder(14.0mm, 5.0mm, z), cylinder(8.0mm, 5.0mm, z))",
        ));
        let got: Vec<(&str, &str, usize)> = undigested
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.deliverable.as_str(), p.count))
            .collect();
        assert_eq!(
            got,
            [
                ("table", "a", 1),
                ("plate", "a", 1),
                ("left", "a", 2),
                ("left nut", "a", 2),
                ("left nut", "b", 2)
            ],
            "{undigested:#?}"
        );
    }

    // Value: protects=a standalone `reference(…)` deliverable of a mechanism design is not a
    // print file, like a reference member of its assembly; fails_when=the single-part branch
    // plans the emitted root before asking `is_reference` (the fixture gets a STEP and a
    // printable STL); why_new=only reference MEMBERS were tested; seam=none; no_claim=a
    // reference emitted by a design that is no mechanism (no reference filter there).
    #[test]
    fn a_mechanism_never_prints_a_standalone_reference_deliverable() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            fn main() {{
                process fdm;
                let fixture = reference(box(50.0mm, 50.0mm, 10.0mm));
                emit rig();
                emit fixture;
            }}",
            machine("rig", "let p1 = box(20.0mm, 10.0mm, 4.0mm);", "p1")
        );
        let plan = plan_of(&src);
        let got: Vec<(&str, &str)> = plan
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.deliverable.as_str()))
            .collect();
        assert_eq!(
            got,
            [("table", "rig"), ("plate", "rig"), ("p1", "rig")],
            "{plan:#?}"
        );
    }

    // Value: protects=a mechanism assembly's identical custom panel nuts are ONE counted print
    // file and a second pose of the machine adds none, exactly like its parts;
    // fails_when=mechanism nuts are deduplicated by ShapeId only (`left nut`, `right nut`, then
    // the second pose's again as `left_nut-2` …, each × 1); why_new=no test planned nuts of a
    // mechanism assembly; seam=none; no_claim=the files written (cli_export covers writing).
    #[test]
    fn a_mechanism_groups_its_identical_panel_nuts_like_its_parts() {
        let plan = plan_of(
            r#"
            struct Panel { d: Length, t: Length }
            struct S { d: Length }
            fn stud() -> Solid {
                let z: Axis = datum_z();
                let s = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(8.0mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
                provide(s.flange, Panel { d: 8.4mm, t: 2.0mm }, cylinder(14.0mm, 1.5mm, z));
                return s;
            }
            fn rig() -> Part {
                let z: Axis = datum_z();
                let one = cut(box(80.0mm, 40.0mm, 2.0mm), move(cylinder(8.4mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
                let plate = cut(one, move(cylinder(8.4mm, 4.0mm, z), 60.0mm, 20.0mm, -1.0mm));
                provide(plate.hole, Panel { d: 8.4mm, t: 2.0mm }, move(cylinder(8.4mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
                provide(plate.hole2, Panel { d: 8.4mm, t: 2.0mm }, move(cylinder(8.4mm, 1.0mm, z), 60.0mm, 20.0mm, 2.0mm));
                let left = stud();
                let right = stud();
                panel_mount(plate.hole, left.flange, cylinder(14.0mm, 5.0mm, z));
                panel_mount(plate.hole2, right.flange, cylinder(14.0mm, 5.0mm, z));
                let table = box(100.0mm, 100.0mm, 5.0mm);
                rest(provide(table.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(plate.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
                return assembly(table, plate, left, right);
            }
            fn main() {
                process fdm;
                let a = rig();
                let b = rig();
                emit a;
                emit b;
            }
        "#,
        );
        let got: Vec<(&str, &str, usize)> = plan
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.stem.as_str(), p.count))
            .collect();
        assert_eq!(
            got,
            [
                ("table", "table", 1),
                ("plate", "plate", 1),
                ("left", "left", 2),
                ("left nut", "left_nut", 2)
            ],
            "{plan:#?}"
        );
        assert!(plan.parts.iter().all(|p| p.deliverable == "a"), "{plan:#?}");
    }

    // Value: protects=two mechanism parts of identical modeling geometry but different resolved
    // `print_up` are two print files, each in its own orientation and counted apart (also
    // across a second pose of the machine); fails_when=the grouping key is the geometry digest
    // alone (one `left` × 2 in `left`'s orientation, the flipped `right` lost); why_new=no test
    // planned identical mechanism parts printed differently; seam=none; no_claim=the STL bytes
    // written (cli_export covers the print rotation).
    #[test]
    fn a_mechanism_groups_identical_parts_only_when_they_print_the_same_way() {
        let plan = plan_of(
            r#"
            struct S { d: Length }
            fn rig() -> Part {
                let z: Axis = datum_z();
                let table = box(100.0mm, 100.0mm, 5.0mm);
                let left = box(20.0mm, 10.0mm, 4.0mm);
                let mid = box(20.0mm, 10.0mm, 4.0mm);
                let right = box(20.0mm, 10.0mm, 4.0mm);
                right.print_up = (0, 0, -1);
                rest(provide(table.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(left.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
                rest(provide(table.top2, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 40.0mm, 30.0mm, 5.0mm)), provide(mid.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
                rest(provide(table.top3, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 70.0mm, 30.0mm, 5.0mm)), provide(right.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
                return assembly(table, left, mid, right);
            }
            fn main() {
                process fdm;
                let a = rig();
                let b = rig();
                emit a;
                emit b;
            }
        "#,
        );
        let got: Vec<(&str, &str, usize, [f64; 3])> = plan
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.stem.as_str(), p.count, p.print_up))
            .collect();
        assert_eq!(
            got,
            [
                ("table", "table", 1, [0.0, 0.0, 1.0]),
                ("left", "left", 2, [0.0, 0.0, 1.0]),
                ("right", "right", 1, [0.0, 0.0, -1.0])
            ],
            "{plan:#?}"
        );
        assert!(plan.parts.iter().all(|p| p.deliverable == "a"), "{plan:#?}");
    }

    /// A mechanism `NAME()`: a table, a `rest`ed plate and the boxes `PARTS` (statements
    /// binding `p1`, `p2`, …) — every box the same 20 × 10 × 4.
    fn machine(name: &str, parts: &str, members: &str) -> String {
        format!(
            "fn {name}() -> Part {{
                let z: Axis = datum_z();
                let table = box(100.0mm, 100.0mm, 5.0mm);
                let plate = box(30.0mm, 30.0mm, 3.0mm);
                rest(provide(table.top, S {{ d: 1mm }}, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(plate.foot, S {{ d: 1mm }}, cylinder(1mm, 0.2mm, z)));
                {parts}
                return assembly(table, plate, {members});
            }}"
        )
    }

    // Value: protects=identical mechanism geometry made of another MATERIAL (or process) is
    // another print file, counted apart; fails_when=the grouping key ignores the resolved
    // manufacturing beyond `print_up` (one `p1` × 2 in PLA, the PETG copy lost);
    // why_new=the print_up test does not cover material / process; seam=none; no_claim=FDM
    // setting overrides (the whole resolved manufacturing is the key).
    #[test]
    fn a_mechanism_groups_identical_parts_only_when_made_of_the_same_material() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            fn main() {{ process fdm; emit rig(); }}",
            machine(
                "rig",
                "let p1 = box(20.0mm, 10.0mm, 4.0mm);
                 p1.material = pla;
                 let p2 = box(20.0mm, 10.0mm, 4.0mm);
                 p2.material = pla;
                 let p3 = box(20.0mm, 10.0mm, 4.0mm);
                 p3.material = petg;",
                "p1, p2, p3"
            )
        );
        let plan = plan_of(&src);
        let got: Vec<(&str, usize)> = plan
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.count))
            .collect();
        assert_eq!(
            got,
            [("table", 1), ("plate", 1), ("p1", 2), ("p3", 1)],
            "{plan:#?}"
        );
    }

    #[test]
    fn identical_plates_share_a_cut_file_only_with_the_same_resolved_kerf() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            fn main() {{ process laser_cut {{ kerf: 0.18mm }}; emit rig(); }}",
            machine(
                "rig",
                "let first = box(20mm, 10mm, 4mm);
                 let same = box(20mm, 10mm, 4mm);
                 same.process = laser_cut { kerf: 0.18mm };
                 let other = box(20mm, 10mm, 4mm);
                 other.process = laser_cut { kerf: 0.25mm };",
                "first, same, other"
            )
        );
        let plan = plan_of(&src);
        let plates: Vec<_> = plan.parts.iter()
            .filter(|p| p.name == "first" || p.name == "other")
            .map(|p| (p.name.as_str(), p.count, p.laser_kerf_mm))
            .collect();
        assert_eq!(plates, [("first", 2, Some(0.18)), ("other", 1, Some(0.25))]);
    }

    // Value: protects=a SECOND, DIFFERENT machine emitted from the same file is counted (its
    // parts shared with the first are its own files), while the same machine in another pose
    // adds nothing; fails_when=a later emit skips every part whose digest an earlier emit
    // planned (machine `b`'s boxes vanish from the export); why_new=every multi-emit test was
    // one machine in two poses; seam=none; no_claim=merging the counts of two machines into
    // one file.
    #[test]
    fn a_second_different_machine_is_counted_and_a_second_pose_is_not() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            {}
            fn main() {{
                process fdm;
                let x = a();
                let y = a();
                let z = b();
                emit x;
                emit y;
                emit z;
            }}",
            machine("a", "let p1 = box(20.0mm, 10.0mm, 4.0mm);", "p1"),
            machine(
                "b",
                "let p1 = box(20.0mm, 10.0mm, 4.0mm);
                 let p2 = box(20.0mm, 10.0mm, 4.0mm);
                 let p3 = box(20.0mm, 10.0mm, 4.0mm);",
                "p1, p2, p3"
            )
        );
        let plan = plan_of(&src);
        let got: Vec<(&str, &str, &str, usize)> = plan
            .parts
            .iter()
            .map(|p| {
                (
                    p.name.as_str(),
                    p.deliverable.as_str(),
                    p.stem.as_str(),
                    p.count,
                )
            })
            .collect();
        assert_eq!(
            got,
            [
                ("table", "x", "table", 1),
                ("plate", "x", "plate", 1),
                ("p1", "x", "p1", 1),
                ("table", "z", "table-2", 1),
                ("plate", "z", "plate-2", 1),
                ("p1", "z", "p1-2", 3)
            ],
            "{plan:#?}"
        );
    }

    // Value: protects=a second pose of the same machine holding a print WITHOUT a digest
    // (`cut_opt`) adds only that print again, not the whole machine; fails_when=a machine is
    // the same pose only when every print has a digest (table, plate and the boxes doubled
    // as `-2` files, each with its own count); why_new=every pose test had digested prints
    // only; seam=none; no_claim=counting the undigested print once (it cannot be proven the
    // same part).
    #[test]
    fn a_second_pose_with_an_undigested_print_doubles_only_that_print() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            fn main() {{
                process fdm;
                let x = a();
                let y = a();
                emit x;
                emit y;
            }}",
            machine(
                "a",
                "let p1 = box(20.0mm, 10.0mm, 4.0mm);
                 let p2 = box(20.0mm, 10.0mm, 4.0mm);
                 let q = cut_opt(box(20.0mm, 10.0mm, 4.0mm), move(cylinder(1mm, 10.0mm, z), 5.0mm, 5.0mm, -1.0mm));",
                "p1, p2, q"
            )
        );
        let plan = plan_of(&src);
        let got: Vec<(&str, &str, &str, usize)> = plan
            .parts
            .iter()
            .map(|p| {
                (
                    p.name.as_str(),
                    p.deliverable.as_str(),
                    p.stem.as_str(),
                    p.count,
                )
            })
            .collect();
        assert_eq!(
            got,
            [
                ("table", "x", "table", 1),
                ("plate", "x", "plate", 1),
                ("p1", "x", "p1", 2),
                ("q", "x", "q", 1),
                ("q", "y", "q-2", 1)
            ],
            "{plan:#?}"
        );
    }

    /// A scratch directory holding `files` (name, content); `dirs` are sub-directories.
    fn scratch(files: &[(&str, &str)], dirs: &[&str]) -> tempfile::TempDir {
        let t = tempfile::tempdir().expect("tempdir");
        for (name, body) in files {
            std::fs::write(t.path().join(name), body).expect("write");
        }
        for d in dirs {
            std::fs::create_dir_all(t.path().join(d)).expect("mkdir");
        }
        t
    }

    fn read(p: &Path) -> String {
        std::fs::read_to_string(p).unwrap_or_else(|e| format!("<{e}>"))
    }

    #[test]
    fn commit_replaces_existing_files_and_places_new_ones() {
        let dir = scratch(&[("a.step", "OLD")], &[]);
        let stage = scratch(&[("a.step", "NEW-A"), ("b.stl", "NEW-B")], &["old"]);
        let targets = [dir.path().join("a.step"), dir.path().join("b.stl")];
        assert_eq!(
            commit_staged(stage.path(), &stage.path().join("old"), &targets, &[]),
            Ok(())
        );
        assert_eq!(read(&targets[0]), "NEW-A");
        assert_eq!(read(&targets[1]), "NEW-B");
    }

    #[test]
    fn removed_files_go_with_the_commit_and_come_back_on_a_rollback() {
        let dir = scratch(&[("a.ts", "OLD-A"), ("a.data-02.ts", "STALE")], &[]);
        let stage = scratch(&[("a.ts", "NEW-A")], &["old"]);
        let targets = [dir.path().join("a.ts")];
        let removed = [dir.path().join("a.data-02.ts")];
        assert_eq!(
            commit_staged(stage.path(), &stage.path().join("old"), &targets, &removed),
            Ok(())
        );
        assert_eq!(read(&targets[0]), "NEW-A");
        assert!(!removed[0].exists());
        // A failed move puts the removed file back with the replaced one.
        let dir = scratch(&[("a.ts", "OLD-A"), ("a.data-02.ts", "STALE")], &[]);
        let stage = scratch(&[("a.ts", "NEW-A")], &["old"]);
        let targets = [dir.path().join("a.ts"), dir.path().join("b.ts")];
        let removed = [dir.path().join("a.data-02.ts")];
        let r = commit_staged(stage.path(), &stage.path().join("old"), &targets, &removed);
        assert!(matches!(r, Err(CommitError::RolledBack(_))), "{r:?}");
        assert_eq!(read(&targets[0]), "OLD-A");
        assert_eq!(read(&removed[0]), "STALE");
    }

    #[test]
    fn a_directory_in_the_way_is_refused_before_anything_is_touched() {
        // The review repro: earlier-run files + a DIRECTORY named like a target.
        let dir = scratch(
            &[("base.step", "OLD-STEP"), ("disc.stl", "OLD-STL")],
            &["pad.stl"],
        );
        let stage = scratch(
            &[("base.step", "N"), ("disc.stl", "N"), ("pad.stl", "N")],
            &["old"],
        );
        let targets = [
            dir.path().join("base.step"),
            dir.path().join("disc.stl"),
            dir.path().join("pad.stl"),
        ];
        let r = commit_staged(stage.path(), &stage.path().join("old"), &targets, &[]);
        assert!(matches!(r, Err(CommitError::Refused(_))), "{r:?}");
        assert_eq!(read(&targets[0]), "OLD-STEP");
        assert_eq!(read(&targets[1]), "OLD-STL");
        assert!(targets[2].is_dir());
    }

    #[test]
    fn a_failed_move_rolls_back_and_restores_the_previous_files() {
        // The preflight passes, then the second move fails (its staged file is missing):
        // the first placed file is removed and the moved-aside original put back.
        let dir = scratch(&[("a.step", "OLD-A"), ("b.stl", "OLD-B")], &[]);
        let stage = scratch(&[("a.step", "NEW-A")], &["old"]);
        let targets = [dir.path().join("a.step"), dir.path().join("b.stl")];
        let r = commit_staged(stage.path(), &stage.path().join("old"), &targets, &[]);
        assert!(matches!(r, Err(CommitError::RolledBack(_))), "{r:?}");
        assert_eq!(read(&targets[0]), "OLD-A");
        assert_eq!(read(&targets[1]), "OLD-B");
        // A target that did not exist before is not left behind.
        let fresh = scratch(&[], &[]);
        let stage = scratch(&[("a.step", "NEW-A")], &["old"]);
        let targets = [fresh.path().join("a.step"), fresh.path().join("b.stl")];
        let r = commit_staged(stage.path(), &stage.path().join("old"), &targets, &[]);
        assert!(matches!(r, Err(CommitError::RolledBack(_))), "{r:?}");
        assert!(!targets[0].exists() && !targets[1].exists());
    }
}
