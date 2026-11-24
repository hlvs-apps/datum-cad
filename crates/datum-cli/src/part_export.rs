//! PER-PART EXPORT — `datum export <PATH> -o <DIR>` (plan W3, task T6).
//!
//! Writes EVERY fabricated part of the design as its own pair of files in `<DIR>`:
//! `<stem>.step` (the B-rep solid — the CAD deliverable) and `<stem>.stl` (the mesh, for
//! printing). What counts as a part:
//!
//! - a **single-part deliverable** (an `emit` of a solid / leaf part) is one part, named
//!   by the deliverable (`machined_housing`);
//! - an **assembly deliverable** (`assembly(...)` / `union(...)`) contributes each of its
//!   LEAF members — a nested sub-assembly is flattened exactly the way the connector
//!   graph flattens it (`assembly::leaf_members`) — named exactly like the assembled
//!   STEP's products (`assembly::member_display_names`: the source binding `base` /
//!   `br/a`, else `part-<i>`), plus every custom nut SOLID of a
//!   `panel_mount(hole, part, nut)` (named `<part> nut`, like the assembled STEP);
//! - a **purchased deliverable** (a bare standard part) is not fabricated: it is SKIPPED
//!   with a note (order it — `datum bom`; `datum build -o` writes its envelope). A design
//!   with nothing to fabricate is `E0509`.
//!
//! Each part is lowered in its OWN modeling frame — never its assembled pose — which is
//! the frame it was designed (and is printed) in; `datum assembly -o` is the assembled
//! picture.
//!
//! **File names** ([`file_stems`]): the part name with every character outside
//! `[A-Za-z0-9_-]` replaced by `_` (`br/a` → `br_a`), capped at [`MAX_STEM`] bytes, a
//! Windows device name (`con`, `nul`, `com1`, …) suffixed with `_`, then de-duplicated
//! CASE-INSENSITIVELY (so the set is collision-free on every file system) in part order by
//! appending `-2`, `-3`, … — deterministic for a given source.
//!
//! **Determinism.** The STEP writer pins its header and names the product after the file
//! stem, so a part's STEP is byte-identical to `datum build -o <stem>.step` of the same
//! solid; STL meshing is deterministic for a fixed deflection. Every STEP is written
//! BEFORE any STL, so each is taken from the unmeshed solid, exactly as `build -o` does.
//!
//! **Nothing half-written.** Every part is lowered BEFORE anything touches the disk (a
//! build failure writes nothing); every file is then written by [`write_part_files`], the
//! one writer, which first passes the shared pre-write gate ([`crate::pre_write_gate`] —
//! where the D13 joint proofs will run), stages all files in a private sub-directory and
//! only then moves them into place; any failure removes what this export wrote
//! (`E0510`).

use datum_core::assembly::{build_graph_for, member_display_names};
use datum_core::assembly_export::{panel_nut_name, panel_nut_sites};
use datum_core::eval::EmittedDeliverable;
use datum_core::ir::{Design, NutRef, ShapeId};
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

/// The longest file stem (bytes, ASCII after sanitizing) — far below every file system's
/// name limit even with a `-<n>` de-duplication suffix and the extension.
pub const MAX_STEM: usize = 96;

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
}

/// Everything the export writes, plus the purchased deliverables it skips.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PartPlan {
    /// The parts, in emit order, then member order.
    pub parts: Vec<PlannedPart>,
    /// The names of PURCHASED deliverables (bare standard parts) — not fabricated, so not
    /// exported.
    pub purchased: Vec<String>,
}

/// Enumerate the parts of `emits` (see the module docs), with their file stems.
///
/// Each emitted shape gets its own connector graph ([`build_graph_for`]) — the very
/// graph the assembled STEP is planned from — so the members, their names
/// ([`member_display_names`]: the binding, else `part-<i>`) and the panel nuts are
/// exactly the assembled STEP's. A shape reached twice (two emits, a nut shared by two
/// mounts) is exported once, under its first name.
pub fn plan_parts(design: &Design, emits: &[EmittedDeliverable]) -> PartPlan {
    let mut plan = PartPlan::default();
    let mut named: Vec<(String, String, ShapeId)> = Vec::new();
    let mut seen: BTreeSet<ShapeId> = BTreeSet::new();
    for emit in emits {
        let Some(root) = emit.shape else {
            plan.purchased.push(emit.name.clone());
            continue;
        };
        let graph = build_graph_for(design, root);
        let members: Vec<ShapeId> = graph.parts.iter().map(|p| p.shape).collect();
        if members == [root] {
            // A single-part deliverable is named by its `emit`.
            if seen.insert(root) {
                named.push((emit.name.clone(), emit.name.clone(), root));
            }
            continue;
        }
        let names = member_display_names(design, &graph);
        for (shape, name) in members.into_iter().zip(names) {
            if seen.insert(shape) {
                named.push((name, emit.name.clone(), shape));
            }
        }
        // A custom nut SOLID of a `panel_mount(hole, part, nut)` is fabricated too (the
        // assembled STEP's `<part> nut`); a norm nut is purchased.
        for site in panel_nut_sites(design, &graph) {
            if let NutRef::Solid(nut) = site.nut.nut {
                if seen.insert(nut) {
                    let name = panel_nut_name(design, &graph, &site);
                    named.push((name, emit.name.clone(), nut));
                }
            }
        }
    }
    let names: Vec<String> = named.iter().map(|(n, _, _)| n.clone()).collect();
    for ((name, deliverable, shape), stem) in named.into_iter().zip(file_stems(&names)) {
        plan.parts.push(PlannedPart {
            name,
            deliverable,
            shape,
            stem,
        });
    }
    plan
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
fn sanitize(name: &str) -> String {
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
}

/// A successful export: the written parts and the lowering's non-fatal warnings.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub struct Exported {
    /// Every written part, in plan order.
    pub parts: Vec<WrittenPart>,
    /// Non-fatal lowering warnings (`W0491`), rendered by the caller.
    pub warnings: Vec<datum_core::Diagnostic>,
}

/// Lower every planned part (nothing is written if one fails), then write them all
/// through [`write_part_files`].
#[cfg(feature = "occt")]
pub fn export_parts(
    design: &Design,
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
    for part in &plan.parts {
        match lower_shape_to_with_warnings(design, &mut backend, part.shape) {
            Ok(l) => {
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
    let parts = write_part_files(&mut backend, design, source, &lowered, dir, deflection)?;
    Ok(Exported { parts, warnings })
}

/// Without the `occt` feature there is no kernel to build with (mirrors `build -o`).
#[cfg(not(feature = "occt"))]
pub fn export_parts(
    _design: &Design,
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
/// 3. Every part's STEP, then STL, is written into a private STAGING directory inside
///    `dir` (same file system), under its FINAL file name — so the STEP header / product
///    name is exactly what `build -o <stem>.step` writes.
/// 4. Only when every file is staged are they renamed into `dir`, in part order.
///
/// A failed write (or rename) is `E0510`, exit 1: the staging directory is removed, any
/// file already moved into place by this call is removed, and a `dir` this call created
/// is removed again if it is left empty — a partial set is never left behind, and a
/// failed STAGING write leaves `dir`'s previous contents untouched.
#[cfg(feature = "occt")]
fn write_part_files(
    backend: &mut impl datum_core::geom::GeometryBackend,
    design: &Design,
    source: &datum_core::diag::SourceMap,
    lowered: &[(&PlannedPart, datum_core::geom::Handle)],
    dir: &Path,
    deflection: f64,
) -> Result<Vec<WrittenPart>, ExportError> {
    // D13 — nothing may be written before the gate admits the design.
    crate::pre_write_gate(design, source).map_err(|code| ExportError {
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
    let staging = dir.join(format!(".datum-export-staging-{}", std::process::id()));
    // Undo everything this call did, then report `E0510` for `what`.
    let fail = |placed: &[PathBuf], what: String| {
        let _ = std::fs::remove_dir_all(&staging);
        for path in placed {
            let _ = std::fs::remove_file(path);
        }
        if created {
            let _ = std::fs::remove_dir(dir);
        }
        ExportError {
            diags: Vec::new(),
            message: format!(
                "[E0510] Error: {what} — nothing from this export was kept in `{}`",
                dir.display()
            ),
            code: std::process::ExitCode::FAILURE,
        }
    };
    // A leftover from a killed run (same pid) is ours: clear it first.
    let _ = std::fs::remove_dir_all(&staging);
    if let Err(e) = std::fs::create_dir_all(&staging) {
        return Err(fail(
            &[],
            format!(
                "could not create the staging directory `{}`: {e}",
                staging.display()
            ),
        ));
    }
    // Stage every file under its final name: ALL STEPs first, from the still-unmeshed
    // solids (meshing for an STL adds a triangulation to the shape in place, and two parts
    // may share kernel geometry), then all STLs.
    for (part, handle) in lowered {
        let (step, _) = part_paths(&staging, &part.stem);
        if let Err(e) = backend.write_step(*handle, &step) {
            return Err(fail(
                &[],
                format!(
                    "could not write the STEP of part `{}`: {}",
                    part.name, e.message
                ),
            ));
        }
    }
    let mut parts = Vec::with_capacity(lowered.len());
    for (part, handle) in lowered {
        let (_, stl) = part_paths(&staging, &part.stem);
        match backend.write_stl(*handle, &stl, deflection) {
            Ok(triangles) => {
                let (step, stl) = part_paths(dir, &part.stem);
                parts.push(WrittenPart {
                    name: part.name.clone(),
                    deliverable: part.deliverable.clone(),
                    step,
                    stl,
                    triangles,
                });
            }
            Err(e) => {
                return Err(fail(
                    &[],
                    format!(
                        "could not write the STL of part `{}`: {}",
                        part.name, e.message
                    ),
                ))
            }
        }
    }
    // Move them into place.
    let mut placed: Vec<PathBuf> = Vec::with_capacity(2 * parts.len());
    for part in &parts {
        for target in [&part.step, &part.stl] {
            let Some(name) = target.file_name() else {
                continue;
            };
            if let Err(e) = std::fs::rename(staging.join(name), target) {
                return Err(fail(
                    &placed,
                    format!("could not move `{}` into place: {e}", target.display()),
                ));
            }
            placed.push(target.clone());
        }
    }
    let _ = std::fs::remove_dir_all(&staging);
    Ok(parts)
}

#[cfg(test)]
mod tests {
    use super::*;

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
        // shape export it once. A norm `hex_nut(M8)` is purchased and is not a part.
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
    }
}
