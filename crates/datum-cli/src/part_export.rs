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
//! **File names** ([`datum_core::part_plan::file_stems`]): the part name with every character outside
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
//! assembly deliverable ([`datum_core::part_plan::PlannedAssembly`]: every member at its solved pose, real
//! threads), named by the `emit` (`<emit>_assembly` when a part already has that name).
//! Its stem is planned together with the parts' (after them), so it
//! never overwrites a part's file or another assembly's, whatever the case or sanitizing.
//! An assembly with a spring also gets a global STEP. The purchased spring appears
//! there at its installed length and contributes to the BOM.
//!
//! **3MF print files** ([`datum_core::part_plan::PlannedPrintSet`], [`crate::threemf`]): every
//! deliverable with a 3-D printed part ([`PlannedPart::printed`]: not laser-cut, not milled /
//! turned / cast, not environment geometry) also gets ONE `<stem>.3mf` holding all of them —
//! each print file one object (its STL's mesh, in print orientation, resting on the bed) with
//! one build item per copy, laid out apart — so a slicer loads the whole print set at once
//! and arranges it on its beds. A print mesh that is not one closed surface is written as it
//! is, with a `W0516` warning naming the part.
//!
//! **Nothing half-written, nothing lost.** Every part is lowered BEFORE anything touches
//! the disk (a build failure writes nothing); every file — the assemblies' STEPs included —
//! is then written by [`write_part_files`], the one writer, which first passes the shared
//! pre-write gate ([`crate::pre_write_gate`] — where the D13 joint proofs will run), stages
//! all files in a uniquely named temporary directory and only then moves them into place
//! ([`commit_staged`]: preflight, move replaced files aside, roll back on failure). A
//! failure (`E0510`) keeps nothing from the export and leaves the user's previous files
//! as they were.

#[cfg(feature = "occt")]
use datum_core::assembly::build_graph_for;
#[cfg(feature = "occt")]
use datum_core::geom::GeometryError;
use datum_core::ir::{Design, ShapeId};
pub use datum_core::part_plan::plan_parts;
use datum_core::part_plan::PartPlan;
#[cfg(feature = "occt")]
use datum_core::part_plan::{PlannedAssembly, PlannedPart, PlannedPrintSet};
use std::path::{Path, PathBuf};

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
    /// How many copies to print from this file ([`datum_core::part_plan::PlannedPart::count`]) — carried with the
    /// file itself, since two mechanism files can share a part name (`brett`, `brett-2`).
    pub count: usize,
    /// A named part's member name ([`PlannedPart::member`]).
    pub member: Option<String>,
    /// The thread geometry its STEP carries (`", ISO 68-1 threads"` / `", printed
    /// threads"`), empty when it holds no printed thread ([`crate::thread_note`]).
    pub threads: String,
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
    /// The thread geometry its STEP carries ([`WrittenPart::threads`]).
    pub threads: String,
}

/// One written 3MF print file.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub struct WrittenPrintSet {
    /// The deliverable's name ([`datum_core::part_plan::PlannedPrintSet::name`]).
    pub name: String,
    /// The 3MF file.
    pub path: PathBuf,
    /// How many objects (distinct print files) it holds.
    pub objects: usize,
    /// How many copies (build items) in all.
    pub copies: usize,
}

/// A successful export: the written parts and the lowering's non-fatal warnings.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub struct Exported {
    /// Every written part, in plan order.
    pub parts: Vec<WrittenPart>,
    /// Every written mechanism assembly STEP, in plan order.
    pub assemblies: Vec<WrittenAssembly>,
    /// Every written 3MF print file, in plan order.
    pub prints: Vec<WrittenPrintSet>,
    /// Non-fatal warnings (`W0491` lowering, `W0516` print meshes), rendered by the caller.
    pub warnings: Vec<datum_core::Diagnostic>,
}

/// Checks required before the staged files can be written.
#[derive(Clone, Copy)]
pub struct ExportChecks {
    pub obligations: bool,
    pub fem: bool,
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
    checks: ExportChecks,
) -> Result<Exported, ExportError> {
    use datum_core::geom::lower_shape_to_with_warnings;
    use datum_occt::OcctBackend;

    let mut backend = OcctBackend::new();
    let mut lowered = Vec::with_capacity(plan.parts.len());
    let mut warnings = Vec::new();
    // The STEPs carry the ISO 68-1 basic thread (LANGUAGE.md §11.4) unless
    // `--printed-threads`: a part holding a printed thread is lowered a second time from the
    // export view for its STEP; its STL and 3MF stay the printed geometry.
    let iso = crate::step_thread_view(design).map_err(|diags| ExportError {
        diags,
        message: "error: the STEP thread geometry could not be made — nothing was written"
            .to_string(),
        code: std::process::ExitCode::FAILURE,
    })?;
    let mut step_handles: Vec<Option<datum_core::geom::Handle>> =
        Vec::with_capacity(plan.parts.len());
    let mut iso_once: std::collections::BTreeMap<usize, datum_core::geom::Handle> =
        std::collections::BTreeMap::new();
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
        // A group that is moved as a whole is printed without the reference geometry in it; its STEP holds all.
        let made = datum_core::discharge::groups_as_made(design, &[part.shape]);
        let made = made.filter(|_| part.coil.is_none() && part.hinge.is_none());
        let key = if part.coil.is_some() || part.hinge.is_some() || made.is_some() {
            None
        } else {
            canon.id(part.shape)
        };
        // A STEP of its own: the ISO thread of a part whose geometry the export view changes, or all of a group.
        let of_step = match &iso {
            Some(view)
                if part.coil.is_none() && part.hinge.is_none() && view.changes(part.shape) =>
            {
                let instead = " (`--printed-threads` writes the printed thread)";
                Some((&view.design, "ISO-thread STEP", instead))
            }
            _ => made.as_ref().map(|_| (design, "STEP", "")),
        };
        let own_step = match of_step {
            None => None,
            Some((of, what, instead)) => match key.and_then(|k| iso_once.get(&k)) {
                Some(h) => Some(*h),
                None => {
                    let t0 = std::time::Instant::now();
                    let built = lower_shape_to_with_warnings(of, &mut backend, part.shape);
                    export_profile(&format!("lower {what} `{}`", part.name), t0);
                    match built {
                        Ok(l) => {
                            if let Some(k) = key {
                                iso_once.insert(k, l.handle);
                            }
                            // (Of a group the print has less, so the warnings are those of all of it.)
                            warnings.extend(l.warnings.into_iter().filter(|_| made.is_some()));
                            Some(l.handle)
                        }
                        Err(diags) => {
                            return Err(ExportError {
                                diags,
                                message: format!(
                                    "error: geometry build failed for the {what} of part `{}` — \
                                     nothing was written{instead}",
                                    part.name
                                ),
                                code: std::process::ExitCode::FAILURE,
                            })
                        }
                    }
                }
            },
        };
        step_handles.push(own_step);
        if let Some((h, w)) = key.and_then(|k| built_once.get(&k)) {
            warnings.extend(w.iter().cloned());
            lowered.push((part, *h));
            continue;
        }
        let t0 = std::time::Instant::now();
        let built = if let Some(hinge) = part.hinge {
            hinge.lower_relaxed(design, &mut backend)
        } else if let Some(coil) = part.coil {
            let mut scratch = Design::default();
            let span = design
                .shapes
                .get(part.shape.0)
                .map_or(datum_core::span::Span::new(0, 0), |s| s.span);
            let shape = coil.geometry(&mut scratch, coil.free, span);
            lower_shape_to_with_warnings(&scratch, &mut backend, shape).and_then(|l| {
                use datum_core::geom::GeometryBackend;
                match backend.valid_single_solid(l.handle) {
                    Ok(true) => Ok(l),
                    Ok(false) => Err(vec![datum_core::Diagnostic::error(
                        "relaxed printed coil is not one solid",
                        span,
                    )
                    .with_code("E0845")]),
                    Err(e) => Err(vec![
                        datum_core::Diagnostic::error(e.message, span).with_code("E0845")
                    ]),
                }
            })
        } else {
            let made = made.as_ref().map_or(design, |(made, _)| made);
            lower_shape_to_with_warnings(made, &mut backend, part.shape)
        };
        export_profile(&format!("lower part `{}`", part.name), t0);
        match built {
            Ok(l) => {
                if let Some(k) = key {
                    built_once.insert(k, (l.handle, l.warnings.clone()));
                }
                warnings.extend(l.warnings.into_iter().filter(|_| made.is_none()));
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
    let step_design = iso.as_ref().map_or(design, |v| &v.design);
    let written = write_part_files(
        &mut backend,
        (design, step_design, &step_handles),
        roots,
        source,
        (&lowered, &plan.assemblies, &plan.print_sets, checks),
        dir,
        deflection,
    )?;
    warnings.extend(written.warnings);
    Ok(Exported {
        parts: written.parts,
        assemblies: written.assemblies,
        prints: written.prints,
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
    _checks: ExportChecks,
) -> Result<Exported, ExportError> {
    Err(ExportError {
        diags: Vec::new(),
        message: "error: this `datum` was built without OCCT (--no-default-features); \
                  `export` needs the `occt` feature — nothing was written"
            .to_string(),
        code: std::process::ExitCode::FAILURE,
    })
}

/// A planned part and its lowered solid (its modeling frame).
#[cfg(feature = "occt")]
type LoweredPart<'a> = (&'a PlannedPart, datum_core::geom::Handle);

/// Where the STEPs come from: the printed design (every check, STL and 3MF), the design the
/// STEPs are lowered from (the ISO export view, else the same), and per lowered part the
/// ISO-thread solid of its STEP (`None`: its printed solid; LANGUAGE.md §11.4).
#[cfg(feature = "occt")]
type StepSource<'a> = (
    &'a Design,
    &'a Design,
    &'a [Option<datum_core::geom::Handle>],
);

/// THE writer of the per-part export: every file `datum export` produces is written
/// here and nowhere else.
///
/// 1. The shared PRE-WRITE GATE ([`crate::pre_write_gate`]) — the single place the D13
///    joint proofs will refuse a design — runs before anything touches the disk.
/// 2. `dir` is created if missing (`E0508` if it cannot be).
/// 3. Every part's STEP, then STL, then every mechanism assembly's global STEP
///    ([`PlannedAssembly`]), then every deliverable's 3MF print file ([`PlannedPrintSet`])
///    is written into a fresh, uniquely named staging directory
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
    (design, step_design, step_handles): StepSource<'_>,
    roots: &[ShapeId],
    source: &datum_core::diag::SourceMap,
    (lowered, assemblies, print_sets, checks): (
        &[LoweredPart<'_>],
        &[PlannedAssembly],
        &[PlannedPrintSet],
        ExportChecks,
    ),
    dir: &Path,
    deflection: f64,
) -> Result<Written, ExportError> {
    // D13 — nothing may be written before the gate admits the design.
    let t0 = std::time::Instant::now();
    let gate = crate::pre_write_gate(design, roots, source, checks.obligations, checks.fem, None);
    export_profile(
        "pre-write gate (joint, insertion, spring and circulation proofs)",
        t0,
    );
    gate.map_err(|code| ExportError {
        diags: Vec::new(),
        message: "error: the design was refused before writing — nothing was written".into(),
        code,
    })?;
    // The writes do not use the gate's kernel state: give its memory back before the
    // assemblies' global STEPs are planned.
    crate::release_check_backend();
    give_back_freed_memory();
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
    let result = stage_and_commit(
        backend,
        (design, step_design, step_handles),
        (lowered, assemblies, print_sets),
        dir,
        deflection,
    )
    .map_err(stage_error);
    if result.is_err() && created {
        // Only succeeds when the directory is empty again — never removes user files.
        let _ = std::fs::remove_dir(dir);
    }
    result
}

/// Return the heap memory the pre-write gate freed to the system before the writes start.
/// The gate measures its roots on worker threads (each root's checks, each root's mounting
/// order lane), each with its own kernel backend; a backend dropped on its thread frees its
/// shapes and meshes into that thread's malloc arena, which glibc keeps (gigabytes on a
/// large machine) after the thread is gone — so the writes' peak would sit on top of it.
/// Memory only: nothing computed or written depends on it.
#[cfg(feature = "occt")]
fn give_back_freed_memory() {
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    {
        extern "C" {
            fn malloc_trim(pad: usize) -> std::ffi::c_int;
        }
        // SAFETY: `malloc_trim` only returns free heap pages to the system; it takes no
        // pointer and is safe to call from any thread at any time.
        unsafe {
            malloc_trim(0);
        }
    }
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

/// Everything one export wrote, plus the warnings of its print meshes (`W0516`).
#[cfg(feature = "occt")]
struct Written {
    parts: Vec<WrittenPart>,
    assemblies: Vec<WrittenAssembly>,
    prints: Vec<WrittenPrintSet>,
    warnings: Vec<datum_core::Diagnostic>,
}

/// Stage every file — each part's STEP + STL, then each mechanism assembly's global STEP,
/// then each deliverable's 3MF — in a fresh staging directory, then [`commit_staged`] them all
/// at once. `Err` carries the E0510 reason. The staging directory is removed on return (the
/// `TempDir` drop), unless a rollback could not put a user's file back — then it is kept and
/// named.
#[cfg(feature = "occt")]
fn stage_and_commit(
    backend: &mut impl datum_core::geom::GeometryBackend,
    (design, step_design, step_handles): StepSource<'_>,
    (lowered, assemblies, print_sets): (&[LoweredPart<'_>], &[PlannedAssembly], &[PlannedPrintSet]),
    dir: &Path,
    deflection: f64,
) -> Result<Written, StageError> {
    // A 3MF in the way that datum did not write — a slicer saves its project (supports,
    // modifiers, plates) into the 3MF it opened — is never replaced: refused before anything
    // is meshed or staged, and checked again right before the commit (meshing takes a while,
    // the slicer may save meanwhile).
    foreign_3mf(dir, print_sets)?;
    let staging = Staging::new(dir)?;
    let new_dir = staging.new_dir.clone();
    let untouched = || format!("nothing was written to `{}`", dir.display());
    let (parts, print_meshes, written_assemblies) = std::thread::scope(|scope| {
        // Each assembly's global STEP is PLANNED (the design scoped to the deliverable, every
        // member lowered at its solved pose on a fresh backend) on a worker thread while the
        // parts are staged here, then staged under its planned stem like a part's STEP.
        let steps = AssemblySteps::prepare(scope, (design, step_design), assemblies, &new_dir);
        let (parts, print_meshes) = match stage_parts(
            backend,
            (design, step_design, step_handles),
            lowered,
            &staging,
            dir,
            deflection,
        ) {
            Ok(staged) => staged,
            Err(e) => {
                steps.discard();
                return Err(e);
            }
        };
        let mut written_assemblies = Vec::with_capacity(assemblies.len());
        for (a, written) in assemblies.iter().zip(steps.write()) {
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
                threads: crate::thread_note(design, Some(a.root)),
            });
        }
        Ok((parts, print_meshes, written_assemblies))
    })?;
    let (prints, warnings) =
        stage_print_sets(design, (lowered, print_sets), &print_meshes, &new_dir, dir)?;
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
        .chain(prints.iter().map(|p| p.path.clone()))
        .collect();
    foreign_3mf(dir, print_sets)?;
    staging.commit(&targets)?;
    Ok(Written {
        parts,
        assemblies: written_assemblies,
        prints,
        warnings,
    })
}

/// Stage every part's STEP, then every part's STL (and a laser plate's SVG + DXF), into
/// `staging`; the written parts name their FINAL paths in `dir`. Also returns each printed
/// part's 3MF mesh ([`PlannedPart::printed`], index-aligned with `lowered`).
#[cfg(feature = "occt")]
fn stage_parts(
    backend: &mut impl datum_core::geom::GeometryBackend,
    (design, step_design, step_handles): StepSource<'_>,
    lowered: &[LoweredPart<'_>],
    staging: &Staging,
    dir: &Path,
    deflection: f64,
) -> Result<(Vec<WrittenPart>, Vec<Option<crate::threemf::PrintMesh>>), StageError> {
    let new_dir = staging.new_dir.clone();
    let untouched = || format!("nothing was written to `{}`", dir.display());
    // What went wrong stands where the source makes the part.
    let failed = |to_do: &str, part: &PlannedPart, e: GeometryError| StageError {
        code: "E0510",
        why: format!("could not {to_do} part `{}` — {}", part.name, untouched()),
        diags: vec![datum_occt::not_written(e).into_diagnostic(design.shapes[part.shape.0].span)],
    };
    // ALL STEPs first, from the still-unmeshed solids (meshing for an STL adds a
    // triangulation to the shape in place, and two parts may share kernel geometry).
    for (i, (part, handle)) in lowered.iter().enumerate() {
        let (step, _) = part_paths(&new_dir, &part.stem);
        let t0 = std::time::Instant::now();
        // The ISO-thread solid of a threaded part (unless `--printed-threads`).
        let handle = step_handles.get(i).copied().flatten().unwrap_or(*handle);
        let handle = &handle;
        // A union deliverable (an assembled layout) is written as a named, grouped STEP:
        // one sub-assembly per nested union, one named component per member.
        let tree = if part.coil.is_none() {
            datum_core::step_names::named_tree(step_design, part.shape, &part.stem)
        } else {
            None
        };
        let written = match tree {
            Some(tree) => backend.write_step_named(*handle, &tree, &step),
            None => backend.write_step(*handle, &step),
        };
        export_profile(&format!("STEP `{}`", part.name), t0);
        written.map_err(|e| failed("write the STEP of", part, e))?;
    }
    let mut parts = Vec::with_capacity(lowered.len());
    // The 3MF mesh of each printed part (index-aligned with `lowered`).
    let mut print_meshes: Vec<Option<crate::threemf::PrintMesh>> =
        Vec::with_capacity(lowered.len());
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
        let triangles = triangles.map_err(|e| failed("write the STL of", part, e))?;
        // The 3MF mesh: the STL's own triangulation (the same deflection, the shape is
        // already meshed), welded.
        print_meshes.push(if part.printed {
            let t0 = std::time::Instant::now();
            let mesh = backend
                .triangulate(mesh, deflection)
                .and_then(|m| crate::threemf::PrintMesh::new(&m).map_err(GeometryError::new))
                .map_err(|e| failed("write the 3MF of", part, e))?;
            export_profile(&format!("3MF mesh `{}`", part.name), t0);
            Some(mesh)
        } else {
            None
        });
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
            threads: crate::thread_note(design, Some(part.shape)),
        });
    }
    Ok((parts, print_meshes))
}

/// The mechanism assemblies' global STEPs, PREPARED on worker threads while the parts are
/// staged (after the pre-write gate admitted the design): each worker takes the next
/// assembly in plan order and PLANS it — the design scoped to its deliverable, every member
/// lowered at its solved pose on a fresh backend
/// ([`datum_core::assembly_export::plan_named_assembly`]) — then WAITS for the verdict:
/// [`AssemblySteps::write`] lets every worker write its plan as `<stem>.step` into the
/// staging directory (on the same backend) and go on with the next assembly,
/// [`AssemblySteps::discard`] ends every worker without writing anything. At most
/// [`assembly_threads`] assemblies are held at once (each holds a whole lowered machine);
/// the files are those of planning and writing one after another.
#[cfg(feature = "occt")]
struct AssemblySteps<'scope> {
    assemblies: &'scope [PlannedAssembly],
    /// Shared with the workers: the next assembly to take, and the verdict.
    shared: std::sync::Arc<StepsShared>,
    workers: Vec<std::thread::ScopedJoinHandle<'scope, Vec<(usize, AssemblyStep)>>>,
    /// Plans and writes the assemblies on the calling thread (in `write`): no worker could be
    /// spawned.
    here: Box<dyn Fn() -> Vec<(usize, AssemblyStep)> + 'scope>,
}

/// What [`AssemblySteps`]' workers share.
#[cfg(feature = "occt")]
#[derive(Default)]
struct StepsShared {
    /// The position (in plan order) of the next assembly to take.
    next: std::sync::atomic::AtomicUsize,
    /// `None` until decided; `Some(true)`: write, `Some(false)`: discard.
    verdict: std::sync::Mutex<Option<bool>>,
    decided: std::sync::Condvar,
}

#[cfg(feature = "occt")]
impl StepsShared {
    /// Record the verdict and wake every waiting worker.
    fn decide(&self, write: bool) {
        let mut verdict = self
            .verdict
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        *verdict = Some(write);
        self.decided.notify_all();
    }

    /// Record `write` as the verdict unless one was recorded, and wake every waiting worker.
    fn decide_unless_decided(&self, write: bool) {
        let mut verdict = self
            .verdict
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        verdict.get_or_insert(write);
        self.decided.notify_all();
    }

    /// Wait for the verdict: whether to write.
    fn wait(&self) -> bool {
        let mut verdict = self
            .verdict
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        loop {
            if let Some(write) = *verdict {
                return write;
            }
            verdict = self
                .decided
                .wait(verdict)
                .unwrap_or_else(std::sync::PoisonError::into_inner);
        }
    }
}

/// What writing one assembly STEP gave: the members it placed, or why it failed.
#[cfg(feature = "occt")]
type AssemblyStep = Result<usize, Vec<datum_core::Diagnostic>>;

/// How many of the mechanism `assemblies` [`AssemblySteps`] plans at once: as many as the
/// available memory and the cores allow ([`crate::memory::concurrent_jobs`], each assembly
/// assumed to hold [`crate::memory::job_bytes`] of its leaf members), at least one.
#[cfg(feature = "occt")]
fn assembly_threads(design: &Design, assemblies: &[PlannedAssembly]) -> usize {
    let needs: Vec<u64> = assemblies
        .iter()
        .map(|a| crate::memory::job_bytes(datum_core::assembly::leaf_members(design, a.root).len()))
        .collect();
    crate::memory::concurrent_jobs(
        &needs,
        &crate::memory::Memory::now(),
        crate::memory::cores(),
    )
}

#[cfg(feature = "occt")]
impl<'scope> AssemblySteps<'scope> {
    /// Start planning `assemblies` on up to `threads` workers (see the type docs); `dir`: the
    /// staging directory the STEPs are written into.
    fn prepare<'env>(
        scope: &'scope std::thread::Scope<'scope, 'env>,
        (design, step_design): (&'env Design, &'env Design),
        assemblies: &'env [PlannedAssembly],
        dir: &'env Path,
    ) -> Self {
        let threads = assembly_threads(design, assemblies);
        if assemblies.len() > 1 && std::env::var("DATUM_EXPORT_PROFILE").is_ok_and(|v| v == "1") {
            eprintln!(
                "[export-profile] assembly STEPs: {}, {threads} planned at once",
                assemblies.len()
            );
        }
        Self::prepare_with_step(scope, (design, step_design), assemblies, dir, threads)
    }

    /// [`AssemblySteps::prepare`] with `threads` workers (none when `assemblies` is empty).
    #[cfg(test)]
    fn prepare_with<'env>(
        scope: &'scope std::thread::Scope<'scope, 'env>,
        design: &'env Design,
        assemblies: &'env [PlannedAssembly],
        dir: &'env Path,
        threads: usize,
    ) -> Self {
        Self::prepare_with_step(scope, (design, design), assemblies, dir, threads)
    }

    /// [`AssemblySteps::prepare_with`] whose STEPs lower `step_design` (the ISO export view,
    /// LANGUAGE.md §11.4) at the poses solved on `design`.
    fn prepare_with_step<'env>(
        scope: &'scope std::thread::Scope<'scope, 'env>,
        (design, step_design): (&'env Design, &'env Design),
        assemblies: &'env [PlannedAssembly],
        dir: &'env Path,
        threads: usize,
    ) -> Self {
        let shared = std::sync::Arc::new(StepsShared::default());
        let work = {
            let shared = shared.clone();
            move || {
                let mut done = Vec::new();
                loop {
                    let at = shared
                        .next
                        .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(a) = assemblies.get(at) else {
                        return done;
                    };
                    let mut backend = datum_occt::OcctBackend::new();
                    let scoped = design.scoped_to(a.root);
                    let graph = build_graph_for(&scoped, a.root);
                    // The members of the STEP design at the poses solved on the printed one.
                    let step_scoped =
                        (!std::ptr::eq(design, step_design)).then(|| step_design.scoped_to(a.root));
                    let t0 = std::time::Instant::now();
                    let plan = datum_core::assembly_export::plan_named_assembly(
                        step_scoped.as_ref().unwrap_or(&scoped),
                        &graph,
                        &mut backend,
                    );
                    export_profile(&format!("assembly STEP plan `{}`", a.name), t0);
                    if !shared.wait() {
                        // Discarded: nothing is written.
                        return done;
                    }
                    let t0 = std::time::Instant::now();
                    let path = dir.join(format!("{}.step", a.stem));
                    let written = plan.and_then(|plan| {
                        datum_core::assembly_export::write_named_plan(
                            &plan,
                            &a.name,
                            &path,
                            &mut backend,
                        )?;
                        Ok(plan.members)
                    });
                    export_profile(&format!("assembly STEP `{}`", a.name), t0);
                    done.push((at, written));
                }
            }
        };
        let work = std::sync::Arc::new(work);
        let workers = (0..threads.min(assemblies.len()))
            .filter_map(|w| {
                let work = work.clone();
                std::thread::Builder::new()
                    .name(format!("datum-assembly-step-{w}"))
                    .stack_size(crate::COMPILE_STACK_BYTES)
                    .spawn_scoped(scope, move || (*work)())
                    .ok()
            })
            .collect();
        AssemblySteps {
            assemblies,
            shared,
            workers,
            here: Box::new(move || (*work)()),
        }
    }

    /// Write every assembly's STEP (see the type docs) and return what each gave, in plan
    /// order. A panic while planning or writing is re-raised unchanged.
    fn write(mut self) -> Vec<AssemblyStep> {
        self.shared.decide(true);
        let mut done = if self.workers.is_empty() {
            (self.here)()
        } else {
            Vec::new()
        };
        for worker in std::mem::take(&mut self.workers) {
            match worker.join() {
                Ok(steps) => done.extend(steps),
                Err(panic) => std::panic::resume_unwind(panic),
            }
        }
        // Every assembly was taken by exactly one worker.
        done.sort_by_key(|(at, _)| *at);
        debug_assert!(done.iter().map(|(at, _)| *at).eq(0..self.assemblies.len()));
        done.into_iter().map(|(_, step)| step).collect()
    }

    /// End every preparation without writing anything (an earlier file failed): each worker
    /// is told so and joined; what it planned is dropped. Returns how many STEPs were written
    /// (none: a worker writes only after [`AssemblySteps::write`]).
    fn discard(mut self) -> usize {
        self.shared.decide(false);
        std::mem::take(&mut self.workers)
            .into_iter()
            .map(|worker| worker.join().map_or(0, |steps| steps.len()))
            .sum()
    }
}

#[cfg(feature = "occt")]
impl Drop for AssemblySteps<'_> {
    /// Left without a verdict (this thread unwinds from a panic): discard, so no worker waits
    /// forever for it and the thread scope can join them.
    fn drop(&mut self) {
        self.shared.decide_unless_decided(false);
    }
}

/// Stage each deliverable's 3MF print file ([`PlannedPrintSet`]) from its printed parts'
/// meshes (`print_meshes`, index-aligned with `lowered`) into `new_dir`; the written print
/// sets name their FINAL paths in `dir`. Also returns a `W0516` warning for every print mesh
/// that is not one closed surface.
#[cfg(feature = "occt")]
fn stage_print_sets(
    design: &Design,
    (lowered, print_sets): (&[LoweredPart<'_>], &[PlannedPrintSet]),
    print_meshes: &[Option<crate::threemf::PrintMesh>],
    new_dir: &Path,
    dir: &Path,
) -> Result<(Vec<WrittenPrintSet>, Vec<datum_core::Diagnostic>), StageError> {
    let untouched = || format!("nothing was written to `{}`", dir.display());
    // Each deliverable's 3MF: its printed parts' meshes, one object per print file.
    let mut warnings = Vec::new();
    for (k, (part, _)) in lowered.iter().enumerate() {
        let Some(mesh) = &print_meshes[k] else {
            continue;
        };
        if mesh.defects() > 0 {
            warnings.push(
                datum_core::Diagnostic::warning(
                    format!(
                        "the 3MF mesh of part `{}` is not one closed surface: {} edge{} not \
                         shared by exactly two triangles, once each way — written as it is \
                         (the slicer may repair it); make the part one valid solid (`fuse` \
                         touching bodies instead of `union`)",
                        part.name,
                        mesh.defects(),
                        if mesh.defects() == 1 { " is" } else { "s are" }
                    ),
                    design
                        .shapes
                        .get(part.shape.0)
                        .map_or(datum_core::span::Span::new(0, 0), |s| s.span),
                )
                .with_code("W0516"),
            );
        }
    }
    let mut prints = Vec::with_capacity(print_sets.len());
    for set in print_sets {
        let objects: Vec<crate::threemf::PrintObject<'_>> = set
            .parts
            .iter()
            .filter_map(|&k| {
                let mesh = print_meshes.get(k)?.as_ref()?;
                let (part, _) = lowered.get(k)?;
                // Named like its files (`brett-2`): two print files can share a part name.
                Some(crate::threemf::PrintObject {
                    name: &part.stem,
                    mesh,
                    count: part.count,
                })
            })
            .collect();
        if objects.len() != set.parts.len() {
            return Err(format!(
                "internal: the 3MF of `{}` is missing a planned part's mesh — {}",
                set.name,
                untouched()
            )
            .into());
        }
        let t0 = std::time::Instant::now();
        let bytes = crate::threemf::package(&set.name, &objects).map_err(|why| {
            format!(
                "could not write the 3MF of `{}`: {why} — {}",
                set.name,
                untouched()
            )
        })?;
        let file = format!("{}.3mf", set.stem);
        std::fs::write(new_dir.join(&file), bytes)
            .map_err(|e| format!("could not stage `{file}`: {e} — {}", untouched()))?;
        export_profile(&format!("3MF `{}`", set.name), t0);
        prints.push(WrittenPrintSet {
            name: set.name.clone(),
            path: dir.join(file),
            objects: objects.len(),
            copies: objects.iter().map(|o| o.count).sum(),
        });
    }
    Ok((prints, warnings))
}

/// `Err` (the E0510 reason) when a print set's `<stem>.3mf` in `dir` is not one datum wrote
/// ([`crate::threemf::written_by_datum`]): a symbolic link, a file larger than any 3MF datum
/// writes, or a package that is not datum's. Absent is fine; a directory is left to the
/// commit's own preflight.
#[cfg(feature = "occt")]
fn foreign_3mf(dir: &Path, print_sets: &[PlannedPrintSet]) -> Result<(), String> {
    for set in print_sets {
        let path = dir.join(format!("{}.3mf", set.stem));
        let Ok(meta) = std::fs::symlink_metadata(&path) else {
            continue; // absent
        };
        if meta.is_dir() {
            continue;
        }
        let ours = meta.is_file()
            && meta.len() < u64::from(u32::MAX)
            && std::fs::read(&path)
                .map(|bytes| crate::threemf::written_by_datum(&bytes))
                .map_err(|e| format!("could not read `{}`: {e}", path.display()))?;
        if !ours {
            return Err(format!(
                "`{}` was not written by datum (a slicer project saved into it?) — move or \
                 rename it to export `{}`'s 3MF; nothing was written to `{}`",
                path.display(),
                set.name,
                dir.display()
            ));
        }
    }
    Ok(())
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
    use super::*;
    use std::collections::BTreeSet;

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
        let plates: Vec<_> = plan
            .parts
            .iter()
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

    // Value: protects=the assemblies' global STEPs PLANNED on worker threads (each assembly on
    // a fresh backend, a worker taking the next assembly once it wrote its last) and WRITTEN
    // once the parts are staged are byte for byte the STEPs `write_named_assembly` writes on a
    // fresh backend, in plan order, for every worker count (none: planned and written on the
    // calling thread), and a DISCARDED preparation — or one left without a verdict by a panic
    // — writes nothing although every worker knows its path; fails_when=a worker writes before
    // the verdict, a panic leaves the workers waiting (the scope hangs), an assembly is taken
    // twice or not at all, the results come back out of order, or the plan and the write do
    // not share one backend; why_new=`AssemblySteps`; seam=the export's staging;
    // no_claim=the gate's own verdicts.
    #[cfg(feature = "occt")]
    #[test]
    fn prepared_assembly_steps_equal_direct_writes_and_a_discarded_one_writes_nothing() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            {}
            fn main() {{
                process fdm;
                let x = a();
                let y = b();
                emit x;
                emit y;
            }}",
            machine("a", "let p1 = box(20.0mm, 10.0mm, 4.0mm);", "p1"),
            machine(
                "b",
                "let p1 = box(20.0mm, 10.0mm, 4.0mm);
                 let p2 = box(20.0mm, 12.0mm, 4.0mm);",
                "p1, p2"
            )
        );
        let r = datum_core::pipeline::compile(&src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.as_ref().expect("ir");
        let plan = plan_parts(design, &r.emits);
        assert_eq!(plan.assemblies.len(), 2, "{plan:#?}");

        for threads in [1, 2] {
            let discarded = tempfile::tempdir().expect("tempdir");
            let wrote = std::thread::scope(|scope| {
                AssemblySteps::prepare_with(
                    scope,
                    design,
                    &plan.assemblies,
                    discarded.path(),
                    threads,
                )
                .discard()
            });
            assert_eq!(wrote, 0, "threads: {threads}");
            assert_eq!(
                std::fs::read_dir(discarded.path())
                    .expect("read dir")
                    .count(),
                0,
                "threads: {threads}"
            );
        }

        // Left without a verdict (a panic while the parts are staged): discarded, so the
        // scope's join does not wait forever and nothing is written.
        let unwound = tempfile::tempdir().expect("tempdir");
        let caught = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            std::thread::scope(|scope| {
                let _steps =
                    AssemblySteps::prepare_with(scope, design, &plan.assemblies, unwound.path(), 2);
                std::panic::resume_unwind(Box::new("staging failed"));
            })
        }));
        assert!(caught.is_err());
        assert_eq!(
            std::fs::read_dir(unwound.path()).expect("read dir").count(),
            0
        );

        let direct = tempfile::tempdir().expect("tempdir");
        let members: Vec<usize> = plan
            .assemblies
            .iter()
            .map(|a| {
                let scoped = design.scoped_to(a.root);
                let graph = build_graph_for(&scoped, a.root);
                datum_core::assembly_export::write_named_assembly(
                    &scoped,
                    &graph,
                    &a.name,
                    &direct.path().join(format!("{}.step", a.stem)),
                    &mut datum_occt::OcctBackend::new(),
                )
                .expect("a direct write")
            })
            .collect();
        for threads in [0, 1, 2, 3] {
            let prepared = tempfile::tempdir().expect("tempdir");
            let written = std::thread::scope(|scope| {
                AssemblySteps::prepare_with(
                    scope,
                    design,
                    &plan.assemblies,
                    prepared.path(),
                    threads,
                )
                .write()
            });
            assert_eq!(written.len(), 2, "threads: {threads}");
            for ((a, written), members) in plan.assemblies.iter().zip(written).zip(&members) {
                assert_eq!(
                    written.expect("a prepared write"),
                    *members,
                    "{} with {threads} threads",
                    a.name
                );
                let read = |dir: &Path| {
                    std::fs::read(dir.join(format!("{}.step", a.stem))).expect("the STEP")
                };
                assert!(
                    read(prepared.path()) == read(direct.path()),
                    "{} with {threads} threads differs from its direct write",
                    a.name
                );
            }
        }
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
