//! FEM load cases → backend runs (wave W4b, T8): the ONE path `datum simulate` and
//! the `--fem` obligation discharge share (design-twice pick, finding A2: the report
//! and the obligations cannot drift).
//!
//! ```text
//! Design::fem_cases[id] ─ part + region shapes lowered in the PART's own frame
//!   + the part's RESOLVED material (part.material, never a default) and print model
//!     (its FdmSettings → two-zone model; any other process → solid), build axis = its
//!     print orientation (`print_up`; part-local +Z by default)
//!   → FemCase → GeometryBackend::structural → FemOutcome
//! ```
//!
//! The evaluator never runs anything here (no I/O, no tools): it only calls
//! [`precheck_case`] (pure) at check time. External tools run inside the backend.
//! Iteration is in [`crate::ir::Design::fem_cases`] order (a `Vec`), so every report is
//! deterministic; the measured wall-clock [`FemCaseRun::elapsed`] is the only
//! non-deterministic field and is reported separately.

use std::path::PathBuf;
use std::time::{Duration, Instant};

use crate::eval::EmittedDeliverable;
use crate::geom::{
    lower_shape_to, FemCase, FemFixture, FemForce, FemInvalid, FemLimits, FemMaterial, FemMeshSpec,
    FemOutcome, FemPrint, GeometryBackend, Handle,
};
use crate::ir::{Design, FemCaseId, FemLoadCase, ManufacturingResolver, PartManufacturing};

/// How the FEM runs are configured (the CLI's `simulate -o` / `--fem`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FemRunOptions {
    /// Write one VTU file per case into this directory (`<part>-<case>.vtu`).
    pub vtu_dir: Option<PathBuf>,
    /// Resource bounds of the external tools (A4).
    pub limits: FemLimits,
}

/// What a case run produced.
#[derive(Clone, Debug, PartialEq)]
pub enum FemRunOutcome {
    /// The backend answered: measured, INDETERMINATE or an invalid case.
    Outcome(FemOutcome),
    /// The case never reached the analysis: its part or a region did not lower, or
    /// the backend failed (stale handle, kernel export). INDETERMINATE, like every
    /// other unmeasurable result.
    Failed(String),
}

/// One load case's run, with the names the reports use.
#[derive(Clone, Debug, PartialEq)]
pub struct FemCaseRun {
    /// The case.
    pub id: FemCaseId,
    /// The part's report name ([`fem_run_names`]).
    pub part: String,
    /// The case name ([`FemLoadCase::name`]).
    pub case: String,
    /// The material's report name (`PETG`), or `none` (no material: `E0804` at check
    /// time, so a run never gets here without one).
    pub material: String,
    /// The print model in one line (`fdm: 2 × 0.45 mm walls, 20 % infill` / `solid`).
    pub print: String,
    /// The outcome.
    pub outcome: FemRunOutcome,
    /// Wall-clock time of this run (lowering + analysis) — measured and reported only
    /// (D12); never part of a deterministic report.
    pub elapsed: Duration,
}

/// Why a load case cannot be analysed, found WITHOUT geometry (check time).
#[derive(Clone, Debug, PartialEq)]
pub enum FemPrecheckError {
    /// The part has no material (`E0804`): FEM never assumes one.
    NoMaterial,
    /// An assembly member has no material (`E0804`).
    MemberNoMaterial {
        /// The member's name.
        member: String,
    },
    /// An assembly member has no process (`E0812`).
    MemberNoProcess {
        /// The member's name.
        member: String,
    },
    /// An assembly load case on fewer than two structural members (`E0815`; a
    /// `reference(…)` member is environment, not structure).
    TooFewMembers {
        /// How many it has.
        found: usize,
    },
    /// The part resolves to NO process (`E0812`): FEM never assumes one either — a
    /// silent "100 % solid" would overstate a sparse-infill print's strength.
    NoProcess,
    /// The forces on ONE region cancel (`E0802`): their net is zero, so the case would
    /// report a ~0 MPa false pass (A8). Opposite forces on different regions are fine.
    CancellingForces {
        /// The region's force names, in source order.
        names: Vec<String>,
    },
    /// [`FemCase::precheck`] rejected the case data (`E0801` / `E0802` / `E0803`).
    Invalid(FemInvalid),
}

/// The forces of `lc` whose NET on one region (the same region solid) is zero within a
/// relative `1e-9` of their summed magnitudes — `(names)` per such region, in source
/// order of the region's first force.
pub fn cancelling_forces(lc: &FemLoadCase) -> Vec<Vec<String>> {
    let mut regions: Vec<crate::ir::ShapeId> = Vec::new();
    for f in &lc.forces {
        if !regions.contains(&f.region) {
            regions.push(f.region);
        }
    }
    regions
        .into_iter()
        .filter_map(|r| {
            let on: Vec<&crate::ir::FemForceRef> =
                lc.forces.iter().filter(|f| f.region == r).collect();
            let mut net = [0.0f64; 3];
            let mut magnitude = 0.0;
            for f in &on {
                for (n, c) in net.iter_mut().zip(f.force) {
                    *n += c;
                }
                magnitude += f.force.iter().map(|c| c * c).sum::<f64>().sqrt();
            }
            let net = net.iter().map(|c| c * c).sum::<f64>().sqrt();
            (on.len() > 1 && magnitude > 0.0 && net <= 1e-9 * magnitude)
                .then(|| on.iter().map(|f| f.name.clone()).collect())
        })
        .collect()
}

/// The FEM material of a resolved part, or `None` without a material.
pub fn fem_material(pm: &PartManufacturing) -> Option<FemMaterial> {
    let m = pm.material?.fem_inputs();
    Some(FemMaterial {
        name: m.name.to_string(),
        youngs_modulus: m.youngs_modulus,
        poisson_ratio: m.poisson_ratio,
        tensile_strength_xy: m.tensile_strength_xy,
        tensile_strength_z: m.tensile_strength_z,
    })
}

/// The print model of a resolved part: its FDM settings (perimeters, line width,
/// infill, infill exponent; build axis = the part's print orientation `print_up`, W7 B7
/// — part-local `+Z` by default) when it is printed FDM, else (a resolved non-FDM
/// process: machined, cast, …) a fully solid part. A part with NO process never gets
/// here: it is `E0812` at check time.
pub fn fem_print(pm: &PartManufacturing) -> FemPrint {
    match &pm.fdm {
        Some(fdm) => {
            let p = fdm.fem_print_inputs();
            FemPrint {
                perimeters: p.perimeters,
                line_width: p.line_width,
                infill: p.infill,
                infill_exponent: p.infill_exponent,
                build_axis: pm.print_up,
            }
        }
        None => FemPrint::solid(),
    }
}

/// The print model in one report line.
pub fn describe_print(pm: &PartManufacturing) -> String {
    match &pm.fdm {
        Some(_) => {
            let p = fem_print(pm);
            // (A re-oriented part names its build direction; the default `+Z` keeps the
            // pre-W7 line.)
            let up = if pm.print_up == crate::process::BUILD_AXIS {
                String::new()
            } else {
                format!(", printed up {}", crate::process::describe_up(pm.print_up))
            };
            format!(
                "fdm: {} × {} mm walls, {} % infill{up}",
                p.perimeters,
                crate::ir::format_value(p.line_width),
                crate::ir::format_value((p.infill * 1000.0).round() / 10.0)
            )
        }
        None => match pm.process {
            Some(p) => format!("solid ({})", p.ident()),
            None => "no process".to_string(),
        },
    }
}

/// Assemble the backend case for `lc` from its geometry handles (`part`, then one
/// handle per fixture, then one per force, in source order).
fn assemble_case(
    lc: &FemLoadCase,
    pm: &PartManufacturing,
    material: FemMaterial,
    part: Handle,
    regions: &[Handle],
    limits: &FemLimits,
    vtu: Option<PathBuf>,
) -> FemCase {
    let region = |i: usize| regions.get(i).copied().unwrap_or(Handle(0));
    FemCase {
        name: lc.name.clone(),
        part,
        fixtures: lc
            .fixtures
            .iter()
            .enumerate()
            .map(|(i, f)| FemFixture {
                name: f.name.clone(),
                region: region(i),
            })
            .collect(),
        forces: lc
            .forces
            .iter()
            .enumerate()
            .map(|(i, f)| FemForce {
                name: f.name.clone(),
                region: region(lc.fixtures.len() + i),
                force: f.force,
            })
            .collect(),
        material,
        print: fem_print(pm),
        mesh: FemMeshSpec {
            size: lc.mesh_size,
            ..FemMeshSpec::default()
        },
        limits: limits.clone(),
        vtu,
    }
}

/// Validate load case `id` with NO geometry (what `datum check` runs, through the
/// evaluator): the part has a process and a material, no region's forces cancel, and
/// [`FemCase::precheck`] accepts the case data (a fixture, a nonzero force, a positive
/// mesh size, the material and print numbers in range). The geometry handles are placeholders — precheck never reads
/// them. A missing material is reported first; the case data is still checked with
/// a placeholder material, so one run reports both.
pub fn precheck_case(
    design: &Design,
    resolver: &ManufacturingResolver<'_>,
    id: FemCaseId,
) -> Vec<FemPrecheckError> {
    let Some(lc) = design.fem_cases.get(id.0) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let pm = if lc.assembly.is_some() {
        // Every member resolves its own material and process.
        let graph = crate::assembly::build_graph_for(design, lc.part);
        let names = crate::assembly::member_display_names(design, &graph);
        let members = fem_members(design, lc.part);
        if members.len() < 2 {
            out.push(FemPrecheckError::TooFewMembers {
                found: members.len(),
            });
        }
        for &(i, shape) in &members {
            let m = resolver.part(shape);
            let member = names.get(i).cloned().unwrap_or_default();
            if m.material.is_none() {
                out.push(FemPrecheckError::MemberNoMaterial {
                    member: member.clone(),
                });
            }
            if m.process.is_none() {
                out.push(FemPrecheckError::MemberNoProcess { member });
            }
        }
        // The case data is checked with the first member's numbers (or placeholders).
        let first = members.first().map_or(lc.part, |&(_, s)| s);
        let mut pm = resolver.part(first);
        if pm.material.is_none() {
            pm.material = crate::material::MATERIALS.first();
        }
        if pm.process.is_none() {
            pm.process = Some(crate::process::BuiltinProcess::CncMill);
        }
        pm
    } else {
        let pm = resolver.part(lc.part);
        if pm.process.is_none() {
            out.push(FemPrecheckError::NoProcess);
        }
        pm
    };
    for names in cancelling_forces(lc) {
        out.push(FemPrecheckError::CancellingForces { names });
    }
    let material = match fem_material(&pm) {
        Some(m) => m,
        None => {
            out.push(FemPrecheckError::NoMaterial);
            FemMaterial {
                name: "placeholder".to_string(),
                youngs_modulus: 1.0,
                poisson_ratio: 0.3,
                tensile_strength_xy: 1.0,
                tensile_strength_z: 1.0,
            }
        }
    };
    let n = lc.fixtures.len() + lc.forces.len();
    let regions = vec![Handle(0); n];
    let case = assemble_case(
        lc,
        &pm,
        material,
        Handle(0),
        &regions,
        &FemLimits::default(),
        None,
    );
    if let Err(e) = case.precheck() {
        out.push(FemPrecheckError::Invalid(e));
    }
    out
}

/// The report names of every load case, index-aligned with
/// [`Design::fem_cases`]: `(part, case, file stem)`.
///
/// The part is named like the rest of the CLI names deliverables: the `emit` whose
/// geometry it is, else its `assembly(a, b, …)` member name, else how the
/// `load_case(...)` call named it ([`FemLoadCase::part_label`]). The file stem
/// (`<part>-<case>`, the VTU file name) keeps only `[A-Za-z0-9_-]` and is
/// de-duplicated case-insensitively in case order (`-2`, `-3`, …) — deterministic.
pub fn fem_run_names(
    design: &Design,
    emits: &[EmittedDeliverable],
) -> Vec<(String, String, String)> {
    let mut taken: Vec<String> = Vec::new();
    design
        .fem_cases
        .iter()
        .map(|lc| {
            let part = emits
                .iter()
                .find(|e| e.shape == Some(lc.part))
                .map(|e| e.name.clone())
                .or_else(|| {
                    design
                        .member_names
                        .iter()
                        .find(|(id, _)| *id == lc.part)
                        .map(|(_, n)| n.clone())
                })
                .unwrap_or_else(|| lc.part_label.clone());
            let base: String = format!("{part}-{}", lc.name)
                .chars()
                .map(|c| {
                    if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                        c
                    } else {
                        '_'
                    }
                })
                .collect();
            let mut stem = base.clone();
            let mut k = 2;
            while taken.iter().any(|t| t.eq_ignore_ascii_case(&stem)) {
                stem = format!("{base}-{k}");
                k += 1;
            }
            taken.push(stem.clone());
            (part, lc.name.clone(), stem)
        })
        .collect()
}

/// Run load case `id` on `backend`: lower its part and every region in the part's own
/// frame, attach the resolved material + print model, and call
/// [`GeometryBackend::structural`]. `names` is the case's [`fem_run_names`] entry.
pub fn run_fem_case(
    design: &Design,
    backend: &mut impl GeometryBackend,
    resolver: &ManufacturingResolver<'_>,
    id: FemCaseId,
    names: &(String, String, String),
    opts: &FemRunOptions,
) -> FemCaseRun {
    let start = Instant::now();
    let pm = resolver.part(
        design
            .fem_cases
            .get(id.0)
            .map_or(crate::ir::ShapeId(0), |c| c.part),
    );
    let mut run = FemCaseRun {
        id,
        part: names.0.clone(),
        case: names.1.clone(),
        material: pm
            .material
            .map_or("none".to_string(), |m| m.name.to_string()),
        print: describe_print(&pm),
        outcome: FemRunOutcome::Failed(String::new()),
        elapsed: Duration::ZERO,
    };
    run.outcome = match design.fem_cases.get(id.0) {
        None => FemRunOutcome::Failed(format!("internal: no load case #{}", id.0)),
        Some(lc) if lc.assembly.is_some() => {
            run.material = "per member".to_string();
            run.print = "per member".to_string();
            run_assembly_case(design, backend, resolver, lc, names, opts)
        }
        Some(lc) => run_case(design, backend, lc, &pm, names, opts),
    };
    run.elapsed = start.elapsed();
    run
}

fn run_case(
    design: &Design,
    backend: &mut impl GeometryBackend,
    lc: &FemLoadCase,
    pm: &PartManufacturing,
    names: &(String, String, String),
    opts: &FemRunOptions,
) -> FemRunOutcome {
    let Some(material) = fem_material(pm) else {
        return FemRunOutcome::Failed(format!("part `{}` has no material (E0804)", names.0));
    };
    if pm.process.is_none() {
        return FemRunOutcome::Failed(format!("part `{}` has no process (E0812)", names.0));
    }
    if !cancelling_forces(lc).is_empty() {
        return FemRunOutcome::Failed("forces on one region cancel (E0802)".to_string());
    }
    let mut lower = |id, what: &str| {
        lower_shape_to(design, backend, id)
            .map(|(h, _)| h)
            .map_err(|diags| {
                let why = diags
                    .first()
                    .map(|d| d.message.clone())
                    .unwrap_or_else(|| "unknown lowering failure".to_string());
                format!("the {what} could not be built: {why}")
            })
    };
    let part = match lower(lc.part, "part") {
        Ok(h) => h,
        Err(e) => return FemRunOutcome::Failed(e),
    };
    let mut regions = Vec::with_capacity(lc.fixtures.len() + lc.forces.len());
    let shapes = lc
        .fixtures
        .iter()
        .map(|f| (f.region, &f.name))
        .chain(lc.forces.iter().map(|f| (f.region, &f.name)));
    for (shape, name) in shapes {
        match lower(shape, &format!("region `{name}`")) {
            Ok(h) => regions.push(h),
            Err(e) => return FemRunOutcome::Failed(e),
        }
    }
    let vtu = opts
        .vtu_dir
        .as_ref()
        .map(|d| d.join(format!("{}.vtu", names.2)));
    let case = assemble_case(lc, pm, material, part, &regions, &opts.limits, vtu);
    match backend.structural(&case) {
        Ok(o) => FemRunOutcome::Outcome(o),
        Err(e) => FemRunOutcome::Failed(e.message),
    }
}

// ---------------------------------------------------------------------------
// Assembly load cases
// ---------------------------------------------------------------------------

/// Default Coulomb friction of a `contact()` interface (mirrors
/// `datum_fem::assembly::DEFAULT_FRICTION`; a test in `datum-occt` keeps them equal):
/// printed PLA / PETG on itself is 0.3–0.5, the lower value slips more (the compliant,
/// safe side for stiffness).
pub const DEFAULT_FRICTION: f64 = 0.3;

/// A printed screw's default preload as a fraction of its core's tensile capacity
/// (`min(S_xy, S_z) · π/4 · d3²`): hand-tight, after the plastic has crept.
pub const PRINTED_SCREW_PRELOAD_FRACTION: f64 = 0.15;

/// A bought bolt's default preload as a fraction of the clamped member's in-plane
/// strength over the head's bearing ring: the plastic under the head, not the steel
/// screw, limits a bolt in a printed part.
pub const BOLT_BEARING_FRACTION: f64 = 0.25;

/// Young's modulus of a bought steel bolt, MPa.
pub const BOLT_STEEL_E: f64 = 210_000.0;

/// The contact distance as a multiple of the members' largest `running_clearance` (the
/// fit play a builder models), and its floor for members without an FDM process, mm.
pub const CONTACT_DISTANCE_FACTOR: f64 = 1.5;
/// See [`CONTACT_DISTANCE_FACTOR`].
pub const CONTACT_DISTANCE_FLOOR: f64 = 0.05;

/// How far past the HOLE thread's major radius (its groove roots) the receiver's fill
/// reaches, mm: inside the part, so the fill swallows the roots instead of grazing them.
pub const THREAD_FILL_MARGIN: f64 = 0.02;

/// A printed screw's threads modelled as CYLINDERS for FEM: the screw's thread region
/// replaced by a cylinder of `r_screw` over its thread length, the hole's grooves
/// filled to `r_hole_out` and bored smooth to `r_screw` — only where the receiver has
/// material round the hole (sampled along the axis), so a through hole's exit gets no
/// fill outside the part. Both surfaces then coincide: the thread zone ties them. `frame`
/// is the hole's world frame (`+Z` into the hole, `0` at its entry).
#[allow(clippy::too_many_arguments)]
fn smooth_threads(
    backend: &mut impl GeometryBackend,
    frame: &crate::assembly::Transform,
    (screw, receiver): (crate::geom::Handle, crate::geom::Handle),
    r_screw: f64,
    r_hole_out: f64,
    thread_length: f64,
    depth: f64,
    pitch: f64,
) -> crate::geom::GeometryResult<(crate::geom::Handle, crate::geom::Handle)> {
    use crate::assembly::Transform;
    let cyl = |backend: &mut _, r: f64, z0: f64, z1: f64| {
        let c = GeometryBackend::cylinder(backend, 2.0 * r, z1 - z0)?;
        crate::mechanism::place(
            backend,
            c,
            &frame.compose(&Transform::translation(0.0, 0.0, z0)),
        )
    };
    // (Everything of the thread goes first. Filled up instead, its crests would lie in the new cylinder and leave their
    // edges on it: the mesh would follow a helix that is no longer there.)
    let clear = cyl(backend, r_hole_out, 0.0, thread_length)?;
    let bare = backend.cut(screw, clear)?;
    let fill = cyl(backend, r_screw, 0.0, thread_length)?;
    // (A screw without a head is nothing but its thread.)
    let screw = if backend.volume(bare)? > 0.0 {
        backend.fuse(bare, fill)?
    } else {
        fill
    };
    // How deep the receiver's material reaches round the hole (4 directions, steps of
    // half a pitch): the fill stops where any direction leaves the part.
    let probe_r = r_hole_out + 0.5;
    let step = (0.5 * pitch).max(0.1);
    let mut reach = 0.0;
    let mut s = 0.5 * step;
    while s < depth {
        let pts: Vec<[f64; 3]> = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]]
            .iter()
            .map(|[x, y]| frame.apply([probe_r * x, probe_r * y, s]))
            .collect();
        let classes = backend.classify_points(receiver, &pts, 1e-6)?;
        if classes.contains(&crate::geom::PointClass::Outside) {
            break;
        }
        reach = (s + 0.5 * step).min(depth);
        s += step;
    }
    if reach <= 0.0 {
        return Ok((screw, receiver));
    }
    let tube = cyl(backend, r_hole_out, 0.0, reach)?;
    let filled = backend.fuse(receiver, tube)?;
    let bore = cyl(backend, r_screw, -pitch - 1.0, reach)?;
    let receiver = backend.cut(filled, bore)?;
    Ok((screw, receiver))
}

/// The analysable members of an assembly load case's part: its leaf members in the
/// assembly graph's order, `reference(…)` members left out (environment, never
/// structure). `(graph member index, shape)`.
pub fn fem_members(design: &Design, root: crate::ir::ShapeId) -> Vec<(usize, crate::ir::ShapeId)> {
    let graph = crate::assembly::build_graph_for(design, root);
    graph
        .parts
        .iter()
        .filter(|p| !design.is_reference(p.shape))
        .map(|p| (p.index, p.shape))
        .collect()
}

fn run_assembly_case(
    design: &Design,
    backend: &mut impl GeometryBackend,
    resolver: &ManufacturingResolver<'_>,
    lc: &FemLoadCase,
    names: &(String, String, String),
    opts: &FemRunOptions,
) -> FemRunOutcome {
    match assemble_assembly_case(design, backend, resolver, lc, names, opts) {
        Ok(case) => match backend.structural_assembly(&case) {
            Ok(o) => FemRunOutcome::Outcome(o),
            Err(e) => FemRunOutcome::Failed(e.message),
        },
        Err(AssemblyCaseError::Failed(msg)) => FemRunOutcome::Failed(msg),
        Err(AssemblyCaseError::Invalid(inv)) => FemRunOutcome::Outcome(FemOutcome::Invalid(inv)),
    }
}

enum AssemblyCaseError {
    Failed(String),
    Invalid(crate::geom::FemInvalid),
}

/// Build the backend's [`crate::geom::FemAssemblyCase`]: every member lowered at its
/// SOLVED pose (the assembly's own lowering), its resolved material and print model
/// (the build axis turned by its pose), the regions in the assembly frame, and the
/// connectors that geometry cannot show: printed screws and bolts (fasteners), glue /
/// panel mounts (bonded pairs). Every other connector's touching faces are found
/// geometrically by the solver.
fn assemble_assembly_case(
    design: &Design,
    backend: &mut impl GeometryBackend,
    resolver: &ManufacturingResolver<'_>,
    lc: &FemLoadCase,
    names: &(String, String, String),
    opts: &FemRunOptions,
) -> Result<crate::geom::FemAssemblyCase, AssemblyCaseError> {
    use crate::geom::{
        FemAssemblyCase, FemFastener, FemFastenerKind, FemInterfaceModel, FemInvalid, FemMember,
    };
    use crate::ir::{ConnectorKind, FemInterface};
    let failed = |m: String| AssemblyCaseError::Failed(m);
    let root = lc.part;
    let graph = crate::assembly::build_graph_for(design, root);
    let solved = crate::assembly::solve(design, &graph);
    let lower_err = |what: &str, diags: Vec<crate::diag::Diagnostic>| {
        let why = diags
            .first()
            .map(|d| d.message.clone())
            .unwrap_or_else(|| "unknown lowering failure".to_string());
        failed(format!("the {what} could not be built: {why}"))
    };
    let (_, placements) =
        lower_shape_to(design, backend, root).map_err(|d| lower_err("assembly", d))?;
    let display = crate::assembly::member_display_names(design, &graph);
    // Graph member index → FEM member index.
    let mut index_of: Vec<Option<usize>> = vec![None; graph.parts.len()];
    let mut members: Vec<FemMember> = Vec::new();
    let mut clearance: f64 = 0.0;
    for p in &graph.parts {
        if design.is_reference(p.shape) {
            continue;
        }
        let name = display.get(p.index).cloned().unwrap_or_default();
        let handle = crate::geom::placement_of(&placements, p.shape)
            .ok_or_else(|| failed(format!("member `{name}` was not placed by the assembly")))?;
        let pm = resolver.part(p.shape);
        let material = fem_material(&pm)
            .ok_or_else(|| failed(format!("member `{name}` has no material (E0804)")))?;
        if pm.process.is_none() {
            return Err(failed(format!("member `{name}` has no process (E0812)")));
        }
        let mut print = fem_print(&pm);
        if let Some(pose) = solved.placement(p.index) {
            print.build_axis = pose.apply_dir(print.build_axis);
        }
        if let Some(fdm) = &pm.fdm {
            clearance = clearance.max(fdm.running_clearance.value);
        }
        index_of[p.index] = Some(members.len());
        members.push(FemMember {
            name,
            part: handle,
            material,
            print,
        });
    }
    let mut fasteners: Vec<FemFastener> = Vec::new();
    let mut bonded: Vec<(usize, usize)> = Vec::new();
    let (mut n_screw, mut n_bolt) = (0usize, 0usize);
    for e in &graph.edges {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        let (Some(a), Some(b)) = (index_of[e.a], index_of[e.b]) else {
            continue; // a reference member: environment, not structure
        };
        match conn.kind {
            ConnectorKind::Glued | ConnectorKind::PanelMount => bonded.push((a.min(b), a.max(b))),
            ConnectorKind::Screw { screw } => {
                n_screw += 1;
                let name = format!("screw-{n_screw}");
                let spec = design
                    .screws
                    .get(screw)
                    .ok_or_else(|| failed("internal: no screw".into()))?;
                let (Some(hole), Some(thread)) = (
                    design.threads.get(spec.hole),
                    design.threads.get(spec.thread),
                ) else {
                    return Err(failed("internal: a screw without its threads".into()));
                };
                // `conn.a` is the hole's interface (member e.a), `conn.b` the thread's.
                let frame =
                    crate::assembly::world_interface_frame(design, &graph, &solved, conn.a, e.a)
                        .ok_or_else(|| {
                            AssemblyCaseError::Invalid(FemInvalid::Fastener {
                                name: name.clone(),
                                detail: "its hole's frame cannot be derived".to_string(),
                            })
                        })?;
                use crate::printed_thread::feature_radii;
                let screw_r = feature_radii(thread);
                let hole_r = feature_radii(hole);
                let pm = resolver.part(graph.parts[e.b].shape);
                let core = std::f64::consts::PI * screw_r.bottom * screw_r.bottom;
                let preload = fem_material(&pm).map_or(0.0, |m| {
                    PRINTED_SCREW_PRELOAD_FRACTION
                        * m.tensile_strength_xy.min(m.tensile_strength_z)
                        * core
                });
                // The threads as their engaged CYLINDERS (the helices would cost the mesh
                // more than the whole part, and the zone is tied anyway).
                // The screw at its MAJOR radius (a shank of that diameter continues it without
                // a step), the hole bored to the same radius: the two surfaces coincide.
                let r_s = screw_r.major;
                let (screw_h, hole_h) = (members[b].part, members[a].part);
                let smoothed = smooth_threads(
                    backend,
                    &frame,
                    (screw_h, hole_h),
                    r_s,
                    hole_r.major + THREAD_FILL_MARGIN,
                    thread.length,
                    hole.length,
                    hole.pitch,
                )
                .map_err(|e| {
                    AssemblyCaseError::Invalid(FemInvalid::Fastener {
                        name: name.clone(),
                        detail: format!("its threads could not be modelled as cylinders: {e}"),
                    })
                })?;
                members[b].part = smoothed.0;
                members[a].part = smoothed.1;
                fasteners.push(FemFastener {
                    name,
                    kind: FemFastenerKind::PrintedScrew {
                        screw: b,
                        receiver: a,
                    },
                    origin: frame.trans,
                    axis: frame.z_axis(),
                    engaged: spec.engaged,
                    radius: screw_r.major.max(hole_r.major) + 0.05,
                    tie_tolerance: 0.5 * thread.pitch.max(hole.pitch) + 0.1,
                    preload,
                });
            }
            ConnectorKind::Bolted { fastener }
            | ConnectorKind::BoltedWithWasher { fastener, .. } => {
                n_bolt += 1;
                let name = format!("bolt-{n_bolt}");
                let invalid = |detail: &str| {
                    AssemblyCaseError::Invalid(FemInvalid::Fastener {
                        name: name.clone(),
                        detail: detail.to_string(),
                    })
                };
                if !crate::assembly::connector_is_located(design, conn) {
                    return Err(invalid(
                        "an un-located bolt has no mate frame to place its axis on (give both \
                         interfaces a locator, LANGUAGE.md §9.1)",
                    ));
                }
                let part = design
                    .standard_parts
                    .get(fastener)
                    .ok_or_else(|| failed("internal: no fastener".into()))?;
                let dim = |k: &str| part.dimensions.get(k).map(|q| q.value);
                let (Some(d), Some(length), Some(pitch), Some(dk)) = (
                    dim("nominal"),
                    dim("length"),
                    dim("pitch"),
                    dim("head_diameter"),
                ) else {
                    return Err(invalid("its norm dimensions are incomplete"));
                };
                let solids = [e.a, e.b]
                    .map(|m| crate::geom::placement_of(&placements, graph.parts[m].shape));
                let pose = crate::assembly_export::fastener_pose(
                    design, &graph, &solved, e, part, solids, backend,
                )
                .map_err(|why| invalid(&why))?;
                let w =
                    crate::assembly::world_interface_frame(design, &graph, &solved, conn.a, e.a)
                        .ok_or_else(|| invalid("its mate frame cannot be derived"))?;
                let up = w.z_axis();
                let axis = [-up[0], -up[1], -up[2]];
                let bearing = pose.apply([0.0, 0.0, length - conn.washer_thickness(design)]);
                let tip = pose.apply([0.0, 0.0, 0.0]);
                let along =
                    |p: [f64; 3]| (0..3).map(|k| (p[k] - w.trans[k]) * axis[k]).sum::<f64>();
                let head_offset = -along(bearing);
                let engaged = along(tip);
                if !(head_offset > 0.0 && engaged > 0.0) {
                    return Err(invalid(
                        "its shank does not reach from the clamped member into the base member",
                    ));
                }
                let stress_d = d - 0.9382 * pitch;
                let stress_area = std::f64::consts::PI / 4.0 * stress_d * stress_d;
                let stiffness = BOLT_STEEL_E * stress_area / (head_offset + 0.4 * d);
                let hole_radius = 0.5 * d + 0.2;
                let head_radius = 0.5 * dk;
                let ring = std::f64::consts::PI * (head_radius.powi(2) - hole_radius.powi(2));
                let pm = resolver.part(graph.parts[e.b].shape);
                let preload = fem_material(&pm).map_or(0.0, |m| {
                    BOLT_BEARING_FRACTION * m.tensile_strength_xy * ring.max(0.0)
                });
                fasteners.push(FemFastener {
                    name,
                    kind: FemFastenerKind::Bolt {
                        head: b,
                        base: a,
                        stiffness,
                        head_radius,
                        hole_radius,
                        head_offset,
                    },
                    origin: w.trans,
                    axis,
                    engaged,
                    radius: 0.6 * d + 0.3,
                    tie_tolerance: 0.5 * pitch + 0.1,
                    preload,
                });
            }
            _ => {}
        }
    }
    bonded.sort_unstable();
    bonded.dedup();
    let mut lower = |id, what: &str| {
        lower_shape_to(design, backend, id)
            .map(|(h, _)| h)
            .map_err(|d| lower_err(what, d))
    };
    let mut fixtures = Vec::with_capacity(lc.fixtures.len());
    for f in &lc.fixtures {
        fixtures.push(crate::geom::FemFixture {
            name: f.name.clone(),
            region: lower(f.region, &format!("region `{}`", f.name))?,
        });
    }
    let mut forces = Vec::with_capacity(lc.forces.len());
    for f in &lc.forces {
        forces.push(crate::geom::FemForce {
            name: f.name.clone(),
            region: lower(f.region, &format!("region `{}`", f.name))?,
            force: f.force,
        });
    }
    let interface = match lc.assembly.map(|a| a.interface) {
        Some(FemInterface::Tied) => FemInterfaceModel::Tied,
        Some(FemInterface::Contact { friction }) => FemInterfaceModel::Contact {
            friction: friction.unwrap_or(DEFAULT_FRICTION),
        },
        None => FemInterfaceModel::Contact {
            friction: DEFAULT_FRICTION,
        },
    };
    Ok(FemAssemblyCase {
        name: lc.name.clone(),
        members,
        fixtures,
        forces,
        interface,
        bonded,
        fasteners,
        contact_distance: (CONTACT_DISTANCE_FACTOR * clearance).max(CONTACT_DISTANCE_FLOOR),
        mesh: FemMeshSpec {
            size: lc.mesh_size,
            ..FemMeshSpec::default()
        },
        limits: opts.limits.clone(),
        vtu: opts
            .vtu_dir
            .as_ref()
            .map(|d| d.join(format!("{}.vtu", names.2))),
    })
}

/// Run every load case of `design`, in [`Design::fem_cases`] order.
pub fn run_fem_cases(
    design: &Design,
    backend: &mut impl GeometryBackend,
    emits: &[EmittedDeliverable],
    opts: &FemRunOptions,
) -> Vec<FemCaseRun> {
    let resolver = design.manufacturing_resolver();
    let names = fem_run_names(design, emits);
    (0..design.fem_cases.len())
        .map(|i| run_fem_case(design, backend, &resolver, FemCaseId(i), &names[i], opts))
        .collect()
}

mod springs;
pub use springs::{check_springs, SpringFemCheck, SpringFemReport};
