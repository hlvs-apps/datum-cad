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
    let pm = resolver.part(lc.part);
    let mut out = Vec::new();
    if pm.process.is_none() {
        out.push(FemPrecheckError::NoProcess);
    }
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
pub use springs::{check_springs, SpringFemReport};
