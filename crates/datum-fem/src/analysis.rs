//! The engine entry points and the mesh-convergence gate.
//!
//! [`Engine::analyze`] solves the problem at the mesh size `h` and again at
//! `h × refinement` and compares the maximum von Mises stress, the maximum
//! interlayer equivalent stress (`√(max(σn,0)² + 3τ²)` on the layer plane,
//! see [`crate::solve`]) and the maximum deflection.
//!
//! ## The one-sided (conservative) gate
//!
//! This is approximate FEM by the user's decision (D1: "approximately …
//! with assumptions like 20 % infill"), so the gate accepts a result that is
//! provably on the safe side and only refuses a number that could be on the
//! unsafe side. Per quantity, with `δ` the signed change from the base to the
//! refined mesh and `t` its tolerance:
//!
//! | change | verdict | reported value |
//! |---|---|---|
//! | `|δ| ≤ t` | settled | the larger of the two |
//! | `δ < −t` (shrinks under refinement) | accepted: **mesh-limited upper bound** | the larger (= base-mesh) value |
//! | `δ > t` (grows under refinement) | **NON-CONVERGED** (INDETERMINATE) | none |
//!
//! * A **growing** stress is the signature of a singularity (sharp
//!   re-entrant corner, point-like load, clamp rim) or an unresolved
//!   concentration: it has no finite answer, so no number is ever reported;
//!   [`NonConvergence::location`] names the spot to fillet.
//! * A **shrinking** stress or deflection means the base mesh was too coarse
//!   and erred on the safe side — typically the print-shell zone model, which
//!   converges from above ([`crate::PrintModel::resolving_mesh_size`]). The
//!   larger (base-mesh) value is an upper bound of the refined one, so it is
//!   reported, flagged [`Bound::MeshLimitedUpperBound`] for display (`datum
//!   simulate` prints it); refining the mesh tightens it.
//! * A growing deflection means the mesh is too coarse for the part's
//!   stiffness (or a point-like load): NON-CONVERGED.
//!
//! The reported values are therefore the envelope (maximum) of both meshes
//! for every quantity, never a value on the unsafe side; the safety factor is
//! computed from the envelope stresses ([`Reported::safety_factor`]).
//!
//! Stress changes are measured as changes of *utilization* (stress /
//! strength: von Mises / XY strength, interlayer equivalent / Z strength),
//! relative to the larger governing utilization of the two meshes. When a
//! stress governs this is its own relative change; a stress far below its
//! share of the strength (e.g. interlayer noise of 1 MPa next to a clamp in
//! a part loaded in-plane at 10 MPa) cannot trip the gate on noise. The
//! deflection change is relative to the larger of the two deflections.
//!
//! ## Fixture rim
//!
//! The gate judges stresses outside the fixture-rim exclusion zone (see
//! [`crate::solve`]); stresses inside it (the idealized clamp's singular
//! edge) are still reported: every reported stress is the maximum over the
//! whole part, and when the governing value lies in the rim zone the result
//! says so ([`Reported::fixture_rim_governs`]) — never a silently higher
//! safety factor.

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use crate::cache::ResultCache;
use crate::case::{FacetClassifier, NoClassifier};
use crate::error::FemError;
use crate::geom::Vec3;
use crate::material::{Material, Zone};
use crate::mesh::{CurvatureRefinement, CurvatureSizing, LocalSize};
use crate::solve::{
    solve_level, Extremum, FixtureExclusion, LayerPeak, Limits, Problem, SafetyFactor, Solution,
    StressDirection,
};
use crate::tools::Toolchain;

/// Default refinement factor: the second solve uses `0.6 × h` (about 4.6×
/// the elements). Large enough that a singular peak (growing like
/// `h^-0.46` at a 270° re-entrant edge) moves by ~25 %, small enough to
/// keep the cost of the gate bounded.
pub const DEFAULT_REFINEMENT: f64 = 0.6;

/// Default stress tolerance of the convergence gate: 10 % (of the governing
/// utilization) between `h` and the refined size. A smooth field on
/// second-order tetrahedra changes by a few percent at this refinement step;
/// a re-entrant-corner singularity grows by ~20–25 %.
pub const DEFAULT_STRESS_TOLERANCE: f64 = 0.10;

/// Default deflection tolerance: 5 % relative change of the maximum
/// deflection (a global quantity that converges much faster than stress).
pub const DEFAULT_DEFLECTION_TOLERANCE: f64 = 0.05;

/// Mesh-convergence gate settings.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ConvergencePolicy {
    /// Refined size factor, `0 < refinement < 1` ([`DEFAULT_REFINEMENT`]).
    pub refinement: f64,
    /// Stress tolerance `t` for von Mises and layer-normal stress
    /// ([`DEFAULT_STRESS_TOLERANCE`]).
    pub stress_tolerance: f64,
    /// Deflection tolerance `t` ([`DEFAULT_DEFLECTION_TOLERANCE`]).
    pub deflection_tolerance: f64,
}

impl Default for ConvergencePolicy {
    fn default() -> ConvergencePolicy {
        ConvergencePolicy {
            refinement: DEFAULT_REFINEMENT,
            stress_tolerance: DEFAULT_STRESS_TOLERANCE,
            deflection_tolerance: DEFAULT_DEFLECTION_TOLERANCE,
        }
    }
}

/// How the analysis is discretized and bounded.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Settings {
    /// Base (coarse) mesh size h, mm.
    pub mesh_size: f64,
    /// Local refinement boxes at the base level (e.g. around a small load
    /// region); the refined level scales each box's size by
    /// [`ConvergencePolicy::refinement`] like h. Part of the cache key.
    pub local_sizes: Vec<LocalSize>,
    /// Curvature-based local refinement of small fillets / holes / rounds
    /// (default on; [`CurvatureRefinement::at`] scales it per level like h).
    /// Part of the cache key.
    pub curvature: CurvatureRefinement,
    /// Element cap and per-subprocess timeout.
    pub limits: Limits,
    /// The convergence gate.
    pub convergence: ConvergencePolicy,
    /// Fixture exclusion zone (resolved once from the base size, so both
    /// levels evaluate the same region).
    pub exclusion: FixtureExclusion,
}

impl Settings {
    /// Defaults for a given base mesh size h (mm).
    pub fn with_mesh_size(mesh_size: f64) -> Settings {
        Settings {
            mesh_size,
            local_sizes: Vec::new(),
            curvature: CurvatureRefinement::default(),
            limits: Limits::default(),
            convergence: ConvergencePolicy::default(),
            exclusion: FixtureExclusion::MeshSize,
        }
    }
}

/// The quantity a convergence check is about.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum Quantity {
    /// Maximum von Mises (material) stress.
    MaxVonMises,
    /// Maximum interlayer equivalent stress.
    MaxInterlayer,
    /// Maximum deflection.
    MaxDeflection,
    /// An assembly's largest joint opening ([`crate::assembly`]).
    JointGap,
}

/// Why an analysis did not converge: a quantity GREW beyond its tolerance
/// under refinement (see the module docs).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NonConvergence {
    /// Which quantity grew (checked in the order max von Mises, max
    /// interlayer, max deflection; the first failure is reported). A
    /// stress: a singularity or unresolved concentration — fillet the corner
    /// or spread the load at `location`. Deflection: the mesh is too coarse
    /// (or the load is point-like).
    pub quantity: Quantity,
    /// Its value at the base size (MPa or mm).
    pub coarse: f64,
    /// Its value at the refined size (MPa or mm).
    pub refined: f64,
    /// The signed change `δ` (> `tolerance`), normalized as in the module docs.
    pub relative_change: f64,
    /// The tolerance it exceeded.
    pub tolerance: f64,
    /// Where it occurs on the refined mesh, mm.
    pub location: Vec3,
}

/// How exact a reported value is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Bound {
    /// Every quantity settled within its tolerance.
    Settled,
    /// At least one quantity shrank beyond its tolerance under refinement:
    /// the reported value is the base-mesh value, an upper bound (safe side)
    /// limited by the mesh. The flags say which.
    MeshLimitedUpperBound {
        /// Max von Mises is a mesh-limited upper bound.
        von_mises: bool,
        /// Max interlayer stress is a mesh-limited upper bound.
        interlayer: bool,
        /// Max deflection is a mesh-limited upper bound.
        deflection: bool,
    },
}

/// Signed changes from the base to the refined mesh, normalized as in the
/// module docs (positive = grew).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Changes {
    /// Von Mises change (relative to the governing utilization).
    pub von_mises: f64,
    /// Interlayer change (relative to the governing utilization).
    pub interlayer: f64,
    /// Deflection change (relative to the larger deflection).
    pub deflection: f64,
}

/// The measured values of a gated analysis: the envelope (maximum) of the
/// base and refined solves for every quantity, over the whole part (fixture
/// rim zone included).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reported {
    /// Max von Mises material stress, MPa, with the location of the level it came from.
    pub max_von_mises: Extremum,
    /// Max interlayer equivalent stress, with its layer-plane normal / shear.
    pub max_interlayer: LayerPeak,
    /// Max layer-normal stress outside the rim zone, MPa (informational;
    /// `≤ 0`: no tension across the layers).
    pub max_layer_normal: Extremum,
    /// Max layer-plane shear stress outside the rim zone, MPa (informational).
    pub max_layer_shear: Extremum,
    /// Safety factor from the envelope stresses:
    /// `min(S_xy / max_von_mises, S_z / max_interlayer)`, with the governing
    /// mode (xy / layer-normal / layer-shear).
    pub safety_factor: SafetyFactor,
    /// Max deflection, mm.
    pub max_deflection: Extremum,
    /// Settled, or a mesh-limited upper bound (print it).
    pub bound: Bound,
    /// The measured changes.
    pub changes: Changes,
    /// The governing stress lies in the fixture-rim exclusion zone: an
    /// idealized-clamp value (reported, not judged by the gate; print it).
    pub fixture_rim_governs: bool,
}

/// Outcome of the convergence gate.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Convergence {
    /// The gate passed (settled or a mesh-limited upper bound): the reported
    /// values are measurements.
    Converged(Box<Reported>),
    /// NON-CONVERGED: a quantity grew; no number is a measurement (INDETERMINATE).
    NonConverged(NonConvergence),
}

/// A convergence-gated analysis.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Analysis {
    /// The load case name.
    pub case: String,
    /// Gate outcome (and, when it passed, the reported values).
    pub convergence: Convergence,
    /// Solve at the base size h (fields for probing / VTU).
    pub coarse: Solution,
    /// Solve at `h × refinement` (fields for probing / VTU).
    pub refined: Solution,
    /// gmsh version used.
    pub gmsh_version: String,
    /// ccx version used.
    pub ccx_version: String,
    /// Wall-clock time of the whole analysis (both levels) when it was computed.
    pub elapsed: Duration,
    /// `true` when this value was loaded from the result cache (then
    /// `elapsed` is the original computation's time). A cached analysis
    /// carries every reported number but its [`Solution::field`]s are empty
    /// unless the engine caches fields ([`Engine::cache_fields`]; then the
    /// refined level's fields are kept).
    pub from_cache: bool,
    /// Why this freshly computed analysis could NOT be stored in the result
    /// cache (unwritable directory, over the size cap, …). Storing is best
    /// effort: a failed write never discards a finished result.
    pub cache_warning: Option<String>,
}

impl Analysis {
    /// The measured (envelope) values, or why there are none.
    pub fn result(&self) -> Result<&Reported, &NonConvergence> {
        match &self.convergence {
            Convergence::Converged(r) => Ok(r.as_ref()),
            Convergence::NonConverged(nc) => Err(nc),
        }
    }

    /// `true` when the gate passed (settled or upper bound).
    pub fn is_converged(&self) -> bool {
        matches!(self.convergence, Convergence::Converged(_))
    }

    /// `true` when the gate passed with a mesh-limited upper bound.
    pub fn is_upper_bound(&self) -> bool {
        match &self.convergence {
            Convergence::Converged(r) => matches!(r.bound, Bound::MeshLimitedUpperBound { .. }),
            Convergence::NonConverged(_) => false,
        }
    }
}

/// Signed change `(refined − coarse) / scale`; non-finite inputs or a NaN
/// give `+∞` (refused).
fn signed_change(coarse: f64, refined: f64, scale: f64) -> f64 {
    if coarse == refined {
        return 0.0;
    }
    if !coarse.is_finite() || !refined.is_finite() || !scale.is_finite() {
        return f64::INFINITY;
    }
    (refined - coarse) / scale.max(f64::MIN_POSITIVE)
}

/// The larger of two extrema (ties → the second).
fn envelope(a: Extremum, b: Extremum) -> Extremum {
    if a.value > b.value {
        a
    } else {
        b
    }
}

/// One level's whole-part maxima: (von Mises, from rim?), (interlayer, from rim?).
fn whole_part(s: &Solution) -> ((Extremum, bool), (LayerPeak, bool)) {
    let vm = match s.rim_max_von_mises {
        Some(r) if r.value > s.max_von_mises.value => (r, true),
        _ => (s.max_von_mises, false),
    };
    let il = match s.rim_max_interlayer {
        Some(r) if r.value > s.max_interlayer.value => (r, true),
        _ => (s.max_interlayer, false),
    };
    (vm, il)
}

/// Apply the one-sided gate to two solves of the same problem
/// (`material` supplies the strengths for utilization and the envelope
/// safety factor).
pub fn convergence(
    coarse: &Solution,
    refined: &Solution,
    policy: &ConvergencePolicy,
    material: &Material,
) -> Convergence {
    let (s_xy, s_z) = (material.tensile_strength_xy, material.tensile_strength_z);
    let u_vm = |s: &Solution| s.max_von_mises.value / s_xy;
    let u_il = |s: &Solution| s.max_interlayer.value / s_z;
    let governing = u_vm(coarse)
        .max(u_vm(refined))
        .max(u_il(coarse))
        .max(u_il(refined));
    let changes = Changes {
        von_mises: signed_change(u_vm(coarse), u_vm(refined), governing),
        interlayer: signed_change(u_il(coarse), u_il(refined), governing),
        deflection: signed_change(
            coarse.max_deflection.value,
            refined.max_deflection.value,
            coarse
                .max_deflection
                .value
                .max(refined.max_deflection.value),
        ),
    };
    let checks = [
        (
            Quantity::MaxVonMises,
            changes.von_mises,
            policy.stress_tolerance,
            (coarse.max_von_mises.value, refined.max_von_mises.value),
            refined.max_von_mises.location,
        ),
        (
            Quantity::MaxInterlayer,
            changes.interlayer,
            policy.stress_tolerance,
            (coarse.max_interlayer.value, refined.max_interlayer.value),
            refined.max_interlayer.location,
        ),
        (
            Quantity::MaxDeflection,
            changes.deflection,
            policy.deflection_tolerance,
            (coarse.max_deflection.value, refined.max_deflection.value),
            refined.max_deflection.location,
        ),
    ];
    for (quantity, change, tolerance, (c, r), location) in checks {
        // Grows beyond the tolerance (or NaN: `change <= tolerance` is false).
        let within = change <= tolerance;
        if !within {
            return Convergence::NonConverged(NonConvergence {
                quantity,
                coarse: c,
                refined: r,
                relative_change: change,
                tolerance,
                location,
            });
        }
    }
    let shrunk = |change: f64, tolerance: f64| change < -tolerance;
    let (lim_vm, lim_il, lim_d) = (
        shrunk(changes.von_mises, policy.stress_tolerance),
        shrunk(changes.interlayer, policy.stress_tolerance),
        shrunk(changes.deflection, policy.deflection_tolerance),
    );
    let bound = if lim_vm || lim_il || lim_d {
        Bound::MeshLimitedUpperBound {
            von_mises: lim_vm,
            interlayer: lim_il,
            deflection: lim_d,
        }
    } else {
        Bound::Settled
    };
    let ((vm_c, vm_c_rim), (il_c, il_c_rim)) = whole_part(coarse);
    let ((vm_r, vm_r_rim), (il_r, il_r_rim)) = whole_part(refined);
    let (max_von_mises, vm_rim) = if vm_c.value > vm_r.value {
        (vm_c, vm_c_rim)
    } else {
        (vm_r, vm_r_rim)
    };
    let (max_interlayer, il_rim) = if il_c.value > il_r.value {
        (il_c, il_c_rim)
    } else {
        (il_r, il_r_rim)
    };
    let safety_factor =
        envelope_safety_factor(&max_von_mises, vm_rim, &max_interlayer, il_rim, s_xy, s_z);
    Convergence::Converged(Box::new(Reported {
        max_von_mises,
        max_interlayer,
        max_layer_normal: envelope(coarse.max_layer_normal, refined.max_layer_normal),
        max_layer_shear: envelope(coarse.max_layer_shear, refined.max_layer_shear),
        fixture_rim_governs: safety_factor.at_fixture_rim,
        safety_factor,
        max_deflection: envelope(coarse.max_deflection, refined.max_deflection),
        bound,
        changes,
    }))
}

/// `min(S_xy / σ_vm, S_z / σ_il)` from envelope stresses. Strengths are not
/// zone-scaled (strain equivalence, see [`crate::material`]), so this equals
/// the per-node minimum.
fn envelope_safety_factor(
    vm: &Extremum,
    vm_rim: bool,
    il: &LayerPeak,
    il_rim: bool,
    s_xy: f64,
    s_z: f64,
) -> SafetyFactor {
    let sf_vm = if vm.value > 0.0 {
        s_xy / vm.value
    } else {
        f64::INFINITY
    };
    let sf_il = if il.value > 0.0 {
        s_z / il.value
    } else {
        f64::INFINITY
    };
    if sf_il < sf_vm {
        SafetyFactor {
            value: sf_il,
            location: il.location,
            zone: il.zone,
            direction: il.mode(),
            stress: il.value,
            strength: s_z,
            at_fixture_rim: il_rim,
        }
    } else {
        SafetyFactor {
            value: sf_vm,
            location: vm.location,
            zone: vm.zone.unwrap_or(Zone::Shell),
            direction: StressDirection::InPlane,
            stress: vm.value,
            strength: s_xy,
            at_fixture_rim: vm_rim,
        }
    }
}

/// Validate analysis settings (the convergence policy, the curvature refinement, the
/// mesh options at the base level, the exclusion distance).
pub(crate) fn check_settings(settings: &Settings) -> Result<(), FemError> {
    check_policy(&settings.convergence)?;
    settings.curvature.check()?;
    crate::mesh::check_options(&crate::mesh::MeshOptions {
        size: settings.mesh_size,
        local: settings.local_sizes.clone(),
        curvature: settings.curvature.at(settings.mesh_size, 1.0),
        element_cap: settings.limits.element_cap,
        timeout: settings.limits.timeout,
    })?;
    if let FixtureExclusion::Distance(d) = settings.exclusion {
        if !(d.is_finite() && d >= 0.0) {
            return Err(FemError::invalid(format!(
                "fixture exclusion distance must be ≥ 0 mm, got {d}"
            )));
        }
    }
    Ok(())
}

fn check_policy(p: &ConvergencePolicy) -> Result<(), FemError> {
    if !(p.refinement.is_finite() && p.refinement > 0.0 && p.refinement < 1.0) {
        return Err(FemError::invalid(format!(
            "convergence refinement must be in (0, 1), got {}",
            p.refinement
        )));
    }
    for (name, t) in [
        ("stress", p.stress_tolerance),
        ("deflection", p.deflection_tolerance),
    ] {
        if !(t.is_finite() && t > 0.0) {
            return Err(FemError::invalid(format!(
                "{name} tolerance must be > 0, got {t}"
            )));
        }
    }
    Ok(())
}

/// Runs analyses: owns the toolchain, the scratch-directory policy and the
/// optional result cache.
#[derive(Debug, Clone)]
pub struct Engine {
    pub(crate) tools: Toolchain,
    pub(crate) work_root: Option<PathBuf>,
    pub(crate) keep_work_dirs: bool,
    pub(crate) cache: Option<ResultCache>,
    pub(crate) cache_fields: bool,
}

impl Engine {
    /// An engine using `tools`, scratch directories under the system temp
    /// dir (removed afterwards), and no cache.
    pub fn new(tools: Toolchain) -> Engine {
        Engine {
            tools,
            work_root: None,
            keep_work_dirs: false,
            cache: None,
            cache_fields: false,
        }
    }

    /// Put scratch directories (one per analysis, `datum-fem-*`) under `dir`.
    pub fn with_work_root(mut self, dir: impl Into<PathBuf>) -> Engine {
        self.work_root = Some(dir.into());
        self
    }

    /// Keep scratch directories (gmsh/ccx inputs, outputs and logs) for
    /// debugging instead of deleting them.
    pub fn keep_work_dirs(mut self, keep: bool) -> Engine {
        self.keep_work_dirs = keep;
        self
    }

    /// Look results up in / store them to `cache`.
    pub fn with_cache(mut self, cache: ResultCache) -> Engine {
        self.cache = Some(cache);
        self
    }

    /// Need the refined level's nodal fields (e.g. for a VTU export) even on a
    /// cache hit: entries are then stored with them, and a compact entry
    /// (numbers only — the default) counts as a miss. Off by default: compact
    /// entries are small.
    pub fn cache_fields(mut self, keep: bool) -> Engine {
        self.cache_fields = keep;
        self
    }

    /// The toolchain in use.
    pub fn tools(&self) -> &Toolchain {
        &self.tools
    }

    pub(crate) fn scratch(&self) -> Result<Scratch, FemError> {
        let root = self.work_root.clone().unwrap_or_else(std::env::temp_dir);
        std::fs::create_dir_all(&root)
            .map_err(|e| FemError::io(format!("create {}", root.display()), e))?;
        let dir = tempfile::Builder::new()
            .prefix("datum-fem-")
            .tempdir_in(&root)
            .map_err(|e| FemError::io(format!("create a scratch dir in {}", root.display()), e))?;
        Ok(Scratch {
            dir: Some(dir),
            keep: self.keep_work_dirs,
        })
    }

    /// Solve once at mesh size `h` (no convergence gate; the default
    /// [`CurvatureRefinement`] at `h`). The numbers of a single solve are NOT
    /// a measurement on their own: use [`Engine::analyze`] for obligations.
    /// Useful for diagnostics and VTU output at a chosen size.
    pub fn solve(
        &self,
        problem: &Problem<'_>,
        h: f64,
        exclusion: FixtureExclusion,
        limits: &Limits,
    ) -> Result<Solution, FemError> {
        self.solve_with(problem, h, exclusion, limits, &mut NoClassifier)
    }

    /// [`Engine::solve`] with a [`FacetClassifier`] answering the case's
    /// [`crate::FacetSelector::External`] selectors.
    pub fn solve_with(
        &self,
        problem: &Problem<'_>,
        h: f64,
        exclusion: FixtureExclusion,
        limits: &Limits,
        classifier: &mut dyn FacetClassifier,
    ) -> Result<Solution, FemError> {
        let scratch = self.scratch()?;
        let dir = scratch.path().join("solve");
        std::fs::create_dir_all(&dir)
            .map_err(|e| FemError::io(format!("create {}", dir.display()), e))?;
        solve_level(
            &self.tools,
            problem,
            h,
            &[],
            CurvatureRefinement::default().at(h, 1.0),
            exclusion.distance(h),
            limits,
            &dir,
            classifier,
        )
    }

    /// Solve at `settings.mesh_size` and at the refined size and apply the
    /// convergence gate. With a cache configured, an identical earlier
    /// request returns the stored analysis (`from_cache = true`, identical
    /// numbers).
    ///
    /// Errors: every [`FemError`] variant; a non-converged analysis is NOT an
    /// error (it is `Ok` with [`Convergence::NonConverged`]). A case with a
    /// [`crate::FacetSelector::External`] selector needs
    /// [`Engine::analyze_with`] ([`FemError::SelectorFailed`] here).
    pub fn analyze(
        &self,
        problem: &Problem<'_>,
        settings: &Settings,
    ) -> Result<Analysis, FemError> {
        self.analyze_with(problem, settings, &mut NoClassifier)
    }

    /// [`Engine::analyze`] with a [`FacetClassifier`] answering the case's
    /// [`crate::FacetSelector::External`] selectors (called once per such
    /// selector and mesh level; not called on a cache hit — the selector
    /// keys are part of the cache key).
    pub fn analyze_with(
        &self,
        problem: &Problem<'_>,
        settings: &Settings,
        classifier: &mut dyn FacetClassifier,
    ) -> Result<Analysis, FemError> {
        check_settings(settings)?;
        let key = self
            .cache
            .as_ref()
            .map(|_| crate::cache::cache_key(problem, settings, &self.tools));
        if let (Some(cache), Some(key)) = (&self.cache, &key) {
            if let Some(hit) = cache.load(key) {
                if !self.cache_fields || hit.refined.has_field() {
                    return Ok(hit);
                }
            }
        }
        let start = Instant::now();
        let scratch = self.scratch()?;
        let h = settings.mesh_size;
        let excl = settings.exclusion.distance(h);
        let coarse = level(
            &self.tools,
            problem,
            h,
            &settings.local_sizes,
            settings.curvature.at(h, 1.0),
            excl,
            settings,
            scratch.path(),
            "h0",
            classifier,
        )?;
        let r = settings.convergence.refinement;
        let h1 = h * r;
        let local1: Vec<LocalSize> = settings
            .local_sizes
            .iter()
            .map(|l| LocalSize {
                size: l.size * r,
                ..*l
            })
            .collect();
        let refined = level(
            &self.tools,
            problem,
            h1,
            &local1,
            settings.curvature.at(h1, r),
            excl,
            settings,
            scratch.path(),
            "h1",
            classifier,
        )?;
        let convergence = convergence(&coarse, &refined, &settings.convergence, problem.material);
        let mut analysis = Analysis {
            case: problem.case.name.clone(),
            convergence,
            coarse,
            refined,
            gmsh_version: self.tools.gmsh.version.clone(),
            ccx_version: self.tools.ccx.version.clone(),
            elapsed: start.elapsed(),
            from_cache: false,
            cache_warning: None,
        };
        // Best effort: a cache that cannot be written never costs the result.
        if let (Some(cache), Some(key)) = (&self.cache, &key) {
            if let Err(e) = cache.store(key, &analysis, self.cache_fields) {
                analysis.cache_warning = Some(e.to_string());
            }
        }
        Ok(analysis)
    }
}

#[allow(clippy::too_many_arguments)]
fn level(
    tools: &Toolchain,
    problem: &Problem<'_>,
    h: f64,
    local: &[LocalSize],
    curvature: Option<CurvatureSizing>,
    excl: f64,
    settings: &Settings,
    root: &Path,
    name: &str,
    classifier: &mut dyn FacetClassifier,
) -> Result<Solution, FemError> {
    let dir = root.join(name);
    std::fs::create_dir_all(&dir)
        .map_err(|e| FemError::io(format!("create {}", dir.display()), e))?;
    solve_level(
        tools,
        problem,
        h,
        local,
        curvature,
        excl,
        &settings.limits,
        &dir,
        classifier,
    )
}

/// A scratch directory that is deleted on drop unless `keep`.
pub(crate) struct Scratch {
    dir: Option<tempfile::TempDir>,
    keep: bool,
}

impl Scratch {
    pub(crate) fn path(&self) -> &Path {
        match &self.dir {
            Some(d) => d.path(),
            None => Path::new("."),
        }
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        if self.keep {
            if let Some(d) = self.dir.take() {
                let _ = d.keep();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::TetMesh;
    use crate::solve::{Field, Timings};

    const S_XY: f64 = 50.0;
    const S_Z: f64 = 30.0;

    fn material() -> Material {
        Material {
            name: "test".into(),
            youngs_modulus: 3500.0,
            poisson_ratio: 0.35,
            tensile_strength_xy: S_XY,
            tensile_strength_z: S_Z,
        }
    }

    fn ext(value: f64, x: f64) -> Extremum {
        Extremum {
            value,
            location: [x, 0.0, 0.0],
            zone: Some(Zone::Shell),
        }
    }

    /// An interlayer peak of pure layer-normal tension `value`.
    fn layer(value: f64, x: f64) -> LayerPeak {
        LayerPeak {
            value,
            normal: value,
            shear: 0.0,
            location: [x, 0.0, 0.0],
            zone: Zone::Shell,
        }
    }

    /// A solution with only the headline values set; `x` tags locations.
    fn sol(vm: f64, il: f64, defl: f64, x: f64) -> Solution {
        let zero = Duration::ZERO;
        Solution {
            mesh_size: 1.0,
            nodes: 0,
            elements: 0,
            shell_elements: 0,
            infill_elements: 0,
            mixed_elements: 0,
            exclusion_distance: 0.0,
            excluded_nodes: 0,
            max_von_mises: ext(vm, x),
            max_interlayer: layer(il, x),
            max_layer_normal: ext(il, x),
            max_layer_shear: ext(0.0, x),
            rim_max_von_mises: None,
            rim_max_interlayer: None,
            safety_factor: envelope_safety_factor(
                &ext(vm, x),
                false,
                &layer(il, x),
                false,
                S_XY,
                S_Z,
            ),
            max_deflection: Extremum {
                value: defl,
                location: [x, 1.0, 0.0],
                zone: None,
            },
            fixtures: Vec::new(),
            forces: Vec::new(),
            timings: Timings {
                mesh: zero,
                setup: zero,
                solve: zero,
                post: zero,
            },
            field: Field {
                mesh: TetMesh {
                    nodes: Vec::new(),
                    elements: Vec::new(),
                },
                shell_level: Vec::new(),
                zones: Vec::new(),
                displacement: Vec::new(),
                stress: Vec::new(),
                von_mises: Vec::new(),
                layer_normal: Vec::new(),
                layer_shear: Vec::new(),
                interlayer: Vec::new(),
                safety_factor: Vec::new(),
                excluded: Vec::new(),
            },
        }
    }

    fn gate(c: &Solution, r: &Solution) -> Convergence {
        convergence(c, r, &ConvergencePolicy::default(), &material())
    }

    #[test]
    fn settled_reports_the_larger_value() {
        let Convergence::Converged(rep) =
            gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(10.5, 1.0, 1.02, 1.0))
        else {
            panic!("expected converged");
        };
        assert_eq!(rep.bound, Bound::Settled);
        assert_eq!(rep.max_von_mises.value, 10.5);
        assert_eq!(rep.max_von_mises.location[0], 1.0);
        assert_eq!(rep.max_deflection.value, 1.02);
        assert_eq!(rep.safety_factor.value, S_XY / 10.5);
        assert!(!rep.fixture_rim_governs);
        assert!(rep.changes.von_mises > 0.0 && rep.changes.von_mises < 0.1);
    }

    #[test]
    fn shrinking_stress_is_a_mesh_limited_upper_bound() {
        // −20 %: the coarse (larger) value is reported and flagged.
        let Convergence::Converged(rep) = gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(8.0, 1.0, 1.0, 1.0))
        else {
            panic!("a shrinking stress is accepted conservatively");
        };
        assert_eq!(
            rep.bound,
            Bound::MeshLimitedUpperBound {
                von_mises: true,
                interlayer: false,
                deflection: false
            }
        );
        assert_eq!(rep.max_von_mises.value, 10.0);
        assert_eq!(rep.max_von_mises.location[0], 0.0);
        // The safety factor comes from the envelope (unsafe side never reported).
        assert_eq!(rep.safety_factor.value, S_XY / 10.0);
        assert_eq!(rep.safety_factor.direction, StressDirection::InPlane);
    }

    #[test]
    fn growing_stress_is_non_converged() {
        // +20 % (normalized by the larger utilization: 2/12 = 16.7 %).
        let Convergence::NonConverged(nc) =
            gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(12.0, 1.0, 1.0, 7.0))
        else {
            panic!("a growing stress must be refused");
        };
        assert_eq!(nc.quantity, Quantity::MaxVonMises);
        assert_eq!((nc.coarse, nc.refined), (10.0, 12.0));
        assert!(nc.relative_change > nc.tolerance);
        assert_eq!(nc.location[0], 7.0);
    }

    #[test]
    fn interlayer_noise_far_below_the_governing_stress_is_ignored() {
        // von Mises utilization 20/50 = 0.4; interlayer 0.2 → 1.0 MPa is a
        // utilization change of 0.027 / 0.4 = 6.7 %.
        let Convergence::Converged(rep) =
            gate(&sol(20.0, 0.2, 1.0, 0.0), &sol(20.0, 1.0, 1.0, 1.0))
        else {
            panic!("noise must not refuse");
        };
        assert_eq!(rep.bound, Bound::Settled);
        assert_eq!(rep.max_interlayer.value, 1.0);
    }

    #[test]
    fn governing_interlayer_growth_is_non_converged() {
        // Interlayer governs (13/30 > 12/50) and grows 30 %.
        let Convergence::NonConverged(nc) =
            gate(&sol(12.0, 10.0, 1.0, 0.0), &sol(12.0, 13.0, 1.0, 1.0))
        else {
            panic!("a growing governing interlayer stress must be refused");
        };
        assert_eq!(nc.quantity, Quantity::MaxInterlayer);
    }

    #[test]
    fn interlayer_governs_the_envelope_safety_factor() {
        let Convergence::Converged(rep) =
            gate(&sol(12.0, 12.0, 1.0, 0.0), &sol(12.0, 11.5, 1.0, 1.0))
        else {
            panic!("expected converged");
        };
        assert_eq!(rep.safety_factor.direction, StressDirection::LayerNormal);
        assert_eq!(rep.safety_factor.value, S_Z / 12.0);
        assert_eq!(rep.safety_factor.strength, S_Z);
        assert_eq!(rep.safety_factor.location[0], 0.0);
        // A shear-dominated interlayer peak reports the shear mode.
        let mut c = sol(12.0, 12.0, 1.0, 0.0);
        c.max_interlayer = LayerPeak {
            value: 12.0,
            normal: 0.0,
            shear: 12.0 / 3f64.sqrt(),
            location: [0.0; 3],
            zone: Zone::Shell,
        };
        let Convergence::Converged(rep) = gate(&c, &sol(12.0, 11.5, 1.0, 1.0)) else {
            panic!("expected converged");
        };
        assert_eq!(rep.safety_factor.direction, StressDirection::LayerShear);
    }

    #[test]
    fn a_higher_fixture_rim_stress_is_reported_and_flagged() {
        // The gated region peaks at 10 MPa; the clamp rim reads 13 MPa. The
        // gate judges 10 → 10.2 (settled) but the reported stress and the
        // safety factor come from the rim, flagged — never a silent higher SF.
        let mut c = sol(10.0, 1.0, 1.0, 0.0);
        c.rim_max_von_mises = Some(ext(13.0, -1.0));
        let mut r = sol(10.2, 1.0, 1.0, 1.0);
        r.rim_max_von_mises = Some(ext(12.5, -2.0));
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(rep.bound, Bound::Settled);
        assert_eq!(rep.max_von_mises.value, 13.0);
        assert_eq!(rep.safety_factor.value, S_XY / 13.0);
        assert!(rep.safety_factor.at_fixture_rim);
        assert!(rep.fixture_rim_governs);
        // A lower rim stress changes nothing.
        let mut c2 = sol(10.0, 1.0, 1.0, 0.0);
        c2.rim_max_von_mises = Some(ext(4.0, -1.0));
        let Convergence::Converged(rep) = gate(&c2, &sol(10.2, 1.0, 1.0, 1.0)) else {
            panic!("expected converged");
        };
        assert_eq!(rep.max_von_mises.value, 10.2);
        assert!(!rep.fixture_rim_governs);
    }

    #[test]
    fn deflection_rules() {
        // Grows 1.0 → 1.1 (9.1 % > 5 %): mesh too coarse, refused.
        let Convergence::NonConverged(nc) =
            gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(10.0, 1.0, 1.1, 1.0))
        else {
            panic!("a growing deflection must be refused");
        };
        assert_eq!(nc.quantity, Quantity::MaxDeflection);
        // Shrinks 1.0 → 0.9: the larger is reported as an upper bound.
        let Convergence::Converged(rep) =
            gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(10.0, 1.0, 0.9, 1.0))
        else {
            panic!("a shrinking deflection is accepted conservatively");
        };
        assert_eq!(rep.max_deflection.value, 1.0);
        assert_eq!(
            rep.bound,
            Bound::MeshLimitedUpperBound {
                von_mises: false,
                interlayer: false,
                deflection: true
            }
        );
    }

    #[test]
    fn non_finite_values_are_refused() {
        assert!(matches!(
            gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(f64::NAN, 1.0, 1.0, 1.0)),
            Convergence::NonConverged(_)
        ));
        assert!(matches!(
            gate(
                &sol(10.0, 1.0, 1.0, 0.0),
                &sol(10.0, 1.0, f64::INFINITY, 1.0)
            ),
            Convergence::NonConverged(_)
        ));
        assert_eq!(signed_change(1.0, 1.0, 0.0), 0.0);
        assert!((signed_change(1.0, 1.25, 1.25) - 0.2).abs() < 1e-12);
        assert!((signed_change(1.25, 1.0, 1.25) + 0.2).abs() < 1e-12);
    }
}
