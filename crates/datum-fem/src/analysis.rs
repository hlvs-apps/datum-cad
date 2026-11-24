//! The engine entry points and the mesh-convergence gate.
//!
//! [`Engine::analyze`] solves the problem at the mesh size `h` and again at
//! `h × refinement`. If the maximum von Mises stress, the governing safety
//! factor or the maximum deflection changes by more than its tolerance
//! between the two, the analysis is [`Convergence::NonConverged`] and names
//! where: a stress singularity (sharp re-entrant corner, point-like load)
//! grows without bound under refinement, so its number must never be used as
//! a measurement. Callers get the numbers only through
//! [`Analysis::result`], which refuses for a non-converged analysis.

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use crate::cache::ResultCache;
use crate::error::FemError;
use crate::geom::Vec3;
use crate::solve::{solve_level, FixtureExclusion, Limits, Problem, Solution};
use crate::tools::Toolchain;

/// Default refinement factor: the second solve uses `0.6 × h` (about 4.6×
/// the elements). Large enough that a singular peak (growing like
/// `h^-0.46` at a 270° re-entrant edge) moves by ~25 %, small enough to
/// keep the cost of the gate bounded.
pub const DEFAULT_REFINEMENT: f64 = 0.6;

/// Default stress tolerance of the convergence gate: 10 % relative change of
/// the maximum von Mises stress and of the governing safety factor between
/// `h` and the refined size. A smooth field on second-order tetrahedra
/// changes by a few percent at this refinement step; a singularity by ~25 %.
pub const DEFAULT_STRESS_TOLERANCE: f64 = 0.10;

/// Default deflection tolerance: 5 % relative change of the maximum
/// deflection (a global quantity that converges much faster than stress).
pub const DEFAULT_DEFLECTION_TOLERANCE: f64 = 0.05;

/// Mesh-convergence gate settings.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ConvergencePolicy {
    /// Refined size factor, `0 < refinement < 1` ([`DEFAULT_REFINEMENT`]).
    pub refinement: f64,
    /// Maximum relative change of max von Mises and of the safety factor
    /// ([`DEFAULT_STRESS_TOLERANCE`]).
    pub stress_tolerance: f64,
    /// Maximum relative change of the max deflection
    /// ([`DEFAULT_DEFLECTION_TOLERANCE`]).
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
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Settings {
    /// Base (coarse) mesh size h, mm.
    pub mesh_size: f64,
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
    /// Maximum von Mises stress.
    MaxVonMises,
    /// Governing safety factor.
    SafetyFactor,
    /// Maximum deflection.
    MaxDeflection,
}

/// Why an analysis did not converge.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NonConvergence {
    /// Which quantity failed to settle (checked in the order max von Mises,
    /// safety factor, max deflection; the first failure is reported).
    pub quantity: Quantity,
    /// Its value at the base size.
    pub coarse: f64,
    /// Its value at the refined size.
    pub refined: f64,
    /// `|refined − coarse| / |refined|`.
    pub relative_change: f64,
    /// The tolerance it exceeded.
    pub tolerance: f64,
    /// Where it occurs on the refined mesh, mm (for a stress singularity:
    /// the corner to fillet).
    pub location: Vec3,
}

impl NonConvergence {
    /// `true` when the stress grew under refinement (max von Mises or max
    /// deflection increased, or the safety factor dropped): the signature of
    /// a stress singularity or an unresolved concentration — report
    /// "add a fillet / spread the load" at [`NonConvergence::location`].
    ///
    /// `false` when it shrank: the coarse mesh was too coarse (typically
    /// for the print shell, see [`crate::PrintModel::resolving_mesh_size`]);
    /// the hint is "use a smaller mesh size". Either way the analysis is
    /// INDETERMINATE.
    pub fn grows(&self) -> bool {
        match self.quantity {
            Quantity::MaxVonMises | Quantity::MaxDeflection => self.refined > self.coarse,
            Quantity::SafetyFactor => self.refined < self.coarse,
        }
    }
}

/// Outcome of the convergence gate.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Convergence {
    /// All three quantities settled; relative changes reported.
    Converged {
        /// Relative change of max von Mises.
        stress_change: f64,
        /// Relative change of the safety factor.
        safety_factor_change: f64,
        /// Relative change of the max deflection.
        deflection_change: f64,
    },
    /// NON-CONVERGED: the numbers are not measurements (INDETERMINATE).
    NonConverged(NonConvergence),
}

/// A convergence-gated analysis.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Analysis {
    /// The load case name.
    pub case: String,
    /// Gate outcome.
    pub convergence: Convergence,
    /// Solve at the base size h.
    pub coarse: Solution,
    /// Solve at `h × refinement`. Its numbers are the reported result.
    pub refined: Solution,
    /// gmsh version used.
    pub gmsh_version: String,
    /// ccx version used.
    pub ccx_version: String,
    /// Wall-clock time of the whole analysis (both levels) when it was computed.
    pub elapsed: Duration,
    /// `true` when this value was loaded from the result cache (then
    /// `elapsed` is the original computation's time).
    pub from_cache: bool,
}

impl Analysis {
    /// The measured result (the refined solve), or the reason it is not one.
    pub fn result(&self) -> Result<&Solution, &NonConvergence> {
        match &self.convergence {
            Convergence::Converged { .. } => Ok(&self.refined),
            Convergence::NonConverged(nc) => Err(nc),
        }
    }

    /// `true` when the gate passed.
    pub fn is_converged(&self) -> bool {
        matches!(self.convergence, Convergence::Converged { .. })
    }
}

fn rel_change(coarse: f64, refined: f64) -> f64 {
    if coarse == refined {
        return 0.0;
    }
    if !coarse.is_finite() || !refined.is_finite() {
        return f64::INFINITY;
    }
    (refined - coarse).abs() / refined.abs().max(f64::MIN_POSITIVE)
}

/// Apply the gate to two solves.
pub fn convergence(
    coarse: &Solution,
    refined: &Solution,
    policy: &ConvergencePolicy,
) -> Convergence {
    let vm = rel_change(coarse.max_von_mises.value, refined.max_von_mises.value);
    let sf = rel_change(coarse.safety_factor.value, refined.safety_factor.value);
    let df = rel_change(coarse.max_deflection.value, refined.max_deflection.value);
    let checks = [
        (
            Quantity::MaxVonMises,
            vm,
            policy.stress_tolerance,
            coarse.max_von_mises.value,
            refined.max_von_mises.value,
            refined.max_von_mises.location,
        ),
        (
            Quantity::SafetyFactor,
            sf,
            policy.stress_tolerance,
            coarse.safety_factor.value,
            refined.safety_factor.value,
            refined.safety_factor.location,
        ),
        (
            Quantity::MaxDeflection,
            df,
            policy.deflection_tolerance,
            coarse.max_deflection.value,
            refined.max_deflection.value,
            refined.max_deflection.location,
        ),
    ];
    for (quantity, change, tolerance, c, r, location) in checks {
        // NaN never passes: `change <= tolerance` is false for NaN.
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
    Convergence::Converged {
        stress_change: vm,
        safety_factor_change: sf,
        deflection_change: df,
    }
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
    tools: Toolchain,
    work_root: Option<PathBuf>,
    keep_work_dirs: bool,
    cache: Option<ResultCache>,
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

    /// The toolchain in use.
    pub fn tools(&self) -> &Toolchain {
        &self.tools
    }

    fn scratch(&self) -> Result<Scratch, FemError> {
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

    /// Solve once at mesh size `h` (no convergence gate). The numbers of a
    /// single solve are NOT a measurement on their own: use
    /// [`Engine::analyze`] for obligations. Useful for diagnostics and VTU
    /// output at a chosen size.
    pub fn solve(
        &self,
        problem: &Problem<'_>,
        h: f64,
        exclusion: FixtureExclusion,
        limits: &Limits,
    ) -> Result<Solution, FemError> {
        let scratch = self.scratch()?;
        let dir = scratch.path().join("solve");
        std::fs::create_dir_all(&dir)
            .map_err(|e| FemError::io(format!("create {}", dir.display()), e))?;
        solve_level(&self.tools, problem, h, exclusion.distance(h), limits, &dir)
    }

    /// Solve at `settings.mesh_size` and at the refined size and apply the
    /// convergence gate. With a cache configured, an identical earlier
    /// request returns the stored analysis (`from_cache = true`, identical
    /// numbers).
    ///
    /// Errors: every [`FemError`] variant; a non-converged analysis is NOT an
    /// error (it is `Ok` with [`Convergence::NonConverged`]).
    pub fn analyze(
        &self,
        problem: &Problem<'_>,
        settings: &Settings,
    ) -> Result<Analysis, FemError> {
        check_policy(&settings.convergence)?;
        crate::mesh::check_options(&crate::mesh::MeshOptions {
            size: settings.mesh_size,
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
        let key = self
            .cache
            .as_ref()
            .map(|_| crate::cache::cache_key(problem, settings, &self.tools));
        if let (Some(cache), Some(key)) = (&self.cache, &key) {
            if let Some(hit) = cache.load(key) {
                return Ok(hit);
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
            excl,
            settings,
            scratch.path(),
            "h0",
        )?;
        let h1 = h * settings.convergence.refinement;
        let refined = level(
            &self.tools,
            problem,
            h1,
            excl,
            settings,
            scratch.path(),
            "h1",
        )?;
        let convergence = convergence(&coarse, &refined, &settings.convergence);
        let analysis = Analysis {
            case: problem.case.name.clone(),
            convergence,
            coarse,
            refined,
            gmsh_version: self.tools.gmsh.version.clone(),
            ccx_version: self.tools.ccx.version.clone(),
            elapsed: start.elapsed(),
            from_cache: false,
        };
        if let (Some(cache), Some(key)) = (&self.cache, &key) {
            cache.store(key, &analysis)?;
        }
        Ok(analysis)
    }
}

fn level(
    tools: &Toolchain,
    problem: &Problem<'_>,
    h: f64,
    excl: f64,
    settings: &Settings,
    root: &Path,
    name: &str,
) -> Result<Solution, FemError> {
    let dir = root.join(name);
    std::fs::create_dir_all(&dir)
        .map_err(|e| FemError::io(format!("create {}", dir.display()), e))?;
    solve_level(tools, problem, h, excl, &settings.limits, &dir)
}

/// A scratch directory that is deleted on drop unless `keep`.
struct Scratch {
    dir: Option<tempfile::TempDir>,
    keep: bool,
}

impl Scratch {
    fn path(&self) -> &Path {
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

    #[test]
    fn relative_change_edge_cases() {
        assert_eq!(rel_change(1.0, 1.0), 0.0);
        assert!((rel_change(1.0, 1.25) - 0.2).abs() < 1e-12);
        assert_eq!(rel_change(f64::INFINITY, f64::INFINITY), 0.0);
        assert!(rel_change(0.0, 1.0) > 0.99);
        assert!(rel_change(1.0, f64::INFINITY).is_infinite());
    }
}
