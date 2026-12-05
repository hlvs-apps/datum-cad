//! Optional deterministic FP64 factorization of symmetric positive-definite
//! stiffness matrices. The GPU library is dynamically discovered; CPU-only
//! installations build and run without a CUDA SDK.
mod residual;
pub use residual::{RefinedSolution, RELATIVE_RESIDUAL};
mod device;
mod ffi;
mod iterative;
mod krylov;
pub use iterative::{try_two_level, CsrView};

use device::{Context, Upper};
use ffi::Api;
use std::cell::{Cell, RefCell};

/// Crossover based on datum's Tet10 cantilever and sparse-infill beam: the
/// smaller case was faster on the CPU. Force either policy for benchmarking.
const AUTO_MIN_EQUATIONS: usize = 20_000;

// A bolted lap's coarse contact mesh takes dozens of Newton solves on one
// pattern. GPU symbolic analysis is amortized even below the single-shot crossover.
const AUTO_MIN_REPEATED_EQUATIONS: usize = 8_000;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SolveKind {
    Single,
    Repeated,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Policy {
    Cpu,
    Auto,
    Cuda,
}

fn policy() -> Result<Policy, String> {
    match std::env::var("DATUM_FEM_SOLVER").as_deref() {
        Ok("cpu") => Ok(Policy::Cpu),
        Ok("auto") | Err(std::env::VarError::NotPresent) => Ok(Policy::Auto),
        Ok("cuda") => Ok(Policy::Cuda),
        _ => Err("DATUM_FEM_SOLVER must be cpu, auto, or cuda".into()),
    }
}

/// Whether the configured backend would place a single SPD system of this
/// size on an available CUDA device. Mesh setup uses this to avoid performing
/// an elaborate CPU ordering when cuDSS will calculate its own permutation.
/// The matrix must still carry a usable order in case automatic mode falls
/// back to the CPU when GPU factorization reaches a resource limit.
pub fn prefers_gpu(equations: usize) -> bool {
    policy().is_ok_and(|p| eligible(p, equations, SolveKind::Single))
        && Api::get().is_ok_and(|api| api.device().is_ok())
}

fn eligible(p: Policy, equations: usize, kind: SolveKind) -> bool {
    let minimum = match kind {
        SolveKind::Single => AUTO_MIN_EQUATIONS,
        SolveKind::Repeated => AUTO_MIN_REPEATED_EQUATIONS,
    };
    p == Policy::Cuda || (p == Policy::Auto && equations >= minimum)
}

/// Includes the auto selection threshold and the numerical backend versions,
/// device architecture and SM count used by deterministic cuDSS.
pub fn cache_identity() -> Result<String, String> {
    let policy = policy()?;
    if policy == Policy::Cpu {
        return Ok("cpu".into());
    }
    let identity = Api::get().map_err(str::to_owned).and_then(Api::identity);
    match (policy, identity) {
        (Policy::Auto, Ok(s)) => Ok(format!(
            "auto-{AUTO_MIN_EQUATIONS}-{AUTO_MIN_REPEATED_EQUATIONS}-{s}"
        )),
        (Policy::Auto, Err(_)) => Ok("auto-cpu".into()),
        (_, result) => result,
    }
}

/// Per-worker counters for measured solver activity, independent of configured policy.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Usage {
    pub gpu_solves: u64,
    pub gpu_iterative_solves: u64,
    pub gpu_iterations: u64,
    pub symbolic_analyses: u64,
    pub numeric_factorizations: u64,
    pub cpu_selections: u64,
    pub cpu_iterative_solves: u64,
    pub cpu_iterations: u64,
    pub fallbacks: u64,
}

impl Usage {
    /// Activity between two samples on the same thread.
    pub fn since(self, before: Usage) -> Self {
        Self {
            gpu_solves: self.gpu_solves.saturating_sub(before.gpu_solves),
            gpu_iterative_solves: self
                .gpu_iterative_solves
                .saturating_sub(before.gpu_iterative_solves),
            gpu_iterations: self.gpu_iterations.saturating_sub(before.gpu_iterations),
            symbolic_analyses: self
                .symbolic_analyses
                .saturating_sub(before.symbolic_analyses),
            numeric_factorizations: self
                .numeric_factorizations
                .saturating_sub(before.numeric_factorizations),
            cpu_selections: self.cpu_selections.saturating_sub(before.cpu_selections),
            cpu_iterative_solves: self
                .cpu_iterative_solves
                .saturating_sub(before.cpu_iterative_solves),
            cpu_iterations: self.cpu_iterations.saturating_sub(before.cpu_iterations),
            fallbacks: self.fallbacks.saturating_sub(before.fallbacks),
        }
    }
}

pub fn usage() -> Usage {
    USAGE.with(Cell::get)
}

/// Record a CPU two-level solve after its fine-grid residual has passed.
pub fn record_cpu_iterations(iterations: usize) {
    let mut work = usage();
    work.cpu_iterative_solves += 1;
    work.cpu_iterations += iterations as u64;
    USAGE.with(|u| u.set(work));
}

/// Last GPU execution error that caused automatic CPU fallback on this worker.
pub fn last_fallback_reason() -> Option<String> {
    LAST_FALLBACK.with(|reason| reason.borrow().clone())
}

fn after_gpu_error(reason: String) -> Result<Option<usize>, String> {
    LAST_FALLBACK.with(|last| last.replace(Some(reason)));
    cpu_selected(true)
}

fn cpu_selected(fallback: bool) -> Result<Option<usize>, String> {
    let mut counts = usage();
    counts.cpu_selections += 1;
    if fallback {
        counts.fallbacks += 1;
    }
    USAGE.with(|u| u.set(counts));
    Ok(None)
}

// One worker reuses its context across mesh levels and its symbolic
// factorization across Newton iterations on the same stiffness pattern.
thread_local! {
    static CONTEXT: RefCell<Option<Context>> = const { RefCell::new(None) };
    static USAGE: Cell<Usage> = Cell::new(Usage::default());
    static LAST_FALLBACK: RefCell<Option<String>> = const { RefCell::new(None) };
}
/// Solve a reduced, full-symmetric, sorted CSR system. Returns the factor size
/// on success, or None when the CPU should solve it. On fallback or error, rhs
/// still contains the original loads.
pub fn try_solve(
    row_ptr: &[usize],
    col_idx: &[usize],
    values: &[f64],
    rhs: &mut [f64],
    max_factor_entries: usize,
    kind: SolveKind,
) -> Result<Option<usize>, String> {
    solve_with_policy(
        policy()?,
        row_ptr,
        col_idx,
        values,
        rhs,
        max_factor_entries,
        kind,
    )
}

fn solve_with_policy(
    policy: Policy,
    row_ptr: &[usize],
    col_idx: &[usize],
    values: &[f64],
    rhs: &mut [f64],
    max_factor_entries: usize,
    kind: SolveKind,
) -> Result<Option<usize>, String> {
    if !eligible(policy, rhs.len(), kind) {
        return cpu_selected(false);
    }
    let api = match Api::get() {
        Ok(api) => api,
        Err(_) if policy == Policy::Auto => return cpu_selected(false),
        Err(e) => return Err(e.into()),
    };
    let device = match api.device() {
        Ok(device) => device,
        Err(_) if policy == Policy::Auto => return cpu_selected(false),
        Err(e) => return Err(e),
    };
    let result = CONTEXT.with(|cell| {
        let mut slot = cell.borrow_mut();
        if slot.as_ref().is_some_and(|ctx| ctx.device != device) {
            slot.take();
        }
        if slot.is_none() {
            *slot = Some(Context::new(api)?);
        }
        let matrix = Upper::from_csr(row_ptr, col_idx, values, rhs.len())?;
        let result =
            slot.as_mut()
                .expect("context created above")
                .solve(matrix, rhs, max_factor_entries);
        if result.is_err() {
            slot.take();
        }
        result
    });
    match result {
        Ok(solved) => {
            let mut counts = usage();
            counts.gpu_solves += 1;
            counts.symbolic_analyses += u64::from(solved.analyzed);
            counts.numeric_factorizations += u64::from(solved.factorized);
            USAGE.with(|u| u.set(counts));
            Ok(Some(solved.entries))
        }
        Err(e) if policy == Policy::Auto => after_gpu_error(e),
        Err(e) => Err(format!("CUDA FEM solve failed: {e}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn small_auto_system_selects_cpu_without_loading_cuda() {
        let start = usage();
        let mut rhs = [1.];
        assert_eq!(
            solve_with_policy(
                Policy::Auto,
                &[0, 1],
                &[0],
                &[2.],
                &mut rhs,
                usize::MAX,
                SolveKind::Single
            )
            .unwrap(),
            None
        );
        assert_eq!(rhs, [1.]);
        assert_eq!(
            usage().since(start),
            Usage {
                cpu_selections: 1,
                ..Usage::default()
            }
        );
    }

    // Run explicitly on a supported host with cargo test -p datum-cudss -- --include-ignored.
    #[test]
    #[ignore = "requires CUDA and cuDSS 1.x"]
    fn reuses_factor_and_refactors_changed_values() {
        let start = usage();
        let ptr = [0, 2, 4];
        let col = [0, 1, 0, 1];
        for (diagonal, load) in [(2.0, 1.0), (2.0, 3.0), (5.0, 7.0)] {
            let mut rhs = [load, 0.];
            let solved = solve_with_policy(
                Policy::Cuda,
                &ptr,
                &col,
                &[diagonal, -1., -1., diagonal],
                &mut rhs,
                usize::MAX,
                SolveKind::Repeated,
            );
            assert!(solved.unwrap().unwrap() >= 3);
            let d = diagonal * diagonal - 1.;
            assert!((rhs[0] - diagonal * load / d).abs() < 1e-12);
            assert!((rhs[1] - load / d).abs() < 1e-12);
        }
        assert_eq!(
            usage().since(start),
            Usage {
                gpu_solves: 3,
                symbolic_analyses: 1,
                numeric_factorizations: 2,
                ..Usage::default()
            }
        );
        let mut rhs = [1., 0.];
        assert!(solve_with_policy(
            Policy::Cuda,
            &ptr,
            &col,
            &[2., -1., -1., 2.],
            &mut rhs,
            1,
            SolveKind::Repeated
        )
        .is_err());
        assert_eq!(rhs, [1., 0.]);
    }

    #[test]
    #[ignore = "requires CUDA and cuDSS 1.x"]
    fn auto_resource_failure_preserves_load_vector_for_cpu_and_records_fallback() {
        let n = AUTO_MIN_EQUATIONS;
        let ptr: Vec<_> = (0..=n).collect();
        let col = &ptr[..n];
        let diag = vec![2.; n];
        let mut rhs = vec![1.; n];
        let start = usage();
        // One entry is too small for the factor even of a diagonal matrix.
        assert_eq!(
            solve_with_policy(
                Policy::Auto,
                &ptr,
                col,
                &diag,
                &mut rhs,
                1,
                SolveKind::Repeated
            )
            .unwrap(),
            None
        );
        assert!(last_fallback_reason().unwrap().contains("factor entries"));
        assert!(rhs.iter().all(|&load| load == 1.));
        assert_eq!(
            usage().since(start),
            Usage {
                cpu_selections: 1,
                fallbacks: 1,
                ..Usage::default()
            }
        );
    }

    #[test]
    fn rejects_invalid_csr_before_upload() {
        assert!(Upper::from_csr(&[0, 2, 1], &[0], &[1.], 2).is_err());
        assert!(Upper::from_csr(&[0, 2, 3], &[1, 0, 1], &[1.; 3], 2).is_err());
        assert!(Upper::from_csr(&[0, 1], &[1], &[1.], 1).is_err());
    }
}
