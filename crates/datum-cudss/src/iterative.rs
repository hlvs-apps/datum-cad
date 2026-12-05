//! Two-level preconditioned CG for meshes whose quadratic-tet factor exceeds
//! device memory. Only the Galerkin coarse system is factored. Iterate on the
//! original full-precision fine system and verify its true residual at exit.
use crate::device::{Context, Plan, Solved, Upper};
use crate::ffi::{check, Api, Handle, KrylovApi};
use crate::krylov::{Buffer, Operator, Ops};
use crate::{
    cpu_selected, policy, usage, Policy, RefinedSolution, CONTEXT, RELATIVE_RESIDUAL, USAGE,
};
use std::mem::size_of_val;

pub type CsrView<'a> = (&'a [usize], &'a [usize], &'a [f64]);
const MAX_ITERATIONS: usize = 6_000;

/// Returns false when automatic selection delegates this mesh to the CPU.
/// The right-hand side is replaced only after a solution passes the residual check.
pub fn try_two_level(
    fine: CsrView<'_>,
    coarse: CsrView<'_>,
    parents: &[[u32; 2]],
    rhs: &mut [f64],
    max_factor_entries: usize,
    cancelled: impl Fn() -> bool,
) -> Result<bool, String> {
    let policy = policy()?;
    if policy == Policy::Cpu {
        cpu_selected(false)?;
        return Ok(false);
    }
    let api = match Api::get() {
        Ok(api) => api,
        Err(_) if policy == Policy::Auto => {
            cpu_selected(false)?;
            return Ok(false);
        }
        Err(e) => return Err(e.into()),
    };
    let device = match api.device() {
        Ok(device) => device,
        Err(_) if policy == Policy::Auto => {
            cpu_selected(false)?;
            return Ok(false);
        }
        Err(e) => return Err(e),
    };
    if let Err(e) = KrylovApi::get(api) {
        if policy == Policy::Auto {
            // The cache identity already marks this installation direct-only.
            cpu_selected(false)?;
            return Ok(false);
        }
        return Err(e);
    }
    let result = CONTEXT.with(|cell| {
        let mut slot = cell.borrow_mut();
        if slot.as_ref().is_some_and(|c| c.device != device) {
            slot.take();
        }
        if slot.is_none() {
            *slot = Some(Context::new(api)?);
        }
        let result = solve(
            slot.as_mut().expect("context initialized"),
            api,
            fine,
            coarse,
            parents,
            rhs,
            max_factor_entries,
            &cancelled,
        );
        if result.is_err() {
            slot.take();
        }
        result
    });
    match result {
        Ok((factor, iterations)) => {
            let mut work = usage();
            work.gpu_solves += 1;
            work.gpu_iterative_solves += 1;
            work.gpu_iterations += iterations as u64;
            work.symbolic_analyses += u64::from(factor.analyzed);
            work.numeric_factorizations += u64::from(factor.factorized);
            USAGE.with(|u| u.set(work));
            Ok(true)
        }
        Err(e) if cancelled() => Err(e),
        Err(e) if policy == Policy::Auto => {
            crate::after_gpu_error(e)?;
            Ok(false)
        }
        Err(e) => Err(format!("CUDA two-level solve failed: {e}")),
    }
}

// Matrix rows in i32 format for cuSPARSE. P has at most two nonzeros per row.
struct Rows {
    ptr: Vec<i32>,
    idx: Vec<i32>,
    val: Vec<f64>,
}
fn transfer(parents: &[[u32; 2]], coarse_n: usize) -> Result<(Rows, Rows), String> {
    let mut p = Rows {
        ptr: vec![0],
        idx: Vec::new(),
        val: Vec::new(),
    };
    let mut counts = vec![0i32; coarse_n];
    for &[a, b] in parents {
        for (c, w) in [
            (a, if a == b { 1. } else { 0.5 }),
            (b, if a == b { 0. } else { 0.5 }),
        ] {
            if c == u32::MAX || w == 0. {
                continue;
            }
            if c as usize >= coarse_n {
                return Err("invalid two-level interpolation parent".into());
            }
            counts[c as usize] += 1;
            p.idx.push(c as i32);
            p.val.push(w);
        }
        p.ptr
            .push(i32::try_from(p.idx.len()).map_err(|_| "interpolation too large for CUDA")?);
    }
    let mut r = Rows {
        ptr: vec![0],
        idx: vec![0; p.idx.len()],
        val: vec![0.; p.val.len()],
    };
    for n in counts {
        r.ptr.push(r.ptr.last().copied().unwrap_or_default() + n);
    }
    let mut next = r.ptr.clone();
    for row in 0..parents.len() {
        for j in p.ptr[row] as usize..p.ptr[row + 1] as usize {
            let col = p.idx[j] as usize;
            let at = next[col] as usize;
            r.idx[at] = row as i32;
            r.val[at] = p.val[j];
            next[col] += 1;
        }
    }
    Ok((p, r))
}

struct FinePattern {
    offsets: Vec<i32>,
    indices: Vec<i32>,
    inverse: Vec<f64>,
}

fn checked_indices(fine: CsrView<'_>, n: usize) -> Result<FinePattern, String> {
    let (ptr, idx, val) = fine;
    if n == 0
        || n > i32::MAX as usize
        || ptr.len() != n + 1
        || ptr[0] != 0
        || ptr[n] != idx.len()
        || idx.len() != val.len()
        || idx.len() > i32::MAX as usize
        || ptr.windows(2).any(|s| s[1] < s[0])
    {
        return Err("invalid fine-grid CSR dimensions".into());
    }
    let mut diag = Vec::with_capacity(n);
    for row in 0..n {
        let cols = &idx[ptr[row]..ptr[row + 1]];
        if cols.last().is_some_and(|&j| j >= n) || cols.windows(2).any(|c| c[1] <= c[0]) {
            return Err("invalid fine-grid CSR column index".into());
        }
        let at = cols
            .binary_search(&row)
            .map_err(|_| "fine grid is missing a diagonal")?;
        let d = val[ptr[row] + at];
        if !d.is_finite() || d <= 0. {
            return Err(format!("invalid stiffness diagonal at row {row}"));
        }
        diag.push(d.recip());
    }
    Ok(FinePattern {
        offsets: ptr.iter().map(|&x| x as i32).collect(),
        indices: idx.iter().map(|&x| x as i32).collect(),
        inverse: diag,
    })
}

struct Preconditioner<'a> {
    factor: &'a Plan,
    restriction: Operator<'a>,
    interpolation: Operator<'a>,
    inverse_diag: Buffer,
}

impl Preconditioner<'_> {
    fn apply(&self, ops: &Ops, n: i32, r: Handle, z: Handle) -> Result<(), String> {
        // Additive SPD preconditioner M^-1 = D^-1 + P (P^T K P)^-1 P^T.
        ops.apply_diagonal(n, self.inverse_diag.ptr, r, z)?;
        self.restriction
            .apply(1., r, 0., self.factor.device_rhs())?;
        self.factor.device_solve()?;
        self.interpolation
            .apply(1., self.factor.device_solution(), 1., z)
    }
}

#[allow(clippy::too_many_arguments)]
fn solve(
    context: &mut Context,
    api: &'static Api,
    fine: CsrView<'_>,
    coarse: CsrView<'_>,
    parents: &[[u32; 2]],
    rhs: &mut [f64],
    limit: usize,
    cancelled: &impl Fn() -> bool,
) -> Result<(Solved, usize), String> {
    let n = rhs.len();
    let nc = coarse
        .0
        .len()
        .checked_sub(1)
        .ok_or("missing coarse CSR offsets")?;
    if parents.len() != n || rhs.iter().any(|x| !x.is_finite()) {
        return Err("invalid fine force vector or prolongation".into());
    }
    let upper = Upper::from_csr(coarse.0, coarse.1, coarse.2, nc)?;
    let (factor, stats) = context.factor(upper, limit)?;
    let ops = Ops::new(api, factor.stream())?;
    let FinePattern {
        offsets,
        indices,
        inverse,
    } = checked_indices(fine, n)?;
    let (p, r) = transfer(parents, nc)?;
    let allocate = || Buffer::new(api, size_of_val(rhs));
    let residual = Buffer::upload(api, rhs)?;
    let x = allocate()?;
    let z = allocate()?;
    let direction = allocate()?;
    let product = allocate()?;
    check(
        unsafe { (api.cuda.cudaMemset)(x.ptr, 0, size_of_val(rhs)) },
        "cudaMemset(solution)",
    )?;
    let a = Operator::new(
        &ops,
        (n, n),
        &offsets,
        &indices,
        fine.2,
        (direction.ptr, product.ptr),
    )?;
    drop(offsets);
    drop(indices);
    let inverse_diag = Buffer::upload(api, &inverse)?;
    drop(inverse);
    let restriction = Operator::new(
        &ops,
        (nc, n),
        &r.ptr,
        &r.idx,
        &r.val,
        (residual.ptr, factor.device_rhs()),
    )?;
    drop(r);
    let interpolation = Operator::new(
        &ops,
        (n, nc),
        &p.ptr,
        &p.idx,
        &p.val,
        (factor.device_solution(), z.ptr),
    )?;
    drop(p);
    let pre = Preconditioner {
        factor,
        restriction,
        interpolation,
        inverse_diag,
    };
    let size = n as i32;
    let norm = |v: Handle| ops.dot(size, v, v).map(f64::sqrt);
    let norm_b = norm(residual.ptr)?;
    if norm_b == 0. {
        rhs.fill(0.);
        return Ok((stats, 0));
    }
    let target = RELATIVE_RESIDUAL * norm_b;
    let mut solution = RefinedSolution::new(n);
    let mut delta = vec![0.; n];
    let mut accurate = vec![0.; n];
    pre.apply(&ops, size, residual.ptr, z.ptr)?;
    let mut rho = ops.dot(size, residual.ptr, z.ptr)?;
    ops.copy(n, z.ptr, direction.ptr)?;
    for iteration in 1..=MAX_ITERATIONS {
        if cancelled() {
            return Err("cancelled during CUDA two-level solve".into());
        }
        a.apply(1., direction.ptr, 0., product.ptr)?;
        let curvature = ops.dot(size, direction.ptr, product.ptr)?;
        if !(rho.is_finite() && rho > 0. && curvature.is_finite() && curvature > 0.) {
            return Err("non-positive curvature in preconditioned conjugate gradient".into());
        }
        let alpha = rho / curvature;
        ops.axpy(size, alpha, direction.ptr, x.ptr)?;
        ops.axpy(size, -alpha, product.ptr, residual.ptr)?;
        let check_true = norm(residual.ptr)? <= target;
        if check_true {
            // Verify on the original fine system with compensated CPU sums;
            // this shares the CPU solver's acceptance criterion and avoids
            // accepting an artificially small, recursively updated residual.
            check(
                unsafe {
                    (api.cuda.cudaMemcpy)(delta.as_mut_ptr().cast(), x.ptr, size_of_val(rhs), 2)
                },
                "cudaMemcpy(two-level solution)",
            )?;
            if solution.refine(fine, &delta, rhs, &mut accurate, cancelled)? {
                rhs.copy_from_slice(solution.rounded());
                return Ok((stats, iteration));
            }
            check(
                unsafe {
                    (api.cuda.cudaMemcpy)(
                        residual.ptr,
                        accurate.as_ptr().cast(),
                        size_of_val(rhs),
                        1,
                    )
                },
                "cudaMemcpy(restart residual)",
            )?;
            check(
                unsafe { (api.cuda.cudaMemset)(x.ptr, 0, size_of_val(rhs)) },
                "cudaMemset(restart correction)",
            )?;
        }
        pre.apply(&ops, size, residual.ptr, z.ptr)?;
        let next = ops.dot(size, residual.ptr, z.ptr)?;
        if check_true {
            ops.copy(n, z.ptr, direction.ptr)?;
        } else {
            ops.scale(size, next / rho, direction.ptr)?;
            ops.axpy(size, 1., z.ptr, direction.ptr)?;
        }
        rho = next;
    }
    Err(format!(
        "two-level PCG did not reach relative residual {RELATIVE_RESIDUAL} in {MAX_ITERATIONS} iterations"
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    #[ignore = "requires CUDA, cuDSS, cuBLAS and cuSPARSE"]
    fn coarse_correction_recovers_known_fine_solution_and_cancellation_preserves_load() {
        let api = Api::get().unwrap();
        let mut ctx = Context::new(api).unwrap();
        // Dirichlet 1-D Laplacian. Endpoints share their coarse parent's
        // motion; the midpoint interpolates equally between them.
        let fine: CsrView = (
            &[0, 2, 5, 7],
            &[0, 1, 0, 1, 2, 1, 2],
            &[2., -1., -1., 2., -1., -1., 2.],
        );
        let coarse: CsrView = (&[0, 2, 4], &[0, 1, 0, 1], &[1.5, -0.5, -0.5, 1.5]);
        let parents = [[0, 0], [0, 1], [1, 1]];
        let mut rhs = [1., 2., 0.];
        let (_, its) = solve(
            &mut ctx,
            api,
            fine,
            coarse,
            &parents,
            &mut rhs,
            usize::MAX,
            &|| false,
        )
        .unwrap();
        assert!(its <= 4);
        for (u, want) in rhs.into_iter().zip([1.75, 2.5, 1.25]) {
            assert!((u - want).abs() < 1e-10);
        }
        let mut b = [1., 2., 0.];
        assert!(solve(
            &mut ctx,
            api,
            fine,
            coarse,
            &parents,
            &mut b,
            usize::MAX,
            &|| true
        )
        .is_err());
        assert_eq!(b, [1., 2., 0.]);
    }
}
