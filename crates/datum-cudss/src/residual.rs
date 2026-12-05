//! Shared final acceptance on the original fine system for CPU and CUDA PCG.

use crate::CsrView;

pub const RELATIVE_RESIDUAL: f64 = 1e-9;

/// Keep the corrections below one displacement ulp until equilibrium is
/// verified. On slender meshes, rounding each displacement first can make
/// the equilibrium residual exceed the tolerance even at the exact solution.
pub struct RefinedSolution {
    high: Vec<f64>,
    low: Vec<f64>,
}

fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let sum = a + b;
    let tail = sum - a;
    let error = (a - (sum - tail)) + (b - tail);
    (sum, error)
}

impl RefinedSolution {
    pub fn new(n: usize) -> Self {
        Self {
            high: vec![0.; n],
            low: vec![0.; n],
        }
    }

    /// The high part is the displacement rounded to working precision.
    pub fn rounded(&self) -> &[f64] {
        &self.high
    }

    /// Add a zero-based PCG correction, then recompute b - K x on the original
    /// system without rounding x to one double. On rejection the same residual
    /// is the right-hand side for the next correction solve.
    pub fn refine(
        &mut self,
        matrix: CsrView<'_>,
        delta: &[f64],
        b: &[f64],
        residual: &mut [f64],
        cancelled: impl Fn() -> bool,
    ) -> Result<bool, String> {
        let (ptr, columns, values) = matrix;
        if ptr.len() != b.len() + 1
            || self.high.len() != b.len()
            || delta.len() != b.len()
            || residual.len() != b.len()
            || columns.len() != values.len()
            || ptr.first() != Some(&0)
            || ptr.last() != Some(&values.len())
        {
            return Err("invalid dimensions in fine-grid residual verification".into());
        }
        for ((hi, lo), &delta) in self.high.iter_mut().zip(&mut self.low).zip(delta) {
            let (sum, error) = two_sum(*hi, delta);
            (*hi, *lo) = two_sum(sum, *lo + error);
        }

        let (mut squared_r, mut squared_b) = (0., 0.);
        for (i, dst) in residual.iter_mut().enumerate() {
            if i % 4096 == 0 && cancelled() {
                return Err("cancelled during fine-grid residual verification".into());
            }
            let span = ptr[i]..ptr[i + 1];
            let cols = columns
                .get(span.clone())
                .ok_or("invalid fine-grid row offsets")?;
            let vals = values.get(span).ok_or("invalid fine-grid row offsets")?;
            let mut sum = b[i];
            let mut correction = 0.0;
            let mut tail = 0.0;
            let mut roundoff_bound = 0.0;
            for (&j, &a) in cols.iter().zip(vals) {
                let &u = self.high.get(j).ok_or("invalid fine-grid column")?;
                let term = -a * u;
                // TwoProductFMA and Neumaier summation retain cancellation
                // errors separately from the leading sum.
                correction += (-a).mul_add(u, -term);
                let next = sum + term;
                correction += if sum.abs() >= term.abs() {
                    (sum - next) + term
                } else {
                    (term - next) + sum
                };
                sum = next;
                let small = -a * self.low[j];
                tail += small;
                roundoff_bound += small.abs();
            }
            let rounded_residual = sum + correction;
            let (lead, error) = two_sum(sum, correction);
            *dst = lead + (error + tail);

            // The difference between the two residuals is K times the
            // displacement's last-bit conversion error, bounded rowwise by
            // |K| |low|. Account for rounding in the bound's own sum.
            let bound = roundoff_bound * (1.0 + (cols.len() as f64 + 4.0) * f64::EPSILON);
            let residual_roundoff = 2.0 * f64::EPSILON * (rounded_residual.abs() + dst.abs());
            if rounded_residual.abs() > dst.abs() + bound + residual_roundoff {
                return Err("fine-grid conversion exceeds its rounding bound".into());
            }
            squared_r += *dst * *dst;
            squared_b += b[i] * b[i];
        }
        if !(squared_r.is_finite() && squared_b.is_finite()) {
            return Err("non-finite fine-grid residual".into());
        }
        Ok(squared_r.sqrt() <= RELATIVE_RESIDUAL * squared_b.sqrt())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn verifies_cancelling_terms_and_rejects_an_inaccurate_solution() {
        let ptr = [0, 3, 4, 5];
        let col = [0, 1, 2, 1, 2];
        let val = [1e16, 1.0, -1e16, 1.0, 1.0];
        let a = (&ptr[..], &col[..], &val[..]);
        let mut r = [0.; 3];
        let mut x = RefinedSolution::new(3);
        assert!(x.refine(a, &[1.; 3], &[1.; 3], &mut r, || false).unwrap());
        assert_eq!(r, [0.; 3]);
        assert!(!x
            .refine(a, &[0., 1., 0.], &[1.; 3], &mut r, || false)
            .unwrap());
        assert_eq!(r, [-1., -1., 0.]);
    }

    #[test]
    fn verifies_a_displacement_whose_nearest_doubles_cannot_balance_the_load() {
        let stiffness = 2f64.powi(-40);
        let correction = 2f64.powi(-54);
        let ptr = [0, 2, 4];
        let col = [0, 1, 0, 1];
        let val = [1., -1., -1., 1. + stiffness];
        let a = (&ptr[..], &col[..], &val[..]);
        let b = [-correction, stiffness + correction];
        let mut r = [0.; 2];
        let mut x = RefinedSolution::new(2);
        assert!(!x.refine(a, &[1., 1.], &b, &mut r, || false).unwrap());
        assert_eq!(r, [-correction, correction]);
        assert!(x
            .refine(a, &[-correction, 0.], &b, &mut r, || false)
            .unwrap());
        assert_eq!(r, [0.; 2]);
        assert_eq!(x.rounded(), &[1., 1.]);
    }
}
