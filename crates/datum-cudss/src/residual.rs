//! Shared final acceptance on the original fine system for CPU and CUDA PCG.

use crate::CsrView;

/// Recompute `r = b - A x` in FP64 with compensated products and sums. A solve
/// must have reached its 1e-9 iterative tolerance before calling this check.
/// Accept a small absolute residual at the scale of the applied forces, plus
/// the rounding error in storing x and applying A. Bound that allowance to
/// 1e-7 relative to the applied force even on poorly conditioned systems.
pub fn verified_residual(
    matrix: CsrView<'_>,
    x: &[f64],
    b: &[f64],
    residual: &mut [f64],
) -> Result<bool, String> {
    let (ptr, columns, values) = matrix;
    if ptr.len() != b.len() + 1
        || x.len() != b.len()
        || residual.len() != b.len()
        || columns.len() != values.len()
        || ptr.first() != Some(&0)
        || ptr.last() != Some(&values.len())
    {
        return Err("invalid dimensions in fine-grid residual verification".into());
    }
    let (mut squared_r, mut squared_b, mut squared_scale) = (0., 0., 0.);
    for (i, dst) in residual.iter_mut().enumerate() {
        let span = ptr[i]..ptr[i + 1];
        let cols = columns
            .get(span.clone())
            .ok_or("invalid fine-grid row offsets")?;
        let vals = values.get(span).ok_or("invalid fine-grid row offsets")?;
        let mut sum = b[i];
        let mut correction = 0.0;
        let mut scale = b[i].abs();
        for (&j, &a) in cols.iter().zip(vals) {
            let &u = x.get(j).ok_or("invalid fine-grid column")?;
            let term = -a * u;
            scale += term.abs();
            // The product and addition residuals are accumulated separately
            // from the leading sum (TwoProductFMA and Neumaier summation).
            correction += (-a).mul_add(u, -term);
            let next = sum + term;
            correction += if sum.abs() >= term.abs() {
                (sum - next) + term
            } else {
                (term - next) + sum
            };
            sum = next;
        }
        *dst = sum + correction;
        squared_r += *dst * *dst;
        squared_b += b[i] * b[i];
        squared_scale += scale * scale;
    }
    if !(squared_r.is_finite() && squared_b.is_finite() && squared_scale.is_finite()) {
        return Err("non-finite fine-grid residual".into());
    }
    let bnorm = squared_b.sqrt();
    let limit = (1e-9 * bnorm + 8.0 * f64::EPSILON * squared_scale.sqrt()).min(1e-7 * bnorm);
    Ok(squared_r.sqrt() <= limit)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn verifies_cancelling_terms_and_rejects_an_inaccurate_solution() {
        // The middle unit disappears in an ordinary left-to-right row sum.
        let ptr = [0, 3, 4, 5];
        let col = [0, 1, 2, 1, 2];
        let val = [1e16, 1.0, -1e16, 1.0, 1.0];
        let a = (&ptr[..], &col[..], &val[..]);
        let mut r = [0.; 3];
        assert!(verified_residual(a, &[1.; 3], &[1.; 3], &mut r).unwrap());
        assert_eq!(r, [0.; 3]);
        assert!(!verified_residual(a, &[1., 2., 1.], &[1.; 3], &mut r).unwrap());
        assert_eq!(r, [-1., -1., 0.]);
    }
}
