// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BSplCLib: the product of a B-spline and a function, a B-spline over a changed parameter, and the common knots of
//! two B-splines (BSplCLib_2.cxx).

use crate::bsplclib::{build_schoenberg_points, eval_extrap, interpolate, nb_poles, reparametrize};
use crate::Error;

/// The Schoenberg points of the new knots.
fn parameters(flat_knots: &[f64], new_degree: i32) -> Vec<f64> {
    let mut p = vec![0.; flat_knots.len() - new_degree as usize - 1];
    build_schoenberg_points(new_degree, flat_knots, &mut p);
    p
}

fn interpolated(new_degree: i32, flat_knots: &[f64], params: &[f64], dim: usize, mut poles: Vec<f64>) -> Result<Vec<f64>, Error> {
    interpolate(new_degree, flat_knots, params, &vec![0; params.len()], dim, &mut poles)?;
    Ok(poles)
}

/// BSplCLib::FunctionMultiply: the poles of `f` times the B-spline, on the flat knots `new_flat` of degree `new_degree`.
pub fn function_multiply(
    f: impl Fn(f64) -> Result<f64, Error>,
    degree: i32,
    flat_knots: &[f64],
    dim: usize,
    poles: &[f64],
    new_flat: &[f64],
    new_degree: i32,
) -> Result<Vec<f64>, Error> {
    let mut params = parameters(new_flat, new_degree);
    let n = params.len();
    let (start, end) = (new_flat[new_degree as usize], new_flat[n]);
    if params[0] < start {
        params[0] = start;
    }
    if params[n - 1] > end {
        params[n - 1] = end;
    }
    let mut new_poles = vec![0.; n * dim];
    for (&u, p) in params.iter().zip(new_poles.chunks_exact_mut(dim)) {
        let k = f(u)?;
        eval_extrap(u, false, 0, [degree, degree], degree, flat_knots, dim, poles, p)?;
        p.iter_mut().for_each(|x| *x *= k);
    }
    interpolated(new_degree, new_flat, &params, dim, new_poles)
}

/// BSplCLib::FunctionReparameterise: the poles of the B-spline at `f` of the parameter.
pub fn function_reparameterise(
    f: impl Fn(f64) -> f64,
    degree: i32,
    flat_knots: &[f64],
    dim: usize,
    poles: &[f64],
    new_flat: &[f64],
    new_degree: i32,
) -> Result<Vec<f64>, Error> {
    let params = parameters(new_flat, new_degree);
    let mut new_poles = vec![0.; params.len() * dim];
    for (&u, p) in params.iter().zip(new_poles.chunks_exact_mut(dim)) {
        eval_extrap(f(u), false, 0, [degree, degree], degree, flat_knots, dim, poles, p)?;
    }
    interpolated(new_degree, new_flat, &params, dim, new_poles)
}

/// Knots and multiplicities of a B-spline, with its degree.
pub type Knots<'a> = (i32, &'a [f64], &'a [i32]);

/// BSplCLib::MergeBSplineKnots: the knots of the product of two B-splines over `start`..`end`, with the
/// multiplicities and the number of poles.
pub fn merge_bspline_knots(tolerance: f64, start: f64, end: f64, one: Knots, two: Knots) -> (i32, Vec<f64>, Vec<i32>) {
    let (degree1, knots1, mults1) = one;
    let (degree2, knots2, mults2) = two;
    let degree = degree1 + degree2;
    if !(start < end - tolerance) {
        let mults = vec![degree + 1; 2];
        return (nb_poles(degree, false, &mults), vec![start, end], mults);
    }
    let scaled = |k: &[f64]| {
        let mut k = k.to_vec();
        reparametrize(start, end, &mut k);
        k
    };
    let (k1, k2) = (scaled(knots1), scaled(knots2));
    let (mut knots, mut mults) = (Vec::new(), Vec::new());
    let mut j = 0;
    for (i, &k) in k1.iter().enumerate() {
        while j < k2.len() && k2[j] <= k - tolerance {
            knots.push(k2[j]);
            mults.push(mults2[j] + degree1);
            j += 1;
        }
        let mut mult = mults1[i] + degree2;
        while j < k2.len() && k2[j] <= k + tolerance {
            mult = degree - (degree1 - mults1[i]).min(degree2 - mults2[j]);
            j += 1;
        }
        knots.push(k);
        mults.push(mult);
    }
    let last = mults.len() - 1;
    mults[0] = degree + 1;
    mults[last] = degree + 1;
    (mults.iter().sum::<i32>() - degree - 1, knots, mults)
}
