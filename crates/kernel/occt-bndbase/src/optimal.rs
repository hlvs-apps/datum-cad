// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The tight boxes of GeomBndLib (`BoxOptimal`): GeomBndLib_OptimizationHelpers.pxx, GeomBndLib_SamplingHelpers.pxx
//! and what GeomBndLib_BezierSurface, _BSplineSurface and _OtherSurface write out each for themselves, and
//! CurveBoxOptimal of GeomBndLib_SplineHelpers.pxx, GeomBndLib_OtherCurve and _OtherCurve2d.
//!
//! The points and the middles between them give a first box. Wherever a point comes as near to a side as a middle
//! has been off the straight line, the smallest value nearby is looked for with a swarm of particles and Brent's or
//! Powell's method.

use crate::error::Result;
use crate::util::{mn, mx};
use occt_gp::precision::{confusion, p_confusion};
use occt_math::mathopt::{brent, powell_with_directions, pso};
use occt_math::{pso::pso as math_pso, BrentMinimum, Function, MultipleVarFunction, Vector};

/// The lower and the upper corner, and how much the box is enlarged.
pub type Corners<const N: usize> = ([f64; N], [f64; N], f64);

/// RealToInt: the fraction is cut off.
fn real_to_int(x: f64) -> i32 {
    x as i32
}

/// The number of points for a part of a spline: `share` of the `n` for the whole.
fn nb_samples_of_part(n: i32, share: f64) -> i32 {
    if share < 0.9 {
        5.max(real_to_int(share * f64::from(n)) + 1)
    } else {
        n
    }
}

/// What the number of points along one parameter of a curve or surface depends on. `None`: it is no spline.
#[derive(Clone, Copy, Debug)]
pub enum SplineSize {
    Bezier { poles: i32 },
    BSpline { degree: i32, knots: i32, first: f64, last: f64 },
    None,
}

/// ComputeNbSamples, ComputeNbSamples2d, ComputeNbUSamples and ComputeNbVSamples on the part `[u1, u2]`: `other` for
/// what is no spline, and never more than `most`.
pub fn nb_samples(size: SplineSize, u1: f64, u2: f64, other: i32, most: i32) -> i32 {
    let n = match size {
        SplineSize::Bezier { poles } => nb_samples_of_part(2 * poles, u2 - u1),
        SplineSize::BSpline { degree, knots, first, last } => {
            nb_samples_of_part(2 * (degree + 1) * (knots - 1), (u2 - u1) / (last - first))
        }
        SplineSize::None => other,
    };
    n.min(most)
}

/// A curve as BoxOptimal asks for it.
pub struct CurveSource<const N: usize, F> {
    /// EvalD0
    pub value: F,
    /// Resolution(max(Tol, Confusion))
    pub resolution: f64,
    pub first: f64,
    pub last: f64,
    pub nb_samples: i32,
}

/// Which side of the box is looked for.
#[derive(Clone, Copy)]
struct Side {
    coordinate: usize,
    is_min: bool,
}

impl Side {
    fn sign(self) -> f64 {
        if self.is_min {
            1.
        } else {
            -1.
        }
    }
}

/// CurveBoxOptimal (3D, 2D) and GeomBndLib_OtherCurve::BoxOptimal.
pub fn curve_box_optimal<const N: usize, F: Fn(f64) -> Result<[f64; N]>>(c: &CurveSource<N, F>, u1: f64, u2: f64, tol: f64) -> Result<Corners<N>> {
    curve_corners(c, u1, u2, tol, adjust_extr_curve)
}

/// GeomBndLib_OtherCurve2d::BoxOptimal: the same with the older methods math_PSO and math_BrentMinimum.
pub fn other_curve2d_box_optimal<F: Fn(f64) -> Result<[f64; 2]>>(c: &CurveSource<2, F>, u1: f64, u2: f64, tol: f64) -> Result<Corners<2>> {
    curve_corners(c, u1, u2, tol, adjust_extr_2d_curve)
}

fn curve_corners<const N: usize, F: Fn(f64) -> Result<[f64; N]>>(
    c: &CurveSource<N, F>,
    u1: f64,
    u2: f64,
    tol: f64,
    adjust: impl Fn(&CurveSource<N, F>, (f64, f64), f64, Side) -> Result<f64>,
) -> Result<Corners<N>> {
    let nb = c.nb_samples;
    let du = (u2 - u1) / f64::from(nb - 1);
    let du2 = du / 2.;
    let (mut lo, mut hi, mut defl) = ([f64::MAX; N], [-f64::MAX; N], [-f64::MAX; N]);
    let mut pts: Vec<[f64; N]> = Vec::with_capacity(nb as usize);
    for i in 0..nb {
        let u = u1 + f64::from(i) * du;
        let p = (c.value)(u)?;
        widen(&mut lo, &mut hi, &p);
        if let Some(before) = pts.last() {
            let middle = (c.value)(u - du2)?;
            measure(&mut lo, &mut hi, &mut defl, &middle, before, &p);
        }
        pts.push(p);
    }
    let eps = mx(tol, confusion());
    for k in 0..N {
        let d = defl[k];
        if d <= eps {
            continue;
        }
        for i in 1..=nb {
            let at = pts[(i - 1) as usize][k];
            let is_min = at - lo[k] < d;
            if !is_min && !(hi[k] - at < d) {
                continue;
            }
            let part = (u1 + f64::from(0.max(i - 2)) * du, u1 + f64::from((nb - 1).min(i)) * du);
            let extr = if is_min { lo[k] } else { hi[k] };
            let found = adjust(c, part, extr, Side { coordinate: k, is_min })?;
            if is_min && found < lo[k] {
                lo[k] = found;
            } else if !is_min && found > hi[k] {
                hi[k] = found;
            }
        }
    }
    Ok((lo, hi, eps))
}

fn widen<const N: usize>(lo: &mut [f64; N], hi: &mut [f64; N], p: &[f64; N]) {
    for k in 0..N {
        if lo[k] > p[k] {
            lo[k] = p[k];
        }
        if hi[k] < p[k] {
            hi[k] = p[k];
        }
    }
}

/// Takes the point in the middle into the box, and how far it is from the middle of the two points beside it.
fn measure<const N: usize>(lo: &mut [f64; N], hi: &mut [f64; N], defl: &mut [f64; N], middle: &[f64; N], a: &[f64; N], b: &[f64; N]) {
    widen(lo, hi, middle);
    for k in 0..N {
        let d = (middle[k] - 0.5 * (a[k] + b[k])).abs();
        if defl[k] < d {
            defl[k] = d;
        }
    }
}

/// AdjustExtrCurve and AdjustExtrCurve2d (GeomBndLib_OptimizationHelpers).
fn adjust_extr_curve<const N: usize, F: Fn(f64) -> Result<[f64; N]>>(
    c: &CurveSource<N, F>,
    (umin, umax): (f64, f64),
    extr0: f64,
    side: Side,
) -> Result<f64> {
    let sign = side.sign();
    let mut extr = sign * extr0;
    let u_tol = mx(c.resolution, p_confusion());
    let du = c.last - c.first;
    let rel_tol = u_tol / mx(umin.abs(), umax.abs());
    let value = |u: f64| -> Result<Option<f64>> {
        if u < umin || u > umax {
            return Ok(None);
        }
        Ok(Some(sign * (c.value)(u)?[side.coordinate]))
    };
    if umax - umin < 0.01 * du {
        let (status, found) = brent(value, umin, umax, rel_tol, 100)?;
        if status.has_result() {
            if let Some((_, v)) = found {
                extr = v;
            }
            return Ok(sign * extr);
        }
    }
    let nb_particles = 8.max(real_to_int(32. * (umax - umin) / du));
    let swarm = pso(|x: &[f64; 1]| value(x[0]), &[umin], &[umax], nb_particles)?.1;
    let t = match swarm {
        Some((at, v)) => {
            extr = v;
            at[0]
        }
        None => (umin + umax) / 2.0,
    };
    let step = mn(0.1 * du, (umax - umin) / f64::from(nb_particles + 1));
    let (status, found) = brent(value, mx(t - step, umin), mn(t + step, umax), rel_tol, 100)?;
    if status.has_result() {
        if let Some((_, v)) = found {
            extr = match swarm {
                Some((_, by_swarm)) => mn(v, by_swarm),
                None => v,
            };
        }
    }
    Ok(sign * extr)
}

/// Curv2dCoordFunc and Curv2dCoordMVarFunc. An error of the curve is kept until the method has ended.
struct Coordinate2d<'a, F> {
    value: &'a F,
    part: (f64, f64),
    side: Side,
    error: Option<crate::Error>,
}

impl<F: Fn(f64) -> Result<[f64; 2]>> Coordinate2d<'_, F> {
    fn at(&mut self, u: f64, f: &mut f64) -> bool {
        if u < self.part.0 || u > self.part.1 || self.error.is_some() {
            return false;
        }
        match (self.value)(u) {
            Ok(p) => {
                *f = self.side.sign() * p[self.side.coordinate];
                true
            }
            Err(e) => {
                self.error = Some(e);
                false
            }
        }
    }
    fn end(&mut self) -> Result<()> {
        self.error.take().map_or(Ok(()), Err)
    }
}

impl<F: Fn(f64) -> Result<[f64; 2]>> Function for Coordinate2d<'_, F> {
    fn value(&mut self, x: f64, f: &mut f64) -> bool {
        self.at(x, f)
    }
}

impl<F: Fn(f64) -> Result<[f64; 2]>> MultipleVarFunction for Coordinate2d<'_, F> {
    fn nb_variables(&self) -> i32 {
        1
    }
    fn value(&mut self, x: &Vector, f: &mut f64) -> bool {
        self.at(x[1], f)
    }
}

/// AdjustExtr2dCurve (GeomBndLib_OtherCurve2d.cxx).
fn adjust_extr_2d_curve<F: Fn(f64) -> Result<[f64; 2]>>(c: &CurveSource<2, F>, (umin, umax): (f64, f64), extr0: f64, side: Side) -> Result<f64> {
    let sign = side.sign();
    let mut extr = sign * extr0;
    let u_tol = mx(c.resolution, p_confusion());
    let du = c.last - c.first;
    let rel_tol = u_tol / mx(umin.abs(), umax.abs());
    let mut f = Coordinate2d { value: &c.value, part: (umin, umax), side, error: None };
    if umax - umin < 0.01 * du {
        let mut m = BrentMinimum::new(rel_tol, 100, u_tol);
        m.perform(&mut f, umin, (umin + umax) / 2., umax);
        f.end()?;
        if m.is_done() {
            return Ok(sign * m.minimum().unwrap_or(extr));
        }
    }
    let nb_particles = 8.max(real_to_int(32. * (umax - umin) / du));
    let step = mn(0.1 * du, (umax - umin) / f64::from(nb_particles + 1));
    let (value, at) = math_pso(&mut f, &[umin], &[umax], &[step], nb_particles as usize, 100);
    f.end()?;
    extr = value;
    let t = at[0];
    let mut m = BrentMinimum::new(rel_tol, 100, u_tol);
    m.perform(&mut f, mx(t - step, umin), t, mn(t + step, umax));
    f.end()?;
    if m.is_done() {
        extr = m.minimum().unwrap_or(extr);
    }
    Ok(sign * extr)
}

/// A surface as BoxOptimal asks for it.
pub struct SurfaceSource<F> {
    /// Value(U, V)
    pub value: F,
    /// LastUParameter - FirstUParameter
    pub range_u: f64,
    /// LastVParameter - FirstVParameter
    pub range_v: f64,
    pub nb_u: i32,
    pub nb_v: i32,
}

/// BoxOptimal of GeomBndLib_BezierSurface, _BSplineSurface and _OtherSurface. `grid` gives the points on the
/// parameters (all V of the first U first), as GeomGridEval_Surface does.
pub fn surface_box_optimal<F: Fn(f64, f64) -> Result<[f64; 3]>>(
    s: &SurfaceSource<F>,
    grid: impl FnOnce(&[f64], &[f64]) -> Result<Vec<[f64; 3]>>,
    [umin, umax, vmin, vmax]: [f64; 4],
    tol: f64,
) -> Result<Corners<3>> {
    let (nu, nv) = (s.nb_u, s.nb_v);
    let du = (umax - umin) / f64::from(nu - 1);
    let dv = (vmax - vmin) / f64::from(nv - 1);
    let (du2, dv2) = (du / 2., dv / 2.);
    let us: Vec<f64> = (0..2 * nu - 1).map(|i| umin + f64::from(i) * du2).collect();
    let vs: Vec<f64> = (0..2 * nv - 1).map(|j| vmin + f64::from(j) * dv2).collect();
    let fine = grid(&us, &vs)?;
    let fine_at = |i: i32, j: i32| &fine[(i * (2 * nv - 1) + j) as usize];
    let at = |i: i32, j: i32| fine_at(2 * i, 2 * j);

    let (mut lo, mut hi, mut defl) = ([f64::MAX; 3], [-f64::MAX; 3], [-f64::MAX; 3]);
    for i in 0..nu {
        for j in 0..nv {
            widen(&mut lo, &mut hi, at(i, j));
            if i > 0 {
                measure(&mut lo, &mut hi, &mut defl, fine_at(2 * i - 1, 2 * j), at(i - 1, j), at(i, j));
            }
            if j > 0 {
                measure(&mut lo, &mut hi, &mut defl, fine_at(2 * i, 2 * j - 1), at(i, j - 1), at(i, j));
            }
        }
    }
    let eps = mx(tol, confusion());
    for k in 0..3 {
        let d = defl[k];
        if d <= eps {
            continue;
        }
        for i in 1..=nu {
            for j in 1..=nv {
                let p = at(i - 1, j - 1)[k];
                let is_min = p - lo[k] < d;
                if !is_min && !(hi[k] - p < d) {
                    continue;
                }
                let part = [
                    umin + f64::from(0.max(i - 2)) * du,
                    umin + f64::from((nu - 1).min(i)) * du,
                    vmin + f64::from(0.max(j - 2)) * dv,
                    vmin + f64::from((nv - 1).min(j)) * dv,
                ];
                let extr = if is_min { lo[k] } else { hi[k] };
                let found = adjust_extr_surf(s, part, extr, eps, Side { coordinate: k, is_min })?;
                if is_min && found < lo[k] {
                    lo[k] = found;
                } else if !is_min && found > hi[k] {
                    hi[k] = found;
                }
            }
        }
    }
    Ok((lo, hi, eps))
}

/// How far a part of a surface reaches in one direction where only some places of it count, looked for from points on a
/// grid. OCCT has no such class.
pub struct SurfacePeaks<F> {
    source: SurfaceSource<F>,
    us: Vec<f64>,
    vs: Vec<f64>,
    points: Vec<[f64; 3]>,
    /// Which of the points count, as far as they have been asked for.
    counts: Vec<Option<bool>>,
}

impl<F: Fn(f64, f64) -> Result<[f64; 3]>> SurfacePeaks<F> {
    pub fn new(
        source: SurfaceSource<F>,
        grid: impl FnOnce(&[f64], &[f64]) -> Result<Vec<[f64; 3]>>,
        [umin, umax, vmin, vmax]: [f64; 4],
    ) -> Result<Self> {
        let along = |a: f64, b: f64, n: i32| -> Vec<f64> { (0..n).map(|i| a + (b - a) * f64::from(i) / f64::from(n - 1)).collect() };
        let (us, vs) = (along(umin, umax, source.nb_u), along(vmin, vmax, source.nb_v));
        let points = grid(&us, &vs)?;
        let counts = vec![None; points.len()];
        Ok(SurfacePeaks { source, us, vs, points, counts })
    }

    /// The least (`is_min`) or greatest value of a coordinate (0, 1, 2) at the places that are the farthest out among
    /// those around them and that `is_inside` accepts. `None` where none is farther out than `beyond`. What reaches
    /// farther out at the border of the places that count is not looked for. Without `asks_points` only the ends of the
    /// ways up are asked for, for an `is_inside` that takes long.
    pub fn farthest<E: From<crate::Error>>(
        &mut self,
        coordinate: usize,
        is_min: bool,
        beyond: f64,
        asks_points: bool,
        mut is_inside: impl FnMut(f64, f64) -> std::result::Result<bool, E>,
    ) -> std::result::Result<Option<f64>, E> {
        let side = Side { coordinate, is_min };
        let (nu, nv) = (self.us.len(), self.vs.len());
        let height = |i: usize, j: usize| -side.sign() * self.points[i * nv + j][coordinate];
        let around = |i: usize, n: usize, steps: usize| i.saturating_sub(steps)..(i + steps + 1).min(n);
        let least = -side.sign() * beyond;
        // A place between the points is higher than the points around it by less than these differ from each other.
        let reach = |i: usize, j: usize| {
            let h = height(i, j);
            let beside = around(i, nu, 2).flat_map(|x| around(j, nv, 2).map(move |y| (x, y)));
            h + beside.fold(0.0f64, |most, (x, y)| mx(most, (h - height(x, y)).abs()))
        };
        let all = (0..nu).flat_map(|i| (0..nv).map(move |j| (i, j)));
        let near: Vec<(usize, usize, f64)> = all.map(|(i, j)| (i, j, reach(i, j))).filter(|n| n.2 > least).collect();
        for &(i, j, _) in &near {
            if asks_points && self.counts[i * nv + j].is_none() {
                self.counts[i * nv + j] = Some(is_inside(self.us[i], self.vs[j])?);
            }
        }
        let counts = |i: usize, j: usize| self.counts[i * nv + j] == Some(true);
        // The highest among all points around, or among those that count: beside the border the way up may lead out.
        // Of points as high as each other every one is a start, for a ridge may go in and out.
        let is_top = |i: usize, j: usize, only: bool| {
            let mut beside = around(i, nu, 1).flat_map(|x| around(j, nv, 1).map(move |y| (x, y)));
            let flat = 1e-12 * height(i, j).abs();
            beside.all(|(x, y)| height(x, y) <= height(i, j) + flat || (only && !counts(x, y)))
        };
        let mut starts = near;
        starts.retain(|&(i, j, _)| is_top(i, j, false) || (counts(i, j) && is_top(i, j, true)));
        starts.sort_by(|a, b| height(b.0, b.1).total_cmp(&height(a.0, a.1)));
        let mut highest = least;
        let mut outside: Vec<[f64; 2]> = Vec::new();
        for (i, j, reach) in starts {
            if counts(i, j) {
                highest = mx(highest, height(i, j));
            }
            if reach <= highest {
                continue;
            }
            let (at, top) = self.climb(i, j, side)?;
            let is_known = |q: &[f64; 2]| (0..2).all(|k| (q[k] - at[k]).abs() <= 1e-9 * (1. + at[k].abs()));
            if top <= highest || outside.iter().any(is_known) {
                continue;
            }
            if is_inside(at[0], at[1])? {
                highest = top;
            } else {
                outside.push(at);
            }
        }
        Ok((highest > least).then_some(-side.sign() * highest))
    }

    /// From a point of the grid to the top of the hill it lies on: the parameters and how far out it is. The way leads
    /// through windows of two cells each way.
    fn climb(&self, i: usize, j: usize, side: Side) -> Result<([f64; 2], f64)> {
        const WINDOWS: usize = 200;
        let (first, last) = ([self.us[0], self.vs[0]], [self.us[self.us.len() - 1], self.vs[self.vs.len() - 1]]);
        let cell = [(last[0] - first[0]) / (self.us.len() - 1) as f64, (last[1] - first[1]) / (self.vs.len() - 1) as f64];
        let depth = |[u, v]: [f64; 2]| -> Result<f64> { Ok(side.sign() * (self.source.value)(u, v)?[side.coordinate]) };
        let mut at = [self.us[i], self.vs[j]];
        let mut best = depth(at)?;
        if !(cell[0] > 0. && cell[1] > 0.) {
            return Ok((at, -best));
        }
        for _ in 0..WINDOWS {
            // The nearest place in the window, and how far outside of it, in cells.
            let within = |x: &[f64; 2]| {
                let mut out = 0.;
                let place = std::array::from_fn(|k| {
                    let step = mn(mx(x[k], -1.), 1.);
                    let p = at[k] + step * cell[k];
                    let q = mn(mx(p, first[k]), last[k]);
                    out += (x[k] - step).abs() + (p - q).abs() / cell[k];
                    q
                });
                (place, out)
            };
            let slope = {
                let mut most = 0.0f64;
                for x in [[-1., 0.], [1., 0.], [0., -1.], [0., 1.]] {
                    most = mx(most, (depth(within(&x).0)? - best).abs());
                }
                10. * most
            };
            let f = |x: &[f64; 2]| -> Result<Option<f64>> {
                let (place, out) = within(x);
                Ok(Some(depth(place)? + slope * out))
            };
            let Some((x, _)) = powell_with_directions(f, &[0., 0.], &[[0.2, 0.], [0., 0.2]], 1e-8, 1e-16, 50)?.1 else { break };
            let place = within(&x).0;
            let value = depth(place)?;
            let gain = best - value;
            if gain > 0. {
                (at, best) = (place, value);
            }
            if gain <= 1e-13 * best.abs() {
                break;
            }
        }
        Ok((at, -best))
    }
}

/// AdjustExtrSurf with SurfCoordFunc: outside its part the surface goes on from the edge with a steep rise.
fn adjust_extr_surf<F: Fn(f64, f64) -> Result<[f64; 3]>>(
    s: &SurfaceSource<F>,
    [umin, umax, vmin, vmax]: [f64; 4],
    extr0: f64,
    tol: f64,
    side: Side,
) -> Result<f64> {
    let sign = side.sign();
    let mut extr = sign * extr0;
    let mut rel_tol = 2. * tol;
    if extr.abs() > tol {
        rel_tol /= extr.abs();
    }
    let value = |u: f64, v: f64| -> Result<f64> { Ok(sign * (s.value)(u, v)?[side.coordinate]) };
    let mid_v = (vmin + vmax) / 2.;
    let (f1, f2) = (value(umin, mid_v)?, value(umax, mid_v)?);
    let d_u = ((f2 - f1) / (umax - umin)).abs();
    let mid_u = (umin + umax) / 2.;
    let (f1, f2) = (value(mid_u, vmin)?, value(mid_u, vmax)?);
    let d_v = ((f2 - f1) / (vmax - vmin)).abs();
    let penalty = mx(10. * mx(d_u, d_v), 1.);
    // The nearest parameter within the bounds, and what it costs.
    let within = |x: f64, lower: f64, upper: f64| {
        if x < lower {
            (lower, penalty * (lower - x))
        } else if x > upper {
            (upper, penalty * (x - upper))
        } else {
            (x, 0.)
        }
    };
    let f = |x: &[f64; 2]| -> Result<Option<f64>> {
        if x[0] >= umin && x[0] <= umax && x[1] >= vmin && x[1] <= vmax {
            return Ok(Some(value(x[0], x[1])?));
        }
        let (u, u_pen) = within(x[0], umin, umax);
        let (v, v_pen) = within(x[1], vmin, vmax);
        Ok(Some(value(u, v)? + u_pen + v_pen))
    };
    let nb_u = 8.max(real_to_int(32. * (umax - umin) / s.range_u));
    let nb_v = 8.max(real_to_int(32. * (vmax - vmin) / s.range_v));
    let t = match pso(f, &[umin, vmin], &[umax, vmax], nb_u * nb_v)?.1 {
        Some((at, v)) => {
            extr = v;
            at
        }
        None => [(umin + umax) / 2.0, (vmin + vmax) / 2.0],
    };
    let (status, found) = powell_with_directions(f, &t, &[[1., 0.], [0., 1.]], rel_tol, tol, 200)?;
    if status.has_result() {
        if let Some((_, v)) = found {
            extr = mn(extr, v);
        }
    }
    Ok(sign * extr)
}
