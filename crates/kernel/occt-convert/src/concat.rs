// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ConcatC1 and C0BSplineToC1BSplineCurve of GeomConvert and Geom2dConvert: B-splines that follow each other become as
//! few curves as their tangents allow, each of them C1.

use occt_bspl::{bsplclib, function_product as product};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d};
use occt_geom::{BSplineCurve, Curve, GeomCurve};
use occt_gp::{precision, Dir, Pnt, Pnt2d, Vec3};

use crate::{geom2d_convert, geom_convert, hermit, Error, ParameterisationType, Result};

const CONFUSION: f64 = precision::confusion();
/// GeomAbs_BSplineCurve::MaxDegree() / 2, as the C++ asks it of the 2D curve in both cases.
const HALF_MAX_DEGREE: i32 = 12;

/// What the 2D and the 3D B-spline have in common here.
pub trait Spline: Clone {
    const DIM: usize;
    fn degree(&self) -> i32;
    fn knots(&self) -> &[f64];
    fn mults(&self) -> &[i32];
    fn flat_knots(&self) -> &[f64];
    fn weights(&self) -> Vec<f64>;
    fn is_rational(&self) -> bool;
    fn is_periodic(&self) -> bool;
    fn first_u_knot_index(&self) -> i32;
    fn last_u_knot_index(&self) -> i32;
    fn first(&self) -> f64;
    fn last(&self) -> f64;
    fn locate_u(&self, u: f64, tol: f64) -> (i32, i32);
    /// The coordinates of the poles, one pole after the other.
    fn poles_flat(&self) -> Vec<f64>;
    fn from_flat(poles: &[f64], weights: Vec<f64>, knots: Vec<f64>, mults: Vec<i32>, degree: i32) -> Result<Self>;
    fn set_weight(&mut self, i: i32, w: f64) -> Result<()>;
    fn segment(&mut self, u1: f64, u2: f64) -> Result<()>;
    /// The length of the first derivative.
    fn speed(&self, u: f64) -> Result<f64>;
    /// CompCurveToBSplineCurve: this curve and another one that begins or ends where it does.
    fn joined(&self, other: &Self, tol: f64, after: bool) -> Result<Self>;
    /// SetPeriodic, and the last knot taken out as far as the curve allows.
    fn close(&mut self) -> Result<()>;
    /// Is the junction of the end of this curve and the begin of the next at least G1?
    fn is_g1_with(&self, next: &Self, tl: f64, ta: f64) -> Result<bool>;
    /// Do the ends meet, with parallel tangents?
    fn is_closed_smoothly(&self, tol: f64, ta: f64) -> Result<bool>;
    /// The tolerance for equal knots in MultNumandDenom.
    fn knot_tolerance(&self) -> f64;
    /// ConcatC1 joins with the end of the curve first in 3D.
    const AFTER: bool;
}

macro_rules! common {
    () => {
        fn degree(&self) -> i32 {
            self.degree()
        }
        fn knots(&self) -> &[f64] {
            self.knots()
        }
        fn mults(&self) -> &[i32] {
            self.multiplicities()
        }
        fn flat_knots(&self) -> &[f64] {
            self.knot_sequence()
        }
        fn weights(&self) -> Vec<f64> {
            self.weights()
        }
        fn is_rational(&self) -> bool {
            self.is_rational()
        }
        fn first_u_knot_index(&self) -> i32 {
            self.first_u_knot_index()
        }
        fn last_u_knot_index(&self) -> i32 {
            self.last_u_knot_index()
        }
        fn first(&self) -> f64 {
            self.first_parameter()
        }
        fn last(&self) -> f64 {
            self.last_parameter()
        }
        fn locate_u(&self, u: f64, tol: f64) -> (i32, i32) {
            self.locate_u(u, tol, false)
        }
        fn set_weight(&mut self, i: i32, w: f64) -> Result<()> {
            self.set_weight(i, w)
        }
        fn segment(&mut self, u1: f64, u2: f64) -> Result<()> {
            self.segment(u1, u2, precision::p_confusion())
        }
        fn speed(&self, u: f64) -> Result<f64> {
            Ok(self.d1(u)?.d1.magnitude())
        }
        fn close(&mut self) -> Result<()> {
            self.set_periodic();
            let last = self.last_u_knot_index();
            let mult = self.multiplicity(last)?;
            self.remove_knot(last, mult - 1, CONFUSION)?;
            Ok(())
        }
    };
}

/// The order of continuity of a spline at a parameter: that of the knot there, or 5 between the knots.
fn order_at(degree: i32, mults: &[i32], (i1, i2): (i32, i32)) -> i32 {
    if i1 > 1 && i2 < mults.len() as i32 && i1 == i2 {
        degree - mults[(i1 - 1) as usize]
    } else {
        5
    }
}

impl Spline for BSplineCurve2d {
    common!();
    const DIM: usize = 2;
    const AFTER: bool = false;
    fn is_periodic(&self) -> bool {
        GeomCurve2d::is_periodic(self)
    }
    fn poles_flat(&self) -> Vec<f64> {
        self.poles().iter().flat_map(|p| [p.x(), p.y()]).collect()
    }
    fn from_flat(poles: &[f64], weights: Vec<f64>, knots: Vec<f64>, mults: Vec<i32>, degree: i32) -> Result<Self> {
        let poles = poles.chunks_exact(2).map(|p| Pnt2d::new(p[0], p[1])).collect();
        BSplineCurve2d::new_rational(poles, weights, knots, mults, degree, false)
    }
    fn joined(&self, other: &Self, tol: f64, after: bool) -> Result<Self> {
        let mut c = geom2d_convert::CompCurveToBSplineCurve2d::with_curve(&Curve2d::BSpline(self.clone()), ParameterisationType::TgtThetaOver2)?;
        if !c.add(&Curve2d::BSpline(other.clone()), tol, after)? {
            return Err(Error::Construction("Geom2dConvert Concatenation Error"));
        }
        c.bspline_curve().cloned().ok_or(Error::Construction("Geom2dConvert Concatenation Error"))
    }
    /// Geom2dConvert's own Continuity.
    fn is_g1_with(&self, next: &Self, tl: f64, ta: f64) -> Result<bool> {
        let (u1, u2) = (self.last_parameter(), next.first_parameter());
        let cont1 = order_at(self.degree(), self.multiplicities(), self.locate_u(u1, self.resolution(tl), false));
        let cont2 = order_at(next.degree(), next.multiplicities(), next.locate_u(u2, next.resolution(tl), false));
        let (a, b) = (self.d1(u1)?, next.d1(u2)?);
        if !(a.p.square_distance(&b.p) <= tl * tl) {
            return Err(Error::Construction("Geom2dConvert: the curves do not meet"));
        }
        if cont1 == 0 || cont2 == 0 || !(a.d1.square_magnitude() >= tl * tl && b.d1.square_magnitude() >= tl * tl) {
            return Ok(false);
        }
        let (m1, m2) = (a.d1.magnitude(), b.d1.magnitude());
        let value = a.d1.dot(&b.d1);
        if m1 <= m2 + tl && m1 >= m2 - tl && value / (m1 * m2) >= 1. - ta * ta {
            return Ok(true);
        }
        let (mut d1, mut d2) = (a.d1, b.d1);
        d1.normalize()?;
        d2.normalize()?;
        Ok(d1.dot(&d2).abs() >= 1. - ta * ta)
    }
    fn is_closed_smoothly(&self, tol: f64, ta: f64) -> Result<bool> {
        let (a, b) = (self.d1(self.first_parameter())?, self.d1(self.last_parameter())?);
        Ok(a.p.square_distance(&b.p) < tol * tol && a.d1.is_parallel(&b.d1, ta)?)
    }
    fn knot_tolerance(&self) -> f64 {
        10. * occt_bspl::epsilon(self.knots()[self.knots().len() - 1].abs())
    }
}

/// GeomLProp_CLProps::Tangent: the first derivative that is not null, turned the way the curve runs.
fn tangent(c: &BSplineCurve, u: f64, order: usize, tol: f64) -> Result<Option<Dir>> {
    let d = c.d3(u)?;
    for (k, v) in [d.d1, d.d2, d.d3].into_iter().enumerate().take(order) {
        if !(v.square_magnitude() > tol * tol) {
            continue;
        }
        let mut v = v;
        if k > 0 {
            let (first, last) = (c.first_parameter(), c.last_parameter());
            let delta = ((last - first) * 1.0e-3).max(1.0e-7);
            let u2 = if u - first < delta { u + delta } else { u - delta };
            let (p1, p2) = (c.d0(u.min(u2))?, c.d0(u.max(u2))?);
            if v.dot(&Vec3::from_points(&p1, &p2)) < 0. {
                v.reverse();
            }
        }
        return Ok(Some(Dir::from_vec(v)?));
    }
    Ok(None)
}

impl Spline for BSplineCurve {
    common!();
    const DIM: usize = 3;
    const AFTER: bool = true;
    fn is_periodic(&self) -> bool {
        GeomCurve::is_periodic(self)
    }
    fn poles_flat(&self) -> Vec<f64> {
        self.poles().iter().flat_map(|p| [p.x(), p.y(), p.z()]).collect()
    }
    fn from_flat(poles: &[f64], weights: Vec<f64>, knots: Vec<f64>, mults: Vec<i32>, degree: i32) -> Result<Self> {
        let poles = poles.chunks_exact(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect();
        BSplineCurve::new_rational(poles, weights, knots, mults, degree, false, true)
    }
    fn joined(&self, other: &Self, tol: f64, after: bool) -> Result<Self> {
        let mut c = geom_convert::CompCurveToBSplineCurve::with_curve(&Curve::BSpline(self.clone()), ParameterisationType::TgtThetaOver2)?;
        if !c.add(&Curve::BSpline(other.clone()), tol, after, true, 0)? {
            return Err(Error::Construction("GeomConvert Concatenation Error"));
        }
        c.bspline_curve().cloned().ok_or(Error::Construction("GeomConvert Concatenation Error"))
    }
    /// GeomLProp::Continuity at least G1.
    fn is_g1_with(&self, next: &Self, tl: f64, ta: f64) -> Result<bool> {
        let (u1, u2) = (self.last_parameter(), next.first_parameter());
        let derivatives = |c: &BSplineCurve, u: f64| {
            let cont = order_at(c.degree(), c.multiplicities(), c.locate_u(u, c.resolution(tl), false));
            match cont {
                5.. => 3,
                4 => 2,
                2 => 1,
                _ => 0,
            }
        };
        let (n1, n2) = (derivatives(self, u1), derivatives(next, u2));
        let (a, b) = (self.d1(u1)?, next.d1(u2)?);
        if !a.p.is_equal(&b.p, tl) {
            return Err(Error::Construction("GeomLProp: the curves do not meet"));
        }
        if n1 < 1 || n2 < 1 {
            return Ok(false);
        }
        if a.d1.reversed().is_equal(&b.d1.reversed(), tl, ta)? {
            return Ok(true);
        }
        Ok(match (tangent(self, u1, n1, tl)?, tangent(next, u2, n2, tl)?) {
            (Some(t1), Some(t2)) => t1.reversed().is_equal(&t2.reversed(), ta),
            _ => false,
        })
    }
    fn is_closed_smoothly(&self, _tol: f64, ta: f64) -> Result<bool> {
        let (a, b) = (self.d1(self.first_parameter())?, self.d1(self.last_parameter())?);
        Ok(self.is_closed() && a.d1.is_parallel(&b.d1, ta)?)
    }
    fn knot_tolerance(&self) -> f64 {
        let k = self.knots();
        let len = k[k.len() - 1] - k[0];
        let tol = precision::p_confusion();
        if len / 5. < tol {
            len / 5.
        } else {
            tol
        }
    }
}

/// MultNumandDenom: the curve with numerator and denominator multiplied by the function of [`hermit::solution`].
fn mult_num_and_denom<S: Spline>(a: &BSplineCurve2d, bs: &S) -> Result<S> {
    let knots = bs.knots();
    let (start, end) = (knots[0], knots[knots.len() - 1]);
    let tolerance = bs.knot_tolerance();
    let mut a_knots = a.knots().to_vec();
    bsplclib::reparametrize(bs.first(), bs.last(), &mut a_knots);
    let ancore = BSplineCurve2d::new(a.poles().to_vec(), a_knots.clone(), a.multiplicities().to_vec(), a.degree(), false)?;
    let (nb, res_knots, res_mults) = product::merge_bspline_knots(
        tolerance,
        start,
        end,
        (a.degree(), &a_knots, a.multiplicities()),
        (bs.degree(), knots, bs.mults()),
    );
    let degree = bs.degree() + a.degree();
    let mut res_flat = vec![0.; (nb + degree + 1) as usize];
    bsplclib::knot_sequence0(&res_knots, &res_mults, &mut res_flat, false);
    let w = bs.weights();
    let mut poles = bs.poles_flat();
    for (p, w) in poles.chunks_exact_mut(S::DIM).zip(&w) {
        p.iter_mut().for_each(|x| *x *= w);
    }
    let (from, to) = (res_flat[degree as usize], res_flat[nb as usize]);
    let law = |u: f64| {
        if !(u >= from && u <= to) {
            return Err(occt_bspl::Error::Failure("GeomConvert_law_evaluator"));
        }
        ancore.d0(u).map(|p| p.y()).map_err(|_| occt_bspl::Error::Failure("GeomConvert_law_evaluator"))
    };
    let mut num = product::function_multiply(law, bs.degree(), bs.flat_knots(), S::DIM, &poles, &res_flat, degree)?;
    let den = product::function_multiply(law, bs.degree(), bs.flat_knots(), 1, &w, &res_flat, degree)?;
    for (p, w) in num.chunks_exact_mut(S::DIM).zip(&den) {
        p.iter_mut().for_each(|x| *x /= w);
    }
    S::from_flat(&num, den, res_knots, res_mults, degree)
}

/// Pretreatment: weights that are equal at the ends become one there.
fn pretreatment<S: Spline>(tab: &mut [S]) -> Result<()> {
    for c in tab {
        if !c.is_rational() {
            continue;
        }
        let w = c.weights();
        let n = w.len();
        let a = w[0];
        if n >= 2 && w[1] == a && w[n - 2] == a && w[n - 1] == a {
            for j in 0..n {
                let wj = c.weights()[j];
                c.set_weight(j as i32 + 1, wj / a)?;
            }
        }
    }
    Ok(())
}

/// NeedToBeTreated: a rational curve whose weights at the ends are not one.
fn need_to_be_treated<S: Spline>(c: &S) -> bool {
    if !c.is_rational() {
        return false;
    }
    let w = c.weights();
    let n = w.len();
    let off = |x: f64| x < 1. - CONFUSION || x > 1. + CONFUSION;
    bsplclib::is_rational(&w, 1, n as i32) && n >= 2 && [w[0], w[1], w[n - 2], w[n - 1]].into_iter().any(off)
}
fn treated<S: Spline>(c: &S) -> Result<S> {
    if need_to_be_treated(c) {
        mult_num_and_denom(&hermit::solution(c)?, c)
    } else {
        Ok(c.clone())
    }
}

/// Need2DegRepara: joined to a ring with equal speeds at the junctions, do first and last speed differ?
fn need_double_degree<S: Spline>(tab: &[S]) -> Result<bool> {
    let mut ratio = 1.;
    for w in tab.windows(2) {
        ratio = ratio * w[0].speed(w[0].last())? / w[1].speed(w[1].first())?;
    }
    Ok(!(1. - CONFUSION..=1. + CONFUSION).contains(&ratio))
}

/// ReorderArrayOfG1Curves: the ring begins behind curve `start`.
fn reorder<S: Spline>(curves: &mut [S], toler: &mut [f64], g1: &mut [bool], start: usize, closed_toler: f64) {
    let n = curves.len();
    curves.rotate_left(start + 1);
    let shift = |old: &[f64]| -> Vec<f64> {
        let mut t = old[start + 1..].to_vec();
        t.push(closed_toler);
        t.extend_from_slice(&old[..start]);
        t
    };
    let new_toler = shift(toler);
    let mut new_g1 = g1[start + 1..].to_vec();
    new_g1.push(true);
    new_g1.extend_from_slice(&g1[..start]);
    toler.copy_from_slice(&new_toler[..n - 1]);
    g1.copy_from_slice(&new_g1[..n - 1]);
}

/// The last curve of a ring over a changed parameter, so that the speed is that of its neighbours at both ends.
fn with_speeds<S: Spline>(c: &S, speed_before: f64, speed_behind: f64) -> Result<S> {
    let degree = c.degree();
    let (umin, umax) = (c.first(), c.last());
    let lambda = c.speed(umin)? / speed_before;
    let lambda2 = speed_behind / c.speed(umax)?;
    let tmax = 2. * lambda * (umax - umin) / (1. + lambda * lambda2);
    let a = (lambda * lambda2 - 1.) / (2. * lambda * tmax);
    let b = 1. / lambda;
    let mut knots = c.knots().to_vec();
    let mut mults = c.mults().to_vec();
    let mut flat = vec![0.; c.weights().len() + degree as usize + 1];
    bsplclib::knot_sequence0(&knots, &mults, &mut flat, false);
    knots[0] = 0.;
    for k in &mut knots[1..] {
        *k = (-b + (b * b - 4. * a * (umin - *k)).sqrt()) / (2. * a);
    }
    mults.iter_mut().for_each(|m| *m += degree);
    let mut new_flat = vec![0.; flat.len() + (degree as usize) * knots.len()];
    bsplclib::knot_sequence0(&knots, &mults, &mut new_flat, false);
    let w = c.weights();
    let mut poles = c.poles_flat();
    for (p, w) in poles.chunks_exact_mut(S::DIM).zip(&w) {
        p.iter_mut().for_each(|x| *x *= w);
    }
    let f = |u: f64| (a * u + b) * u + umin;
    let mut new_poles = product::function_reparameterise(f, degree, &flat, S::DIM, &poles, &new_flat, 2 * degree)?;
    let new_weights = product::function_reparameterise(f, degree, &flat, 1, &w, &new_flat, 2 * degree)?;
    for (p, w) in new_poles.chunks_exact_mut(S::DIM).zip(&new_weights) {
        p.iter_mut().for_each(|x| *x /= w);
    }
    S::from_flat(&new_poles, new_weights, knots, mults, 2 * degree)
}

/// ConcatC1: joins the curves wherever the tangents agree. `closed` says that the last one leads into the first; it is
/// taken back when the ring cannot be made. The second result gives the first curve of each group, and where the last
/// group ends.
pub fn concat_c1<S: Spline>(
    curves: &[S],
    toler: &[f64],
    closed: &mut bool,
    closed_toler: f64,
    angular_toler: f64,
) -> Result<(Vec<S>, Vec<usize>)> {
    let n = curves.len();
    if n == 0 || toler.len() + 1 < n {
        return Err(Error::OutOfRange("ConcatC1: no curves"));
    }
    let mut curves = curves.to_vec();
    let mut toler = toler[..n - 1].to_vec();
    let mut g1 = Vec::with_capacity(n - 1);
    for (w, t) in curves.windows(2).zip(&toler) {
        g1.push(w[0].is_g1_with(&w[1], *t, angular_toler)?);
    }
    // How many junctions behind `index` are smooth.
    let smooth = |g1: &[bool], index: usize| g1[index..].iter().take_while(|&&x| x).count();
    let mut nb_group = 0;
    let mut index = 0;
    let mut group0 = 0;
    while index < n {
        occt_parallel::tick();
        let k = smooth(&g1, index.min(n - 1));
        nb_group += 1;
        if index == 0 {
            group0 = k;
        }
        index += 1 + k;
    }
    if *closed && nb_group != 1 {
        nb_group -= 1;
        reorder(&mut curves, &mut toler, &mut g1, group0, closed_toler);
    }

    pretreatment(&mut curves)?;
    let double_degree = need_double_degree(&curves)?;
    if nb_group == 1 && *closed && double_degree && curves[n - 1].degree() > HALF_MAX_DEGREE {
        *closed = false;
    }
    let mut out = Vec::with_capacity(nb_group);
    if nb_group == 1 && *closed {
        // One smooth ring: the curve of the smallest degree comes last, for its degree is doubled.
        let mut min = 0;
        for (i, c) in curves.iter().enumerate() {
            if c.degree() <= curves[min].degree() {
                min = i;
            }
        }
        if min != n - 1 {
            reorder(&mut curves, &mut toler, &mut g1, min, closed_toler);
        }
        let mut ring = treated(&curves[0])?;
        for j in 1..n {
            let mut c = treated(&curves[j])?;
            if j == n - 1 && double_degree {
                c = with_speeds(&c, ring.speed(ring.last())?, curves[0].speed(curves[0].first())?)?;
            }
            ring = ring.joined(&c, toler[j - 1], false)?;
        }
        ring.close()?;
        out.push(ring);
        return Ok((out, vec![0, 0]));
    }
    let mut indices = Vec::with_capacity(nb_group + 1);
    let offset = if !*closed || nb_group == 1 { 0 } else { group0 + 1 };
    let mut index = 0;
    for _ in 0..nb_group {
        let k = smooth(&g1, index.min(n - 1));
        indices.push(index + offset);
        let mut c = treated(&curves[index])?;
        for j in index + 1..=index + k {
            c = c.joined(&treated(&curves[j])?, toler[j - 1], S::AFTER)?;
        }
        out.push(c);
        index += 1 + k;
    }
    indices.push(offset);
    Ok((out, indices))
}

/// C0BSplineToArrayOfC1BSplineCurve: the curve cut at its knots without a derivative, and joined where it is smooth.
fn c0_bspline_to_array_of_c1<S: Spline>(bs: &S, angular_toler: f64, toler: f64) -> Result<Vec<S>> {
    let (first, last) = (bs.first_u_knot_index() as usize, bs.last_u_knot_index() as usize);
    let (mults, knots, degree) = (bs.mults(), bs.knots(), bs.degree());
    let from = if S::DIM == 2 { first + 1 } else { first };
    let mut nb = 1 + (from..last).filter(|&i| mults[i - 1] == degree).count();
    if S::DIM == 2 {
        nb = nb.min(knots.len() - 1);
    }
    if nb <= 1 {
        return Ok(vec![bs.clone()]);
    }
    let mut curves = Vec::with_capacity(nb);
    let mut u2 = bs.first();
    let mut j = first + 1;
    for _ in 0..nb {
        let u1 = u2;
        while j < last && mults[j - 1] < degree {
            occt_parallel::tick();
            j += 1;
        }
        u2 = *knots.get(j - 1).ok_or(Error::OutOfRange("C0BSplineToArrayOfC1BSplineCurve"))?;
        j += 1;
        let mut c = bs.clone();
        c.segment(u1, u2)?;
        curves.push(c);
    }
    let mut closed = bs.is_closed_smoothly(toler, angular_toler)?;
    // The 2D version leaves the angle for ConcatC1 to its default.
    let angular_toler = if S::DIM == 2 { precision::angular() } else { angular_toler };
    Ok(concat_c1(&curves, &vec![toler; nb - 1], &mut closed, toler, angular_toler)?.0)
}

/// C0BSplineToC1BSplineCurve: the curve with as few knots without a derivative as possible.
pub fn c0_bspline_to_c1<S: Spline>(bs: &S, toler: f64) -> Result<S> {
    c0_bspline_to_c1_angular(bs, toler, 1.0e-7)
}

/// C0BSplineToC1BSplineCurve with the angle up to which two tangents are taken for parallel.
pub fn c0_bspline_to_c1_angular<S: Spline>(bs: &S, toler: f64, angular_toler: f64) -> Result<S> {
    let mut parts = c0_bspline_to_array_of_c1(bs, angular_toler, toler)?.into_iter();
    let mut c = parts.next().ok_or(Error::Construction("C0BSplineToC1BSplineCurve"))?;
    for p in parts {
        c = c.joined(&p, toler, S::DIM == 2)?;
    }
    Ok(c)
}
