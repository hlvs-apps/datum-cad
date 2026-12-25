// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Geom2dConvert::ConcatC1` and `C0BSplineToC1BSplineCurve` (ModelingData/TKGeomBase/Geom2dConvert/Geom2dConvert.cxx),
//! with the static functions of that file they need, and `BSplCLib::MergeBSplineKnots`.

use occt_bspl::{bsplclib, plib};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d};
use occt_geom::{Error, Result, Shape};
use occt_gp::{precision, Pnt2d};

use crate::conic::ParameterisationType;
use crate::geom2d_convert::CompCurveToBSplineCurve2d;
use crate::hermit;

const NOT_JOINED: Error = Error::Construction("Geom2dConvert Concatenation Error");

/// `BSplCLib::MergeBSplineKnots`: knots and multiplicities of the product of two splines, and how many poles it has.
fn merge_bspline_knots(
    tolerance: f64,
    start_value: f64,
    end_value: f64,
    (degree1, knots1, mults1): (i32, &[f64], &[i32]),
    (degree2, knots2, mults2): (i32, &[f64], &[i32]),
) -> (usize, Vec<f64>, Vec<i32>) {
    let degree = degree1 + degree2;
    let (mut new_knots, mut new_mults) = (Vec::new(), Vec::new());
    if start_value < end_value - tolerance {
        let (mut k1, mut k2) = (knots1.to_vec(), knots2.to_vec());
        bsplclib::reparametrize(start_value, end_value, &mut k1);
        bsplclib::reparametrize(start_value, end_value, &mut k2);
        let mut jj = 0;
        for (&k, &m) in k1.iter().zip(mults1) {
            while jj < k2.len() && k2[jj] <= k - tolerance {
                new_knots.push(k2[jj]);
                new_mults.push(mults2[jj] + degree1);
                jj += 1;
            }
            let mut mult = m + degree2;
            while jj < k2.len() && k2[jj] <= k + tolerance {
                mult = degree - (degree1 - m).min(degree2 - mults2[jj]);
                jj += 1;
            }
            new_knots.push(k);
            new_mults.push(mult);
        }
    } else {
        new_knots.extend([start_value, end_value]);
        new_mults.extend([0, 0]);
    }
    let last = new_mults.len() - 1;
    new_mults[0] = degree + 1;
    new_mults[last] = degree + 1;
    ((new_mults.iter().sum::<i32>() - degree - 1) as usize, new_knots, new_mults)
}

fn flat(knots: &[f64], mults: &[i32]) -> Vec<f64> {
    let mut f = vec![0.0; mults.iter().sum::<i32>() as usize];
    bsplclib::knot_sequence0(knots, mults, &mut f, false);
    f
}

/// The poles times their weights, one coordinate after the other.
fn weighted(bs: &BSplineCurve2d) -> Vec<f64> {
    bs.poles().iter().zip(bs.weights()).flat_map(|(p, w)| [p.x() * w, p.y() * w]).collect()
}

fn divided(poles: &[f64], weights: &[f64]) -> Vec<Pnt2d> {
    poles.chunks_exact(2).zip(weights).map(|(p, w)| Pnt2d::new(p[0] / w, p[1] / w)).collect()
}

/// `MultNumandDenom`: numerator and denominator of `bs` times the heights of `a`.
fn mult_num_and_denom(a: &BSplineCurve2d, bs: &BSplineCurve2d) -> Result<BSplineCurve2d> {
    let (start_value, end_value) = (bs.knot(1)?, bs.knot(bs.nb_knots())?);
    let tolerance = 10.0 * occt_bspl::epsilon(end_value.abs());
    let mut a_knots = a.knots().to_vec();
    bsplclib::reparametrize(bs.first_parameter(), bs.last_parameter(), &mut a_knots);
    let ancore = BSplineCurve2d::new(a.poles(), a_knots.clone(), a.multiplicities().to_vec(), a.degree(), false)?;
    let (_, knots, mults) = merge_bspline_knots(
        tolerance,
        start_value,
        end_value,
        (a.degree(), &a_knots, a.multiplicities()),
        (bs.degree(), bs.knots(), bs.multiplicities()),
    );
    let degree = bs.degree() + a.degree();
    let flat_knots = flat(&knots, &mults);
    let (first, last) = (flat_knots[degree as usize], flat_knots[flat_knots.len() - 1 - degree as usize]);
    let mut law = |u: f64| if u >= first && u <= last { ancore.d0(u).ok().map(|p| p.y()) } else { None };
    let mut times = |dim: usize, poles: &[f64]| {
        bsplclib::function_multiply(&mut law, bs.degree(), bs.knot_sequence(), dim, poles, &flat_knots, degree)
    };
    let num = times(2, &weighted(bs))?;
    let den = times(1, &bs.weights())?;
    BSplineCurve2d::new_rational(divided(&num, &den), den, knots, mults, degree, false)
}

/// `Pretreatment`: weights that are the same at both ends become 1 there.
fn pretreatment(tab: &mut [BSplineCurve2d]) -> Result<()> {
    for bs in tab {
        let n = bs.nb_poles();
        let a = bs.weight(1)?;
        if bs.is_rational() && bs.weight(2)? == a && bs.weight(n - 1)? == a && bs.weight(n)? == a {
            for j in 1..=n {
                bs.set_weight(j, bs.weight(j)? / a)?;
            }
        }
    }
    Ok(())
}

/// `NeedToBeTreated`: whether a rational curve has other weights than 1 at its ends.
fn need_to_be_treated(bs: &BSplineCurve2d) -> Result<bool> {
    let n = bs.nb_poles();
    if !bs.is_rational() || !bsplclib::is_rational(&bs.weights(), 1, n) {
        return Ok(false);
    }
    for i in [1, 2, n - 1, n] {
        let w = bs.weight(i)?;
        if w < 1.0 - precision::confusion() || w > 1.0 + precision::confusion() {
            return Ok(true);
        }
    }
    Ok(false)
}

fn treated(bs: &BSplineCurve2d) -> Result<BSplineCurve2d> {
    if need_to_be_treated(bs)? {
        mult_num_and_denom(&hermit::solution(bs, 0.000001, 0.000001)?, bs)
    } else {
        Ok(bs.clone())
    }
}

/// The lengths of the first derivatives at the start and at the end.
fn speeds(bs: &BSplineCurve2d) -> Result<(f64, f64)> {
    Ok((bs.d1(bs.first_parameter())?.d1.magnitude(), bs.d1(bs.last_parameter())?.d1.magnitude()))
}

/// `Need2DegRepara`: whether the speeds do not fit once round a closed curve.
fn need_2deg_repara(tab: &[BSplineCurve2d]) -> Result<bool> {
    let mut rapport = 1.0;
    for w in tab.windows(2) {
        rapport = rapport * speeds(&w[0])?.1 / speeds(&w[1])?.0;
    }
    Ok(rapport > 1.0 + precision::confusion() || rapport < 1.0 - precision::confusion())
}

/// `Indexmin`: the last curve of the lowest degree.
fn index_min(tab: &[BSplineCurve2d]) -> usize {
    let (mut index, mut degree) = (0, tab[0].degree());
    for (i, bs) in tab.iter().enumerate() {
        if bs.degree() <= degree {
            degree = bs.degree();
            index = i;
        }
    }
    index
}

/// The curves, the tolerance at the joint after each and whether it is smooth.
struct Chain {
    curves: Vec<BSplineCurve2d>,
    toler: Vec<f64>,
    g1: Vec<bool>,
}

impl Chain {
    /// `ReorderArrayOfG1`: starts after the curve `start_index`; the joint between the last and the first is smooth.
    fn reorder(&mut self, start_index: usize, closed_tolerance: f64) {
        self.toler.push(closed_tolerance);
        self.g1.push(true);
        self.curves.rotate_left(start_index + 1);
        self.toler.rotate_left(start_index + 1);
        self.g1.rotate_left(start_index + 1);
        self.toler.pop();
        self.g1.pop();
    }

    /// How many smooth joints follow the curve `index` without a break.
    fn smooth_after(&self, index: usize) -> usize {
        self.g1[index.min(self.g1.len())..].iter().take_while(|g| **g).count()
    }
}

/// `Continuity` of two splines at their joint, where `c1` ends at `u1` and `c2` starts at `u2`: C0, G1 or C1. Both are
/// turned round, as all callers ask.
fn continuity(c1: &BSplineCurve2d, c2: &BSplineCurve2d, u1: f64, u2: f64, tl: f64, ta: f64) -> Result<Shape> {
    let order = |c: &BSplineCurve2d, u: f64| -> Result<i32> {
        let (index1, index2) = c.locate_u(u, c.resolution(tl), false);
        Ok(if index1 > 1 && index2 < c.nb_knots() && index1 == index2 { c.degree() - c.multiplicity(index1)? } else { 5 })
    };
    let (cont1, cont2) = (order(c1, u1)?, order(c2, u2)?);
    let (e1, e2) = (c1.d1(u1)?, c2.d1(u2)?);
    if e1.p.square_distance(&e2.p) > tl * tl {
        return Err(Error::Failure("Courbes non jointives"));
    }
    let (mut d1, mut d2) = (-e1.d1, -e2.d1);
    if cont1 == 0 || cont2 == 0 || d1.square_magnitude() < tl * tl || d2.square_magnitude() < tl * tl {
        return Ok(Shape::C0);
    }
    let value = d1.dot(&d2);
    let (m1, m2) = (d1.magnitude(), d2.magnitude());
    if m1 <= m2 + tl && m1 >= m2 - tl && value / (m1 * m2) >= 1.0 - ta * ta {
        return Ok(Shape::C1);
    }
    d1.normalize()?;
    d2.normalize()?;
    Ok(if d1.dot(&d2).abs() >= 1.0 - ta * ta { Shape::G1 } else { Shape::C0 })
}

/// The last curve of a closed chain with a parameter of the second degree, so that it joins the chain before it (`before`)
/// and the first curve with the same speed.
fn repara_deg2(curve1: &BSplineCurve2d, before: &BSplineCurve2d, first: &BSplineCurve2d) -> Result<BSplineCurve2d> {
    let (start, end) = speeds(curve1)?;
    let lambda = start / speeds(before)?.1;
    let lambda2 = speeds(first)?.0 / end;
    let (umin, umax) = (curve1.first_parameter(), curve1.last_parameter());
    let tmax = 2.0 * lambda * (umax - umin) / (1.0 + lambda * lambda2);
    let a = (lambda * lambda2 - 1.0) / (2.0 * lambda * tmax);
    let b = 1.0 / lambda;
    let c = umin;
    let coeffs = [c, b, a];
    let degree = curve1.degree();
    let new_degree = 2 * degree;
    let old_flat = flat(curve1.knots(), curve1.multiplicities());
    let mut knots = curve1.knots().to_vec();
    knots[0] = 0.0;
    for k in &mut knots[1..] {
        *k = (-b + (b * b - 4.0 * a * (c - *k)).sqrt()) / (2.0 * a);
    }
    let mults: Vec<i32> = curve1.multiplicities().iter().map(|m| degree + m).collect();
    let flat_knots = flat(&knots, &mults);
    let mut square = |u: f64| {
        let mut r = [0.0];
        plib::eval_polynomial(u, 0, 2, 1, &coeffs, &mut r);
        Some(r[0])
    };
    let mut through = |dim: usize, poles: &[f64]| {
        bsplclib::function_reparameterise(&mut square, degree, &old_flat, dim, poles, &flat_knots, new_degree)
    };
    let num = through(2, &weighted(curve1))?;
    let den = through(1, &curve1.weights())?;
    BSplineCurve2d::new_rational(divided(&num, &den), den, knots, mults, new_degree, false)
}

fn joined(first: BSplineCurve2d, second: BSplineCurve2d, tolerance: f64, after: bool) -> Result<BSplineCurve2d> {
    let mut c = CompCurveToBSplineCurve2d::with_curve(&Curve2d::BSpline(first), ParameterisationType::TgtThetaOver2)?;
    if !c.add(&Curve2d::BSpline(second), tolerance, after)? {
        return Err(NOT_JOINED);
    }
    c.bspline_curve().cloned().ok_or(NOT_JOINED)
}

/// `Geom2dConvert::ConcatC1`: joins curves that follow each other with a common tangent into C1 curves. `toler`: the
/// tolerance at each joint. Gives also the indices of the joints that stay. C++ default of `angular_tolerance`:
/// Precision::Angular().
pub fn concat_c1(
    curves: Vec<BSplineCurve2d>,
    toler: &[f64],
    closed_flag: &mut bool,
    closed_tolerance: f64,
    angular_tolerance: f64,
) -> Result<(Vec<BSplineCurve2d>, Vec<usize>)> {
    let nb_curve = curves.len();
    if nb_curve == 0 || toler.len() + 1 != nb_curve {
        return Err(Error::Range("Geom2dConvert::ConcatC1"));
    }
    let mut chain = Chain { curves, toler: toler.to_vec(), g1: Vec::with_capacity(nb_curve) };
    for (w, &tol) in chain.curves.windows(2).zip(toler) {
        let cont = continuity(&w[0], &w[1], w[0].last_parameter(), w[1].first_parameter(), tol, angular_tolerance)?;
        chain.g1.push(cont >= Shape::G1);
    }
    let (mut nb_group, mut index) = (0, 0);
    let nb_vertex_group0 = chain.smooth_after(0);
    while index < nb_curve {
        nb_group += 1;
        index += 1 + chain.smooth_after(index);
    }
    if *closed_flag && nb_group != 1 {
        nb_group -= 1;
        chain.reorder(nb_vertex_group0, closed_tolerance);
    }
    pretreatment(&mut chain.curves)?;

    let need_double_deg_repara = need_2deg_repara(&chain.curves)?;
    if nb_group == 1
        && *closed_flag
        && need_double_deg_repara
        && chain.curves[nb_curve - 1].degree() > BSplineCurve2d::max_degree() / 2
    {
        *closed_flag = false;
    }

    if nb_group == 1 && *closed_flag {
        // One closed curve, smooth everywhere.
        let index = index_min(&chain.curves);
        if index != nb_curve - 1 {
            chain.reorder(index, closed_tolerance);
        }
        let mut curve2 = treated(&chain.curves[0])?;
        for j in 1..nb_curve {
            let mut curve1 = treated(&chain.curves[j])?;
            if j == nb_curve - 1 && need_double_deg_repara {
                curve1 = repara_deg2(&curve1, &curve2, &chain.curves[0])?;
            }
            curve2 = joined(curve2, curve1, chain.toler[j - 1], false)?;
        }
        curve2.set_periodic();
        let last = curve2.last_u_knot_index();
        let mult = curve2.multiplicity(last)?;
        curve2.remove_knot(last, mult - 1, precision::confusion())?;
        return Ok((vec![curve2], vec![0, 0]));
    }

    let (mut result, mut indices, mut index) = (Vec::new(), Vec::new(), 0);
    // The indices belong to the order before the curves were turned.
    let shift = if *closed_flag && nb_group != 1 { nb_vertex_group0 + 1 } else { 0 };
    for _ in 0..nb_group {
        let nb_vertex_g1 = chain.smooth_after(index);
        indices.push(index + shift);
        let mut curve = treated(&chain.curves[index])?;
        for j in index + 1..=index + nb_vertex_g1 {
            // OCCT takes the tolerance of the joint before the curves were turned.
            curve = joined(curve, treated(&chain.curves[j])?, toler[j - 1], false)?;
        }
        result.push(curve);
        index += 1 + nb_vertex_g1;
    }
    indices.push(shift);
    Ok((result, indices))
}

/// The pieces between the knots where the curve is C0 only, and whether it is closed there. None for one piece.
fn c1_pieces(bs: &BSplineCurve2d, first: i32, closed: impl Fn(f64) -> bool, angular_tolerance: f64) -> Result<Option<(Vec<BSplineCurve2d>, bool)>> {
    let degree = bs.degree();
    let mut nb_curve_c1 = 1;
    for i in first..=bs.last_u_knot_index() - 1 {
        if bs.multiplicity(i)? == degree {
            nb_curve_c1 += 1;
        }
    }
    nb_curve_c1 = nb_curve_c1.min(bs.nb_knots() - 1);
    if nb_curve_c1 <= 1 {
        return Ok(None);
    }
    let mut pieces = Vec::new();
    let mut u2 = bs.first_parameter();
    let mut j = bs.first_u_knot_index() + 1;
    for _ in 0..nb_curve_c1 {
        let u1 = u2;
        while j < bs.last_u_knot_index() && bs.multiplicity(j)? < degree {
            j += 1;
        }
        u2 = bs.knot(j)?;
        j += 1;
        let mut piece = bs.clone();
        piece.segment(u1, u2, precision::p_confusion())?;
        pieces.push(piece);
    }
    let (a, b) = (bs.d1(bs.first_parameter())?, bs.d1(bs.last_parameter())?);
    let closed_flag = closed(a.p.square_distance(&b.p)) && a.d1.is_parallel(&b.d1, angular_tolerance)?;
    Ok(Some((pieces, closed_flag)))
}

/// `Geom2dConvert::C0BSplineToC1BSplineCurve`: the same curve with a parameter that makes it C1, where its corners allow
/// that.
pub fn c0_bspline_to_c1_bspline_curve(bs: &BSplineCurve2d, tolerance: f64) -> Result<BSplineCurve2d> {
    let first = bs.first_u_knot_index() + 1;
    let Some((pieces, mut closed_flag)) = c1_pieces(bs, first, |d2| d2 < tolerance * tolerance, 1.0e-7)? else {
        return Ok(bs.clone());
    };
    let toler = vec![tolerance; pieces.len() - 1];
    let (parts, _) = concat_c1(pieces, &toler, &mut closed_flag, tolerance, precision::angular())?;
    let mut parts = parts.into_iter();
    let mut c = parts.next().ok_or(NOT_JOINED)?;
    for x in parts {
        c = joined(c, x, tolerance, true)?;
    }
    Ok(c)
}

/// `Geom2dConvert::C0BSplineToArrayOfC1BSplineCurve`: C1 curves that together are the same curve.
pub fn c0_bspline_to_array_of_c1_bspline_curve(bs: &BSplineCurve2d, angular_tolerance: f64, tolerance: f64) -> Result<Vec<BSplineCurve2d>> {
    let first = bs.first_u_knot_index();
    let Some((pieces, mut closed_flag)) = c1_pieces(bs, first, |d2| d2 < tolerance, angular_tolerance)? else {
        return Ok(vec![bs.clone()]);
    };
    let toler = vec![tolerance; pieces.len() - 1];
    Ok(concat_c1(pieces, &toler, &mut closed_flag, tolerance, angular_tolerance)?.0)
}
