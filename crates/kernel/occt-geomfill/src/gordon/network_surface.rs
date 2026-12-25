// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomFill_NetworkSurface: the B-spline surface through a prepared network of profiles (along U) and guides
//! (along V). It is the skin of the profiles plus the skin of the guides minus the surface through their crossings.

use occt_approx::interpolate::GeomApiInterpolate;
use occt_bspl::{bsplclib, bsplslib};
use occt_geom::{BSplineCurve, BSplineSurface, Curve, GeomCurve, HCurve};
use occt_gp::gp::resolution;
use occt_gp::precision::{confusion, p_confusion};
use occt_gp::Pnt;
use std::sync::Arc;

use super::Grid;
use crate::profiler::GeomFillProfiler;
use crate::{Error, Result};

/// GeomFill_NetworkSurface::ResultStatus
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NetworkStatus {
    NotStarted,
    Done,
    InvalidInput,
    CurveCompatibilityFailed,
    SkinningFailed,
    ReferenceSurfaceFailed,
    KnotAlignmentFailed,
    RationalDegreeOverflow,
    RationalConstructionFailed,
    PeriodicityFailed,
    ConstructionFailed,
}

/// What GeomFill_NetworkSurface::Init takes: the grids have one row per guide and one column per profile.
#[derive(Clone, Debug)]
pub struct Network {
    pub profiles: Vec<BSplineCurve>,
    pub guides: Vec<BSplineCurve>,
    pub profile_parameters: Vec<f64>,
    pub guide_parameters: Vec<f64>,
    pub intersection_points: Grid<Pnt>,
    pub intersection_weights: Grid<f64>,
    pub tolerance: f64,
    pub is_u_closed: bool,
    pub is_v_closed: bool,
}

/// GeomFill_NetworkSurface::Perform: the surface, or the status that names the step that failed.
pub fn network_surface(mut n: Network) -> std::result::Result<BSplineSurface, NetworkStatus> {
    if !is_ready_to_build(&n) {
        return Err(NetworkStatus::InvalidInput);
    }
    // OCCT catches every exception of this part and reports the construction as failed.
    build(&mut n).map_err(|e| match e {
        Failure::Status(s) => s,
        Failure::Thrown => NetworkStatus::ConstructionFailed,
    })
}

/// A step that reports its failure, or one that ends in what is an exception in OCCT.
enum Failure {
    Status(NetworkStatus),
    Thrown,
}

impl<E: Into<Error>> From<E> for Failure {
    fn from(_: E) -> Self {
        Failure::Thrown
    }
}

type Step<T> = std::result::Result<T, Failure>;

fn build(n: &mut Network) -> Step<BSplineSurface> {
    if !prepare_curve_family(&mut n.profiles)? || !prepare_curve_family(&mut n.guides)? {
        return Err(Failure::Status(NetworkStatus::CurveCompatibilityFailed));
    }
    let mut surface = make_network_surface(n)?;
    let tolerance = n.tolerance.max(confusion());
    if n.is_u_closed {
        if !can_set_periodic(&surface, true, tolerance)? {
            return Err(Failure::Status(NetworkStatus::PeriodicityFailed));
        }
        surface.set_u_periodic();
    }
    if n.is_v_closed {
        if !can_set_periodic(&surface, false, tolerance)? {
            return Err(Failure::Status(NetworkStatus::PeriodicityFailed));
        }
        surface.set_v_periodic();
    }
    let mut uknots = surface.u_knots().to_vec();
    let mut vknots = surface.v_knots().to_vec();
    bsplclib::reparametrize(0.0, 1.0, &mut uknots);
    bsplclib::reparametrize(0.0, 1.0, &mut vknots);
    surface.set_u_knots(1, &uknots)?;
    surface.set_v_knots(1, &vknots)?;
    Ok(surface)
}

fn increasing(parameters: &[f64]) -> bool {
    parameters.len() >= 2 && parameters.windows(2).all(|w| w[1] > w[0] + p_confusion())
}

fn is_ready_to_build(n: &Network) -> bool {
    let (np, ng) = (n.profiles.len(), n.guides.len());
    np >= 2
        && ng >= 2
        && !n.profiles.iter().chain(&n.guides).any(|c| c.is_periodic())
        && np == n.profile_parameters.len()
        && ng == n.guide_parameters.len()
        && n.intersection_points.size() == (ng, np)
        && n.intersection_weights.size() == (ng, np)
        && increasing(&n.profile_parameters)
        && increasing(&n.guide_parameters)
        && n.intersection_weights.values().iter().all(|&w| w > confusion())
}

fn has_rational_curve(curves: &[BSplineCurve]) -> bool {
    curves.iter().any(|c| c.is_rational())
}

fn is_compatible_curve_family(curves: &[BSplineCurve]) -> bool {
    let Some(reference) = curves.first() else {
        return false;
    };
    curves[1..].iter().all(|c| {
        c.is_rational() == reference.is_rational()
            && c.degree() == reference.degree()
            && c.nb_poles() == reference.nb_poles()
            && c.multiplicities() == reference.multiplicities()
            && c.knots().iter().zip(reference.knots()).all(|(a, b)| (a - b).abs() <= p_confusion())
    })
}

/// Gives the curves one degree and one knot vector. Rational curves must have that already.
fn prepare_curve_family(curves: &mut Vec<BSplineCurve>) -> Result<bool> {
    if has_rational_curve(curves) {
        return Ok(is_compatible_curve_family(curves));
    }
    let mut profiler = GeomFillProfiler::new();
    for c in curves.iter() {
        let c: HCurve = Arc::new(Curve::BSpline(c.clone()));
        profiler.add_curve(&c)?;
    }
    profiler.perform(p_confusion())?;
    *curves = profiler.curves().to_vec();
    Ok(true)
}

/// The basis that interpolates one family of curves at its parameters.
struct SkinningBasis {
    degree: i32,
    knots: Vec<f64>,
    mults: Vec<i32>,
    flat_knots: Vec<f64>,
}

impl SkinningBasis {
    fn new(parameters: &[f64]) -> Self {
        let nb = parameters.len();
        let degree = 3.min(nb - 1);
        let internal = nb - degree - 1;
        let mut knots = vec![parameters[0]];
        let mut mults = vec![degree as i32 + 1];
        for k in 0..internal {
            let mut sum = 0.0;
            for p in &parameters[k + 1..=k + degree] {
                sum += p;
            }
            knots.push(sum / degree as f64);
            mults.push(1);
        }
        knots.push(parameters[nb - 1]);
        mults.push(degree as i32 + 1);
        let flat_knots = knots.iter().zip(&mults).flat_map(|(&k, &m)| std::iter::repeat_n(k, m as usize)).collect();
        SkinningBasis { degree: degree as i32, knots, mults, flat_knots }
    }
}

fn pole_weight(curve: &BSplineCurve, index: i32) -> Result<f64> {
    Ok(if curve.is_rational() { curve.weight(index)? } else { 1.0 })
}

/// The poles across the family: one row per pole of the curves, one column per curve.
fn skin_poles(curves: &[BSplineCurve], parameters: &[f64], basis: &SkinningBasis) -> Result<(Grid<Pnt>, Grid<f64>)> {
    let nb = curves[0].nb_poles();
    let mut poles = Vec::new();
    let mut weights = Vec::new();
    for i in 1..=nb {
        let mut row = Vec::with_capacity(3 * curves.len());
        let mut row_weights = Vec::with_capacity(curves.len());
        for c in curves {
            let p = c.pole(i)?;
            row.extend([p.x(), p.y(), p.z()]);
            row_weights.push(pole_weight(c, i)?);
        }
        bsplclib::interpolate_rational(basis.degree, &basis.flat_knots, parameters, &vec![0; curves.len()], 3, &mut row, &mut row_weights)?;
        poles.extend(row.as_chunks::<3>().0.iter().map(|c| Pnt::new(c[0], c[1], c[2])));
        weights.extend(row_weights);
    }
    Ok((Grid::from_rows(curves.len(), poles), Grid::from_rows(curves.len(), weights)))
}

fn make_profile_skin(profiles: &[BSplineCurve], parameters: &[f64], v: &SkinningBasis) -> Result<BSplineSurface> {
    let (poles, weights) = skin_poles(profiles, parameters, v)?;
    let base = &profiles[0];
    Ok(BSplineSurface::new_rational(
        poles.values(),
        weights.values(),
        profiles.len(),
        base.knots(),
        &v.knots,
        base.multiplicities(),
        &v.mults,
        base.degree(),
        v.degree,
        false,
        false,
    )?)
}

fn make_guide_skin(guides: &[BSplineCurve], parameters: &[f64], u: &SkinningBasis) -> Result<BSplineSurface> {
    let (poles, weights) = skin_poles(guides, parameters, u)?;
    let base = &guides[0];
    Ok(BSplineSurface::new_rational(
        poles.transposed().values(),
        weights.transposed().values(),
        base.nb_poles() as usize,
        &u.knots,
        base.knots(),
        &u.mults,
        base.multiplicities(),
        u.degree,
        base.degree(),
        false,
        false,
    )?)
}

type Knots = (Vec<f64>, Vec<i32>);

/// Joins two knot vectors of one range. None when the ranges differ.
fn unite_knots(degree: i32, k1: &[f64], m1: &[i32], k2: &[f64], m2: &[i32]) -> Option<Knots> {
    let (start, end) = (*k1.first()?, *k1.last()?);
    if (start - *k2.first()?).abs() > p_confusion() || (end - *k2.last()?).abs() > p_confusion() || start >= end - p_confusion() {
        return None;
    }
    let mut entries: Vec<(f64, i32)> = Vec::new();
    for (&knot, &mult) in k1.iter().zip(m1).chain(k2.iter().zip(m2)) {
        let knot = if (knot - start).abs() <= p_confusion() {
            start
        } else if (knot - end).abs() <= p_confusion() {
            end
        } else {
            knot
        };
        let most = if knot == start || knot == end { degree + 1 } else { degree };
        entries.push((knot, mult.min(most)));
    }
    entries.sort_by(|a, b| a.0.total_cmp(&b.0));
    // Knots that are close become the first of them, with the largest multiplicity.
    let (mut knots, mut mults) = (Vec::new(), Vec::new());
    let mut current = *entries.first()?;
    for &e in &entries[1..] {
        if (e.0 - current.0).abs() <= p_confusion() {
            current.1 = current.1.max(e.1);
            continue;
        }
        knots.push(current.0);
        mults.push(current.1);
        current = e;
    }
    knots.push(current.0);
    mults.push(current.1);
    Some((knots, mults))
}

/// Gives the three surfaces one degree and one knot vector in each direction. False when the ranges differ.
fn align_surfaces(s: [&mut BSplineSurface; 3]) -> Result<bool> {
    let udegree = s.iter().map(|x| x.u_degree()).max().unwrap_or(0);
    let vdegree = s.iter().map(|x| x.v_degree()).max().unwrap_or(0);
    let [a, b, c] = s;
    a.increase_degree(udegree, vdegree)?;
    b.increase_degree(udegree, vdegree)?;
    c.increase_degree(udegree, vdegree)?;
    let u = unite_knots(udegree, a.u_knots(), a.u_multiplicities(), b.u_knots(), b.u_multiplicities())
        .and_then(|(k, m)| unite_knots(udegree, &k, &m, c.u_knots(), c.u_multiplicities()));
    let v = unite_knots(vdegree, a.v_knots(), a.v_multiplicities(), b.v_knots(), b.v_multiplicities())
        .and_then(|(k, m)| unite_knots(vdegree, &k, &m, c.v_knots(), c.v_multiplicities()));
    let (Some((uk, um)), Some((vk, vm))) = (u, v) else {
        return Ok(false);
    };
    for x in [a, b, c] {
        x.insert_u_knots(&uk, &um, p_confusion(), false)?;
        x.insert_v_knots(&vk, &vm, p_confusion(), false)?;
    }
    Ok(true)
}

/// The degree, knots, multiplicities and flat knots of a product of three B-splines on one basis.
struct TripleBasis {
    degree: i32,
    knots: Vec<f64>,
    mults: Vec<i32>,
    flat_knots: Vec<f64>,
}

impl TripleBasis {
    /// None when the degree is above what a B-spline may have.
    fn new(knots: &[f64], mults: &[i32], degree: i32) -> Option<Self> {
        let product = 3 * degree;
        if product > BSplineSurface::max_degree() {
            return None;
        }
        let last = knots.len() - 1;
        let mults: Vec<i32> = mults.iter().enumerate().map(|(i, &m)| if i == 0 || i == last { product + 1 } else { product.min(2 * degree + m) }).collect();
        let flat_knots = knots.iter().zip(&mults).flat_map(|(&k, &m)| std::iter::repeat_n(k, m as usize)).collect();
        Some(TripleBasis { degree: product, knots: knots.to_vec(), mults, flat_knots })
    }
}

fn homogeneous(s: &BSplineSurface) -> bsplslib::Surface<'_, Pnt> {
    bsplslib::Surface {
        poles: s.poles(),
        nb_v: s.nb_v_poles() as usize,
        weights: Some(s.weights()),
        uknots: s.u_knots(),
        vknots: s.v_knots(),
        umults: Some(s.u_multiplicities()),
        vmults: Some(s.v_multiplicities()),
        udegree: s.u_degree(),
        vdegree: s.v_degree(),
        urational: true,
        vrational: true,
        uperiodic: false,
        vperiodic: false,
    }
}

/// Numerator and denominator of a surface times the denominators of the two others.
fn multiply_by_denominators(s: &BSplineSurface, first: &BSplineSurface, second: &BSplineSurface, u: &TripleBasis, v: &TripleBasis) -> Result<Vec<[f64; 4]>> {
    let (first, second) = (homogeneous(first), homogeneous(second));
    let weight = |s: &bsplslib::Surface<Pnt>, u: f64, v: f64| bsplslib::homogeneous_d0(u, v, 0, 0, s).ok().map(|(_, w)| w);
    let mut product = |u: f64, v: f64| Some(weight(&first, u, v)? * weight(&second, u, v)?);
    Ok(bsplslib::function_multiply(&mut product, &homogeneous(s), &u.flat_knots, &v.flat_knots, u.degree, v.degree)?)
}

/// The skin of the profiles plus the skin of the guides minus the reference surface.
fn make_corrected_profile_skin(profile: &BSplineSurface, guide: &BSplineSurface, reference: &BSplineSurface) -> Step<BSplineSurface> {
    let size = |s: &BSplineSurface| (s.nb_u_poles(), s.nb_v_poles());
    if size(profile) != size(guide) || size(profile) != size(reference) {
        return Err(Failure::Status(NetworkStatus::RationalConstructionFailed));
    }
    if ![profile, guide, reference].iter().any(|s| s.is_u_rational() || s.is_v_rational()) {
        let poles: Vec<Pnt> = profile
            .poles()
            .iter()
            .zip(guide.poles())
            .zip(reference.poles())
            .map(|((p, g), r)| Pnt::new(p.x() + g.x() - r.x(), p.y() + g.y() - r.y(), p.z() + g.z() - r.z()))
            .collect();
        return Ok(BSplineSurface::new(
            &poles,
            profile.nb_v_poles() as usize,
            profile.u_knots(),
            profile.v_knots(),
            profile.u_multiplicities(),
            profile.v_multiplicities(),
            profile.u_degree(),
            profile.v_degree(),
            false,
            false,
        )?);
    }
    let u = TripleBasis::new(profile.u_knots(), profile.u_multiplicities(), profile.u_degree());
    let v = TripleBasis::new(profile.v_knots(), profile.v_multiplicities(), profile.v_degree());
    let (Some(u), Some(v)) = (u, v) else {
        return Err(Failure::Status(NetworkStatus::RationalDegreeOverflow));
    };
    let nb_v = v.flat_knots.len() as i32 - v.degree - 1;
    if (u.flat_knots.len() as i32 - u.degree - 1) < 2 || nb_v < 2 {
        return Err(Failure::Status(NetworkStatus::RationalConstructionFailed));
    }
    let p = multiply_by_denominators(profile, guide, reference, &u, &v)?;
    let g = multiply_by_denominators(guide, profile, reference, &u, &v)?;
    let r = multiply_by_denominators(reference, profile, guide, &u, &v)?;
    let mut poles = Vec::with_capacity(p.len());
    let mut weights = Vec::with_capacity(p.len());
    for ((p, g), r) in p.iter().zip(&g).zip(&r) {
        let w = p[3];
        if w <= confusion() || (g[3] - w).abs() > confusion() || (r[3] - w).abs() > confusion() {
            return Err(Failure::Status(NetworkStatus::RationalConstructionFailed));
        }
        weights.push(w);
        let c = |i: usize| (p[i] + g[i] - r[i]) / w;
        poles.push(Pnt::new(c(0), c(1), c(2)));
    }
    Ok(BSplineSurface::new_rational(&poles, &weights, nb_v as usize, &u.knots, &v.knots, &u.mults, &v.mults, u.degree, v.degree, false, false)?)
}

fn can_set_periodic(s: &BSplineSurface, along_u: bool, tolerance: f64) -> Result<bool> {
    let (nu, nv) = (s.nb_u_poles(), s.nb_v_poles());
    for i in 1..=if along_u { nv } else { nu } {
        let (first, last) = if along_u { (s.pole(1, i)?, s.pole(nu, i)?) } else { (s.pole(i, 1)?, s.pole(i, nv)?) };
        if first.distance(&last) > tolerance {
            return Ok(false);
        }
    }
    Ok(true)
}

/// A guide through the start points of the closed profiles. None when it cannot be interpolated.
fn make_profile_seam_guide(profiles: &[BSplineCurve], parameters: &[f64]) -> Result<Option<BSplineCurve>> {
    let points = profiles.iter().map(|p| Ok(p.d0(p.first_parameter())?)).collect::<Result<Vec<Pnt>>>()?;
    let mut interpolator = GeomApiInterpolate::with_parameters(&points, parameters, false, confusion())?;
    interpolator.perform()?;
    Ok(if interpolator.is_done() { Some(interpolator.curve()?) } else { None })
}

/// The guides of closed profiles, completed so that there is one at each end of the profiles. The last guide is
/// the first once more.
fn complete_closed_guide_seam(n: &mut Network, needs_start: bool, needs_end: bool) -> Result<bool> {
    let (start, end) = (n.profiles[0].first_parameter(), n.profiles[0].last_parameter());
    let mut points = n.intersection_points.rows();
    let mut weights = n.intersection_weights.rows();
    if needs_start {
        let Some(seam) = make_profile_seam_guide(&n.profiles, &n.profile_parameters)? else {
            return Ok(false);
        };
        n.guides.insert(0, seam);
        n.guide_parameters.insert(0, start);
        points.insert(0, n.profiles.iter().map(|p| Ok(p.d0(p.first_parameter())?)).collect::<Result<_>>()?);
        weights.insert(0, n.profiles.iter().map(|p| pole_weight(p, 1)).collect::<Result<_>>()?);
    }
    if needs_end {
        n.guides.push(n.guides[0].clone());
        n.guide_parameters.push(end);
        points.push(points[0].clone());
        weights.push(weights[0].clone());
    }
    n.intersection_points = Grid::from_rows(n.profiles.len(), points.concat());
    n.intersection_weights = Grid::from_rows(n.profiles.len(), weights.concat());
    Ok(true)
}

fn make_network_surface(n: &mut Network) -> Step<BSplineSurface> {
    if n.is_u_closed {
        let needs_start = n.guide_parameters[0] > n.profiles[0].first_parameter() + p_confusion();
        let needs_end = n.guide_parameters[n.guide_parameters.len() - 1] < n.profiles[0].last_parameter() - p_confusion();
        if needs_start || needs_end {
            if !complete_closed_guide_seam(n, needs_start, needs_end)? {
                return Err(Failure::Status(NetworkStatus::SkinningFailed));
            }
            if !prepare_curve_family(&mut n.guides)? {
                return Err(Failure::Status(NetworkStatus::CurveCompatibilityFailed));
            }
        }
    }
    let u = SkinningBasis::new(&n.guide_parameters);
    let v = SkinningBasis::new(&n.profile_parameters);
    let mut profile = make_profile_skin(&n.profiles, &n.profile_parameters, &v)?;
    let mut guide = make_guide_skin(&n.guides, &n.guide_parameters, &u)?;

    // When only one of the two families is rational, the reference surface is a polynomial one.
    let polynomial = has_rational_curve(&n.profiles) != has_rational_curve(&n.guides);
    let mut grid: Vec<[f64; 4]> = n
        .intersection_points
        .values()
        .iter()
        .zip(n.intersection_weights.values())
        .map(|(p, &w)| if polynomial { [p.x(), p.y(), p.z(), 1.0] } else { [p.x() * w, p.y() * w, p.z() * w, w] })
        .collect();
    bsplslib::interpolate_homogeneous(u.degree, v.degree, &u.flat_knots, &v.flat_knots, &n.guide_parameters, &n.profile_parameters, &mut grid)?;
    let mut poles = Vec::with_capacity(grid.len());
    for g in &grid {
        if polynomial {
            poles.push(Pnt::new(g[0], g[1], g[2]));
        } else if g[3] <= resolution() {
            return Err(Failure::Status(NetworkStatus::ReferenceSurfaceFailed));
        } else {
            poles.push(Pnt::new(g[0] / g[3], g[1] / g[3], g[2] / g[3]));
        }
    }
    let weights: Vec<f64> = grid.iter().map(|g| g[3]).collect();
    let mut reference =
        BSplineSurface::new_rational(&poles, &weights, n.profiles.len(), &u.knots, &v.knots, &u.mults, &v.mults, u.degree, v.degree, false, false)?;
    if !align_surfaces([&mut profile, &mut guide, &mut reference])? {
        return Err(Failure::Status(NetworkStatus::KnotAlignmentFailed));
    }
    make_corrected_profile_skin(&profile, &guide, &reference)
}
