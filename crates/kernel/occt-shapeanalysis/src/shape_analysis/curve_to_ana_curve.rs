// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomConvert_CurveToAnaCurve (TKGeomBase/GeomConvert): the line, circle or ellipse that a curve is within a tolerance.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_geom::{Circle, CurveType, Ellipse, Line};
use occt_gp::{elclib, Ax2, Ax3, Circ, Dir, Elips, Lin, Trsf};
use occt_gce::gce::MakeCirc;
use occt_math::linalg::Gauss;
use occt_math::{Matrix, Vector};

use crate::prelude::*;
use crate::Result;

const REAL_LAST: f64 = precision::REAL_LAST;

/// GeomConvert_ConvType with the target.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Goal<T> {
    /// Only this kind.
    Target(T),
    /// The first kind that fits.
    Simplest,
    /// The kind that fits best.
    MinGap,
}

/// The analytical curve with its range and the largest distance found.
#[derive(Clone, Debug)]
pub struct AnaCurve {
    pub curve: HCurve,
    pub first: f64,
    pub last: f64,
    pub gap: f64,
}

/// ConvertToAnalytical, and ComputeCurve below it.
pub fn curve_to_ana_curve(c: &HCurve, tolerance: f64, c1: f64, c2: f64, goal: Goal<CurveType>) -> Result<Option<AnaCurve>> {
    let mut c = c;
    let points = [c.value(c1)?, c.value(c2)?, c.value(c1 + (c2 - c1) / 2.)?];
    while let Curve::Trimmed(t) = &**c {
        occt_parallel::tick();
        c = t.basis_curve();
    }
    let line = |tol| compute_line(c, tol, c1, c2);
    let circle = |tol| compute_circle(c, tol, c1, c2);
    let ellipse = |tol| compute_ellipse(c, tol, c1, c2);
    match goal {
        Goal::Target(CurveType::Line) => return line(tolerance),
        Goal::Target(CurveType::Circle) => return circle(tolerance),
        Goal::Target(CurveType::Ellipse) => return ellipse(tolerance),
        Goal::Simplest => {
            if let Some(l) = line(tolerance)? {
                return Ok(Some(l));
            }
            if let Some(c) = circle(tolerance)? {
                return Ok(Some(c));
            }
            return ellipse(tolerance);
        }
        _ => {}
    }
    let gap = |c: &Option<AnaCurve>| c.as_ref().map_or(REAL_LAST, |c| c.gap);
    let [p1, p2, p3] = points;
    if p1.distance(&p2) < 2. * tolerance && p1.distance(&p3) < 2. * tolerance {
        let (c, l) = (circle(tolerance)?, line(tolerance)?);
        return Ok(if c.is_none() || gap(&l) < gap(&c) { l } else { c });
    }
    let l = line(tolerance)?;
    let mut tol = tolerance.min(gap(&l));
    let mut found = vec![l];
    if !precision::is_infinite(c1) && !precision::is_infinite(c2) {
        let c = circle(tol)?;
        tol = tol.min(gap(&c));
        found.push(c);
        found.push(ellipse(tol)?);
    }
    let mut best: Option<AnaCurve> = None;
    for c in found.into_iter().flatten() {
        if c.gap < best.as_ref().map_or(REAL_LAST, |b| b.gap) {
            best = Some(c);
        }
    }
    Ok(best)
}

/// IsLinear: the largest distance of the poles from the line through the two that lie farthest apart.
pub fn is_linear(poles: &[Pnt], tolerance: f64) -> Result<Option<f64>> {
    let mut d_max = 0.;
    let mut ends = None;
    for (i, a) in poles.iter().enumerate() {
        for b in &poles[i + 1..] {
            let d = a.square_distance(b);
            if d > d_max {
                d_max = d;
                ends = Some((*a, *b));
            }
        }
    }
    let Some((a, b)) = ends.filter(|_| d_max >= precision::square_confusion()) else { return Ok(None) };
    let line = Lin::from_pnt_dir(a, Dir::from_vec(Vec3::from_points(&a, &b))?);
    let mut a_max = 0.;
    for p in poles {
        let d = line.square_distance(p);
        if d > tolerance * tolerance {
            return Ok(None);
        }
        if d > a_max {
            a_max = d;
        }
    }
    Ok(Some(a_max.sqrt()))
}

/// ComputeLine.
fn compute_line(c: &HCurve, tolerance: f64, c1: f64, c2: f64) -> Result<Option<AnaCurve>> {
    if let Curve::Line(_) = &**c {
        return Ok(Some(AnaCurve { curve: c.clone(), first: c1, last: c2, gap: 0. }));
    }
    let (p1, p2) = (c.value(c1)?, c.value(c2)?);
    if p1.square_distance(&p2) < precision::square_confusion() {
        return Ok(None);
    }
    let poles = match &**c {
        Curve::BSpline(b) => b.poles().to_vec(),
        Curve::Bezier(b) => b.poles().to_vec(),
        _ => {
            const NB: i32 = 23;
            let dt = (c2 - c1) / f64::from(NB - 1);
            let mut poles = vec![p1];
            for i in 1..NB - 1 {
                poles.push(c.value(c1 + f64::from(i) * dt)?);
            }
            poles.push(p2);
            poles
        }
    };
    let Some(gap) = is_linear(&poles, tolerance)? else { return Ok(None) };
    let line = Lin::from_pnt_dir(p1, Dir::from_vec(Vec3::from_points(&p1, &p2))?);
    Ok(Some(AnaCurve { curve: Arc::new(Curve::Line(Line::from_lin(&line))), first: elclib::parameter_lin(&line, &p1), last: elclib::parameter_lin(&line, &p2), gap }))
}

/// GetCircle: the circle through three points, whose X axis goes to the first.
pub fn circle_through(p0: &Pnt, p1: &Pnt, p2: &Pnt) -> Result<Option<Circ>> {
    let far = INFINITE.sqrt();
    if [p0, p1, p2].iter().any(|p| p.x().abs() > far || p.y().abs() > far || p.z().abs() > far) {
        return Ok(None);
    }
    let Ok(mut c) = MakeCirc::pnt_pnt_pnt(p0, p1, p2) else { return Ok(None) };
    if c.radius() < gp::resolution() {
        return Ok(None);
    }
    let mut axes = *c.position();
    axes.set_x_direction(&Dir::from_vec(Vec3::from_points(c.location(), p0))?)?;
    c.set_position(axes);
    Ok(Some(c))
}

/// The range of a curve on a closed conic, from the parameters of its ends and of its middle.
fn range_on(at: impl Fn(f64) -> Result<f64>, c1: f64, c2: f64) -> Result<(f64, f64)> {
    const TURN: f64 = 2. * PI;
    let mut cf = elclib::in_period(at(c1)?, 0., TURN);
    if cf.abs() < P_CONFUSION || (TURN - cf).abs() < P_CONFUSION {
        cf = 0.;
    }
    let cm = elclib::in_period(at((c1 + c2) / 2.)?, cf, cf + TURN);
    Ok((cf, elclib::in_period(at(c2)?, cm, cm + TURN)))
}

/// ComputeCircle.
fn compute_circle(c: &HCurve, tol: f64, c1: f64, c2: f64) -> Result<Option<AnaCurve>> {
    if let Curve::Circle(_) = &**c {
        return Ok(Some(AnaCurve { curve: c.clone(), first: c1, last: c2, gap: 0. }));
    }
    let (p0, p1, p2) = (c.value(c1)?, c.value((c1 + c1 + c2) / 3.)?, c.value((c1 + c2 + c2) / 3.)?);
    let Some(circ) = circle_through(&p0, &p1, &p2)? else { return Ok(None) };
    let du = (c2 - c1) / 20.;
    let mut gap = 0.;
    for i in 0..=20 {
        let d = circ.distance(&c.value(c1 + du * f64::from(i))?);
        if d > tol {
            return Ok(None);
        }
        if d > gap {
            gap = d;
        }
    }
    let (first, last) = range_on(|t| Ok(elclib::parameter_circ(&circ, &c.value(t)?)), c1, c2)?;
    Ok(Some(AnaCurve { curve: Arc::new(Curve::Circle(Circle::from_circ(&circ))), first, last, gap }))
}

/// IsArrayPntPlanar: the normal of the plane that all points lie in.
fn normal_of(p: &[Pnt], prec: f64) -> Result<Option<Dir>> {
    let [p1, p2, p3, rest @ ..] = p else { return Ok(None) };
    if p1.distance(p2) < prec || p1.distance(p3) < prec {
        return Ok(None);
    }
    let (v1, v2) = (Vec3::from_points(p1, p2), Vec3::from_points(p1, p3));
    if v1.is_parallel(&v2, prec)? {
        return Ok(None);
    }
    let n = v1.crossed(&v2);
    if [n.x(), n.y(), n.z()].iter().any(|x| precision::is_infinite(*x)) || n.magnitude() < gp::resolution() {
        return Ok(None);
    }
    for q in rest {
        let d = p1.distance(q);
        if d < prec || precision::is_infinite(d) || !n.is_normal(&Vec3::from_points(p1, q), prec)? {
            return Ok(None);
        }
    }
    Ok(Some(Dir::from_vec(n)?))
}

/// ConicDefinition for an ellipse a x^2 + b1 xy + c y^2 + d1 x + e1 y + 1 = 0: the centre, the direction of the main axis,
/// the smaller and the larger radius.
fn ellipse_definition(a: f64, b1: f64, c: f64, d1: f64, e1: f64) -> Option<(Pnt2d, Pnt2d, f64, f64)> {
    const EPS: f64 = 1e-8;
    let (b, d, e, f) = (b1 / 2., d1 / 2., e1 / 2., 1.);
    let gdet = a * c * f + 2. * b * d * e - c * d * d - a * e * e - b * b * f;
    let pdet = a * c - b * b;
    let centre = Pnt2d::new((b * e - c * d) / pdet, (b * d - a * e) / pdet);
    let (term1, term2) = (a - c, 2. * b);
    let (cos2t, auxil) = if term2.abs() <= EPS && term1.abs() <= EPS {
        (1., 0.)
    } else {
        if term1.abs() < EPS {
            return None;
        }
        let t2d = term2 / term1;
        (1. / (1. + t2d * t2d).sqrt(), (term1 * term1 + term2 * term2).sqrt())
    };
    let axis = Pnt2d::new(((1. + cos2t) / 2.).sqrt(), ((1. - cos2t) / 2.).sqrt());
    let (aprim, cprim) = ((a + c + auxil) / 2., (a + c - auxil) / 2.);
    if aprim.abs() < gp::resolution() || cprim.abs() < gp::resolution() {
        return None;
    }
    let (term1, term2) = (-gdet / (aprim * pdet), -gdet / (cprim * pdet));
    if term1 <= EPS || term2 <= EPS {
        return None;
    }
    let (r1, r2) = (term1.sqrt(), term2.sqrt());
    Some(if r2 < r1 { (centre, axis, r2, r1) } else { (centre, axis, r1, r2) })
}

/// ComputeEllipse.
fn compute_ellipse(c: &HCurve, tol: f64, c1: f64, c2: f64) -> Result<Option<AnaCurve>> {
    if let Curve::Ellipse(_) = &**c {
        return Ok(Some(AnaCurve { curve: c.clone(), first: c1, last: c2, gap: 0. }));
    }
    let (start, end) = (c.value(c1)?, c.value(c2)?);
    let c2n = if start.distance(&end) < P_CONFUSION { c2 - (c2 - c1) / 5. } else { c2 };
    let mut points = vec![start];
    let mut sum = XYZ::default();
    sum = sum.added(start.xyz());
    let dc = (c2n - c1) / 4.;
    for i in 1..5 {
        let p = c.value(c1 + dc * f64::from(i))?;
        sum = sum.added(p.xyz());
        points.push(p);
    }
    sum = sum.divided(5.).multiplied(-1.);
    let shift = Vec3::from_xyz(sum);
    points.iter_mut().for_each(|p| p.translate(&shift));
    let Some(normal) = normal_of(&points, P_CONFUSION)? else { return Ok(None) };
    let mut t = Trsf::default();
    t.set_transformation_to(&Ax3::from_pnt_dir(Pnt::new(0., 0., 0.), normal));
    let back = t.inverted()?;
    let (mut m, mut f, mut s) = (Matrix::new(1, 5, 1, 5), Vector::new(1, 5), Vector::new(1, 5));
    let mut zn = 0.;
    for (i, p) in (1..).zip(&points) {
        let p = p.transformed(&t);
        let (x, y) = (p.x(), p.y());
        zn = p.z();
        for (j, v) in (1..).zip([x * x, x * y, y * y, x, y]) {
            m[(i, j)] = v;
        }
        f[i] = -1.;
    }
    let solver = Gauss::new(&m, 1e-20)?;
    if !solver.is_done() {
        return Ok(None);
    }
    solver.solve(&f, &mut s)?;
    let (af, bf, cf, df, ef) = (s[1], s[2], s[3], s[4], s[5]);
    let q1 = af * cf + bf * ef * df / 4. - cf * df * df / 4. - bf * bf / 4. - af * ef * ef / 4.;
    let q2 = af * cf - bf * bf / 4.;
    let q3 = af + cf;
    if !(q2 > 0. && q1 * q3 < 0.) {
        return Ok(None);
    }
    let Some((centre, axis, rmin, rmax)) = ellipse_definition(af, bf, cf, df, ef) else { return Ok(None) };
    if rmax - rmin < CONFUSION {
        return Ok(None);
    }
    let centre = Pnt::new(centre.x(), centre.y(), zn);
    let new_centre = centre.transformed(&back);
    // The direction of the axis counts as normalised, as gp_Dir has it.
    let axis = Dir::new(axis.x(), axis.y(), 0.)?;
    let beside = Pnt::new(centre.x() + axis.x() * 10., centre.y() + axis.y() * 10., centre.z() + axis.z() * 10.).transformed(&back);
    // A centre far away swallows the step along the axis. The direction is then not a number, as in the release build of OCCT.
    let main = Dir::from_xyz_no_check(beside.xyz().subtracted(new_centre.xyz()));
    let mut elips = Elips::new(Ax2::new(new_centre, normal, main)?, rmax, rmin)?;
    elips.translate(&shift.multiplied(-1.));
    let ellipse = Curve::Ellipse(Ellipse::from_elips(&elips));
    let mut gap = 0.;
    let dc = (c2 - c1) / 20.;
    for i in 1..=20 {
        let p = c.value(c1 + f64::from(i) * dc)?;
        let d = ellipse.value(elclib::parameter_elips(&elips, &p))?.distance(&p);
        if d > tol {
            return Ok(None);
        }
        if d > gap {
            gap = d;
        }
    }
    let (first, last) = range_on(|t| Ok(elclib::parameter_elips(&elips, &c.value(t)?)), c1, c2)?;
    Ok(Some(AnaCurve { curve: Arc::new(ellipse), first, last, gap }))
}
