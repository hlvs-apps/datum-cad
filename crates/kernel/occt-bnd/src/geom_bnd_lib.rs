// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomBndLib (ModelingData/TKGeomBase/GeomBndLib, OCCT 8.0.2): bounding boxes of Geom curves, which
//! BndLib_Add3dCurve::Add / AddOptimal delegate to in OCCT 8.
//!
//! GeomBndLib_Curve chooses the evaluator (`Evaluator`): Line, Circle, Ellipse, Hyperbola, Parabola, BezierCurve,
//! BSplineCurve, OffsetCurve or OtherCurve (points on the adaptor). Box is made of formulas, poles and points;
//! BoxOptimal looks for the extreme points of all curves that have no formula (`occt_bndbase::optimal`).

use crate::error::{Error, Result};
use crate::bndlib::{open_max, open_min, open_min_max};
use crate::optimal::{curve_box_optimal as extreme_points, nb_samples, Corners, CurveSource, SplineSize};
use crate::util::{mn, mx};
use crate::BndBox;
use occt_brepadaptor::CurveAdaptor;
use occt_bspl::epsilon;
use occt_geom::{BSplineCurve, BezierCurve, Curve, CurveType, GeomAdaptorCurve, GeomCurve, HCurve, OffsetCurve};
use occt_gp::precision::{angular, confusion, is_negative_infinite as neg_inf, is_positive_infinite as pos_inf, p_confusion, parametric, square_confusion};
use occt_gp::{elclib, sin_cos, Circ, Elips, Hypr, Lin, Parab, Pnt, Vec3, XYZ};
use std::f64::consts::PI;
use std::sync::Arc;

#[inline]
fn coord(v: &XYZ, k: usize) -> f64 {
    match k {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

// ------------------------------------------------------------------------------------------- InfiniteHelpers

fn open_all_min(b: &mut BndBox) {
    b.open_x_min();
    b.open_y_min();
    b.open_z_min();
}
fn open_all_max(b: &mut BndBox) {
    b.open_x_max();
    b.open_y_max();
    b.open_z_max();
}

// ------------------------------------------------------------------------------------------- analytic curves

/// GeomBndLib_Line::Box(gp_Lin, U1, U2, Tol).
pub fn line_box(l: &Lin, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    let mut b = BndBox::new();
    let d = *l.direction();
    if neg_inf(u1) {
        if neg_inf(u2) {
            return Err(Error::Failure("GeomBndLib_Line::Box - bad parameter"));
        } else if pos_inf(u2) {
            open_min_max(&d, &mut b);
            b.add_pnt(&elclib::value_lin(0., l));
        } else {
            open_min(&d, &mut b);
            b.add_pnt(&elclib::value_lin(u2, l));
        }
    } else if pos_inf(u1) {
        if neg_inf(u2) {
            open_min_max(&d, &mut b);
            b.add_pnt(&elclib::value_lin(0., l));
        } else if pos_inf(u2) {
            return Err(Error::Failure("GeomBndLib_Line::Box - bad parameter"));
        } else {
            open_max(&d, &mut b);
            b.add_pnt(&elclib::value_lin(u2, l));
        }
    } else {
        b.add_pnt(&elclib::value_lin(u1, l));
        if neg_inf(u2) {
            open_min(&d, &mut b);
        } else if pos_inf(u2) {
            open_max(&d, &mut b);
        } else {
            b.add_pnt(&elclib::value_lin(u2, l));
        }
    }
    b.enlarge(tol);
    Ok(b)
}

/// GeomBndLib_Circle::Box / GeomBndLib_Ellipse::Box (full): per-axis amplitude sqrt(a^2 x_k^2 + b^2 y_k^2).
fn conic_full_box(ra: f64, rb: f64, o: &XYZ, xd: &XYZ, yd: &XYZ, tol: f64) -> BndBox {
    let mut b = BndBox::new();
    let mut mnv = [0.; 3];
    let mut mxv = [0.; 3];
    for k in 0..3 {
        let xk = coord(xd, k);
        let yk = coord(yd, k);
        let amp = (ra * ra * xk * xk + rb * rb * yk * yk).sqrt();
        mnv[k] = coord(o, k) - amp;
        mxv[k] = coord(o, k) + amp;
    }
    b.update(mnv[0], mnv[1], mnv[2], mxv[0], mxv[1], mxv[2]);
    b.enlarge(tol);
    b
}

/// The arc part of GeomBndLib_Circle::Box / GeomBndLib_Ellipse::Box. `circle` selects the circle's
/// atan(y/x) and its value swap (the ellipse swaps only the parameters).
#[allow(clippy::too_many_arguments)]
fn conic_arc_box(ra: f64, rb: f64, o: &XYZ, xd: &XYZ, yd: &XYZ, u1: f64, u2: f64, tol: f64, circle: bool, value: impl Fn(f64) -> Pnt) -> BndBox {
    let mut b = BndBox::new();
    let (u1, u2) = elclib::adjust_periodic(0., 2. * PI, epsilon(1.), u1, u2);
    b.add_pnt(&value(u1));
    b.add_pnt(&value(u2));
    for k in 0..3 {
        let xk = coord(xd, k);
        let yk = coord(yd, k);
        let mut tmin = if xk.abs() > occt_gp::gp::resolution() {
            let t = if circle { (yk / xk).atan() } else { ((rb * yk) / (ra * xk)).atan() };
            elclib::in_period(t, 0., 2. * PI)
        } else {
            PI / 2.
        };
        let mut tmax = if tmin <= PI { tmin + PI } else { tmin - PI };
        let (s1, c1) = sin_cos(tmin);
        let (s2, c2) = sin_cos(tmax);
        let vmin = ra * c1 * xk + rb * s1 * yk + coord(o, k);
        let vmax = ra * c2 * xk + rb * s2 * yk + coord(o, k);
        if vmin > vmax {
            std::mem::swap(&mut tmin, &mut tmax);
        }
        let tk = elclib::in_period(tmin, u1, u1 + 2. * PI);
        if tk >= u1 && tk <= u2 {
            b.add_pnt(&value(tmin));
        }
        let tk = elclib::in_period(tmax, u1, u1 + 2. * PI);
        if tk >= u1 && tk <= u2 {
            b.add_pnt(&value(tmax));
        }
    }
    b.enlarge(tol);
    b
}

const CONIC_PERIOD: f64 = 2. * PI - p_confusion();

/// GeomBndLib_Circle::Box(gp_Circ, Tol).
pub fn circle_box(c: &Circ, tol: f64) -> BndBox {
    let p = c.position();
    conic_full_box(c.radius(), c.radius(), &c.location().0, &p.x_direction().xyz(), &p.y_direction().xyz(), tol)
}
/// GeomBndLib_Circle::Box(gp_Circ, U1, U2, Tol).
pub fn circle_arc_box(c: &Circ, u1: f64, u2: f64, tol: f64) -> BndBox {
    if u2 - u1 >= CONIC_PERIOD {
        return circle_box(c, tol);
    }
    let p = *c.position();
    let r = c.radius();
    conic_arc_box(r, r, &c.location().0, &p.x_direction().xyz(), &p.y_direction().xyz(), u1, u2, tol, true, |u| elclib::circle_value(u, &p, r))
}
/// GeomBndLib_Ellipse::Box(gp_Elips, Tol).
pub fn ellipse_box(e: &Elips, tol: f64) -> BndBox {
    let p = e.position();
    conic_full_box(e.major_radius(), e.minor_radius(), &e.location().0, &p.x_direction().xyz(), &p.y_direction().xyz(), tol)
}
/// GeomBndLib_Ellipse::Box(gp_Elips, U1, U2, Tol).
pub fn ellipse_arc_box(e: &Elips, u1: f64, u2: f64, tol: f64) -> BndBox {
    if u2 - u1 >= CONIC_PERIOD {
        return ellipse_box(e, tol);
    }
    let p = *e.position();
    let (ra, rb) = (e.major_radius(), e.minor_radius());
    conic_arc_box(ra, rb, &e.location().0, &p.x_direction().xyz(), &p.y_direction().xyz(), u1, u2, tol, false, |u| elclib::ellipse_value(u, &p, ra, rb))
}

fn hyperbola_finite(h: &Hypr, t1: f64, t2: f64, b: &mut BndBox) {
    b.add_pnt(&elclib::value_hypr(t1, h));
    b.add_pnt(&elclib::value_hypr(t2, h));
    if t1 * t2 < 0. {
        b.add_pnt(&elclib::value_hypr(0., h));
    }
    let pos = h.position();
    let xd = pos.x_direction().xyz();
    let yd = pos.y_direction().xyz();
    let (rmaj, rmin) = (h.major_radius(), h.minor_radius());
    let eps = epsilon(1.);
    for i in 0..3 {
        let a = rmin * coord(&yd, i);
        let bb = rmaj * coord(&xd, i);
        let abp = (a + bb).abs();
        let bam = (bb - a).abs();
        if abp < eps || bam < eps {
            continue;
        }
        let cf = bam / abp;
        let t3 = 0.5 * cf.ln();
        if t3 < t1 || t3 > t2 {
            continue;
        }
        b.add_pnt(&elclib::value_hypr(t3, h));
    }
}

/// The shared infinite-parameter skeleton of GeomBndLib_Hyperbola::Box / GeomBndLib_Parabola::Box.
fn open_curve_box(u1: f64, u2: f64, tol: f64, name: &'static str, value: impl Fn(f64) -> Pnt, finite: impl FnOnce(&mut BndBox)) -> Result<BndBox> {
    let mut b = BndBox::new();
    if neg_inf(u1) {
        if neg_inf(u2) {
            return Err(Error::Failure(name));
        } else if pos_inf(u2) {
            open_all_max(&mut b);
        } else {
            b.add_pnt(&value(u2));
        }
        open_all_min(&mut b);
    } else if pos_inf(u1) {
        if neg_inf(u2) {
            open_all_min(&mut b);
        } else if pos_inf(u2) {
            return Err(Error::Failure(name));
        } else {
            b.add_pnt(&value(u2));
        }
        open_all_max(&mut b);
    } else {
        if neg_inf(u2) {
            b.add_pnt(&value(u1));
            open_all_min(&mut b);
        } else if pos_inf(u2) {
            b.add_pnt(&value(u1));
            open_all_max(&mut b);
        } else {
            finite(&mut b);
        }
    }
    b.enlarge(tol);
    Ok(b)
}

/// GeomBndLib_Hyperbola::Box(gp_Hypr, U1, U2, Tol).
pub fn hyperbola_box(h: &Hypr, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    open_curve_box(u1, u2, tol, "GeomBndLib_Hyperbola::Box - bad parameter", |u| elclib::value_hypr(u, h), |b| {
        b.add_pnt(&elclib::value_hypr(u1, h));
        hyperbola_finite(h, u1, u2, b)
    })
}
/// GeomBndLib_Parabola::Box(gp_Parab, U1, U2, Tol).
pub fn parabola_box(p: &Parab, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    open_curve_box(u1, u2, tol, "GeomBndLib_Parabola::Box - bad parameter", |u| elclib::value_parab(u, p), |b| {
        b.add_pnt(&elclib::value_parab(u1, p));
        b.add_pnt(&elclib::value_parab(u2, p));
        if u1 * u2 < 0. {
            b.add_pnt(&elclib::value_parab(0., p));
        }
    })
}

// ------------------------------------------------------------------------------------------- spline helpers

/// SplineHelpers::FillBox: 2N+1 samples on [first, last]; returns the largest midpoint deflection.
fn fill_box<C: Adaptor3dCurve + ?Sized>(b: &mut BndBox, c: &C, first: f64, last: f64, n: i32) -> Result<f64> {
    b.add_pnt(&c.d0(first)?);
    let mut p = first;
    let mut tol = 0.0f64;
    let dp = last - first;
    if dp.abs() > p_confusion() {
        let mut p1 = c.d0(first)?;
        let step = dp / (2 * n) as f64;
        for _ in 1..=n {
            p += step;
            let p2 = c.d0(p)?;
            b.add_pnt(&p2);
            p += step;
            let p3 = c.d0(p)?;
            b.add_pnt(&p3);
            let pc = Pnt::new((p1.0.x + p3.0.x) / 2.0, (p1.0.y + p3.0.y) / 2.0, (p1.0.z + p3.0.z) / 2.0);
            tol = mx(tol, pc.distance(&p2));
            p1 = p3;
        }
    } else {
        b.add_pnt(&c.d0(last)?);
    }
    Ok(tol)
}

/// SplineHelpers::ReduceSplineBox (all poles): the sampled box clipped by the poles' box.
fn reduce_spline_box(poles: &[Pnt], orig: &BndBox, reduced: &mut BndBox) {
    let mut pb = BndBox::new();
    for p in poles {
        pb.add_pnt(p);
    }
    let (xn, xx, yn, yx, zn, zx) = (orig.get_x_min(), orig.get_x_max(), orig.get_y_min(), orig.get_y_max(), orig.get_z_min(), orig.get_z_max());
    if !pb.is_void() {
        reduced.update(mx(xn, pb.get_x_min()), mx(yn, pb.get_y_min()), mx(zn, pb.get_z_min()), mn(xx, pb.get_x_max()), mn(yx, pb.get_y_max()), mn(zx, pb.get_z_max()));
    } else {
        reduced.update(xn, yn, zn, xx, yx, zx);
    }
}

const WEAKNESS: f64 = 1.5;

/// GeomBndLib_BezierCurve::Box(U1, U2, Tol).
fn bezier_box(h: &HCurve, bz: &BezierCurve, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    let ga = GeomAdaptorCurve::new(h)?;
    let mut sampled = BndBox::new();
    let defl = fill_box(&mut sampled, &ga, u1, u2, bz.degree())?;
    sampled.enlarge(WEAKNESS * defl);
    let mut b = BndBox::new();
    reduce_spline_box(bz.poles(), &sampled, &mut b);
    b.enlarge(tol);
    Ok(b)
}

/// GeomBndLib_BSplineCurve::Box(U1, U2, Tol).
fn bspline_box(h: &HCurve, bs: &BSplineCurve, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    let (mut a1, mut a2) = (u1, u2);
    // More than once round a closed curve is all of it. OCCT takes the part that is left after whole periods.
    let is_whole = bs.is_periodic() && a2 - a1 > bs.last_parameter() - bs.first_parameter() + p_confusion();
    let is_part = (bs.first_parameter() - a1).abs() > parametric(tol) || (bs.last_parameter() - a2).abs() > parametric(tol);
    let seg = if is_part && !is_whole {
        let mut s = bs.clone();
        if s.is_periodic() {
            (a1, a2) = elclib::adjust_periodic(s.first_parameter(), s.last_parameter(), p_confusion(), a1, a2);
        } else {
            if s.first_parameter() > a1 {
                a1 = s.first_parameter();
            }
            if s.last_parameter() < a2 {
                a2 = s.last_parameter();
            }
        }
        let mut seg_tol = 2.0 * p_confusion();
        let mut is_once_round = false;
        if s.is_periodic() {
            let period = s.last_parameter() - s.first_parameter();
            let direct = (a2 - a1).abs();
            let cross1 = (a2 - period - a1).abs();
            let cross2 = (a1 - period - a2).abs();
            let min_diff = mn(direct, mn(cross1, cross2));
            is_once_round = direct > 0.5 * period && min_diff <= 100.0 * epsilon(s.last_parameter());
            if min_diff < seg_tol {
                seg_tol = min_diff * 0.01;
            }
        } else if (a2 - a1).abs() < seg_tol {
            seg_tol = (a2 - a1).abs() * 0.01;
        }
        match s.segment(a1, a2, seg_tol) {
            Ok(()) => Some(Arc::new(Curve::BSpline(s))),
            // The ends are too near to each other to be two knots: all of the curve too.
            Err(_) if is_once_round => None,
            Err(e) => return Err(e.into()),
        }
    } else {
        None
    };
    let h = seg.as_ref().unwrap_or(h);
    let curve = match &**h {
        Curve::BSpline(c) => c,
        _ => bs,
    };
    let ga = GeomAdaptorCurve::new(h)?;
    let mut sampled = BndBox::new();
    let kf = curve.first_u_knot_index();
    let kl = curve.last_u_knot_index();
    let deg = curve.degree();
    let knots = curve.knots();
    let mut max_defl = 0.0f64;
    let mut first = knots[(kf - 1) as usize];
    for k in (kf + 1)..=kl {
        let last = knots[(k - 1) as usize];
        max_defl = mx(fill_box(&mut sampled, &ga, first, last, deg)?, max_defl);
        first = last;
    }
    let mut b = BndBox::new();
    if !sampled.is_void() {
        sampled.enlarge(WEAKNESS * max_defl);
        reduce_spline_box(bs.poles(), &sampled, &mut b);
        b.enlarge(tol);
    }
    Ok(b)
}

// ------------------------------------------------------------------------------------------- offset curve

fn try_offset_line(basis: &Curve, off: &OffsetCurve, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    let Curve::Line(line) = basis else { return Ok(BndBox::new()) };
    let dir = off.direction();
    let bl = line.lin();
    let mut shift = Vec3::from_dir(bl.direction()).crossed(&Vec3::from_dir(dir));
    if shift.square_magnitude() <= square_confusion() {
        return Ok(BndBox::new());
    }
    shift.normalize()?;
    shift.multiply(off.offset());
    let loc = bl.location().translated(&shift);
    let mut b = line_box(&Lin::from_pnt_dir(loc, *bl.direction()), u1, u2, 0.)?;
    b.enlarge(tol);
    Ok(b)
}

fn try_offset_circle(basis: &Curve, off: &OffsetCurve, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    let Curve::Circle(circle) = basis else { return Ok(BndBox::new()) };
    let dir = off.direction();
    let bc = circle.circ();
    let dot_axis = bc.axis().direction().dot(dir).abs();
    if (1.0 - dot_axis).abs() > angular() {
        return Ok(BndBox::new());
    }
    let umid = 0.5 * (u1 + u2);
    let (p, v1) = elclib::d1_circ(umid, &bc);
    if v1.square_magnitude() <= square_confusion() {
        return Ok(BndBox::new());
    }
    let mut normal = v1.crossed(&Vec3::from_dir(dir));
    if normal.square_magnitude() <= square_confusion() {
        return Ok(BndBox::new());
    }
    normal.normalize()?;
    let mut radial = Vec3::from_points(bc.location(), &p);
    if radial.square_magnitude() <= square_confusion() {
        return Ok(BndBox::new());
    }
    radial.normalize()?;
    let sign = normal.dot(&radial);
    if (sign.abs() - 1.0).abs() > 1e-9 {
        return Ok(BndBox::new());
    }
    let new_radius = bc.radius() + off.offset() * sign;
    let mut b = BndBox::new();
    if new_radius > confusion() {
        let mut oc = bc;
        oc.set_radius(new_radius)?;
        b = circle_arc_box(&oc, u1, u2, 0.);
    } else if new_radius.abs() <= confusion() {
        b.add_pnt(bc.location());
    } else {
        return Ok(BndBox::new());
    }
    b.enlarge(tol);
    Ok(b)
}

/// tryOffsetLine, then tryOffsetCircle.
fn offset_of_line_or_circle(off: &OffsetCurve, u1: f64, u2: f64, tol: f64) -> Result<Option<BndBox>> {
    let basis = off.basis_curve();
    let mut b = try_offset_line(basis, off, u1, u2, tol)?;
    if b.is_void() {
        b = try_offset_circle(basis, off, u1, u2, tol)?;
    }
    Ok((!b.is_void()).then_some(b))
}

/// GeomBndLib_OffsetCurve::Box(U1, U2, Tol).
fn offset_box(off: &OffsetCurve, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    if let Some(b) = offset_of_line_or_circle(off, u1, u2, tol)? {
        return Ok(b);
    }
    let basis = off.basis_curve();
    let offset = off.offset().abs();
    let dir = off.direction();
    let mut b = handle_box(basis, u1, u2, 0., false)?;
    if b.is_void() {
        return Ok(b);
    }
    let (dx, dy, dz) = (dir.x(), dir.y(), dir.z());
    let ex = offset * mx(0.0, 1.0 - dx * dx).sqrt();
    let ey = offset * mx(0.0, 1.0 - dy * dy).sqrt();
    let ez = offset * mx(0.0, 1.0 - dz * dz).sqrt();
    let open = [b.is_open_x_min(), b.is_open_x_max(), b.is_open_y_min(), b.is_open_y_max(), b.is_open_z_min(), b.is_open_z_max()];
    if b.has_finite_part() {
        let f = b.finite_part();
        b.update(f.get_x_min() - ex, f.get_y_min() - ey, f.get_z_min() - ez, f.get_x_max() + ex, f.get_y_max() + ey, f.get_z_max() + ez);
    }
    if open[0] {
        b.open_x_min();
    }
    if open[1] {
        b.open_x_max();
    }
    if open[2] {
        b.open_y_min();
    }
    if open[3] {
        b.open_y_max();
    }
    if open[4] {
        b.open_z_min();
    }
    if open[5] {
        b.open_z_max();
    }
    b.enlarge(tol);
    Ok(b)
}

// ------------------------------------------------------------------------------------------- GeomBndLib_OtherCurve

/// GeomBndLib_OtherCurve::Box(U1, U2, Tol): 33 pairs of steps, enlarged by 1.5 times the largest deflection.
fn other_box<C: Adaptor3dCurve + ?Sized>(c: &C, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    let mut sampled = BndBox::new();
    let deflection = fill_box(&mut sampled, c, u1, u2, 33)?;
    sampled.enlarge(WEAKNESS * deflection);
    let (x, y, z, xx, yy, zz) = sampled.get()?;
    let mut b = BndBox::new();
    b.update(x, y, z, xx, yy, zz);
    b.enlarge(tol);
    Ok(b)
}

/// CurveBoxOptimal of GeomBndLib_BezierCurve and _BSplineCurve, and GeomBndLib_OtherCurve::BoxOptimal.
fn sampled_box_optimal<C: Adaptor3dCurve + ?Sized>(c: &C, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    let (first, last) = c.range();
    let source = CurveSource {
        value: |u: f64| {
            let p = c.d0(u)?;
            Ok([p.x(), p.y(), p.z()])
        },
        resolution: c.resolution(mx(tol, confusion()))?,
        first,
        last,
        nb_samples: c.nb_samples(u1, u2)?,
    };
    Ok(box_of(extreme_points(&source, u1, u2, tol)?))
}

/// The box between two corners, enlarged.
pub(crate) fn box_of((lo, hi, eps): Corners<3>) -> BndBox {
    let mut b = BndBox::new();
    b.add_pnt(&Pnt::new(lo[0], lo[1], lo[2]));
    b.add_pnt(&Pnt::new(hi[0], hi[1], hi[2]));
    b.enlarge(eps);
    b
}

/// GeomBndLib_OffsetCurve::BoxOptimal
fn offset_box_optimal(h: &HCurve, off: &OffsetCurve, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    if let Some(b) = offset_of_line_or_circle(off, u1, u2, tol)? {
        return Ok(b);
    }
    sampled_box_optimal(&GeomAdaptorCurve::new(h)?, u1, u2, tol)
}

// ------------------------------------------------------------------------------------------- GeomBndLib_Curve

/// The evaluator that GeomBndLib_Curve holds.
pub enum Evaluator {
    Line(Lin),
    Circle(Circ),
    Ellipse(Elips),
    Hyperbola(Hypr),
    Parabola(Parab),
    /// A Bezier or B-spline curve, moved to where the adaptor has it.
    Spline(HCurve),
    /// An offset curve of a GeomAdaptor_Curve.
    Offset(HCurve),
    /// GeomBndLib_OtherCurve on the adaptor itself.
    Other,
}

/// What GeomBndLib_Curve asks of an Adaptor3d_Curve.
pub trait Adaptor3dCurve {
    fn evaluator(&self) -> Result<Evaluator>;
    fn d0(&self, u: f64) -> Result<Pnt>;
    fn resolution(&self, tol: f64) -> Result<f64>;
    /// FirstParameter, LastParameter
    fn range(&self) -> (f64, f64);
    /// ComputeNbSamples of GeomBndLib_SamplingHelpers.pxx
    fn nb_samples(&self, _u1: f64, _u2: f64) -> Result<i32> {
        Ok(NB_SAMPLES)
    }
}

/// Points on a curve that is no spline, for BoxOptimal.
const NB_SAMPLES: i32 = 33;
/// No curve gets more points than this.
const MAX_SAMPLES: i32 = 500;

impl Adaptor3dCurve for GeomAdaptorCurve {
    fn evaluator(&self) -> Result<Evaluator> {
        let handle = || self.curve().cloned().ok_or(Error::Failure("GeomAdaptor_Curve: no curve"));
        Ok(match self.get_type() {
            CurveType::Line => Evaluator::Line(self.line()?),
            CurveType::Circle => Evaluator::Circle(self.circle()?),
            CurveType::Ellipse => Evaluator::Ellipse(self.ellipse()?),
            CurveType::Hyperbola => Evaluator::Hyperbola(self.hyperbola()?),
            CurveType::Parabola => Evaluator::Parabola(self.parabola()?),
            CurveType::BezierCurve | CurveType::BSplineCurve => Evaluator::Spline(handle()?),
            CurveType::OffsetCurve => Evaluator::Offset(handle()?),
            CurveType::OtherCurve => Evaluator::Other,
        })
    }
    fn d0(&self, u: f64) -> Result<Pnt> {
        Ok(self.d0(u)?)
    }
    fn resolution(&self, tol: f64) -> Result<f64> {
        Ok(self.resolution(tol))
    }
    fn range(&self) -> (f64, f64) {
        (self.first_parameter(), self.last_parameter())
    }
    fn nb_samples(&self, u1: f64, u2: f64) -> Result<i32> {
        let size = match self.get_type() {
            CurveType::BezierCurve => SplineSize::Bezier { poles: self.bezier()?.nb_poles() },
            CurveType::BSplineCurve => {
                let bs = self.bspline()?;
                SplineSize::BSpline { degree: bs.degree(), knots: bs.nb_knots(), first: bs.first_parameter(), last: bs.last_parameter() }
            }
            _ => SplineSize::None,
        };
        Ok(nb_samples(size, u1, u2, NB_SAMPLES, MAX_SAMPLES))
    }
}

impl Adaptor3dCurve for CurveAdaptor {
    fn evaluator(&self) -> Result<Evaluator> {
        if let CurveAdaptor::Geom(g) = self {
            return g.evaluator();
        }
        Ok(match self.get_type() {
            CurveType::Line => Evaluator::Line(self.line()?),
            CurveType::Circle => Evaluator::Circle(self.circle()?),
            CurveType::Ellipse => Evaluator::Ellipse(self.ellipse()?),
            CurveType::Hyperbola => Evaluator::Hyperbola(self.hyperbola()?),
            CurveType::Parabola => Evaluator::Parabola(self.parabola()?),
            CurveType::BezierCurve => Evaluator::Spline(Arc::new(Curve::Bezier(self.bezier()?))),
            CurveType::BSplineCurve => Evaluator::Spline(Arc::new(Curve::BSpline(self.bspline()?))),
            CurveType::OffsetCurve | CurveType::OtherCurve => Evaluator::Other,
        })
    }
    fn d0(&self, u: f64) -> Result<Pnt> {
        Ok(self.d0(u)?)
    }
    fn resolution(&self, tol: f64) -> Result<f64> {
        Ok(self.resolution(tol)?)
    }
    fn range(&self) -> (f64, f64) {
        (self.first_parameter(), self.last_parameter())
    }
}

/// GeomBndLib_Curve(const occ::handle<Geom_Curve>&): the evaluator for a curve, or for the one a trimmed curve trims.
/// A curve trimmed twice is an OtherCurve.
fn evaluator_of_handle(c: &HCurve) -> Result<Evaluator> {
    let g = match &**c {
        Curve::Trimmed(t) => t.basis_curve(),
        _ => c,
    };
    Ok(match &**g {
        Curve::Line(l) => Evaluator::Line(l.lin()),
        Curve::Circle(ci) => Evaluator::Circle(ci.circ()),
        Curve::Ellipse(e) => Evaluator::Ellipse(e.elips()?),
        Curve::Hyperbola(h) => Evaluator::Hyperbola(h.hypr()?),
        Curve::Parabola(p) => Evaluator::Parabola(p.parab()),
        Curve::Bezier(_) | Curve::BSpline(_) => Evaluator::Spline(g.clone()),
        Curve::Offset(_) => Evaluator::Offset(g.clone()),
        Curve::Trimmed(_) => Evaluator::Other,
    })
}

/// GeomBndLib_Curve(Handle(Geom_Curve)).Box or .BoxOptimal(U1, U2, Tol).
pub(crate) fn handle_box(c: &HCurve, u1: f64, u2: f64, tol: f64, is_optimal: bool) -> Result<BndBox> {
    let e = evaluator_of_handle(c)?;
    let adaptor = GeomAdaptorCurve::new(c)?;
    if is_optimal {
        evaluated_box_optimal(&e, &adaptor, u1, u2, tol)
    } else {
        evaluated_box(&e, &adaptor, u1, u2, tol)
    }
}

fn evaluated_box<C: Adaptor3dCurve + ?Sized>(e: &Evaluator, c: &C, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    match e {
        Evaluator::Line(l) => line_box(l, u1, u2, tol),
        Evaluator::Circle(ci) => Ok(circle_arc_box(ci, u1, u2, tol)),
        Evaluator::Ellipse(e) => Ok(ellipse_arc_box(e, u1, u2, tol)),
        Evaluator::Hyperbola(h) => hyperbola_box(h, u1, u2, tol),
        Evaluator::Parabola(p) => parabola_box(p, u1, u2, tol),
        Evaluator::Spline(h) | Evaluator::Offset(h) => match &**h {
            Curve::Bezier(bz) => bezier_box(h, bz, u1, u2, tol),
            Curve::BSpline(bs) => bspline_box(h, bs, u1, u2, tol),
            Curve::Offset(o) => offset_box(o, u1, u2, tol),
            _ => other_box(c, u1, u2, tol),
        },
        Evaluator::Other => other_box(c, u1, u2, tol),
    }
}

fn evaluated_box_optimal<C: Adaptor3dCurve + ?Sized>(e: &Evaluator, c: &C, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    match e {
        Evaluator::Spline(h) => sampled_box_optimal(&GeomAdaptorCurve::new(h)?, u1, u2, tol),
        Evaluator::Offset(h) => match &**h {
            Curve::Offset(o) => offset_box_optimal(h, o, u1, u2, tol),
            _ => sampled_box_optimal(c, u1, u2, tol),
        },
        Evaluator::Other => sampled_box_optimal(c, u1, u2, tol),
        _ => evaluated_box(e, c, u1, u2, tol),
    }
}

/// GeomBndLib_Curve(adaptor).Box(U1, U2, Tol).
pub fn curve_box<C: Adaptor3dCurve + ?Sized>(c: &C, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    evaluated_box(&c.evaluator()?, c, u1, u2, tol)
}

/// GeomBndLib_Curve(adaptor).BoxOptimal(U1, U2, Tol).
pub fn curve_box_optimal<C: Adaptor3dCurve + ?Sized>(c: &C, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    evaluated_box_optimal(&c.evaluator()?, c, u1, u2, tol)
}

/// BndLib_Add3dCurve::Add(C, U1, U2, Tol, B).
pub fn add_curve_range<C: Adaptor3dCurve + ?Sized>(c: &C, u1: f64, u2: f64, tol: f64, b: &mut BndBox) -> Result<()> {
    b.add(&curve_box(c, u1, u2, tol)?);
    Ok(())
}
/// BndLib_Add3dCurve::Add(C, Tol, B).
pub fn add_curve<C: Adaptor3dCurve + ?Sized>(c: &C, tol: f64, b: &mut BndBox) -> Result<()> {
    let (u1, u2) = c.range();
    add_curve_range(c, u1, u2, tol, b)
}
/// BndLib_Add3dCurve::AddOptimal(C, U1, U2, Tol, B).
pub fn add_curve_optimal_range<C: Adaptor3dCurve + ?Sized>(c: &C, u1: f64, u2: f64, tol: f64, b: &mut BndBox) -> Result<()> {
    b.add(&curve_box_optimal(c, u1, u2, tol)?);
    Ok(())
}
/// BndLib_Add3dCurve::AddOptimal(C, Tol, B).
pub fn add_curve_optimal<C: Adaptor3dCurve + ?Sized>(c: &C, tol: f64, b: &mut BndBox) -> Result<()> {
    let (u1, u2) = c.range();
    add_curve_optimal_range(c, u1, u2, tol, b)
}
