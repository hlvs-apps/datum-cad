// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeCustom_Curve2d, ShapeCustom_Curve and ShapeCustom_Surface (TKShHealing/ShapeCustom). The classes that change
//! whole shapes are in occt-shapeprocess.

use std::sync::Arc;

use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, Line2d};
use occt_geom::{
    BSplineCurve, BSplineSurface, ConicalSurface, Curve, CylindricalSurface, GeomCurve, GeomSurface, HCurve, HSurface, Plane, SphericalSurface, Surface,
    ToroidalSurface,
};
use occt_gp::{elclib, elslib, gp, precision, Ax3, Dir, Dir2d, Lin2d, Pln, Pnt, Pnt2d, Vec2d, Vec3};

use crate::error::Result;
use crate::shape_analysis::geom::nearest_plane;
use crate::shape_analysis::{ShapeAnalysisCurve, ShapeAnalysisSurface};

/// ShapeCustom_Curve2d::IsLinear: the largest distance of the poles from the line through the two that lie farthest
/// apart, when no pole lies farther from it than `tolerance`.
pub fn is_linear(poles: &[Pnt2d], tolerance: f64) -> Result<Option<f64>> {
    if poles.len() < 2 {
        return Ok(None);
    }
    let mut d_max = 0.;
    let mut ends = (poles[0], poles[0]);
    for (i, a) in poles.iter().enumerate() {
        for b in &poles[i + 1..] {
            let dist = a.square_distance(b);
            if dist > d_max {
                d_max = dist;
                ends = (*a, *b);
            }
        }
    }
    if d_max < precision::p_confusion() * precision::p_confusion() {
        return Ok(None);
    }
    let tol2 = tolerance * tolerance;
    let line = Lin2d::new(ends.0, Dir2d::from_vec(&Vec2d::from_points(&ends.0, &ends.1))?);
    let mut a_max: f64 = 0.;
    for p in poles {
        let dist = line.square_distance(p);
        if dist > tol2 {
            return Ok(None);
        }
        if dist > a_max {
            a_max = dist;
        }
    }
    Ok(Some(a_max.sqrt()))
}

/// What ShapeCustom_Curve2d::ConvertToLine2d gives: the line, the parameters of the ends on it, the deviation.
#[derive(Clone, Debug)]
pub struct Line2dOfCurve {
    pub line: Line2d,
    pub first: f64,
    pub last: f64,
    pub deviation: f64,
}

/// ShapeCustom_Curve2d::ConvertToLine2d: the line for a B-spline or a Bezier curve that is straight within the
/// tolerance between `c1` and `c2`.
pub fn convert_to_line2d(curve: &Curve2d, c1: f64, c2: f64, tolerance: f64) -> Result<Option<Line2dOfCurve>> {
    let p1 = curve.value(c1)?;
    let p2 = curve.value(c2)?;
    if p1.square_distance(&p2) < tolerance * tolerance {
        return Ok(None);
    }
    let deviation = match curve {
        Curve2d::BSpline(b) => is_linear(&b.poles(), tolerance)?,
        Curve2d::Bezier(b) => is_linear(&b.poles(), tolerance)?,
        _ => None,
    };
    let Some(deviation) = deviation else { return Ok(None) };
    // GetLine
    let mut line = Lin2d::new(p1, Dir2d::from_vec(&Vec2d::from_points(&p1, &p2))?);
    line.set_location(elclib::value_lin2d(c1, &line));
    let first = elclib::parameter_lin2d(&line, &p1);
    let last = elclib::parameter_lin2d(&line, &p2);
    Ok(Some(Line2dOfCurve { line: Line2d::from_lin2d(&line), first, last, deviation }))
}

/// ShapeCustom_Curve2d::SimplifyBSpline2d: takes a knot out where the first derivative that may jump has the same
/// direction on both sides. True when the number of knots became smaller.
pub fn simplify_bspline2d(b: &mut BSplineCurve2d, tolerance: f64) -> Result<bool> {
    let at_start = b.nb_knots();
    let mut nb = at_start;
    let mut knot = nb - 1;
    let mut go_on = true;
    while go_on && nb > 2 {
        occt_parallel::tick();
        let mult = b.multiplicity(knot)?;
        let order = b.degree() - mult;
        if order > 1 && b.is_cn(order)? {
            let u = b.knot(knot)?;
            let left = b.local_dn(u, knot - 1, knot, order)?;
            let right = b.local_dn(u, knot, knot + 1, order)?;
            if left.is_parallel(&right, precision::angular())? {
                // What RemoveKnot throws is caught.
                let _ = b.remove_knot(knot, mult - 1, tolerance);
            }
        }
        knot -= 1;
        nb = b.nb_knots();
        if knot == 1 || knot == nb {
            go_on = false;
        }
    }
    Ok(at_start > nb)
}

/// The knots of a closed spline with one more at each end, so that it can be made periodic; None when the ends do not
/// permit it.
fn periodic_knots(knots: &[f64], mults: &[i32], degree: i32) -> Option<Option<(Vec<f64>, Vec<i32>)>> {
    let n = knots.len();
    let (first, last) = (mults[0], mults[n - 1]);
    if first == degree + 1 && last == degree + 1 {
        let a = 0.5 * (knots[1] - knots[0] + knots[n - 1] - knots[n - 2]);
        let k = [&[knots[0] - a], knots, &[knots[n - 1] + a]].concat();
        let mut m = [&[1], mults, &[1]].concat();
        m[1] = degree;
        m[n] = degree;
        return Some(Some((k, m)));
    }
    if first > degree || last > degree + 1 {
        return None;
    }
    Some(None)
}

/// ShapeCustom_Curve::ConvertToPeriodic: a closed B-spline that is not periodic, made periodic.
pub fn curve_to_periodic(curve: &HCurve, preci: f64) -> Result<Option<HCurve>> {
    let Curve::BSpline(b) = &**curve else { return Ok(None) };
    if !ShapeAnalysisCurve::is_closed(curve, preci) || b.is_periodic() || b.nb_poles() <= 3 {
        return Ok(None);
    }
    let mut b = b.clone();
    match periodic_knots(b.knots(), b.multiplicities(), b.degree()) {
        None => return Ok(None),
        Some(Some((k, m))) => b = BSplineCurve::new_rational(b.poles().to_vec(), b.weights(), k, m, b.degree(), false, true)?,
        Some(None) => {}
    }
    b.set_periodic();
    Ok(Some(Arc::new(Curve::BSpline(b))))
}

/// ShapeCustom_Surface::ConvertToPeriodic: a closed B-spline surface made periodic in U and V where it is closed.
pub fn surface_to_periodic(surface: &HSurface, preci: f64) -> Result<Option<HSurface>> {
    let Surface::BSpline(s) = &**surface else { return Ok(None) };
    let mut s = s.clone();
    let mut sas = ShapeAnalysisSurface::new(surface.clone())?;
    let (u_closed, v_closed) = (sas.is_u_closed(preci)?, sas.is_v_closed(preci)?);
    let mut converted = false;
    let rebuilt = |s: &BSplineSurface, uk: &[f64], um: &[i32], vk: &[f64], vm: &[i32]| {
        BSplineSurface::new_rational(s.poles(), s.weights(), s.nb_v_poles() as usize, uk, vk, um, vm, s.u_degree(), s.v_degree(), s.is_u_periodic(), s.is_v_periodic())
    };
    if u_closed && !s.is_u_periodic() && s.nb_u_poles() > 3 {
        if let Some(k) = periodic_knots(s.u_knots(), s.u_multiplicities(), s.u_degree()) {
            if let Some((k, m)) = k {
                s = rebuilt(&s, &k, &m, s.v_knots(), s.v_multiplicities())?;
            }
            s.set_u_periodic();
            converted = true;
        }
    }
    if v_closed && !s.is_v_periodic() && s.nb_v_poles() > 3 {
        if let Some(k) = periodic_knots(s.v_knots(), s.v_multiplicities(), s.v_degree()) {
            if let Some((k, m)) = k {
                s = rebuilt(&s, s.u_knots(), s.u_multiplicities(), &k, &m)?;
            }
            s.set_v_periodic();
            converted = true;
        }
    }
    Ok(converted.then(|| Arc::new(Surface::BSpline(s))))
}

/// A point of an iso line, the middle between it and the one that lies opposite, and half their distance.
struct Across {
    a: Pnt,
    mid: Pnt,
    r: f64,
}

fn across(iso: &Curve, t1: f64, t2: f64) -> Result<Across> {
    let a = iso.value(t1)?;
    let b = iso.value(0.5 * (t1 + t2))?;
    let mid = middle(&a, &b);
    Ok(Across { r: mid.distance(&a), a, mid })
}

fn middle(a: &Pnt, b: &Pnt) -> Pnt {
    Pnt::new(0.5 * (a.x() + b.x()), 0.5 * (a.y() + b.y()), 0.5 * (a.z() + b.z()))
}

fn dir(from: &Pnt, to: &Pnt) -> Result<Dir> {
    Ok(Dir::from_vec(Vec3::from_points(from, to))?)
}

fn plane_through(s: &Surface, u: (f64, f64), v: (f64, f64), tol: f64) -> Result<Option<(Surface, f64)>> {
    let p = [s.value(u.0, v.0)?, s.value(u.1, v.0)?, s.value(u.0, v.1)?, s.value(u.1, v.1)?];
    let Some((mut pln, gap)) = nearest_plane(&p)? else { return Ok(None) };
    if gap > tol {
        return Ok(None);
    }
    let normal = |q: &[Pnt; 3]| Vec3::from_points(&q[0], &q[1]).crossed(&Vec3::from_points(&q[0], &q[2]));
    let plane = Plane::from_pln(&pln);
    let new = [plane.value(u.0, v.0)?, plane.value(u.1, v.0)?, plane.value(u.0, v.1)?];
    if normal(&[p[0], p[1], p[2]]).dot(&normal(&new)) < 0. {
        let mut ax3 = *pln.position();
        ax3.z_reverse();
        ax3.x_reverse();
        pln = Pln::new(ax3);
    }
    Ok(Some((Surface::Plane(Plane::from_pln(&pln)), gap)))
}

/// A cylinder, a cone or a sphere through three iso lines. `closed_u` says that the lines run along U.
fn round_surface(s: &Surface, u: (f64, f64), v: (f64, f64), closed_u: bool, nb_v: i32, tol: f64) -> Result<Option<Surface>> {
    let iso = |t: f64| if closed_u { s.v_iso(t) } else { s.u_iso(t) };
    let middle_iso = iso(0.5 * (v.0 + v.1))?;
    let (p1, p2, p3) = (across(&iso(v.0)?, u.0, u.1)?, across(&iso(v.1)?, u.0, u.1)?, across(&middle_iso, u.0, u.1)?);
    let orig = middle_iso.d1(0.)?.d1;
    let a_vec = Vec3::from_points(&p1.mid, &p2.mid);
    let a_dir = Dir::from_vec(a_vec)?;
    let mut ax3 = Ax3::new(p1.mid, a_dir, dir(&p3.mid, &p3.a)?)?;
    if Vec3::from_dir(ax3.y_direction()).dot(&orig) < 0. {
        ax3.y_reverse();
    }
    let mut new = if nb_v > 2 && p1.r.abs() < tol && p2.r.abs() < tol && p3.r.abs() > tol {
        Surface::Sphere(SphericalSurface::new(ax3, p3.r)?)
    } else if nb_v == 2 && (p2.r - p1.r).abs() < tol {
        Surface::Cylinder(CylindricalSurface::new(ax3, p1.r)?)
    } else if nb_v == 2 {
        let angle = a_vec.angle(&Vec3::from_points(&p1.a, &p2.a))?;
        let mut cone = if p1.r < p2.r {
            ConicalSurface::new(ax3, angle, p1.r)?
        } else {
            ConicalSurface::new(Ax3::new(p2.mid, a_dir.reversed(), dir(&p2.mid, &p2.a)?)?, angle, p2.r)?
        };
        cone.u_reverse();
        return Ok(Some(Surface::Cone(cone)));
    } else {
        return Ok(None);
    };
    if !closed_u {
        new.u_reverse();
    }
    Ok(Some(new))
}

/// A torus through three iso lines in U.
fn torus_through(s: &Surface, u: (f64, f64), v: (f64, f64), reversed: bool, tol: f64) -> Result<Option<Surface>> {
    let at = |t: f64| across(&s.u_iso(t)?, v.0, v.1);
    let (a, b, c) = (at(u.0)?, at(0.5 * (u.0 + u.1))?, at(0.25 * (u.0 + u.1))?);
    if (a.r - b.r).abs() >= tol || (a.r - c.r).abs() >= tol {
        return Ok(None);
    }
    let centre = middle(&a.mid, &b.mid);
    let mut axis = Vec3::from_points(&centre, &a.mid).crossed(&Vec3::from_points(&centre, &c.mid));
    if axis.magnitude() <= gp::resolution() {
        axis = Vec3::new(0., 0., 1.);
    }
    let (mut major, mut minor) = (centre.distance(&a.mid), b.r);
    if major < minor {
        (major, minor) = (minor, major);
    }
    let mut torus = ToroidalSurface::new(Ax3::from_pnt_dir(centre, Dir::from_vec(axis)?), major, minor)?;
    if reversed {
        torus.u_reverse();
    }
    Ok(Some(Surface::Torus(torus)))
}

/// ShapeCustom_Surface::ConvertToAnalytical: the plane, cylinder, cone, sphere or torus for a B-spline or a Bezier
/// surface that lies on one within the tolerance, and the largest distance found (None when nothing was measured).
pub fn surface_to_analytical(surface: &HSurface, tol: f64) -> Result<(Option<HSurface>, Option<f64>)> {
    let s = &**surface;
    let (mut nb_u, mut nb_v, deg_u, deg_v) = match s {
        Surface::BSpline(b) => (b.nb_u_poles(), b.nb_v_poles(), b.u_degree(), b.v_degree()),
        Surface::Bezier(b) => (b.nb_u_poles(), b.nb_v_poles(), b.u_degree(), b.v_degree()),
        _ => return Ok((None, None)),
    };
    let (u1, u2, v1, v2) = s.bounds();
    let (mut u, mut v) = ((u1, u2), (v1, v2));
    let mut closed_u = true;
    let new = if nb_u == 2 && nb_v == 2 {
        if deg_u == 1 && deg_v == 1 {
            return Ok(match plane_through(s, u, v, tol)? {
                Some((p, gap)) => (Some(Arc::new(p)), Some(gap)),
                None => (None, None),
            });
        }
        None
    } else {
        let (uc, vc) = (s.is_u_closed(), s.is_v_closed());
        if uc && vc {
            match torus_through(s, u, v, false, tol)? {
                Some(t) => Some(t),
                None => {
                    // The bounds stay exchanged for the test of the distances.
                    (u, v) = (v, u);
                    torus_through(s, u, v, true, tol)?
                }
            }
        } else if uc || vc {
            closed_u = uc;
            if !closed_u {
                (u, v) = (v, u);
                (nb_u, nb_v) = (nb_v, nb_u);
            }
            let _ = nb_u;
            round_surface(s, u, v, closed_u, nb_v, tol)?
        } else {
            None
        }
    };
    let Some(new) = new else { return Ok((None, None)) };
    const NP: i32 = 21;
    let mut gap: f64 = 0.;
    let (du, dv) = ((u.1 - u.0) / f64::from(NP - 1), (v.1 - v.0) / f64::from(NP - 1));
    for j in 0..NP {
        let t = v.0 + dv * f64::from(j);
        let iso = if closed_u { s.v_iso(t)? } else { s.u_iso(t)? };
        for i in 0..NP {
            let p = iso.value(u.0 + du * f64::from(i))?;
            let (a, b) = match &new {
                Surface::Cylinder(c) => elslib::parameters_cylinder(&c.cylinder(), &p),
                Surface::Cone(c) => elslib::parameters_cone(&c.cone()?, &p),
                Surface::Sphere(c) => elslib::parameters_sphere(&c.sphere(), &p),
                Surface::Torus(c) => elslib::parameters_torus(&c.torus()?, &p),
                _ => (0., 0.),
            };
            let d = p.distance(&new.value(a, b)?);
            if d > gap {
                gap = d;
            }
            if d > tol {
                return Ok((None, Some(gap)));
            }
        }
    }
    Ok((Some(Arc::new(new)), Some(gap)))
}
