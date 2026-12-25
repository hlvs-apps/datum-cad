// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomConvert_SurfToAnaSurf (TKGeomBase/GeomConvert): the plane, cylinder, cone, sphere or torus that a surface is within
//! a tolerance. With it GeomConvert_FuncSphereLSDist, FuncCylinderLSDist and FuncConeLSDist.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_approx2::iso_curve::iso_curve;
use occt_extrema2::ext_elc::ExtElC;
use occt_geom::{
    ConicalSurface, CurveType, CylindricalSurface, GeomAdaptorSurface, Plane, RectangularTrimmedSurface, SLProps, SphericalSurface, SurfaceType, ToroidalSurface,
};
use occt_geomfill::geomlib::planar_surface;
use occt_gp::{elslib, Ax1, Ax3, Circ, Dir, Lin, Pln};
use occt_intana::{QuadQuadGeo, ResultType};
use occt_math::minimum_nd::Powell;
use occt_math::pso::pso;
use occt_math::{Matrix, MultipleVarFunction, Vector};

use super::curve_to_ana_curve::{circle_through, curve_to_ana_curve, Goal};
use crate::prelude::*;
use crate::Result;

const REAL_LAST: f64 = precision::REAL_LAST;

/// The sum of the squares that a least square search makes small.
pub(crate) enum LsDist<'a> {
    Sphere(&'a [XYZ]),
    Cylinder(&'a [XYZ], Dir),
    Cone(&'a [XYZ], Dir),
}

impl MultipleVarFunction for LsDist<'_> {
    fn nb_variables(&self) -> i32 {
        if let LsDist::Cone(..) = self { 5 } else { 4 }
    }

    fn value(&mut self, x: &Vector, f: &mut f64) -> bool {
        let loc = XYZ::new(x[1], x[2], x[3]);
        let r2 = x[4] * x[4];
        *f = 0.;
        match self {
            LsDist::Sphere(points) => {
                for p in *points {
                    let d = p.subtracted(loc).square_modulus() - r2;
                    *f += d * d;
                }
            }
            LsDist::Cylinder(points, dir) => {
                let dir = Vec3::from_dir(dir);
                for p in *points {
                    let d = Vec3::from_xyz(p.subtracted(loc)).cross_square_magnitude(&dir) - r2;
                    *f += d * d;
                }
            }
            LsDist::Cone(points, dir) => {
                let pos = Ax3::from_pnt_dir(Pnt::from_xyz(loc), *dir);
                for p in *points {
                    *f += cone_distance2(&pos, x[4], x[5], p);
                }
            }
        }
        true
    }
}

/// The square of the distance of a point from the one that has its parameters on a cone.
pub(crate) fn cone_distance2(pos: &Ax3, angle: f64, r: f64, p: &XYZ) -> f64 {
    let p = Pnt::from_xyz(*p);
    let (u, v) = elslib::cone_parameters(pos, r, angle, &p);
    p.square_distance(&elslib::cone_d0(u, v, pos, r, angle))
}

/// math_PSO from a box round the start, and math_Powell from the point it found. `accept` looks at each point and ends the
/// search with true. For a cylinder and a cone the first directions of the second search lie across the axis `pos`.
pub(crate) fn search(f: &mut LsDist, low: &[f64], upp: &[f64], mut accept: impl FnMut(&[f64], bool) -> bool, across: impl Fn(&[f64]) -> Option<Ax3>) {
    let n = low.len();
    let steps: Vec<f64> = low.iter().zip(upp).map(|(a, b)| (b - a) / 10.).collect();
    let (_, start) = pso(f, low, upp, &steps, 32, 100);
    if accept(&start, false) {
        return;
    }
    let mut dirs = Matrix::new(1, n as i32, 1, n as i32);
    for i in 1..=n as i32 {
        dirs[(i, i)] = 1.;
    }
    if let Some(pos) = across(&start) {
        let (u, v) = (pos.x_direction(), pos.y_direction());
        if let Ok(uv) = Dir::from_xyz(u.xyz().added(v.xyz())) {
            for (j, d) in [(1, *u), (2, *v), (3, uv)] {
                (dirs[(1, j)], dirs[(2, j)], dirs[(3, j)]) = (d.x(), d.y(), d.z());
            }
        }
    }
    let mut from = Vector::new(1, n as i32);
    start.iter().zip(1..).for_each(|(x, i)| from[i] = *x);
    let mut powell = Powell::new(f, CONFUSION, 200, 1e-12);
    powell.perform(f, &from, &dirs);
    if let (true, Ok(at)) = (powell.is_done(), powell.location()) {
        let at: Vec<f64> = (1..=n as i32).map(|i| at[i]).collect();
        accept(&at, true);
    }
}

/// GetLSGap for a cylinder.
fn cylinder_gap(points: &[XYZ], pos: &Ax3, r: f64) -> f64 {
    let (loc, dir) = (pos.location().xyz(), Vec3::from_dir(pos.direction()));
    points.iter().fold(0., |gap: f64, p| gap.max((Vec3::from_xyz(p.subtracted(loc)).crossed(&dir).magnitude() - r).abs()))
}

/// GetCylByLS: moves the axis and the radius so that the points lie nearer.
fn cylinder_by_least_squares(points: &[XYZ], tol: f64, pos: &mut Ax3, r: &mut f64) -> bool {
    let mut gap = cylinder_gap(points, pos, *r);
    if gap <= CONFUSION {
        return true;
    }
    let l = *pos.location();
    let start = [l.x(), l.y(), l.z(), *r];
    let d = 0.2 * *r;
    let (low, upp) = (start.map(|x| x - d), start.map(|x| x + d));
    let mut f = LsDist::Cylinder(points, *pos.direction());
    let at_start = std::cell::Cell::new(*pos);
    let accept = |x: &[f64], second: bool| {
        let mut p = *pos;
        p.set_location(Pnt::new(x[0], x[1], x[2]));
        at_start.set(p);
        let g = cylinder_gap(points, &p, x[3]);
        if !second || g < gap {
            gap = g;
            *pos = p;
            *r = x[3];
        }
        gap <= CONFUSION
    };
    // gp_Pln takes its X axis from the direction alone.
    search(&mut f, &low, &upp, accept, |_| {
        let p = at_start.get();
        Some(*Pln::from_pnt_dir(*p.location(), *p.direction()).position())
    });
    gap <= tol
}

/// What was found, and the largest distance (-1 or RealLast where nothing was measured).
#[derive(Clone, Debug)]
pub struct AnaSurf {
    pub surface: Option<HSurface>,
    pub gap: f64,
}

fn none(gap: f64) -> Result<AnaSurf> {
    Ok(AnaSurf { surface: None, gap })
}

/// IsCanonical.
pub fn is_canonical(s: &Surface) -> bool {
    matches!(s, Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_))
}

/// IsSame: are two elementary surfaces one within the tolerance?
pub fn is_same(s1: &HSurface, s2: &HSurface, tol: f64) -> Result<bool> {
    if !is_canonical(s1) || !is_canonical(s2) {
        return Ok(false);
    }
    let (a, b) = (GeomAdaptorSurface::new(s1)?, GeomAdaptorSurface::new(s2)?);
    if a.get_type() != b.get_type() {
        return Ok(false);
    }
    let mut g = QuadQuadGeo::default();
    match a.get_type() {
        SurfaceType::Plane => g.perform_pln_pln(&a.plane()?, &b.plane()?, tol, tol),
        SurfaceType::Cylinder => g.perform_cylinder_cylinder(&a.cylinder()?, &b.cylinder()?, tol),
        SurfaceType::Cone => g.perform_cone_cone(&a.cone()?, &b.cone()?, tol),
        SurfaceType::Sphere => g.perform_sphere_sphere(&a.sphere()?, &b.sphere()?, tol),
        SurfaceType::Torus => g.perform_torus_torus(&a.torus()?, &b.torus()?, tol),
        _ => return Ok(false),
    }
    Ok(g.is_done() && matches!(g.type_inter(), Ok(ResultType::Same)))
}

/// CheckVTrimForRevSurf: a cone made by turning a line is cut at its apex.
fn trim_at_apex(r: &occt_geom::SurfaceOfRevolution, v1: &mut f64, v2: &mut f64) {
    let Curve::Line(l) = &**r.basis_curve() else { return };
    let ext = ExtElC::lin_lin(&l.lin(), &Lin::new(r.axis()));
    if !ext.done || ext.parallel {
        return;
    }
    let Some(i) = ext.sq.iter().position(|d| *d < precision::square_confusion()) else { return };
    let at = ext.pts[i].0.parameter();
    if at <= *v1 || at >= *v2 {
        return;
    }
    if at - *v1 > *v2 - at {
        *v2 = at;
    } else {
        *v1 = at;
    }
}

/// ConvertToAnalytical over the whole surface; an infinite one between -1 and 1.
pub fn surf_to_ana_surf(s: &HSurface, tol: f64, goal: Goal<SurfaceType>) -> Result<AnaSurf> {
    let (mut u1, mut u2, mut v1, mut v2) = s.bounds();
    if precision::is_infinite(u1) && precision::is_infinite(u2) {
        (u1, u2) = (-1., 1.);
    }
    if precision::is_infinite(v1) && precision::is_infinite(v2) {
        (v1, v2) = (-1., 1.);
        if let Surface::Revolution(r) = &**s {
            trim_at_apex(r, &mut v1, &mut v2);
        }
    }
    surf_to_ana_surf_within(s, tol, goal, (u1, u2), (v1, v2))
}

/// ConvertToAnalytical over a part of the surface.
pub fn surf_to_ana_surf_within(s: &HSurface, tol: f64, goal: Goal<SurfaceType>, u: (f64, f64), v: (f64, f64)) -> Result<AnaSurf> {
    let a = GeomAdaptorSurface::new(s)?;
    let own = match a.get_type() {
        SurfaceType::Plane => Some(Surface::Plane(Plane::from_pln(&a.plane()?))),
        SurfaceType::Cylinder => Some(Surface::Cylinder(CylindricalSurface::from_cylinder(&a.cylinder()?))),
        SurfaceType::Cone => Some(Surface::Cone(ConicalSurface::from_cone(&a.cone()?))),
        SurfaceType::Sphere => Some(Surface::Sphere(SphericalSurface::from_sphere(&a.sphere()?))),
        SurfaceType::Torus => Some(Surface::Torus(ToroidalSurface::from_torus(&a.torus()?))),
        _ => None,
    };
    if let Some(own) = own {
        return Ok(AnaSurf { surface: Some(Arc::new(own)), gap: 0. });
    }
    let (mut u1, mut u2, mut v1, mut v2) = s.bounds();
    if u.0 < u1 || u.1 > u2 || v.0 < v1 || v.1 > v2 {
        return none(-1.);
    }
    let mut is_part = false;
    let mut to = |bound: &mut f64, asked: f64, inside: f64| {
        if inside > P_CONFUSION {
            *bound = asked;
            is_part = true;
        }
    };
    let (du1, du2, dv1, dv2) = (u.0 - u1, u2 - u.1, v.0 - v1, v2 - v.1);
    to(&mut u1, u.0, du1);
    to(&mut u2, u.1, du2);
    to(&mut v1, v.0, dv1);
    to(&mut v2, v.1, dv2);
    let part: HSurface = Arc::new(match &**s {
        Surface::BSpline(b) => {
            let mut b = b.clone();
            if is_part {
                b.segment(u1, u2, v1, v2, P_CONFUSION, P_CONFUSION)?;
            }
            Surface::BSpline(b)
        }
        Surface::Bezier(b) => {
            let mut b = b.clone();
            if is_part {
                b.segment(u1, u2, v1, v2)?;
            }
            Surface::Bezier(b)
        }
        _ => Surface::RectangularTrimmed(RectangularTrimmedSurface::with_bounds(s.clone(), u1, u2, v1, v2)?),
    });
    let (us, vs) = ((u1, u2), (v1, v2));
    let mut found: Vec<HSurface> = vec![];
    if let Some(p) = planar_surface(&part, tol)? {
        let p: HSurface = Arc::new(Surface::Plane(Plane::from_pln(&p)));
        if matches!(goal, Goal::Simplest | Goal::Target(SurfaceType::Plane)) {
            let gap = gap_between(&part, us, vs, &p, REAL_LAST)?;
            return Ok(AnaSurf { surface: Some(p), gap });
        }
        found.push(p);
    } else if goal == Goal::Target(SurfaceType::Plane) {
        return none(REAL_LAST);
    }
    // No parts that are twisted: the tolerance is small beside the size.
    let diagonal = s.value(u1, v1)?.distance(&s.value(u1 + u2, (v1 + v2) / 2.)?);
    let tol = if tol > diagonal / 1000. { diagonal / 1000. } else { tol };
    let u_iso: HCurve = Arc::new(iso_curve(&part, true, 0.5 * (u1 + u2))?);
    let v_iso: HCurve = Arc::new(iso_curve(&part, false, 0.5 * (v1 + v2))?);
    let u_mid = curve_to_ana_curve(&u_iso, tol, v1, v2, Goal::Simplest)?.map(|c| c.curve);
    let v_mid = curve_to_ana_curve(&v_iso, tol, u1, u2, Goal::Simplest)?.map(|c| c.curve);
    let is_line = |c: &Option<HCurve>| matches!(c.as_deref(), Some(Curve::Line(_)));
    let mut looks_done = false;
    match (u_mid.as_deref(), v_mid.as_deref()) {
        (Some(Curve::Circle(uc)), Some(Curve::Circle(vc))) => {
            looks_done = true;
            if matches!(goal, Goal::Target(SurfaceType::Cylinder | SurfaceType::Cone)) {
                return none(REAL_LAST);
            }
            let (uc, vc) = (uc.circ(), vc.circ());
            let new = match torus_or_sphere(s, &vc, &uc, vs, us, tol, false)? {
                Some(n) => Some(n),
                None => torus_or_sphere(s, &uc, &vc, us, vs, tol, true)?,
            };
            if let Some(new) = new {
                let kind = if let Surface::Torus(_) = &*new { SurfaceType::Torus } else { SurfaceType::Sphere };
                if matches!(goal, Goal::Target(t) if t != kind) {
                    return none(REAL_LAST);
                }
                found.push(new);
            }
        }
        (Some(Curve::Line(l)), Some(Curve::Circle(c))) | (Some(Curve::Circle(c)), Some(Curve::Line(l))) => {
            if matches!(goal, Goal::Target(SurfaceType::Sphere | SurfaceType::Torus)) {
                return none(REAL_LAST);
            }
            let round_v = is_line(&u_mid);
            let new = if round_v {
                cylinder_or_cone([iso_curve(&part, false, v1)?, iso_curve(&part, false, v2)?], &c.circ(), l.lin().direction(), us, tol)?
            } else {
                cylinder_or_cone([iso_curve(&part, true, u1)?, iso_curve(&part, true, u2)?], &c.circ(), l.lin().direction(), vs, tol)?
            };
            if let Some(new) = new {
                looks_done = true;
                let kind = if let Surface::Cone(_) = &*new { SurfaceType::Cone } else { SurfaceType::Cylinder };
                if matches!(goal, Goal::Target(t) if t != kind) {
                    return none(REAL_LAST);
                }
                found.push(new);
            }
        }
        _ => {}
    }
    if !looks_done && (is_line(&u_mid) || is_line(&v_mid)) {
        if let Some(c) = cylinder_by_curvature(&part, us, vs, tol)? {
            found.push(c);
        }
    }
    let mut best = AnaSurf { surface: None, gap: REAL_LAST };
    for new in found {
        let gap = gap_between(&part, us, vs, &new, tol)?;
        if gap > tol {
            continue;
        }
        let kind = GeomAdaptorSurface::new(&new)?.get_type();
        match goal {
            Goal::Target(t) if t != kind => {}
            Goal::MinGap if gap >= best.gap => {}
            Goal::MinGap => best = AnaSurf { surface: Some(new), gap },
            _ => return Ok(AnaSurf { surface: Some(new), gap }),
        }
    }
    Ok(best)
}

fn as_circle(c: Curve, range: (f64, f64), tol: f64) -> Result<Option<Circ>> {
    let found = curve_to_ana_curve(&Arc::new(c), tol, range.0, range.1, Goal::Target(CurveType::Circle))?;
    Ok(found.and_then(|c| if let Curve::Circle(c) = &*c.curve { Some(c.circ()) } else { None }))
}

/// TryCylinerCone: from the circles at both ends, one of which may be a point, and the one in the middle.
fn cylinder_or_cone(ends: [Curve; 2], middle: &Circ, line: &Dir, range: (f64, f64), tol: f64) -> Result<Option<HSurface>> {
    let [first, last] = &ends;
    let (c1, c3) = (as_circle(first.clone(), range, tol)?, as_circle(last.clone(), range, tol)?);
    if c1.is_none() && c3.is_none() {
        return Ok(None);
    }
    let place = |circle: &Option<Circ>, iso: &Curve| -> Result<(f64, Pnt)> {
        Ok(match circle {
            Some(c) => (c.radius(), *c.location()),
            None => (0., iso.value((iso.last_parameter() - iso.first_parameter()) / 2.)?),
        })
    };
    let ((r1, p1), (r3, p3)) = (place(&c1, first)?, place(&c3, last)?);
    let r2 = middle.radius();
    let axis = |from: Pnt, to: Pnt| -> Result<Ax3> { Ok(Ax3::from_pnt_dir(from, Dir::from_vec(Vec3::from_points(&from, &to))?)) };
    if (r2 - r1).abs() < tol && (r3 - r1).abs() < tol && (r3 - r2).abs() < tol {
        return Ok(Some(Arc::new(Surface::Cylinder(CylindricalSurface::new(axis(p1, p3)?, r1)?))));
    }
    if (r1.abs() > r2.abs() && r2.abs() > r3.abs()) || (r3.abs() > r2.abs() && r2.abs() > r1.abs()) {
        let mut angle = Vec3::from_dir(line).angle(&Vec3::from_points(&p3, &p1))?;
        if angle > PI / 2. {
            angle = PI - angle;
        }
        let (r, axes) = if r1 > r3 { (r3, axis(p3, p1)?) } else { (r1, axis(p1, p3)?) };
        return Ok(Some(Arc::new(Surface::Cone(ConicalSurface::new(axes, angle, r)?))));
    }
    Ok(None)
}

/// TryTorusSphere: from two more circles beside `circle`, iso lines in U when `along_u`.
fn torus_or_sphere(s: &HSurface, circle: &Circ, other: &Circ, (p1, p2): (f64, f64), range: (f64, f64), tol: f64, along_u: bool) -> Result<Option<HSurface>> {
    let r = circle.radius();
    let at = |p: f64| -> Result<Option<Circ>> { as_circle(iso_curve(s, along_u, p)?, range, tol) };
    let (c1, c2) = (at(p1 + (p2 - p1) / 3.)?, at(p1 + (p2 - p1) * 2. / 3.)?);
    let (Some(c1), Some(c2)) = (c1, c2) else { return Ok(None) };
    if (r - c1.radius()).abs() > tol || (r - c2.radius()).abs() > tol {
        return Ok(None);
    }
    let (q1, q2, q3) = (*circle.location(), *c1.location(), *c2.location());
    if q1.distance(&q2) < tol || q1.distance(&q3) < tol {
        let axes = Ax3::from_pnt_dir(q1, *other.axis().direction());
        return Ok(Some(Arc::new(Surface::Sphere(SphericalSurface::new(axes, r)?))));
    }
    let Some(major) = circle_through(&q1, &q2, &q3)? else { return Ok(None) };
    let centre = *major.location();
    let axis = Dir::from_xyz(q1.xyz().subtracted(centre.xyz()).crossed(q3.xyz().subtracted(centre.xyz())))?;
    Ok(Some(Arc::new(Surface::Torus(ToroidalSurface::new(Ax3::from_pnt_dir(centre, axis), major.radius(), r)?))))
}

/// TryCylinderByGaussField: one principal curvature is nothing, the other one is the same everywhere.
fn cylinder_by_curvature(s: &HSurface, (u1, u2): (f64, f64), (v1, v2): (f64, f64), toler: f64) -> Result<Option<HSurface>> {
    const NB: i32 = 7;
    let (du, dv) = ((u2 - u1) / f64::from(NB), (v2 - v1) / f64::from(NB));
    let tol = 1e3 * toler;
    let mut props = SLProps::new(s.clone(), 2, CONFUSION)?;
    let (mut radii, mut points) = (vec![], vec![]);
    let (mut sum_max, mut sum_min, mut sum_r, mut sum_dir, mut sign) = (0., 0., 0., XYZ::default(), 1.);
    let mut u = u1 + du / 2.;
    for _ in 0..NB {
        let mut v = v1 + dv / 2.;
        for _ in 0..NB {
            props.set_parameters(u, v)?;
            if !props.is_curvature_defined()? || props.is_umbilic()? {
                return Ok(None);
            }
            let c = props.curvatures()?;
            if c.gaussian.abs().sqrt() > toler {
                return Ok(None);
            }
            let (mut min, mut max, mut dir) = (c.min.abs(), c.max.abs(), c.dir_min);
            if min > max {
                sign = -1.;
                (min, max) = (max, min);
                dir = c.dir_max;
            }
            let r = 1. / max;
            let n = radii.len() as f64;
            radii.push(r);
            if n > 0. && ((max - sum_max / n).abs() > tol / (r * r) || (min - sum_min / n).abs() > tol) {
                return Ok(None);
            }
            sum_r += r;
            sum_dir = sum_dir.added(dir.xyz());
            sum_max += max;
            sum_min += min;
            points.push(props.value().xyz());
            v += dv;
        }
        u += du;
    }
    let n = radii.len() as f64;
    if (sum_min / n).abs() > toler {
        return Ok(None);
    }
    let r = sum_r / n;
    let sigma = (radii.iter().fold(0., |s, x| s + (x - r) * (x - r)) / n).sqrt();
    if 3. * sigma / n.sqrt() > tol {
        return Ok(None);
    }
    props.set_parameters(u1, v1)?;
    if !props.is_curvature_defined()? {
        return Ok(None);
    }
    let mut at = props.value();
    at.translate(&Vec3::from_xyz(props.normal()?.xyz().multiplied(sign * r)));
    let mut pos = Ax3::default();
    pos.set_axis(&Ax1::new(at, Dir::from_xyz(sum_dir.divided(n))?))?;
    let (mut better, mut radius) = (pos, r);
    if !cylinder_by_least_squares(&points, toler, &mut better, &mut radius) {
        (better, radius) = (pos, r);
    }
    Ok(Some(Arc::new(Surface::Cylinder(CylindricalSurface::new(better, radius)?))))
}

/// ComputeGap: the largest distance at the middles of 20 by 20 cells; ends when it is more than `tol`.
fn gap_between(s: &HSurface, (u1, u2): (f64, f64), (v1, v2): (f64, f64), new: &HSurface, tol: f64) -> Result<f64> {
    const NP: i32 = 21;
    let a = GeomAdaptorSurface::new(new)?;
    let on: Box<dyn Fn(&Pnt) -> Pnt> = match a.get_type() {
        SurfaceType::Plane => {
            let p = a.plane()?;
            Box::new(move |q| { let (s, t) = elslib::parameters_pln(&p, q); elslib::value_pln(s, t, &p) })
        }
        SurfaceType::Cylinder => {
            let p = a.cylinder()?;
            Box::new(move |q| { let (s, t) = elslib::parameters_cylinder(&p, q); elslib::value_cylinder(s, t, &p) })
        }
        SurfaceType::Cone => {
            let p = a.cone()?;
            Box::new(move |q| { let (s, t) = elslib::parameters_cone(&p, q); elslib::value_cone(s, t, &p) })
        }
        SurfaceType::Sphere => {
            let p = a.sphere()?;
            Box::new(move |q| { let (s, t) = elslib::parameters_sphere(&p, q); elslib::value_sphere(s, t, &p) })
        }
        SurfaceType::Torus => {
            let p = a.torus()?;
            Box::new(move |q| { let (s, t) = elslib::parameters_torus(&p, q); elslib::value_torus(s, t, &p) })
        }
        _ => return Ok(INFINITE),
    };
    let (du, dv) = ((u2 - u1) / f64::from(NP - 1), (v2 - v1) / f64::from(NP - 1));
    let mut gap = 0.;
    for j in 0..NP - 1 {
        let v = v1 + dv * f64::from(j) + dv / 2.;
        for i in 0..NP - 1 {
            let p = s.value(u1 + du * f64::from(i) + du / 2., v)?;
            let d = p.distance(&on(&p));
            if d > gap {
                gap = d;
            }
            if gap > tol {
                return Ok(gap);
            }
        }
    }
    Ok(gap)
}
