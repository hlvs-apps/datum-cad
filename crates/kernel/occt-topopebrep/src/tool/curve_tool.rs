// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_CurveTool.{hxx,cxx}`.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_approx::app_par_curves::MultiBSpCurve;
use occt_approx::bspl_compute_line::ParametrizationType;
use occt_bnd::brep_bnd_lib::uv_bounds;
use occt_brepadaptor::{BRepAdaptorSurface, CurveAdaptor};
use occt_gce::gce::{MakeCirc, MakeLin, MakeLin2d};
use occt_geom::geom2d::{
    BSplineCurve2d, Circle2d, Curve2d, Ellipse2d, GeomCurve2d, HCurve2d, Hyperbola2d, Line2d, Parabola2d,
};
use occt_bspl::epsilon;
use occt_geom::{BSplineCurve, Curve, CurveType, GeomAdaptorCurve, GeomSurface, HCurve, Surface, SurfaceType};
use occt_geomint::WLApprox;
use occt_gp::{elslib, precision, Ax2d, Dir2d, Pln, Pnt, Pnt2d, Trsf2d, Vec2d, Vec3};
use occt_intss::intpatch::line::LineTrans;
use occt_intss::intpatch::wline::WLine;
use occt_intss::intsurf::{LineOn2S, PntOn2S};
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Face, Shape};

use crate::error::{Error, Result};
use crate::tool::GeomTool;

/// Makes the curves of an intersection line.
#[derive(Clone, Copy, Debug, Default)]
pub struct CurveTool {
    geom_tool: GeomTool,
}

impl CurveTool {
    /// `TopOpeBRepTool_CurveTool(GT)`.
    pub fn new(gt: &GeomTool) -> Self {
        Self { geom_tool: *gt }
    }

    pub fn change_geom_tool(&mut self) -> &mut GeomTool {
        &mut self.geom_tool
    }

    pub fn get_geom_tool(&self) -> &GeomTool {
        &self.geom_tool
    }

    pub fn set_geom_tool(&mut self, gt: &GeomTool) {
        self.geom_tool = *gt;
    }
}

/// The knots and multiplicities of a B-spline of degree 1 through `n` points: the parameter of a point is its index.
fn knots_of_points(n: usize) -> (Vec<f64>, Vec<i32>) {
    let mults = (1..=n).map(|k| if k == 1 || k == n { 2 } else { 1 }).collect();
    ((1..=n).map(|k| k as f64).collect(), mults)
}

/// `MakeBSpline1fromPnt(P)`: the B-spline of degree 1 through the points.
pub fn make_bspline1_from_pnt(points: Vec<Pnt>) -> Result<HCurve> {
    let (knots, mults) = knots_of_points(points.len());
    Ok(Arc::new(Curve::BSpline(BSplineCurve::new(points, knots, mults, 1, false)?)))
}

/// `MakeBSpline1fromPnt2d(P)`.
pub fn make_bspline1_from_pnt2d(points: Vec<Pnt2d>) -> Result<HCurve2d> {
    let (knots, mults) = knots_of_points(points.len());
    Ok(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(points, knots, mults, 1, false)?)))
}

/// `MakePCurve(PC)`: the curve that a projection gave. `None` where the C++ gives a null handle.
pub fn make_pcurve(pc: &ProjectedCurve) -> Result<Option<HCurve2d>> {
    let c2d = match pc.get_type() {
        CurveType::Line => Curve2d::Line(Line2d::from_lin2d(&pc.line()?)),
        CurveType::Circle => Curve2d::Circle(Circle2d::from_circ2d(&pc.circle()?)),
        CurveType::Ellipse => Curve2d::Ellipse(Ellipse2d::from_elips2d(&pc.ellipse()?)),
        CurveType::Parabola => Curve2d::Parabola(Parabola2d::from_parab2d(&pc.parabola()?)),
        CurveType::Hyperbola => Curve2d::Hyperbola(Hyperbola2d::from_hypr2d(&pc.hyperbola()?)),
        CurveType::BSplineCurve => return Ok(pc.bspline()?),
        _ => return Err(Error::Failure("CurveTool::MakePCurve")),
    };
    Ok(Some(Arc::new(c2d)))
}

/// `CheckPCurve`: do 23 points of the curve lie in the box of the face, up to a hundredth of its size?
fn check_p_curve(a_pc: &HCurve2d, a_face: &Face) -> Result<bool> {
    const N_POINTS: i32 = 23;
    let (mut umin, mut umax, mut vmin, mut vmax) = uv_bounds(a_face)?;
    let tol_u = ((umax - umin) * 0.01).max(precision::confusion());
    let tol_v = ((vmax - vmin) * 0.01).max(precision::confusion());
    let (fp, lp) = (a_pc.first_parameter(), a_pc.last_parameter());
    let step = (lp - fp) / f64::from(N_POINTS + 1);

    let a_surf = bt::surface(a_face).0.ok_or(Error::NullObject("CheckPCurve"))?;
    let a_surf = match &*a_surf {
        Surface::RectangularTrimmed(t) => Arc::clone(t.basis_surface()),
        _ => a_surf,
    };
    let pnt = a_pc.d0((fp + lp) / 2.0)?;
    // Moves the box to the period in which the middle of the curve lies.
    let shift = |x: f64, min: &mut f64, max: &mut f64, period: f64| {
        let mut nshift = ((x - *min) / period) as i32;
        if x < *min + period * f64::from(nshift) {
            nshift -= 1;
        }
        *min += period * f64::from(nshift);
        *max += period * f64::from(nshift);
    };
    if a_surf.is_u_periodic() {
        shift(pnt.x(), &mut umin, &mut umax, a_surf.u_period()?);
    }
    if a_surf.is_v_periodic() {
        shift(pnt.y(), &mut vmin, &mut vmax, a_surf.v_period()?);
    }
    for i in 1..=N_POINTS {
        let pnt = a_pc.d0(fp + f64::from(i) * step)?;
        let (u, v) = (pnt.x(), pnt.y());
        if umin - u > tol_u || u - umax > tol_u || vmin - v > tol_v || v - vmax > tol_v {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `CheckApproxResults`: has the approximation two poles at least, and no knots on each other?
fn check_approx_results(amc: &MultiBSpCurve) -> bool {
    amc.nb_poles() >= 2
        && amc.nb_curves() >= 1
        && amc.knots().windows(2).all(|k| k[1] - k[0] > epsilon(k[0]))
}

/// `MakeCurve3DfromWLineApprox(Approx, CI)`: the first curve of the approximation.
fn make_curve3d_from_wline_approx(amc: &MultiBSpCurve) -> Result<BSplineCurve> {
    let poles = amc.curve.curve3(1).into_iter().map(|p| Pnt::new(p[0], p[1], p[2])).collect();
    Ok(BSplineCurve::new(poles, amc.knots().to_vec(), amc.multiplicities().to_vec(), amc.degree(), false)?)
}

/// `MakeCurve2DfromWLineApproxAndPlane(Approx, Pl)`: the first curve of the approximation on a plane.
fn make_curve2d_from_wline_approx_and_plane(amc: &MultiBSpCurve, pl: &Pln) -> Result<BSplineCurve2d> {
    let on_plane = |p: [f64; 3]| {
        let (u, v) = elslib::parameters_pln(pl, &Pnt::new(p[0], p[1], p[2]));
        Pnt2d::new(u, v)
    };
    let poles = amc.curve.curve3(1).into_iter().map(on_plane).collect();
    Ok(BSplineCurve2d::new(poles, amc.knots().to_vec(), amc.multiplicities().to_vec(), amc.degree(), false)?)
}

/// `MakeCurve2DfromWLineApprox(Approx, CI)`: the curve with this index.
fn make_curve2d_from_wline_approx(amc: &MultiBSpCurve, ci: i32) -> Result<BSplineCurve2d> {
    let poles = amc.curve.curve2(ci).into_iter().map(|p| Pnt2d::new(p[0], p[1])).collect();
    Ok(BSplineCurve2d::new(poles, amc.knots().to_vec(), amc.multiplicities().to_vec(), amc.degree(), false)?)
}

/// The points of the lines on both faces: `BRepApprox_ApproxLine(C3D, PC1, PC2)`.
struct Points {
    p3d: Vec<Pnt>,
    p1: Option<Vec<Pnt2d>>,
    p2: Option<Vec<Pnt2d>>,
}

impl Points {
    /// The points without those that lie on the one before them or on the line to the one after them; the first and
    /// the last stay.
    fn thinned(&self, tol3d: f64, tol2d: f64) -> Result<Self> {
        let nbpol = self.p3d.len();
        let mut is_valid = vec![true; nbpol];
        let tol = (100.0 * tol3d * tol3d).max(1.0e-10);
        let tl2d = tol * (tol2d * tol2d) / (tol3d * tol3d);
        let (def, def2d) = (tol, tol2d);
        let square = |p: &Option<Vec<Pnt2d>>, i: usize, j: usize| {
            p.as_ref().map_or(0.0, |p| p[i].square_distance(&p[j]))
        };
        let from_line = |p: &Option<Vec<Pnt2d>>, last: usize, ip: usize| -> Result<f64> {
            let Some(p) = p else {
                return Ok(0.0);
            };
            Ok(MakeLin2d::pnt_pnt(&p[last], &p[ip + 1])?.square_distance(&p[ip]))
        };
        let mut left = vec![0];
        for ip in 1..nbpol {
            if !is_valid[ip] {
                continue;
            }
            let last = left[left.len() - 1];
            let d = self.p3d[last].square_distance(&self.p3d[ip]);
            if d <= tol && square(&self.p1, last, ip) <= tl2d && square(&self.p2, last, ip) <= tl2d {
                continue;
            }
            if ip + 1 < nbpol && self.p3d[last].distance(&self.p3d[ip + 1]) < 10.0 * tol {
                match MakeLin::pnt_pnt(&self.p3d[last], &self.p3d[ip + 1]) {
                    Ok(l) => {
                        let d = l.square_distance(&self.p3d[ip]);
                        let d1 = from_line(&self.p1, last, ip)?;
                        let d2 = from_line(&self.p2, last, ip)?;
                        if d <= def && d1 <= def2d && d2 <= def2d {
                            continue;
                        }
                    }
                    Err(_) => is_valid[ip + 1] = false,
                }
            }
            left.push(ip);
        }
        if left.len() < 2 {
            left.push(nbpol - 1);
        } else if let Some(last) = left.last_mut() {
            *last = nbpol - 1;
        }
        let of = |p: &Vec<Pnt2d>| left.iter().map(|&i| p[i]).collect();
        Ok(Self {
            p3d: left.iter().map(|&i| self.p3d[i]).collect(),
            p1: self.p1.as_ref().map(of),
            p2: self.p2.as_ref().map(of),
        })
    }

    /// Does the line double back, or bend from one point to the next more than a line of an intersection should?
    fn is_bad(&self) -> Result<bool> {
        let p = &self.p3d;
        let npol = p.len();
        let mut par = vec![0.0; npol];
        for ip in 1..npol {
            let dist = p[ip - 1].distance(&p[ip]);
            if dist < precision::confusion() {
                return Ok(true);
            }
            par[ip] = par[ip - 1] + dist;
        }
        let circle_curvature = |ip: usize| -> Result<f64> {
            let v1 = Vec3::from_points(&p[ip - 1], &p[ip]);
            let v2 = Vec3::from_points(&p[ip], &p[ip + 1]);
            if v1.is_parallel(&v2, 1.0e-4)? {
                return Ok(0.0);
            }
            Ok(1.0 / MakeCirc::pnt_pnt_pnt(&p[ip - 1], &p[ip], &p[ip + 1])?.radius())
        };
        let mut curvature = vec![0.0; npol];
        if npol >= 3 {
            curvature[0] = circle_curvature(1)?;
            curvature[npol - 1] = if npol > 3 { circle_curvature(npol - 2)? } else { curvature[0] };
        }
        let slope = |ip: usize| {
            let dt = par[ip + 1] - par[ip];
            [(p[ip + 1].x() - p[ip].x()) / dt, (p[ip + 1].y() - p[ip].y()) / dt, (p[ip + 1].z() - p[ip].z()) / dt]
        };
        let mut before = slope(0);
        for ip in 1..npol - 1 {
            let after = slope(ip);
            let d2t = 2.0 / (par[ip + 1] - par[ip - 1]);
            let [x, y, z] = std::array::from_fn(|k| d2t * (after[k] - before[k]));
            curvature[ip] = f64::sqrt(x * x + y * y + z * z);
            before = after;
        }
        // The limit is from experience. The C++ compares each change of the curvature with the first one.
        const CRIT: f64 = 1000.0;
        let change = |ip: usize| (curvature[ip + 1] - curvature[ip]) / (par[ip + 1] - par[ip]);
        let first = change(0);
        let mut ksi = 0.0;
        for ip in 1..npol - 1 {
            ksi += (change(ip) - first).abs();
            if ksi > CRIT {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// The points as a walking line.
    fn wline(&self) -> WLine {
        let mut line = LineOn2S::new();
        for (i, p) in self.p3d.iter().enumerate() {
            let on = |p: &Option<Vec<Pnt2d>>| p.as_ref().map_or(Pnt2d::default(), |p| p[i]);
            let (p1, p2) = (on(&self.p1), on(&self.p2));
            let mut q = PntOn2S::new();
            q.set_value(p, p1.x(), p1.y(), p2.x(), p2.y());
            line.add(&q);
        }
        WLine::new(line, false, LineTrans::Undecided)
    }
}

/// `GeomLib_CheckBSplineCurve(C, Tolerance, AngularTolerance)` with `FixTangent`, and `GeomLib_Check2dBSplineCurve`:
/// where the curve starts or ends by going back, the poles there are put on the chord to the first pole that lies in
/// front. `cross`: the length of the cross product of two unit vectors, squared in space, and its limit.
fn fix_tangents<const N: usize>(p: &mut [[f64; N]], tolerance: f64, cross: impl Fn(&[f64; N], &[f64; N]) -> bool) {
    let n = p.len();
    if n < 4 {
        return;
    }
    let vector = |a: &[f64; N], b: &[f64; N]| -> [f64; N] { std::array::from_fn(|k| b[k] - a[k]) };
    let dot = |a: &[f64; N], b: &[f64; N]| (1..N).fold(a[0] * b[0], |s, k| s + a[k] * b[k]);
    // The pole that lies in front, seen from the end where `at` counts from.
    let in_front = |p: &[[f64; N]], at: &dyn Fn(usize) -> usize| -> Option<usize> {
        let tangent = vector(&p[at(0)], &p[at(1)]);
        let tangent_magnitude = dot(&tangent, &tangent).sqrt();
        for ii in 2..n {
            let a_vector = vector(&p[at(0)], &p[at(ii)]);
            let vector_magnitude = dot(&a_vector, &a_vector).sqrt();
            if tangent_magnitude > tolerance && vector_magnitude > tolerance {
                let unit = |v: &[f64; N], m: f64| -> [f64; N] { std::array::from_fn(|k| v[k] / m) };
                if cross(&unit(&tangent, tangent_magnitude), &unit(&a_vector, vector_magnitude)) {
                    return None;
                }
                if dot(&tangent, &a_vector) < 0.0 {
                    return Some(ii);
                }
            }
        }
        None
    };
    let from_start = |i: usize| i;
    let from_end = |i: usize| n - 1 - i;
    let ends: [&dyn Fn(usize) -> usize; 2] = [&from_start, &from_end];
    let second = ends.map(|at| in_front(p, at));
    for (at, ind) in ends.into_iter().zip(second) {
        let Some(ind) = ind else {
            continue;
        };
        let (p1, p2) = (p[at(0)], p[at(ind)]);
        for i in 1..ind {
            let t = i as f64 / ind as f64;
            p[at(i)] = std::array::from_fn(|k| (1.0 - t) * p1[k] + t * p2[k]);
        }
    }
}

const TOL_CHECK: f64 = 1.0e-7;
const TOL_ANG_CHECK: f64 = 1.0e-6;

fn check_curve(c: &mut BSplineCurve) -> Result<()> {
    let mut poles: Vec<[f64; 3]> = c.poles().iter().map(|p| [p.x(), p.y(), p.z()]).collect();
    let old = poles.clone();
    fix_tangents(&mut poles, TOL_CHECK, |a, b| {
        let [x, y, z] = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        x * x + y * y + z * z > TOL_ANG_CHECK * TOL_ANG_CHECK
    });
    for (i, p) in poles.iter().enumerate().filter(|(i, p)| old[*i] != **p) {
        c.set_pole(i as i32 + 1, Pnt::new(p[0], p[1], p[2]))?;
    }
    Ok(())
}

fn check_curve2d(c: &mut BSplineCurve2d) -> Result<()> {
    let mut poles: Vec<[f64; 2]> = c.poles().iter().map(|p| [p.x(), p.y()]).collect();
    let old = poles.clone();
    fix_tangents(&mut poles, TOL_CHECK, |a, b| (a[0] * b[1] - a[1] * b[0]).abs() > TOL_ANG_CHECK);
    for (i, p) in poles.iter().enumerate().filter(|(i, p)| old[*i] != **p) {
        c.set_pole(i as i32 + 1, Pnt2d::new(p[0], p[1]))?;
    }
    Ok(())
}

impl CurveTool {
    /// `MakeCurves(parmin, parmax, C3D, PC1, PC2, S1, S2, C3Dnew, PC1new, PC2new, TolReached3d, TolReached2d)`:
    /// approximates the curves of degree 1 of an intersection line, from one pole to another. False when that fails or
    /// a new curve leaves its face.
    ///
    /// Of more than a hundred poles some are taken out, and the shorter curves take the place of the given ones, for the
    /// next edge of the line. What is approximated then are the points of the old curves, up to the number of poles of
    /// the shorter ones, as in the C++.
    pub fn make_curves(
        &self,
        parmin: f64,
        parmax: f64,
        c3d: &mut HCurve,
        pc1: &mut Option<HCurve2d>,
        pc2: &mut Option<HCurve2d>,
        s1: &Shape,
        s2: &Shape,
        c3dnew: &mut Option<HCurve>,
        pc1new: &mut Option<HCurve2d>,
        pc2new: &mut Option<HCurve2d>,
        tol_reached3d: &mut f64,
        tol_reached2d: &mut f64,
    ) -> Result<bool> {
        const NULL_CURVE: Error = Error::NullObject("TopOpeBRepTool_CurveTool::MakeCurves");
        if !self.geom_tool.comp_c3d() {
            return Ok(false);
        }
        let (comp_pc1, comp_pc2) = (self.geom_tool.comp_pc1(), self.geom_tool.comp_pc2());
        let (mut tol3d, mut tol2d) = self.geom_tool.get_tolerances();
        let mut nb_pnt_max = self.geom_tool.nb_pnt_max();
        let iparmin = parmin as i32;
        let mut iparmax = parmax as i32;

        let Curve::BSpline(hc3d) = &**c3d else {
            return Err(NULL_CURVE);
        };
        let poles_of = |pc: &Option<HCurve2d>| match pc.as_deref() {
            Some(Curve2d::BSpline(c)) => Some(c.poles().to_vec()),
            _ => None,
        };
        let points = Points { p3d: hc3d.poles().to_vec(), p1: poles_of(&*pc1), p2: poles_of(&*pc2) };
        let npol = points.p3d.len();
        let short = |p: &Option<Vec<Pnt2d>>| p.as_ref().is_some_and(|p| p.len() < npol);
        if (comp_pc1 && points.p1.is_none()) || (comp_pc2 && points.p2.is_none()) {
            return Err(NULL_CURVE);
        }
        if npol < 2 || short(&points.p1) || short(&points.p2) {
            return Err(Error::OutOfRange("TopOpeBRepTool_CurveTool::MakeCurves"));
        }
        if npol > 100 {
            let used = Points {
                p3d: points.p3d.clone(),
                p1: points.p1.clone().filter(|_| comp_pc1),
                p2: points.p2.clone().filter(|_| comp_pc2),
            };
            let left = used.thinned(tol3d, tol2d)?;
            let nb_pol = left.p3d.len();
            if nb_pol < npol {
                *c3d = make_bspline1_from_pnt(left.p3d)?;
                for (pc, p) in [(&mut *pc1, left.p1), (&mut *pc2, left.p2)] {
                    if let Some(p) = p {
                        *pc = Some(make_bspline1_from_pnt2d(p)?);
                    }
                }
                iparmax = nb_pol as i32;
            }
        }

        let (deg_min, mut deg_max) = (4, 8);
        let mut parametrization = ParametrizationType::ChordLength;
        if points.is_bad()? {
            let tt = (10.0 * tol3d).min(precision::approximation());
            tol2d = tt * tol2d / tol3d;
            tol3d = tt;
            nb_pnt_max = 40;
            deg_max = 4;
            parametrization = ParametrizationType::Centripetal;
        }

        let (f1, f2) = (topods::face(s1)?, topods::face(s2)?);
        let bas1 = BRepAdaptorSurface::new(&f1, true)?;
        let bas2 = BRepAdaptorSurface::new(&f2, true)?;
        let plane1 = comp_pc1 && bas1.get_type() == SurfaceType::Plane;
        let plane2 = !plane1 && comp_pc2 && bas2.get_type() == SurfaceType::Plane;
        let mut approx = WLApprox::new();
        approx.set_parameters(tol3d, tol2d, deg_min, deg_max, 0, nb_pnt_max, true, parametrization);
        approx.perform(
            &bas1.to_surface(),
            &bas2.to_surface(),
            &points.wline(),
            true,
            comp_pc1 && !plane1,
            comp_pc2 && !plane2,
            iparmin,
            iparmax,
        )?;

        let null = |c3dnew: &mut Option<HCurve>, pc1new: &mut Option<HCurve2d>, pc2new: &mut Option<HCurve2d>| {
            *c3dnew = None;
            if comp_pc1 {
                *pc1new = None;
            }
            if comp_pc2 {
                *pc2new = None;
            }
        };
        if !approx.is_done() || !check_approx_results(approx.value(1)) {
            null(c3dnew, pc1new, pc2new);
            return Ok(false);
        }
        let amc = approx.value(1);
        let mut c = make_curve3d_from_wline_approx(amc)?;
        let mut c1 = match (comp_pc1, plane1) {
            (false, _) => None,
            (true, true) => Some(make_curve2d_from_wline_approx_and_plane(amc, &bas1.plane()?)?),
            (true, false) => Some(make_curve2d_from_wline_approx(amc, 2)?),
        };
        let mut c2 = match (comp_pc2, plane2) {
            (false, _) => None,
            (true, true) => Some(make_curve2d_from_wline_approx_and_plane(amc, &bas2.plane()?)?),
            (true, false) => Some(make_curve2d_from_wline_approx(amc, if comp_pc1 && !plane1 { 3 } else { 2 })?),
        };
        for (c, f) in [(&c1, &f1), (&c2, &f2)] {
            if let Some(c) = c {
                if !check_p_curve(&Arc::new(Curve2d::BSpline(c.clone())), f)? {
                    null(c3dnew, pc1new, pc2new);
                    return Ok(false);
                }
            }
        }
        *tol_reached3d = approx.tol_reached3d();
        *tol_reached2d = approx.tol_reached2d();
        check_curve(&mut c)?;
        for c in [&mut c1, &mut c2].into_iter().flatten() {
            check_curve2d(c)?;
        }
        *c3dnew = Some(Arc::new(Curve::BSpline(c)));
        if comp_pc1 {
            *pc1new = c1.map(|c| Arc::new(Curve2d::BSpline(c)));
        }
        if comp_pc2 {
            *pc2new = c2.map(|c| Arc::new(Curve2d::BSpline(c)));
        }
        Ok(true)
    }

    /// `MakePCurveOnFace(S, C3D, TolReached2d, first = 0.0, last = 0.0)`: projects the curve, or its part between
    /// `first` and `last` when `first` is the smaller one, on the face, and moves the result to where the face lies.
    pub fn make_pcurve_on_face(
        s: &Shape,
        c3d: &HCurve,
        tol_reached2d: &mut f64,
        first: f64,
        last: f64,
    ) -> Result<Option<HCurve2d>> {
        let f = topods::face(s)?;
        let bas = BRepAdaptorSurface::new(&f, false)?;
        let gac = if first < last {
            GeomAdaptorCurve::with_bounds(c3d, first, last)?
        } else {
            GeomAdaptorCurve::new(c3d)?
        };
        let projcurv =
            ProjectedCurve::with_default_tolerance(&bas.to_surface(), &CurveAdaptor::Geom(gac.clone()))?;
        let mut c2d = make_pcurve(&projcurv)?.ok_or(Error::NullObject("MakePCurveOnFace"))?;
        *tol_reached2d = projcurv.get_tolerance();
        let (umin, umax, vmin, vmax) = uv_bounds(&f)?;
        let t = (gac.first_parameter() + gac.last_parameter()) * 0.5;
        let mut p2 = c2d.d0(t)?;

        if bas.get_type() == SurfaceType::Sphere {
            let mincond = p2.y() < bas.first_v_parameter();
            let maxcond = p2.y() > bas.last_v_parameter();
            if mincond || maxcond {
                // Beyond a pole: mirrored at the pole, and half a turn on.
                let pct = Arc::make_mut(&mut c2d);
                let po = Pnt2d::new(0.0, if maxcond { PI / 2.0 } else { -PI / 2.0 });
                let mut a_trsf = Trsf2d::new();
                a_trsf.set_mirror_ax2d(&Ax2d::new(po, Dir2d::DX));
                pct.transform(&a_trsf)?;
                let mut vec = Vec2d::new(PI, 0.0);
                if p2.x() - bas.first_u_parameter() - PI > -1.0e-7 {
                    vec.reverse();
                }
                pct.translate(&vec)?;
                p2 = c2d.d0(t)?;
            }
        }

        // One period towards the face.
        let shift = |x: f64, min: f64, max: f64, period: f64| {
            if min - x > 1.0e-7 {
                period
            } else if x - max > 1.0e-7 {
                -period
            } else {
                0.0
            }
        };
        let du = if bas.is_u_periodic() { shift(p2.x(), umin, umax, bas.u_period()?) } else { 0.0 };
        let dv = if bas.is_v_periodic() { shift(p2.y(), vmin, vmax, bas.v_period()?) } else { 0.0 };
        if du != 0.0 || dv != 0.0 {
            Arc::make_mut(&mut c2d).translate(&Vec2d::new(du, dv))?;
        }
        Ok(Some(c2d))
    }
}
