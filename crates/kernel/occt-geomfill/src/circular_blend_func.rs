// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_CircularBlendFunc.{hxx,cxx}`: the arcs of a circle round a path, between two curves.

use std::f64::consts::PI;

use occt_brepadaptor::CurveAdaptor;
use occt_brepbuilder2::gcpnts::QuasiUniformDeflection;
use occt_convert::ParameterisationType;
use occt_geom::Shape;
use occt_gp::{precision, Pnt, Pnt2d, Vec2d, Vec3, XYZ};

use crate::error::{Error, Result};
use crate::geom_fill_circle as circle;
use crate::sweep_approx::ApproxSweepFunction;

const TOL_ANG: f64 = 1.0e-6;

/// GeomFillNextShape
fn next_shape(s: Shape) -> Shape {
    match s {
        Shape::C0 => Shape::C1,
        Shape::C1 => Shape::C2,
        Shape::C2 => Shape::C3,
        _ => Shape::CN,
    }
}

/// GeomFillFusInt: two rising lists of parameters in one; nearly equal values become their mean.
fn fus_int(i1: &[f64], i2: &[f64]) -> Vec<f64> {
    let epspar = precision::p_confusion() * 0.99;
    let (mut a, mut b) = (0, 0);
    let mut seq = Vec::with_capacity(i1.len() + i2.len());
    while a < i1.len() && b < i2.len() {
        occt_parallel::tick();
        let (v1, v2) = (i1[a], i2[b]);
        if (v1 - v2).abs() <= epspar {
            seq.push((v1 + v2) / 2.);
            a += 1;
            b += 1;
        } else if v1 < v2 {
            seq.push(v1);
            a += 1;
        } else {
            seq.push(v2);
            b += 1;
        }
    }
    seq.extend_from_slice(&i2[b..]);
    seq.extend_from_slice(&i1[a..]);
    seq
}

/// `gp_Vec::SetLinearForm(a, v1, v2)`
fn linear1(a: f64, v1: &Vec3, v2: &Vec3) -> Vec3 {
    let mut r = Vec3::default();
    r.set_linear_form_a1_v2(a, v1, v2);
    r
}

/// `gp_Vec::SetLinearForm(a1, v1, a2, v2, v3)`
fn linear2(a1: f64, v1: &Vec3, a2: f64, v2: &Vec3, v3: &Vec3) -> Vec3 {
    let mut r = Vec3::default();
    r.set_linear_form_a2_v3(a1, v1, a2, v2, v3);
    r
}

/// Half of `radius * n1 + radius * n2 + p1 + p2`: the middle of the two centres.
fn middle(radius: f64, n1: XYZ, n2: XYZ, p1: XYZ, p2: XYZ) -> XYZ {
    let mut r = XYZ::default();
    r.set_linear_form_a3_xyz4(radius, n1, radius, n2, 1., p1, p2);
    r.multiplied(0.5)
}

/// The derivatives of a vector `v` divided by its length: `v` becomes a unit vector.
fn normalize_d1(v: &mut Vec3, dv: &mut Vec3) {
    let inv = 1. / v.magnitude();
    v.multiply(inv);
    *dv = linear1(-dv.dot(v), v, dv);
    dv.multiply(inv);
}

/// As `normalize_d1`, with the second derivative.
fn normalize_d2(v: &mut Vec3, dv: &mut Vec3, d2v: &mut Vec3) {
    let inv = 1. / v.magnitude();
    v.multiply(inv);
    let sc = dv.dot(v);
    *d2v = linear2(3. * sc * sc * inv - d2v.dot(v) - inv * dv.square_magnitude(), v, -2. * sc * inv, dv, d2v);
    *dv = linear1(-sc, v, dv);
    d2v.multiply(inv);
    dv.multiply(inv);
}

/// `GeomFill_CircularBlendFunc`.
pub struct CircularBlendFunc {
    path: CurveAdaptor,
    curve1: CurveAdaptor,
    curve2: CurveAdaptor,
    t_path: CurveAdaptor,
    t_curve1: CurveAdaptor,
    t_curve2: CurveAdaptor,
    bary: XYZ,
    radius: f64,
    max_ang: f64,
    min_ang: f64,
    nb_poles: i32,
    nb_knots: i32,
    degree: i32,
    t_conv: ParameterisationType,
}

impl CircularBlendFunc {
    pub fn new(path: &CurveAdaptor, curve1: &CurveAdaptor, curve2: &CurveAdaptor, radius: f64, polynomial: bool) -> Result<Self> {
        let mut f = CircularBlendFunc {
            path: path.clone(),
            curve1: curve1.clone(),
            curve2: curve2.clone(),
            t_path: path.clone(),
            t_curve1: curve1.clone(),
            t_curve2: curve2.clone(),
            bary: XYZ::default(),
            radius,
            max_ang: precision::REAL_FIRST,
            min_ang: precision::REAL_LAST,
            nb_poles: 0,
            nb_knots: 0,
            degree: 0,
            t_conv: ParameterisationType::TgtThetaOver2,
        };
        f.discret()?;
        f.t_conv = if polynomial {
            ParameterisationType::Polynomial
        } else if f.max_ang > 0.65 * PI {
            ParameterisationType::QuasiAngular
        } else {
            ParameterisationType::TgtThetaOver2
        };
        // No angle was a number, or the two curves are one: an arc without length has a single pole.
        if f.max_ang < 0. || (f.max_ang == 0. && !polynomial) {
            return Err(Error::Construction("GeomFill_CircularBlendFunc: the arcs have no length"));
        }
        (f.nb_poles, f.nb_knots, f.degree) = circle::get_shape(f.max_ang, &mut f.t_conv);
        // A radius that no circle can have is an error here: get_tolerance() has no way to tell it.
        circle::get_tolerance(f.t_conv, f.min_ang, f.radius, 0., 0.)?;
        Ok(f)
    }

    /// The angles of the arcs and the middle of the surface, from points on the path.
    fn discret(&mut self) -> Result<()> {
        let first = self.path.first_parameter();
        let last = self.path.last_parameter();
        let length = |c: &CurveAdaptor| -> Result<f64> {
            let (p1, p2, p3) = (c.value(first)?, c.value((first + last) / 2.)?, c.value(last)?);
            Ok(p1.distance(&p2) + p2.distance(&p3))
        };
        let (l1, l2) = (length(&self.curve1)?, length(&self.curve2)?);
        let (l, c) = if l1 > l2 { (l1, &self.curve1) } else { (l2, &self.curve2) };
        let samp = QuasiUniformDeflection::new_all(c, 1.0e-2 * l, Shape::C1)?;
        let (parameters, percent) = if samp.is_done() {
            let n = samp.nb_points()?;
            let t = (1..=n).map(|i| samp.parameter(i)).collect::<std::result::Result<Vec<f64>, _>>()?;
            (t, 1. / (2 * n) as f64)
        } else {
            let delta = (last - first) / 20.;
            let mut t = first;
            let mut all = Vec::with_capacity(21);
            for _ in 0..=20 {
                all.push(t);
                t += delta;
            }
            (all, 1. / 42.)
        };
        let mut bary = XYZ::default();
        for t in parameters {
            let (p1, p2, center) = (self.curve1.d0(t)?, self.curve2.d0(t)?, self.path.d0(t)?);
            let mut ns1 = Vec3::from_points(&p1, &center);
            let mut ns2 = Vec3::from_points(&p2, &center);
            ns1.normalize()?;
            ns2.normalize()?;
            let mut cosa = ns1.dot(&ns2);
            if cosa > 1. {
                cosa = 1.;
            }
            let angle = cosa.acos().abs();
            if angle > self.max_ang {
                self.max_ang = angle;
            }
            if angle < self.min_ang {
                self.min_ang = angle;
            }
            bary += p1.xyz().added(p2.xyz());
        }
        self.bary = bary.multiplied(percent);
        Ok(())
    }

    fn all_intervals(&self, s: Shape) -> Result<Vec<f64>> {
        let center = self.path.intervals(next_shape(s))?;
        let cbs = fus_int(&self.curve1.intervals(s)?, &self.curve2.intervals(s)?);
        Ok(fus_int(&center, &cbs))
    }
}

impl ApproxSweepFunction for CircularBlendFunc {
    fn d0(&mut self, param: f64, _: f64, _: f64, poles: &mut [Pnt], _: &mut [Pnt2d], weights: &mut [f64]) -> Result<bool> {
        let center = self.t_path.d0(param)?;
        let p1 = self.t_curve1.d0(param)?;
        let p2 = self.t_curve2.d0(param)?;
        let mut ns1 = Vec3::from_points(&p1, &center);
        let mut ns2 = Vec3::from_points(&p2, &center);
        let mut nplan = if ns1.is_parallel(&ns2, TOL_ANG)? { self.t_path.d1(param)?.d1 } else { ns1.crossed(&ns2) };
        ns1.normalize()?;
        ns2.normalize()?;
        nplan.normalize()?;
        let center = Pnt::from_xyz(middle(self.radius, ns1.xyz(), ns2.xyz(), p1.xyz(), p2.xyz()));
        circle::get_circle(self.t_conv, &ns1, &ns2, &nplan, &p1, &p2, self.radius, &center, poles, weights)?;
        Ok(true)
    }

    fn d1(
        &mut self,
        param: f64,
        _: f64,
        _: f64,
        poles: &mut [Pnt],
        dpoles: &mut [Vec3],
        _: &mut [Pnt2d],
        _: &mut [Vec2d],
        weights: &mut [f64],
        dweights: &mut [f64],
    ) -> Result<bool> {
        let path = self.t_path.d1(param)?;
        let c1 = self.t_curve1.d1(param)?;
        let c2 = self.t_curve2.d1(param)?;
        let (p1, p2) = (c1.p, c2.p);
        let mut ns1 = Vec3::from_points(&p1, &path.p);
        let mut ns2 = Vec3::from_points(&p2, &path.p);
        let mut dns1 = path.d1.subtracted(&c1.d1);
        let mut dns2 = path.d1.subtracted(&c2.d1);
        let (mut nplan, mut dnplan);
        if ns1.is_parallel(&ns2, TOL_ANG)? {
            let d = self.t_path.d2(param)?;
            (nplan, dnplan) = (d.d1, d.d2);
        } else {
            nplan = ns1.crossed(&ns2);
            dnplan = dns1.crossed(&ns2).added(&ns1.crossed(&dns2));
        }
        normalize_d1(&mut ns1, &mut dns1);
        normalize_d1(&mut ns2, &mut dns2);
        let center = Pnt::from_xyz(middle(self.radius, ns1.xyz(), ns2.xyz(), p1.xyz(), p2.xyz()));
        let d_center = Vec3::from_xyz(middle(self.radius, dns1.xyz(), dns2.xyz(), c1.d1.xyz(), c2.d1.xyz()));
        normalize_d1(&mut nplan, &mut dnplan);
        circle::get_circle_d1(
            self.t_conv,
            &ns1,
            &ns2,
            &dns1,
            &dns2,
            &nplan,
            &dnplan,
            &p1,
            &p2,
            &c1.d1,
            &c2.d1,
            self.radius,
            0.,
            &center,
            &d_center,
            poles,
            dpoles,
            weights,
            dweights,
        )?;
        Ok(true)
    }

    fn d2(
        &mut self,
        param: f64,
        _: f64,
        _: f64,
        poles: &mut [Pnt],
        dpoles: &mut [Vec3],
        d2poles: &mut [Vec3],
        _: &mut [Pnt2d],
        _: &mut [Vec2d],
        _: &mut [Vec2d],
        weights: &mut [f64],
        dweights: &mut [f64],
        d2weights: &mut [f64],
    ) -> Result<bool> {
        let path = self.t_path.d2(param)?;
        let c1 = self.t_curve1.d2(param)?;
        let c2 = self.t_curve2.d2(param)?;
        let (p1, p2) = (c1.p, c2.p);
        let mut ns1 = Vec3::from_points(&p1, &path.p);
        let mut dns1 = path.d1.subtracted(&c1.d1);
        let mut d2ns1 = path.d2.subtracted(&c1.d2);
        let mut ns2 = Vec3::from_points(&p2, &path.p);
        let mut dns2 = path.d1.subtracted(&c2.d1);
        let mut d2ns2 = path.d2.subtracted(&c2.d2);
        let (mut nplan, mut dnplan, mut d2nplan);
        if ns1.is_parallel(&ns2, TOL_ANG)? {
            let d = self.t_path.d3(param)?;
            (nplan, dnplan, d2nplan) = (d.d1, d.d2, d.d3);
        } else {
            nplan = ns1.crossed(&ns2);
            dnplan = dns1.crossed(&ns2).added(&ns1.crossed(&dns2));
            d2nplan = linear2(1., &d2ns1.crossed(&ns2), 2., &dns1.crossed(&dns2), &ns1.crossed(&d2ns2));
        }
        normalize_d2(&mut ns1, &mut dns1, &mut d2ns1);
        normalize_d2(&mut ns2, &mut dns2, &mut d2ns2);
        let center = Pnt::from_xyz(middle(self.radius, ns1.xyz(), ns2.xyz(), p1.xyz(), p2.xyz()));
        let d_center = Vec3::from_xyz(middle(self.radius, dns1.xyz(), dns2.xyz(), c1.d1.xyz(), c2.d1.xyz()));
        let d2_center = Vec3::from_xyz(middle(self.radius, d2ns1.xyz(), d2ns2.xyz(), c1.d2.xyz(), c2.d2.xyz()));
        normalize_d2(&mut nplan, &mut dnplan, &mut d2nplan);
        circle::get_circle_d2(
            self.t_conv,
            &ns1,
            &ns2,
            &dns1,
            &dns2,
            &d2ns1,
            &d2ns2,
            &nplan,
            &dnplan,
            &d2nplan,
            &p1,
            &p2,
            &c1.d1,
            &c2.d1,
            &c1.d2,
            &c2.d2,
            self.radius,
            0.,
            0.,
            &center,
            &d_center,
            &d2_center,
            poles,
            dpoles,
            d2poles,
            weights,
            dweights,
            d2weights,
        )?;
        Ok(true)
    }

    fn nb_2d_curves(&self) -> i32 {
        0
    }
    fn section_shape(&self) -> (usize, usize, i32) {
        (self.nb_poles as usize, self.nb_knots as usize, self.degree)
    }
    fn knots(&self, tknots: &mut [f64]) {
        circle::knots(self.t_conv, tknots);
    }
    fn mults(&self, tmults: &mut [i32]) {
        circle::mults(self.t_conv, tmults);
    }
    fn is_rational(&self) -> bool {
        self.t_conv != ParameterisationType::Polynomial
    }
    fn nb_intervals(&self, s: Shape) -> Result<i32> {
        Ok(self.all_intervals(s)?.len() as i32 - 1)
    }
    fn intervals(&self, t: &mut [f64], s: Shape) -> Result<()> {
        for (to, from) in t.iter_mut().zip(self.all_intervals(s)?) {
            *to = from;
        }
        Ok(())
    }
    fn set_interval(&mut self, first: f64, last: f64) -> Result<()> {
        let eps = precision::p_confusion();
        self.t_path = self.path.trim(first, last, eps)?;
        self.t_curve1 = self.curve1.trim(first, last, eps)?;
        self.t_curve2 = self.curve2.trim(first, last, eps)?;
        Ok(())
    }
    fn get_tolerance(&self, bound_tol: f64, surf_tol: f64, angle_tol: f64, tol3d: &mut [f64]) {
        let tol = circle::get_tolerance(self.t_conv, self.min_ang, self.radius, angle_tol, surf_tol).unwrap_or(surf_tol);
        let up = tol3d.len() - 1;
        tol3d.fill(surf_tol);
        tol3d[1] = tol.min(surf_tol);
        tol3d[up - 1] = tol3d[1];
        tol3d[0] = tol.min(bound_tol);
        tol3d[up] = tol3d[0];
    }
    fn set_tolerance(&mut self, _: f64, _: f64) {}
    fn barycentre_of_surf(&mut self) -> Result<Pnt> {
        Ok(Pnt::from_xyz(self.bary))
    }
    fn maximal_section(&self) -> Result<f64> {
        Ok(self.max_ang * self.radius)
    }
    fn get_minimal_weight(&self, weights: &mut [f64]) -> Result<()> {
        circle::get_minimal_weights(self.t_conv, self.min_ang, self.max_ang, weights)
    }
}
