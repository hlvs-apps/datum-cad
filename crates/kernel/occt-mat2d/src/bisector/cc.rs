// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bisector_BisecCC: the bisector of two curves. The first curve is the guide: a parameter `u` on it has the point
//! `F(u,v) = P1(u) - 1/2 * |P2(v)P1(u)|^2 / (N(u).P2(v)P1(u)) * N(u)`, where `v` is the zero of
//! `H(u,v) = (Tu.P1(u)P2(v))^2 |Tv|^2 - (Tv.P1(u)P2(v))^2 |Tu|^2`.

use std::any::Any;
use std::sync::Arc;

use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, OtherCurve2d, OtherGeomCurve2d};
use occt_geom::{Curve2dD1, Curve2dD2, Curve2dD3, Geom2dAdaptorCurve, Shape};
use occt_gp::{gp, precision, Ax2d, Dir2d, Pnt2d, Trsf2d, Vec2d};
use occt_int2d::GInter;
use occt_math::{BissecNewton, Function, FunctionRoot, FunctionRoots};

use super::{curvature, is_convex, one_less, BisecPC, FunctionH, PointOnBis, PolyBis};
use crate::error::to_geom;
use crate::Result;

const INF: f64 = precision::infinite();
const CONF: f64 = precision::confusion();

/// Bisector_BisecCC. OCCT's parameter shift is always zero and its maximal distance is never read: both are left out.
#[derive(Debug, Clone)]
pub struct BisecCC {
    curve1: HCurve2d,
    curve2: HCurve2d,
    sign1: f64,
    sign2: f64,
    start_intervals: Vec<f64>,
    end_intervals: Vec<f64>,
    polygon: PolyBis,
    is_empty: bool,
    is_convex1: bool,
    is_convex2: bool,
    extension_start: bool,
    extension_end: bool,
    point_start: Pnt2d,
    point_end: Pnt2d,
}

/// A point of the bisector, the parameters of its projections on both curves and its distance from them (squared
/// where ValueAndDist and ValueByInt compute it, plain on an extension).
#[derive(Clone, Copy, Debug)]
pub struct Located {
    pub p: Pnt2d,
    pub u1: f64,
    pub u2: f64,
    pub dist: f64,
}

/// ProjOnCurve: the parameter of the nearest point, None when nothing projects.
fn proj_on_curve(p: &Pnt2d, c: &HCurve2d) -> Result<Option<f64>> {
    let (first, last) = (c.first_parameter(), c.last_parameter());
    let mut f = c.d1(first)?;
    let mut l = c.d1(last)?;
    if p.is_equal(&f.p, CONF) {
        return Ok(Some(first));
    }
    if p.is_equal(&l.p, CONF) {
        return Ok(Some(last));
    }
    let ppf = Vec2d::new(f.p.x() - p.x(), f.p.y() - p.y());
    f.d1.normalize()?;
    if ppf.dot(&f.d1).abs() < CONF {
        return Ok(Some(first));
    }
    let ppl = Vec2d::new(l.p.x() - p.x(), l.p.y() - p.y());
    l.d1.normalize()?;
    if ppl.dot(&l.d1).abs() < CONF {
        return Ok(Some(last));
    }
    let proj = ProjectPointOnCurve2d::init(p, c, first, last)?;
    if proj.nb_points() > 0 {
        Ok(Some(proj.lower_distance_parameter()?))
    } else {
        Ok(None)
    }
}

/// TestExtension: the curves meet at the start or end of the first one and go on in the same direction there.
fn test_extension(c1: &Curve2d, c2: &Curve2d, start: bool) -> Result<bool> {
    let mut a = c1.d1(if start { c1.first_parameter() } else { c1.last_parameter() })?;
    let mut b = c2.d1(c2.first_parameter())?;
    if a.p.is_equal(&b.p, CONF) {
        a.d1.normalize()?;
        b.d1.normalize()?;
        return Ok(a.d1.dot(&b.d1) > 1.0 - CONF);
    }
    b = c2.d1(c2.last_parameter())?;
    if a.p.is_equal(&b.p, CONF) {
        // OCCT normalizes one of the two only.
        b.d1.normalize()?;
        return Ok(a.d1.dot(&b.d1) > 1.0 - CONF);
    }
    Ok(false)
}

/// DiscretPar: the step and the number of samples for a range of parameters.
fn discret_par(du: f64, eps_min: f64, eps_max: f64, nb_min: i32, nb_max: i32) -> (f64, i32) {
    if du <= nb_min as f64 * eps_min {
        return (du / (nb_min + 1) as f64, nb_min);
    }
    let step = du / nb_max as f64;
    let eps = if step < eps_max { step } else { eps_max };
    if eps < eps_min {
        (eps_min, (du / eps_min) as i32)
    } else {
        (eps, nb_max)
    }
}

/// The normal of the guide at a point as a line.
fn normal_line(p: &Pnt2d, n: &Vec2d) -> Result<HCurve2d> {
    Ok(Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(*p, Dir2d::from_vec(n)?)))))
}

impl BisecCC {
    /// Perform(Cu1, Cu2, Side1, Side2, Origin, DistMax = 500)
    pub fn new(cu1: &Curve2d, cu2: &Curve2d, side1: f64, side2: f64, origin: &Pnt2d) -> Result<BisecCC> {
        let mut b = BisecCC {
            curve1: Arc::new(cu1.clone()),
            curve2: Arc::new(cu2.clone()),
            sign1: side1,
            sign2: side2,
            start_intervals: Vec::new(),
            end_intervals: Vec::new(),
            polygon: PolyBis::default(),
            is_empty: false,
            is_convex1: is_convex(cu1, side1)?,
            is_convex2: is_convex(cu2, side2)?,
            extension_start: false,
            extension_end: false,
            point_start: Pnt2d::default(),
            point_end: Pnt2d::default(),
        };
        let mut nb_pnts = 21;
        const EPS_MIN: f64 = 10. * CONF;
        let mut ya_poly = true;
        let mut ori_in_poly = false;

        // The first point of the polygon.
        let Some(mut u) = proj_on_curve(origin, &b.curve1)? else {
            b.is_empty = true;
            return Ok(b);
        };
        let mut v = b.value_by_int(u)?;
        if v.dist < CONF {
            let ap1 = b.curve1.d0(v.u1)?;
            let ap2 = b.curve2.d0(v.u2)?;
            let dp = ap1.distance(&v.p) + ap2.distance(&v.p);
            let dorig = ap1.distance(origin) + ap2.distance(origin);
            if dp < dorig {
                b.is_empty = true;
                return Ok(b);
            }
        }
        if v.dist < INF {
            // The parameter of the origin has a point.
            b.append(u, &v);
            b.start_intervals.push(u);
            if v.p.is_equal(origin, CONF) {
                ori_in_poly = true;
            }
        } else {
            // The origin is on an extension: look for the first point.
            let du = (b.curve1.last_parameter() - u) / (nb_pnts - 1) as f64;
            u += du;
            for _ in 1..nb_pnts {
                v = b.value_by_int(u)?;
                if v.dist < INF {
                    let u_sol = b.search_bound(u - du, u)?;
                    v = b.value_by_int(u_sol)?;
                    b.start_intervals.push(u_sol);
                    b.append(u_sol, &v);
                    break;
                }
                u += du;
            }
        }

        if b.polygon.length() != 0 {
            b.sup_last_parameter()?;
            // The polygon of the bisector.
            u = b.first_parameter();
            let range = b.last_parameter() - u;
            if range < EPS_MIN {
                nb_pnts = 3;
            }
            let du = range / (nb_pnts - 1) as f64;
            u += du;
            let mut prev_pnt = v.p;
            for _ in 1..nb_pnts {
                v = b.value_by_int(u)?;
                if v.dist < INF {
                    if v.p.distance(&prev_pnt) > CONF {
                        b.append(u, &v);
                    }
                } else {
                    let u_sol = b.search_bound(u - du, u)?;
                    v = b.value_by_int(u_sol)?;
                    if let Some(e) = b.end_intervals.first_mut() {
                        *e = u_sol;
                    }
                    if v.p.distance(&prev_pnt) > CONF {
                        b.append(u_sol, &v);
                    }
                    break;
                }
                u += du;
                prev_pnt = v.p;
            }
        } else {
            ya_poly = false;
        }

        b.point_start = *origin;
        if b.is_convex1 && b.is_convex2 {
            if ya_poly {
                b.point_end = b.polygon.last().point;
            }
        } else {
            // An extension at an end exists where one curve is concave and the curves touch each other there. The one at
            // the start counts only if the origin is not a point of the polygon.
            b.extension_start = !ori_in_poly && test_extension(&b.curve1, &b.curve2, true)?;
            b.extension_end = test_extension(&b.curve1, &b.curve2, false)?;
            b.point_end = if b.extension_end {
                b.curve1.d0(b.curve1.last_parameter())?
            } else if ya_poly {
                b.polygon.last().point
            } else {
                b.compute_point_end()?
            };
            if ya_poly {
                if b.extension_start {
                    let p1 = b.polygon.first().point;
                    let start = b.first_parameter();
                    b.start_intervals.insert(0, start - b.point_start.distance(&p1));
                    b.end_intervals.insert(0, start);
                }
                if b.extension_end {
                    let p1 = b.polygon.last().point;
                    let u_first = b.last_parameter();
                    let u_last = u_first + b.point_end.distance(&p1);
                    b.start_intervals.push(u_first);
                    b.end_intervals.push(u_last);
                }
            } else {
                // Without a polygon the bisector is a segment.
                b.start_intervals.push(0.);
                b.end_intervals.push(b.point_end.distance(&b.point_start));
            }
        }
        if !ya_poly && !b.extension_start && !b.extension_end {
            b.is_empty = true;
        }
        if b.polygon.length() <= 2 {
            b.is_empty = true;
        }
        Ok(b)
    }

    fn append(&mut self, u: f64, v: &Located) {
        self.polygon.append(PointOnBis {
            param_on_c1: v.u1,
            param_on_c2: v.u2,
            param_on_bis: u,
            distance: v.dist,
            point: v.p,
        });
    }

    pub fn is_extend_at_start(&self) -> bool {
        self.extension_start
    }
    pub fn is_extend_at_end(&self) -> bool {
        self.extension_end
    }
    pub fn is_empty(&self) -> bool {
        self.is_empty
    }
    pub fn intervals(&self) -> Vec<(f64, f64)> {
        self.start_intervals.iter().copied().zip(self.end_intervals.iter().copied()).collect()
    }
    /// Curve(1), the guide.
    pub fn curve1(&self) -> &HCurve2d {
        &self.curve1
    }
    /// Curve(2)
    pub fn curve2(&self) -> &HCurve2d {
        &self.curve2
    }
    pub fn polygon(&self) -> &PolyBis {
        &self.polygon
    }

    /// ChangeGuide: the same bisector with the parameters of the other curve. Only the part of the polygon is kept.
    pub fn change_guide(&self) -> BisecCC {
        let swap = |p: &PointOnBis| PointOnBis {
            param_on_c1: p.param_on_c2,
            param_on_c2: p.param_on_c1,
            param_on_bis: p.param_on_c2,
            distance: p.distance,
            point: p.point,
        };
        let mut polygon = PolyBis::default();
        if self.sign1 == self.sign2 {
            // The other curve runs the other way.
            self.polygon.points().iter().rev().for_each(|p| polygon.append(swap(p)));
        } else {
            self.polygon.points().iter().for_each(|p| polygon.append(swap(p)));
        }
        BisecCC {
            curve1: self.curve2.clone(),
            curve2: self.curve1.clone(),
            sign1: self.sign2,
            sign2: self.sign1,
            start_intervals: vec![polygon.first().param_on_bis],
            end_intervals: vec![polygon.last().param_on_bis],
            polygon,
            is_empty: true,
            is_convex1: self.is_convex2,
            is_convex2: self.is_convex1,
            extension_start: false,
            extension_end: false,
            point_start: Pnt2d::default(),
            point_end: Pnt2d::default(),
        }
    }

    /// ValueAndDist: the point at a parameter, from the start the polygon gives.
    pub fn value_and_dist(&self, u: f64) -> Result<Located> {
        if self.polygon.length() <= 1 || u < self.polygon.first().param_on_bis || u > self.polygon.last().param_on_bis {
            return Ok(self.extension(u)?.0);
        }
        let interval = self.polygon.interval(u);
        let (a, b) = (self.polygon.value(interval), self.polygon.value(interval + 1));
        let (u_min, u_max) = (a.param_on_bis, b.param_on_bis);
        let (mut v_min, mut v_max) = (a.param_on_c2, b.param_on_c2);
        let v_init = if (u_max - u_min).abs() < gp::resolution() {
            v_min
        } else {
            let alpha = (u - u_min) / (u_max - u_min);
            v_min + alpha * (v_max - v_min)
        };
        if v_max < v_min {
            std::mem::swap(&mut v_min, &mut v_max);
        }
        let u1 = u;
        let mut u2 = 0.;
        let mut valid = true;

        // The parameter on curve 2.
        const EPS_H: f64 = 1.0e-9;
        const EPS_H100: f64 = 1.0e-7;
        let d = self.curve1.d1(u1)?;
        let (p1, t1) = (d.p, d.d1);
        let n1 = Vec2d::new(t1.y(), -t1.x());
        if (v_max - v_min) < precision::p_confusion() {
            u2 = v_init;
        } else {
            let mut h = FunctionH::new(&self.curve2, p1, (self.sign1 * self.sign2) * t1)?;
            let mut f_init = 0.;
            h.value(v_init, &mut f_init);
            h.check()?;
            if f_init.abs() < EPS_H {
                u2 = v_init;
            } else {
                let mut newton = BissecNewton::new(EPS_H);
                newton.perform(&mut h, v_min - EPS_H100, v_max + EPS_H100, 10);
                h.check()?;
                if newton.is_done() {
                    u2 = newton.root()?;
                } else {
                    let root = FunctionRoot::new_bounded(&mut h, v_init, EPS_H, v_min - EPS_H100, v_max + EPS_H100, 100);
                    h.check()?;
                    if root.is_done() {
                        u2 = root.root()?;
                    } else {
                        valid = false;
                    }
                }
            }
        }

        let mut p_bis = self.point_start;
        let mut dist = 0.;
        if valid {
            let p2 = self.curve2.d0(u2)?;
            let p2p1 = Vec2d::new(p1.x() - p2.x(), p1.y() - p2.y());
            let square_p2p1 = p2p1.square_magnitude();
            let n1p2p1 = n1.dot(&p2p1);
            // Epsilon(1)
            const EPS: f64 = f64::EPSILON;
            if p1.is_equal(&p2, CONF) {
                p_bis = p1;
                dist = 0.0;
            } else if n1p2p1 * self.sign1 < EPS {
                valid = false;
            } else {
                p_bis = p1.translated(&(-(0.5 * square_p2p1 / n1p2p1) * n1));
                dist = p1.square_distance(&p_bis);
            }
        }

        if !valid {
            // Cut the bisector of the point and curve 2 with the normal of the guide.
            let mut d_min = INF;
            let bis_pc = BisecPC::with_range(&self.curve2, &p1, self.sign2, v_min, v_max)?;
            for (u_pc, u_nor, p) in cut_with_normal(bis_pc, &p1, &n1)? {
                if u_nor * self.sign1 < precision::p_confusion() && p.square_distance(&p1) < d_min {
                    d_min = p.square_distance(&p1);
                    p_bis = p;
                    u2 = u_pc;
                    dist = d_min;
                }
            }
        }
        Ok(Located { p: p_bis, u1, u2, dist })
    }

    /// ValueByInt: the point at a parameter, from nothing. The distance is infinite where there is none.
    pub fn value_by_int(&self, u: f64) -> Result<Located> {
        let u1 = u;
        let mut u2 = 0.;
        let d = self.curve1.d1(u1)?;
        let (p1, tan1) = (d.p, d.d1);
        let n1 = Vec2d::new(tan1.y(), -tan1.x());

        // The point of the guide may be an end of curve 2.
        let (first2, last2) = (self.curve2.first_parameter(), self.curve2.last_parameter());
        for end in [first2, last2] {
            if p1.distance(&self.curve2.d0(end)?) < CONF {
                u2 = end;
                let tan2 = self.curve2.d1(u2)?.d1;
                if (self.is_convex1 && self.is_convex2) || !tan1.is_parallel(&tan2, precision::angular())? {
                    return Ok(Located { p: p1, u1, u2, dist: 0. });
                }
            }
        }

        let (mut u_first2, mut u_last2) = (first2, last2);
        if !self.polygon.is_empty() {
            if self.sign1 == self.sign2 {
                u_last2 = self.polygon.last().param_on_c2;
            } else {
                u_first2 = self.polygon.last().param_on_c2;
            }
        }
        if (u_last2 - u_first2).abs() < precision::p_confusion() / 100. {
            return Ok(Located { p: p1, u1, u2, dist: INF });
        }

        const EPS_MAX: f64 = 1.0e-6;
        const EPS_H: f64 = 1.0e-8;
        let (eps_x, nb_samples) = discret_par((u_last2 - u_first2).abs(), EPS_H, EPS_MAX, 2, 20);
        let mut h = FunctionH::new(&self.curve2, p1, (self.sign1 * self.sign2) * tan1)?;
        let roots = FunctionRoots::new(&mut h, u_first2, u_last2, nb_samples, eps_x, EPS_H, EPS_H, 0.);
        h.check()?;
        let mut d_min = INF;
        let mut p_sol = p1;
        let mut ya_sol = false;
        if roots.is_done() {
            for &u_sol in roots.roots() {
                let p2 = self.curve2.d0(u_sol)?;
                let p2p1 = Vec2d::new(p1.x() - p2.x(), p1.y() - p2.y());
                let square_p2p1 = p2p1.square_magnitude();
                let n1p2p1 = n1.dot(&p2p1);
                // The solution has to be on the right side of the curves.
                if n1p2p1 * self.sign1 > 0. {
                    let p = p1.translated(&(-(0.5 * square_p2p1 / n1p2p1) * n1));
                    let dist_pp1 = p1.square_distance(&p);
                    if dist_pp1 < d_min {
                        d_min = dist_pp1;
                        p_sol = p;
                        u2 = u_sol;
                        ya_sol = true;
                    }
                }
            }
        }

        let dist = d_min;
        if ya_sol {
            // The point must not lie between the curves in a straight line, nor beyond a centre of curvature.
            let p2 = self.curve2.d0(u2)?;
            let pp1 = Vec2d::new(p1.x() - p_sol.x(), p1.y() - p_sol.y());
            let pp2 = Vec2d::new(p2.x() - p_sol.x(), p2.y() - p_sol.y());
            if pp1.dot(&pp2) > (1. - precision::angular()) * dist {
                ya_sol = false;
            } else {
                for (convex, c, uc) in [(self.is_convex1, &self.curve1, u1), (self.is_convex2, &self.curve2, u2)] {
                    if ya_sol && !convex {
                        let k = curvature(c, uc, CONF)?;
                        if k != 0. && dist > 1. / (k * k) {
                            ya_sol = false;
                        }
                    }
                }
            }
        }
        if ya_sol {
            Ok(Located { p: p_sol, u1, u2, dist })
        } else {
            Ok(Located { p: p1, u1, u2, dist: INF })
        }
    }

    /// Values: the point and the first derivative. OCCT computes no higher one and answers zero.
    fn values(&self, u: f64, n: i32) -> Result<(Pnt2d, Vec2d)> {
        let zero = Vec2d::new(0., 0.);
        if u < self.polygon.first().param_on_bis || u > self.polygon.last().param_on_bis {
            let (l, t) = self.extension(u)?;
            return Ok((l.p, t));
        }
        let l = self.value_and_dist(u)?;
        if n == 0 {
            return Ok((l.p, zero));
        }
        let c1 = self.curve1.d2(l.u1)?;
        let (p1, tu, tuu) = (c1.p, c1.d1, c1.d2);
        let nor = Vec2d::new(-tu.y(), tu.x());
        let nu = Vec2d::new(-tuu.y(), tuu.x());
        let c2 = self.curve2.d2(l.u2)?;
        let (p2, tv, tvv) = (c2.p, c2.d1, c2.d2);
        let pu_pv = Vec2d::new(p2.x() - p1.x(), p2.y() - p1.y());

        // dH/du and dH/dv.
        let tu_tu = tu.dot(&tu);
        let tv_tv = tv.dot(&tv);
        let tu_tv = tu.dot(&tv);
        let tu_pu_pv = tu.dot(&pu_pv);
        let tv_pu_pv = tv.dot(&pu_pv);
        let tuu_pu_pv = tuu.dot(&pu_pv);
        let tu_tuu = tu.dot(&tuu);
        let tvv_pu_pv = tvv.dot(&pu_pv);
        let tv_tvv = tv.dot(&tvv);
        let dhdu = 2.
            * (tu_pu_pv * (tuu_pu_pv - tu_tu) * tv_tv + tv_pu_pv * tu_tv * tu_tu - tu_tuu * tv_pu_pv * tv_pu_pv);
        let dhdv = 2.
            * (tu_pu_pv * tu_tv * tv_tv + tv_tvv * tu_pu_pv * tu_pu_pv - tv_pu_pv * (tvv_pu_pv + tv_tv) * tu_tu);

        // dF/du and dF/dv, with F(u,v) = Pu - (A(u,v)/B(u,v))*Nor(u).
        let nor_pu_pv = nor.dot(&pu_pv);
        let nu_pu_pv = nu.dot(&pu_pv);
        let nor_tv = nor.dot(&tv);
        let a = 0.5 * pu_pv.square_magnitude();
        let b = -nor_pu_pv;
        let bb = b * b;
        let dadu = -tu_pu_pv;
        let dbdu = -nu_pu_pv;
        let dadv = tv_pu_pv;
        let dbdv = -nor_tv;
        let v1 = if bb < gp::resolution() {
            let v = tu.normalized()? + tv.normalized()?;
            (0.5 * tu.square_magnitude()) * v
        } else {
            let dfdu = tu - (dadu / b - dbdu * a / bb) * nor - (a / b) * nu;
            let dfdv = (-dadv / b + dbdv * a / bb) * nor;
            if dhdv.abs() > gp::resolution() {
                dfdu + dfdv * (-dhdu / dhdv)
            } else {
                tu
            }
        };
        Ok((l.p, v1))
    }

    /// Extension: the straight continuation of the bisector, with its direction.
    fn extension(&self, u: f64) -> Result<(Located, Vec2d)> {
        let same_side = self.sign1 == self.sign2;
        let (first2, last2) = (self.curve2.first_parameter(), self.curve2.last_parameter());
        let mut du = 0.;
        let (mut p, mut p1) = (Pnt2d::default(), Pnt2d::default());
        let (mut u1, mut u2) = (0., 0.);
        let mut tang = Vec2d::new(0., 0.);
        let mut tangent_from: Option<PointOnBis> = None;
        if self.polygon.is_empty() {
            // The segment from pointStart to pointEnd.
            du = u - self.first_parameter();
            p = self.point_start;
            p1 = self.point_end;
            u1 = self.curve1.last_parameter();
            u2 = if same_side { first2 } else { last2 };
            tang = Vec2d::new(p1.x() - p.x(), p1.y() - p.y());
        } else if u < self.polygon.first().param_on_bis {
            let p_ref = self.polygon.first();
            p = p_ref.point;
            du = u - p_ref.param_on_bis;
            if self.extension_start {
                p1 = self.point_start;
                u1 = self.curve1.first_parameter();
                u2 = if same_side { last2 } else { first2 };
                tang = Vec2d::new(p.x() - p1.x(), p.y() - p1.y());
            } else {
                tangent_from = Some(p_ref);
            }
        } else if u > self.polygon.last().param_on_bis {
            let p_ref = self.polygon.last();
            p = p_ref.point;
            du = u - p_ref.param_on_bis;
            if self.extension_end {
                p1 = self.point_end;
                u1 = self.curve1.last_parameter();
                u2 = if same_side { last2 } else { first2 };
                tang = Vec2d::new(p1.x() - p.x(), p1.y() - p.y());
            } else {
                tangent_from = Some(p_ref);
            }
        }
        if let Some(p_ref) = tangent_from {
            u1 = p_ref.param_on_c1;
            u2 = p_ref.param_on_c2;
            let p2 = self.curve2.d0(u2)?;
            let d = self.curve1.d1(u1)?;
            p1 = d.p;
            tang = Vec2d::new(2. * p.x() - p1.x() - p2.x(), 2. * p.y() - p1.y() - p2.y());
            if tang.magnitude() < CONF {
                tang = d.d1;
            }
            if d.d1.dot(&tang) < 0. {
                tang = -tang;
            }
        }
        let t = tang.normalized()?;
        let p_bis = Pnt2d::new(p.x() + du * t.x(), p.y() + du * t.y());
        let dist = p1.distance(&p_bis);
        Ok((Located { p: p_bis, u1, u2, dist }, t))
    }

    /// SupLastParameter: the bisector ends where the last point of curve 2 projects on the guide.
    fn sup_last_parameter(&mut self) -> Result<()> {
        self.end_intervals.push(self.curve1.last_parameter());
        let u_on_c2 =
            if self.sign1 == self.sign2 { self.curve2.first_parameter() } else { self.curve2.last_parameter() };
        if let Some(u_on_c1) = point_by_int(&self.curve2, &self.curve1, self.sign2, self.sign1, u_on_c2)? {
            if u_on_c1 > self.first_parameter() && u_on_c1 < self.last_parameter() {
                self.end_intervals[0] = u_on_c1;
            }
        }
        Ok(())
    }

    /// Parameter(P)
    pub fn parameter(&self, p: &Pnt2d) -> Result<f64> {
        let (first, last) = (self.first_parameter(), self.last_parameter());
        if p.is_equal(&self.value_and_dist(first)?.p, CONF) {
            Ok(first)
        } else if p.is_equal(&self.value_and_dist(last)?.p, CONF) {
            Ok(last)
        } else {
            Ok(proj_on_curve(p, &self.curve1)?.unwrap_or(0.))
        }
    }

    /// SearchBound: the parameter between two where the points begin or end.
    fn search_bound(&self, u1: f64, u2: f64) -> Result<f64> {
        let (mut u11, mut u22) = (u1, u2);
        let v = self.value_by_int(u11)?;
        let (mut p_bis_prec, mut dist1) = (v.p, v.dist);
        let v = self.value_by_int(u22)?;
        let (mut p_bis, mut dist2) = (v.p, v.dist);
        while (u22 - u11) > precision::p_confusion() || (dist1 < INF && dist2 < INF && !p_bis.is_equal(&p_bis_prec, CONF))
        {
            occt_parallel::tick();
            p_bis_prec = p_bis;
            let u_mid = 0.5 * (u22 + u11);
            if u_mid <= u11 || u_mid >= u22 {
                // No number lies between the bounds any more.
                break;
            }
            let mid = self.value_by_int(u_mid)?;
            p_bis = mid.p;
            if (dist1 < INF) == (mid.dist < INF) {
                u11 = u_mid;
                dist1 = mid.dist;
            } else {
                u22 = u_mid;
                dist2 = mid.dist;
            }
        }
        Ok(if self.value_by_int(u11)?.dist < INF { u11 } else { u22 })
    }

    /// ComputePointEnd: the centre of curvature of the more bent curve.
    fn compute_point_end(&self) -> Result<Pnt2d> {
        let u1 = self.curve1.first_parameter();
        let u2 = if self.sign1 == self.sign2 { self.curve2.last_parameter() } else { self.curve2.first_parameter() };
        let k1 = curvature(&self.curve1, u1, CONF)?;
        let k2 = curvature(&self.curve2, u2, CONF)?;
        let kc = if !self.is_convex1 && !self.is_convex2 {
            if k1 < k2 {
                k1
            } else {
                k2
            }
        } else if !self.is_convex1 {
            k1
        } else {
            k2
        };
        let mut d = self.curve1.d1(u1)?;
        d.d1.normalize()?;
        let rc = if kc != 0. { (1. / kc).abs() } else { INF };
        Ok(Pnt2d::new(d.p.x() - self.sign1 * rc * d.d1.y(), d.p.y() + self.sign1 * rc * d.d1.x()))
    }
}

/// The crossings of the bisector of a point and a curve with the normal of the guide through that point: the parameter
/// on the bisector, on the normal, and the point.
fn cut_with_normal(bis_pc: BisecPC, p1: &Pnt2d, n1: &Vec2d) -> Result<Vec<(f64, f64, Pnt2d)>> {
    let bis: HCurve2d = Arc::new(Curve2d::Other(OtherCurve2d::new(bis_pc)));
    let a_bis = Geom2dAdaptorCurve::new(&bis)?;
    let a_nor = Geom2dAdaptorCurve::new(&normal_line(p1, n1)?)?;
    let mut inter = GInter::new();
    inter.perform(&a_bis, &a_nor, CONF, CONF)?;
    if !inter.is_done() {
        return Ok(Vec::new());
    }
    Ok(inter.points().iter().map(|p| (p.param_on_first(), p.param_on_second(), *p.value())).collect())
}

/// PointByInt: the parameter on curve B of the bisector's point at a parameter of curve A, None where there is none.
fn point_by_int(ca: &HCurve2d, cb: &HCurve2d, sign_a: f64, sign_b: f64, u_on_a: f64) -> Result<Option<f64>> {
    let convex_a = is_convex(ca, sign_a)?;
    let convex_b = is_convex(cb, sign_b)?;
    let d = ca.d1(u_on_a)?;
    let (p1, tan1) = (d.p, d.d1);
    let n1 = Vec2d::new(tan1.y(), -tan1.x());

    // The point may be an end of curve B.
    for end in [cb.first_parameter(), cb.last_parameter()] {
        if p1.distance(&cb.d0(end)?) < CONF {
            let tan2 = cb.d1(end)?.d1;
            if convex_a && convex_b {
                return Ok(Some(end));
            }
            if !tan1.is_parallel(&tan2, precision::angular())? {
                return Ok(None);
            }
        }
    }

    let bis_pc = BisecPC::new(cb, &p1, sign_b)?;
    if bis_pc.is_empty() {
        return Ok(None);
    }
    let mut d_min = INF;
    let mut best = None;
    for (u_pc, u_nor, p) in cut_with_normal(bis_pc, &p1, &n1)? {
        if u_nor * sign_a < precision::p_confusion() && p.square_distance(&p1) < d_min {
            d_min = p.square_distance(&p1);
            best = Some((u_pc, p));
        }
    }
    let Some((u_on_b, p_sol)) = best else { return Ok(None) };

    let p2 = cb.d0(u_on_b)?;
    if p1.square_distance(&p_sol) < 1.0e-32 || p2.square_distance(&p_sol) < 1.0e-32 {
        return Ok(None);
    }
    let pp1 = Dir2d::new(p1.x() - p_sol.x(), p1.y() - p_sol.y())?;
    let pp2 = Dir2d::new(p2.x() - p_sol.x(), p2.y() - p_sol.y())?;
    if pp1.dot(&pp2) > 1. - precision::angular() {
        return Ok(None);
    }
    let dist = d_min.sqrt();
    for (convex, c, u) in [(convex_a, ca, u_on_a), (convex_b, cb, u_on_b)] {
        if !convex {
            let k = curvature(c, u, CONF)?;
            if k != 0. && dist > (1. / k).abs() {
                return Ok(None);
            }
        }
    }
    Ok(Some(u_on_b))
}

impl GeomCurve2d for BisecCC {
    fn d0(&self, u: f64) -> occt_geom::Result<Pnt2d> {
        Ok(self.value_and_dist(u).map_err(to_geom)?.p)
    }
    fn d1(&self, u: f64) -> occt_geom::Result<Curve2dD1> {
        let (p, d1) = self.values(u, 1).map_err(to_geom)?;
        Ok(Curve2dD1 { p, d1 })
    }
    fn d2(&self, u: f64) -> occt_geom::Result<Curve2dD2> {
        let (p, d1) = self.values(u, 2).map_err(to_geom)?;
        Ok(Curve2dD2 { p, d1, d2: Vec2d::new(0., 0.) })
    }
    fn d3(&self, u: f64) -> occt_geom::Result<Curve2dD3> {
        let (p, d1) = self.values(u, 3).map_err(to_geom)?;
        Ok(Curve2dD3 { p, d1, d2: Vec2d::new(0., 0.), d3: Vec2d::new(0., 0.) })
    }
    fn dn(&self, u: f64, n: i32) -> occt_geom::Result<Vec2d> {
        if n < 1 {
            return Err(occt_geom::Error::UndefinedDerivative);
        }
        let v = self.values(u, n).map_err(to_geom)?;
        match n {
            1 => Ok(v.1),
            2 | 3 => Ok(Vec2d::new(0., 0.)),
            _ => Err(occt_geom::Error::UndefinedDerivative),
        }
    }
    fn first_parameter(&self) -> f64 {
        self.start_intervals.first().copied().unwrap_or(0.)
    }
    fn last_parameter(&self) -> f64 {
        self.end_intervals.last().copied().unwrap_or(0.)
    }
    fn is_closed(&self) -> bool {
        self.curve1.is_closed()
            && self.first_parameter() == self.curve1.first_parameter()
            && self.last_parameter() == self.curve1.last_parameter()
    }
    fn is_periodic(&self) -> bool {
        false
    }
    fn continuity(&self) -> Shape {
        one_less(self.curve1.continuity())
    }
    fn is_cn(&self, n: i32) -> occt_geom::Result<bool> {
        Ok(self.curve1.is_cn(n + 1)? && self.curve2.is_cn(n + 1)?)
    }
    fn reversed_parameter(&self, u: f64) -> f64 {
        self.last_parameter() + self.first_parameter() - u
    }
    fn reverse(&mut self) {}
    fn transform(&mut self, t: &Trsf2d) -> occt_geom::Result<()> {
        Arc::make_mut(&mut self.curve1).transform(t)?;
        Arc::make_mut(&mut self.curve2).transform(t)?;
        self.polygon.transform(t);
        self.point_start.transform(t);
        self.point_end.transform(t);
        Ok(())
    }
}

impl OtherGeomCurve2d for BisecCC {
    fn copy(&self) -> Box<dyn OtherGeomCurve2d> {
        Box::new(self.clone())
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
    fn type_name(&self) -> &'static str {
        "Bisector_BisecCC"
    }
    /// Bisector_BisecCC::Reverse throws Standard_NotImplemented.
    fn can_reverse(&self) -> bool {
        false
    }
}
