// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bisector_BisecPC: the bisector of a curve and a point. Each parameter of the curve has one point of the bisector:
//! `F(u) = P(u) - 1/2 * |PP(u)|^2 / (N(u)|PP(u)) * N(u)`, with N the normal of the curve.

use std::any::Any;

use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, OtherGeomCurve2d};
use occt_geom::{Curve2dD1, Curve2dD2, Curve2dD3, Shape};
use occt_gp::{elclib, gp, precision, Ax2d, Dir2d, Pnt2d, Trsf2d, Vec2d};

use super::{is_convex, one_less};
use crate::error::to_geom;
use crate::Result;

const INF: f64 = precision::infinite();

/// Bisector_BisecPC. OCCT keeps a parameter shift and intervals for periodic curves with several pieces, but fills in
/// one piece only, so there is no shift.
#[derive(Debug, Clone)]
pub struct BisecPC {
    curve: HCurve2d,
    point: Pnt2d,
    sign: f64,
    intervals: Vec<(f64, f64)>,
    /// The index of the interval that comes from the curve; the others are extensions.
    bis_interval: usize,
    dist_max: f64,
    is_empty: bool,
    is_convex: bool,
    extension_start: bool,
    extension_end: bool,
    point_start_bis: Pnt2d,
    point_end_bis: Pnt2d,
}

/// A point of the bisector with up to two derivatives.
#[derive(Clone, Copy)]
struct Values {
    p: Pnt2d,
    v1: Vec2d,
    v2: Vec2d,
}

impl BisecPC {
    fn empty(cu: &Curve2d, p: &Pnt2d, side: f64, dist_max: f64) -> Result<BisecPC> {
        Ok(BisecPC {
            curve: std::sync::Arc::new(cu.clone()),
            point: *p,
            sign: side,
            intervals: Vec::new(),
            bis_interval: 0,
            dist_max,
            is_empty: false,
            is_convex: is_convex(cu, side)?,
            extension_start: false,
            extension_end: false,
            point_start_bis: Pnt2d::default(),
            point_end_bis: Pnt2d::default(),
        })
    }

    /// Bisector_BisecPC(Cu, P, Side, UMin, UMax): the bisector over a range of the curve.
    pub fn with_range(cu: &Curve2d, p: &Pnt2d, side: f64, umin: f64, umax: f64) -> Result<BisecPC> {
        let mut b = Self::empty(cu, p, side, 0.)?;
        b.intervals.push((umin, umax));
        b.point_start_bis = b.values(umin, 0)?.p;
        b.point_end_bis = b.values(umax, 0)?.p;
        Ok(b)
    }

    /// Perform(Cu, P, Side, DistMax = 500)
    pub fn new(cu: &Curve2d, p: &Pnt2d, side: f64) -> Result<BisecPC> {
        let mut b = Self::empty(cu, p, side, 500.)?;
        b.compute_intervals()?;
        if b.is_empty {
            return Ok(b);
        }
        b.point_start_bis = b.values(b.first_parameter(), 0)?.p;
        b.point_end_bis = b.values(b.last_parameter(), 0)?.p;

        // The extensions towards a point that ends the curve.
        if !b.is_convex {
            let (f, l) = (b.first_parameter(), b.last_parameter());
            if p.is_equal(&b.curve.d0(b.curve.first_parameter())?, precision::confusion()) {
                b.extension_start = true;
                let u_first = f - p.distance(&b.point_start_bis);
                b.intervals.insert(0, (u_first, f));
                b.bis_interval = 1;
            } else if p.is_equal(&b.curve.d0(b.curve.last_parameter())?, precision::confusion()) {
                b.extension_end = true;
                let u_last = l + p.distance(&b.point_end_bis);
                b.intervals.push((l, u_last));
                b.bis_interval = 0;
            }
        }
        Ok(b)
    }

    pub fn is_extend_at_start(&self) -> bool {
        self.extension_start
    }
    pub fn is_extend_at_end(&self) -> bool {
        self.extension_end
    }
    pub fn intervals(&self) -> Vec<(f64, f64)> {
        self.intervals.clone()
    }
    pub fn is_empty(&self) -> bool {
        self.is_empty
    }

    /// The interval of the curve itself.
    fn bis(&self) -> (f64, f64) {
        self.intervals.get(self.bis_interval).copied().unwrap_or((0., 0.))
    }

    /// Extension: a straight piece between the bisector and the point.
    fn extension(&self, u: f64, start: bool) -> Result<Values> {
        let mut v = Values { p: self.point, v1: Vec2d::new(0., 0.), v2: Vec2d::new(0., 0.) };
        let (end, u_end) = if start { (self.point_start_bis, self.bis().0) } else { (self.point_end_bis, self.bis().1) };
        if end.is_equal(&self.point, precision::p_confusion()) {
            v.p = end;
        } else {
            let du = u - u_end;
            let dir = if start {
                Dir2d::new(end.x() - self.point.x(), end.y() - self.point.y())?
            } else {
                Dir2d::new(self.point.x() - end.x(), self.point.y() - end.y())?
            };
            v.p = Pnt2d::new(end.x() + du * dir.x(), end.y() + du * dir.y());
            v.v1 = Vec2d::new(dir.x(), dir.y());
        }
        Ok(v)
    }

    /// Values: the point and `n` derivatives. Without a point on this side of the curve the answer is the given point
    /// with derivatives of zero.
    fn values(&self, u: f64, n: i32) -> Result<Values> {
        let (first, last) = self.bis();
        if u < first {
            return self.extension(u, true);
        } else if u > last {
            return self.extension(u, false);
        }
        let zero = Vec2d::new(0., 0.);
        let mut r = Values { p: self.point, v1: zero, v2: zero };
        let (pc, tu, tuu, t3u) = match n {
            0 => {
                let d = self.curve.d1(u)?;
                (d.p, d.d1, zero, zero)
            }
            1 => {
                let d = self.curve.d2(u)?;
                (d.p, d.d1, d.d2, zero)
            }
            2 => {
                let d = self.curve.d3(u)?;
                (d.p, d.d1, d.d2, d.d3)
            }
            // OCCT evaluates nothing for the third derivative.
            _ => (Pnt2d::default(), zero, zero, zero),
        };
        let appc = Vec2d::new(pc.x() - self.point.x(), pc.y() - self.point.y());
        let nor = Vec2d::new(-tu.y(), tu.x());
        let square_ppc = appc.square_magnitude();
        let nor_ppc = nor.dot(&appc);
        if !(nor_ppc.abs() > gp::resolution() && (nor_ppc * self.sign) < 0.) {
            return Ok(r);
        }
        let a1 = 0.5 * square_ppc / nor_ppc;
        r.p = Pnt2d::new(pc.x() - nor.x() * a1, pc.y() - nor.y() * a1);
        if n == 0 {
            return Ok(r);
        }

        let nu = Vec2d::new(-tuu.y(), tuu.x());
        let nu_ppc = nu.dot(&appc);
        let tu_ppc = tu.dot(&appc);
        let nor_ppc_e2 = nor_ppc * nor_ppc;
        let a2 = tu_ppc / nor_ppc - 0.5 * nu_ppc * square_ppc / nor_ppc_e2;
        r.v1 = tu - a1 * nu - a2 * nor;
        if n == 1 {
            return Ok(r);
        }

        let nuu = Vec2d::new(-t3u.y(), t3u.x());
        let nor_ppc_e4 = nor_ppc_e2 * nor_ppc_e2;
        let nuu_ppc = nuu.dot(&appc);
        let tuu_ppc = tuu.dot(&appc);
        let a21 = tuu_ppc / nor_ppc - tu_ppc * nu_ppc / nor_ppc_e2;
        let a22 = (0.5 * nuu_ppc * square_ppc + nu_ppc * tu_ppc) / nor_ppc_e2
            - nu_ppc * square_ppc * nor_ppc * nu_ppc / nor_ppc_e4;
        let a2u = a21 - a22;
        r.v2 = tuu - (2. * a2) * nu - a1 * nuu - a2u * nor;
        Ok(r)
    }

    /// Distance: the square of the distance of the point with parameter `u` from the curve, infinite where there is
    /// none.
    pub fn distance(&self, u: f64) -> Result<f64> {
        let d = self.curve.d1(u)?;
        let (pc, tan) = (d.p, d.d1);
        let appc = Vec2d::new(pc.x() - self.point.x(), pc.y() - self.point.y());
        let nor = Vec2d::new(-tan.y(), tan.x());
        let nor_nor = nor.square_magnitude();
        let square_mag_ppc = appc.square_magnitude();
        let prosca = nor.dot(&appc);
        if self.point.is_equal(&pc, precision::confusion()) {
            // On a concave curve the common point is not the one that is wanted.
            return Ok(if self.is_convex { 0. } else { INF });
        }
        if prosca.abs() < precision::confusion() || (prosca * self.sign) > 0. {
            Ok(INF)
        } else {
            let a = 0.5 * square_mag_ppc / prosca;
            Ok(a * a * nor_nor)
        }
    }

    /// SearchBound: where the distance passes the maximum.
    fn search_bound(&self, u1: f64, u2: f64) -> Result<f64> {
        let mut u_mid = 0.;
        let dist_max2 = self.dist_max * self.dist_max;
        let (mut u11, mut u22) = (u1, u2);
        let mut dist1 = self.distance(u11)?;
        while (u22 - u11) > precision::p_confusion() {
            occt_parallel::tick();
            u_mid = 0.5 * (u22 + u11);
            if u_mid <= u11 || u_mid >= u22 {
                // No number lies between the bounds any more.
                break;
            }
            let dist_mid = self.distance(u_mid)?;
            if (dist1 > dist_max2) == (dist_mid > dist_max2) {
                u11 = u_mid;
                dist1 = dist_mid;
            } else {
                u22 = u_mid;
            }
        }
        Ok(u_mid)
    }

    /// ComputeIntervals: the range of the curve whose points are nearer than the maximal distance.
    fn compute_intervals(&mut self) -> Result<()> {
        let dist_max2 = self.dist_max * self.dist_max;
        let u1 = self.curve.first_parameter();
        let u2 = self.curve.last_parameter();
        let dist1 = self.distance(u1)?;
        let dist2 = self.distance(u2)?;
        let mut dist_proj = INF;
        let mut u_proj = 0.;
        let mut ya_proj = false;
        let proj = ProjectPointOnCurve2d::init(&self.point, &self.curve, u1, u2)?;
        if proj.nb_points() > 0 {
            u_proj = proj.lower_distance_parameter()?;
            dist_proj = self.distance(u_proj)?;
            ya_proj = true;
        }

        let (mut u_start, mut u_end) = (0., 0.);
        if dist1 < dist_max2 && dist2 < dist_max2 {
            if dist_proj > dist_max2 && ya_proj {
                self.is_empty = true;
            } else {
                self.intervals.push((u1, u2));
            }
            return Ok(());
        } else if dist1 > dist_max2 && dist2 > dist_max2 {
            if dist_proj < dist_max2 {
                u_start = self.search_bound(u1, u_proj)?;
                u_end = self.search_bound(u_proj, u2)?;
            } else {
                self.is_empty = true;
                return Ok(());
            }
        } else if dist1 < dist_max2 {
            u_start = u1;
            u_end = self.search_bound(u1, u2)?;
        } else if dist2 < dist_max2 {
            u_end = u2;
            u_start = self.search_bound(u1, u2)?;
        }
        self.intervals.push((u_start, u_end));
        Ok(())
    }

    /// Parameter(P)
    pub fn parameter(&self, p: &Pnt2d) -> Result<f64> {
        let tol = precision::confusion();
        let (first, last) = self.bis();
        if p.is_equal(&self.point_start_bis, tol) {
            return Ok(first);
        }
        if p.is_equal(&self.point_end_bis, tol) {
            return Ok(last);
        }
        if self.extension_start {
            let s = self.point_start_bis;
            let axe = Ax2d::new(s, Dir2d::new(s.x() - p.x(), s.y() - p.y())?);
            let u = elclib::line_parameter_2d(&axe, p);
            let proj = elclib::line_value_2d(u, &axe);
            if proj.is_equal(p, tol) && u < 0. {
                return Ok(u + first);
            }
        }
        if self.extension_end {
            let e = self.point_end_bis;
            let axe = Ax2d::new(e, Dir2d::new(p.x() - e.x(), p.y() - e.y())?);
            let u = elclib::line_parameter_2d(&axe, p);
            let proj = elclib::line_value_2d(u, &axe);
            if proj.is_equal(p, tol) && u > 0. {
                return Ok(u + last);
            }
        }
        let proj =
            ProjectPointOnCurve2d::init(p, &self.curve, self.curve.first_parameter(), self.curve.last_parameter())?;
        if proj.nb_points() > 0 {
            Ok(proj.lower_distance_parameter()?)
        } else {
            Ok(0.)
        }
    }
}

impl GeomCurve2d for BisecPC {
    fn d0(&self, u: f64) -> occt_geom::Result<Pnt2d> {
        Ok(self.values(u, 0).map_err(to_geom)?.p)
    }
    fn d1(&self, u: f64) -> occt_geom::Result<Curve2dD1> {
        let v = self.values(u, 1).map_err(to_geom)?;
        Ok(Curve2dD1 { p: v.p, d1: v.v1 })
    }
    fn d2(&self, u: f64) -> occt_geom::Result<Curve2dD2> {
        let v = self.values(u, 2).map_err(to_geom)?;
        Ok(Curve2dD2 { p: v.p, d1: v.v1, d2: v.v2 })
    }
    fn d3(&self, u: f64) -> occt_geom::Result<Curve2dD3> {
        let v = self.values(u, 3).map_err(to_geom)?;
        Ok(Curve2dD3 { p: v.p, d1: v.v1, d2: v.v2, d3: Vec2d::new(0., 0.) })
    }
    fn dn(&self, u: f64, n: i32) -> occt_geom::Result<Vec2d> {
        if n < 1 {
            return Err(occt_geom::Error::UndefinedDerivative);
        }
        let v = self.values(u, n).map_err(to_geom)?;
        match n {
            1 => Ok(v.v1),
            2 => Ok(v.v2),
            3 => Ok(Vec2d::new(0., 0.)),
            _ => Err(occt_geom::Error::UndefinedDerivative),
        }
    }
    fn first_parameter(&self) -> f64 {
        self.intervals.first().map_or(0., |i| i.0)
    }
    fn last_parameter(&self) -> f64 {
        self.intervals.last().map_or(0., |i| i.1)
    }
    fn is_closed(&self) -> bool {
        self.curve.is_closed()
            && self.intervals.first() == Some(&(self.curve.first_parameter(), self.curve.last_parameter()))
    }
    fn is_periodic(&self) -> bool {
        false
    }
    fn continuity(&self) -> Shape {
        one_less(self.curve.continuity())
    }
    fn is_cn(&self, n: i32) -> occt_geom::Result<bool> {
        self.curve.is_cn(n + 1)
    }
    fn reversed_parameter(&self, u: f64) -> f64 {
        self.last_parameter() + self.first_parameter() - u
    }
    fn reverse(&mut self) {}
    fn transform(&mut self, t: &Trsf2d) -> occt_geom::Result<()> {
        std::sync::Arc::make_mut(&mut self.curve).transform(t)?;
        self.point.transform(t);
        self.point_start_bis.transform(t);
        self.point_end_bis.transform(t);
        Ok(())
    }
}

impl OtherGeomCurve2d for BisecPC {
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
        "Bisector_BisecPC"
    }
    /// Bisector_BisecPC::Reverse throws Standard_NotImplemented.
    fn can_reverse(&self) -> bool {
        false
    }
}
