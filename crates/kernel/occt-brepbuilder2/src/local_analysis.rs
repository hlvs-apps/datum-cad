// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `LocalAnalysis_SurfaceContinuity.{hxx,cxx}` (TKGeomAlgo): how two surfaces go on into each other at a point, with the
//! part of `GeomLProp_SLProps` it asks. The curves are in [`crate::local_analysis_curve`]; the printing is not ported.

use std::f64::consts::PI;

use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{GeomSurface, HSurface, Shape};
use occt_gp::{Dir, Pnt, Vec3};

use occt_geom::lprop::{curvatures, Curvatures};
use occt_geom::{cslib, SurfD2};
use crate::error::{Error, Result};

/// `LocalAnalysis_StatusErrorType`
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StatusErrorType {
    NullFirstDerivative,
    NullSecondDerivative,
    TangentNotDefined,
    NormalNotDefined,
    CurvatureNotDefined,
}

/// The limits: C++ defaults 1.0e-3 each, `percent` 0.01, `maxlen` 10000.
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// A shorter derivative counts as null.
    pub eps_nul: f64,
    pub eps_c0: f64,
    pub eps_c1: f64,
    pub eps_c2: f64,
    pub eps_g1: f64,
    pub percent: f64,
    pub maxlen: f64,
}

impl Default for Limits {
    fn default() -> Self {
        Self { eps_nul: 1.0e-3, eps_c0: 1.0e-3, eps_c1: 1.0e-3, eps_c2: 1.0e-3, eps_g1: 1.0e-3, percent: 0.01, maxlen: 10000.0 }
    }
}

/// `GeomLProp_SLProps` at one point: the derivatives up to the order asked for.
struct SLProps {
    lin_tol: f64,
    p: Pnt,
    d1u: Vec3,
    d1v: Vec3,
    d2u: Vec3,
    d2v: Vec3,
    duv: Vec3,
}

impl SLProps {
    fn new(s: &HSurface, u: f64, v: f64, order: i32, lin_tol: f64) -> Result<Self> {
        let z = Vec3::default();
        let mut r = Self { lin_tol, p: Pnt::default(), d1u: z, d1v: z, d2u: z, d2v: z, duv: z };
        match order {
            0 => r.p = s.d0(u, v)?,
            1 => {
                let d = s.d1(u, v)?;
                (r.p, r.d1u, r.d1v) = (d.p, d.d1u, d.d1v);
            }
            _ => {
                let d = s.d2(u, v)?;
                (r.p, r.d1u, r.d1v, r.d2u, r.d2v, r.duv) = (d.p, d.d1u, d.d1v, d.d2u, d.d2v, d.d2uv);
            }
        }
        Ok(r)
    }

    /// `IsNormalDefined` and `Normal`
    fn normal(&self) -> Option<Dir> {
        cslib::normal(&self.d1u, &self.d1v, self.lin_tol).1
    }

    /// `IsCurvatureDefined` and what it computes. The second derivatives are needed.
    fn curvature(&self) -> Result<Option<Curvatures>> {
        let Some(normal) = self.normal() else { return Ok(None) };
        let tol2 = self.lin_tol * self.lin_tol;
        let tangent = |d1: &Vec3, d2: &Vec3| d1.square_magnitude() > tol2 || d2.square_magnitude() > tol2;
        if !tangent(&self.d1u, &self.d2u) || !tangent(&self.d1v, &self.d2v) {
            return Ok(None);
        }
        let d = SurfD2 { p: self.p, d1u: self.d1u, d1v: self.d1v, d2u: self.d2u, d2v: self.d2v, d2uv: self.duv };
        Ok(curvatures(&d, &normal))
    }
}

/// An angle as one between lines.
pub(crate) fn acute(ang: f64) -> f64 {
    if ang > PI / 2.0 {
        PI - ang
    } else {
        ang
    }
}

/// `LocalAnalysis_SurfaceContinuity`
#[derive(Clone, Debug)]
pub struct SurfaceContinuity {
    limits: Limits,
    type_cont: Shape,
    is_done: bool,
    error_status: Option<StatusErrorType>,
    cont_c0: f64,
    cont_c1u: f64,
    cont_c1v: f64,
    cont_c2u: f64,
    cont_c2v: f64,
    cont_g1: f64,
    lambda1u: f64,
    lambda2u: f64,
    lambda1v: f64,
    lambda2v: f64,
    eta1: f64,
    eta2: f64,
    eta: f64,
    zeta1: f64,
    zeta2: f64,
    zeta: f64,
    gap: f64,
}

impl SurfaceContinuity {
    fn empty(order: Shape, limits: Limits) -> Self {
        Self {
            limits,
            type_cont: order,
            is_done: true,
            error_status: None,
            cont_c0: 0.0,
            cont_c1u: 0.0,
            cont_c1v: 0.0,
            cont_c2u: 0.0,
            cont_c2v: 0.0,
            cont_g1: 0.0,
            lambda1u: 0.0,
            lambda2u: 0.0,
            lambda1v: 0.0,
            lambda2v: 0.0,
            eta1: 0.0,
            eta2: 0.0,
            eta: 0.0,
            zeta1: 0.0,
            zeta2: 0.0,
            zeta: 0.0,
            gap: 0.0,
        }
    }

    /// The two surfaces at one point each.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        surf1: &HSurface,
        u1: f64,
        v1: f64,
        surf2: &HSurface,
        u2: f64,
        v2: f64,
        order: Shape,
        limits: Limits,
    ) -> Result<Self> {
        let mut r = Self::empty(order, limits);
        let n = match order {
            Shape::C0 => 0,
            Shape::C1 | Shape::G1 => 1,
            Shape::C2 | Shape::G2 => 2,
            _ => return Ok(r),
        };
        let s1 = SLProps::new(surf1, u1, v1, n, limits.eps_nul)?;
        let s2 = SLProps::new(surf2, u2, v2, n, limits.eps_nul)?;
        r.cont_c0 = s1.p.distance(&s2.p);
        match order {
            Shape::C1 => r.surf_c1(&s1, &s2)?,
            Shape::C2 => {
                r.surf_c1(&s1, &s2)?;
                r.surf_c2(&s1, &s2)?;
            }
            Shape::G1 => r.surf_g1(&s1, &s2)?,
            Shape::G2 => {
                r.surf_g1(&s1, &s2)?;
                r.surf_g2(&s1, &s2)?;
            }
            _ => {}
        }
        Ok(r)
    }

    /// The two surfaces at the parameter `u` of a pcurve on each.
    pub fn on_curves(
        curv1: &HCurve2d,
        curv2: &HCurve2d,
        u: f64,
        surf1: &HSurface,
        surf2: &HSurface,
        order: Shape,
        limits: Limits,
    ) -> Result<Self> {
        if u > curv1.last_parameter()
            || u < curv1.first_parameter()
            || u > curv2.last_parameter()
            || u < curv2.first_parameter()
        {
            return Ok(Self { is_done: false, ..Self::empty(order, limits) });
        }
        let pt1 = curv1.value(u)?;
        let pt2 = curv2.value(u)?;
        Self::new(surf1, pt1.x(), pt1.y(), surf2, pt2.x(), pt2.y(), order, limits)
    }

    fn fail(&mut self, e: StatusErrorType) {
        self.is_done = false;
        self.error_status = Some(e);
    }

    /// `SurfC1`
    fn surf_c1(&mut self, s1: &SLProps, s2: &SLProps) -> Result<()> {
        let (norm1u, norm2u) = (s1.d1u.magnitude(), s2.d1u.magnitude());
        let (norm1v, norm2v) = (s1.d1v.magnitude(), s2.d1v.magnitude());
        let eps = self.limits.eps_nul;
        if !(norm1u > eps && norm2u > eps && norm1v > eps && norm2v > eps) {
            self.fail(StatusErrorType::NullFirstDerivative);
            return Ok(());
        }
        self.lambda1u = if norm1u >= norm2u { norm2u / norm1u } else { norm1u / norm2u };
        self.lambda1v = if norm1v >= norm2v { norm2v / norm1v } else { norm1v / norm2v };
        self.cont_c1u = acute(s1.d1u.angle(&s2.d1u)?);
        self.cont_c1v = acute(s1.d1v.angle(&s2.d1v)?);
        Ok(())
    }

    /// `SurfC2`
    fn surf_c2(&mut self, s1: &SLProps, s2: &SLProps) -> Result<()> {
        let eps = self.limits.eps_nul;
        // Lambda1, Lambda2 and the angle between the second derivatives in one direction.
        let compare = |d11: &Vec3, d12: &Vec3, d21: &Vec3, d22: &Vec3| -> Result<_> {
            let (norm11, norm12) = (d11.magnitude(), d12.magnitude());
            let (norm21, norm22) = (d21.magnitude(), d22.magnitude());
            if !(norm11 > eps && norm12 > eps) {
                return Ok(Err(StatusErrorType::NullFirstDerivative));
            }
            if !(norm21 > eps && norm22 > eps) {
                return Ok(Err(StatusErrorType::NullSecondDerivative));
            }
            let (lambda1, lambda2) = if norm11 >= norm12 {
                (norm12 / norm11, norm22 / norm21)
            } else {
                (norm11 / norm12, norm21 / norm22)
            };
            Ok(Ok((lambda1, lambda2, acute(d21.angle(d22)?))))
        };
        match compare(&s1.d1u, &s2.d1u, &s1.d2u, &s2.d2u)? {
            Ok(r) => (self.lambda1u, self.lambda2u, self.cont_c2u) = r,
            Err(e) => self.fail(e),
        }
        match compare(&s1.d1v, &s2.d1v, &s1.d2v, &s2.d2v)? {
            Ok(r) => (self.lambda1v, self.lambda2v, self.cont_c2v) = r,
            Err(e) => self.fail(e),
        }
        Ok(())
    }

    /// `SurfG1`
    fn surf_g1(&mut self, s1: &SLProps, s2: &SLProps) -> Result<()> {
        match (s1.normal(), s2.normal()) {
            (Some(d1), Some(d2)) => self.cont_g1 = acute(d1.angle(&d2)),
            _ => self.fail(StatusErrorType::NormalNotDefined),
        }
        Ok(())
    }

    /// `SurfG2`
    fn surf_g2(&mut self, s1: &SLProps, s2: &SLProps) -> Result<()> {
        let (Some(c1), Some(c2)) = (s1.curvature()?, s2.curvature()?) else {
            self.fail(StatusErrorType::CurvatureNotDefined);
            return Ok(());
        };
        // C++ gives the directions the names of each other, which changes nothing: only their sum counts.
        let mean = |c: &Curvatures| {
            let (a, b) = (&c.dir_max, &c.dir_min);
            Dir::new(
                (a.x().abs() + b.x().abs()) / 2.0,
                (a.y().abs() + b.y().abs()) / 2.0,
                (a.z().abs() + b.z().abs()) / 2.0,
            )
        };
        let alpha = mean(&c1)?.angle(&mean(&c2)?);
        self.eta1 = (c1.min + c1.max) / 2.0;
        self.eta2 = (c2.min + c2.max) / 2.0;
        self.eta = (self.eta1 + self.eta2) / 2.0;
        self.zeta1 = (c1.max - c1.min) / 2.0;
        self.zeta2 = (c2.max - c2.min) / 2.0;
        self.zeta = (self.zeta1 + self.zeta2) / 2.0;
        let deta = (self.eta1 - self.eta2) / 2.0;
        let dzeta = (self.zeta1 - self.zeta2) / 2.0;
        let (sin, cos) = occt_gp::sin_cos(alpha);
        self.gap = deta.abs() + (dzeta * dzeta * cos * cos + self.zeta * self.zeta * sin * sin).sqrt();
        Ok(())
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }

    /// Why it is not done. Nothing when a parameter lies outside a pcurve.
    pub fn status_error(&self) -> Option<StatusErrorType> {
        self.error_status
    }

    fn done<T>(&self, v: T) -> Result<T> {
        if self.is_done {
            Ok(v)
        } else {
            Err(Error::NotDone("LocalAnalysis_SurfaceContinuity"))
        }
    }

    pub fn continuity_status(&self) -> Result<Shape> {
        self.done(self.type_cont)
    }

    pub fn is_c0(&self) -> Result<bool> {
        self.done(self.cont_c0 <= self.limits.eps_c0)
    }

    pub fn is_c1(&self) -> Result<bool> {
        let eps = self.limits.eps_c1;
        Ok(self.is_c0()? && self.cont_c1u <= eps && self.cont_c1v <= eps)
    }

    pub fn is_c2(&self) -> Result<bool> {
        if !self.is_c1()? {
            return Ok(false);
        }
        let (e1, e2) = (self.limits.eps_c1, self.limits.eps_c2);
        let eps1u = 0.5 * e1 * e1 * self.lambda1u;
        let eps1v = 0.5 * e1 * e1 * self.lambda1v;
        let eps2u = 0.5 * e2 * e2 * self.lambda2u;
        let eps2v = 0.5 * e2 * e2 * self.lambda2v;
        Ok(self.cont_c2u < e2
            && self.cont_c2v < e2
            && (self.lambda1u * self.lambda1u - self.lambda2u).abs() <= eps1u * eps1u + eps2u
            && (self.lambda1v * self.lambda1v - self.lambda2v).abs() <= eps1v * eps1v + eps2v)
    }

    pub fn is_g1(&self) -> Result<bool> {
        Ok(self.is_c0()? && self.cont_g1 <= self.limits.eps_g1)
    }

    pub fn is_g2(&self) -> Result<bool> {
        if !self.is_g1()? {
            return Ok(false);
        }
        let epsnl = 8.0 * self.limits.eps_c0 / (self.limits.maxlen * self.limits.maxlen);
        let (eta, zeta, gap, percent) = (self.eta, self.zeta, self.gap, self.limits.percent);
        if eta.abs() < epsnl && zeta.abs() < epsnl {
            return Ok(true);
        }
        let comparable = self.zeta1.abs() < epsnl && self.zeta2.abs() < epsnl
            || self.eta1.abs() < epsnl && self.eta2.abs() < epsnl
            || (zeta.abs() - eta.abs()).abs() < epsnl
            || self.eta1 < self.zeta1 && self.eta2 < self.zeta2
            || self.eta1 > self.zeta1 && self.eta2 > self.zeta2;
        Ok(comparable
            && (eta >= 2.0 * zeta && gap <= percent * (eta - zeta)
                || zeta >= eta && gap <= percent * zeta
                || zeta <= eta && eta <= 2.0 * zeta && gap <= percent * eta))
    }

    pub fn c0_value(&self) -> Result<f64> {
        self.done(self.cont_c0)
    }

    pub fn c1u_angle(&self) -> Result<f64> {
        self.done(self.cont_c1u)
    }

    pub fn c1v_angle(&self) -> Result<f64> {
        self.done(self.cont_c1v)
    }

    pub fn c2u_angle(&self) -> Result<f64> {
        self.done(self.cont_c2u)
    }

    pub fn c2v_angle(&self) -> Result<f64> {
        self.done(self.cont_c2v)
    }

    pub fn g1_angle(&self) -> Result<f64> {
        self.done(self.cont_g1)
    }

    pub fn c1u_ratio(&self) -> Result<f64> {
        self.done(self.lambda1u)
    }

    pub fn c2u_ratio(&self) -> Result<f64> {
        self.done(self.lambda2u)
    }

    pub fn c1v_ratio(&self) -> Result<f64> {
        self.done(self.lambda1v)
    }

    pub fn c2v_ratio(&self) -> Result<f64> {
        self.done(self.lambda2v)
    }

    pub fn g2_curvature_gap(&self) -> Result<f64> {
        self.done(self.gap)
    }
}
