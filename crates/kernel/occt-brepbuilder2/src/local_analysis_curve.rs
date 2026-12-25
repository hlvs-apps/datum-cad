// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `LocalAnalysis_CurveContinuity.{hxx,cxx}` (TKGeomAlgo): how two curves go on into each other at a point.

use std::f64::consts::PI;

use occt_geom::lprop::CLProps;
use occt_geom::{HCurve, Shape};

use crate::error::{Error, Result};
use crate::local_analysis::{acute, StatusErrorType};

/// The limits: C++ defaults 1.0e-3 each, `percent` 0.01, `maxlen` 10000. `eps_nul` has no default there.
#[derive(Clone, Copy, Debug)]
pub struct CurveLimits {
    /// A shorter derivative counts as null.
    pub eps_nul: f64,
    pub eps_c0: f64,
    pub eps_c1: f64,
    pub eps_c2: f64,
    pub eps_g1: f64,
    pub eps_g2: f64,
    pub percent: f64,
    pub maxlen: f64,
}

impl CurveLimits {
    pub fn new(eps_nul: f64) -> Self {
        Self {
            eps_nul,
            eps_c0: 1.0e-3,
            eps_c1: 1.0e-3,
            eps_c2: 1.0e-3,
            eps_g1: 1.0e-3,
            eps_g2: 1.0e-3,
            percent: 0.01,
            maxlen: 10000.0,
        }
    }
}

/// `LocalAnalysis_CurveContinuity`
#[derive(Clone, Debug)]
pub struct CurveContinuity {
    limits: CurveLimits,
    type_cont: Shape,
    is_done: bool,
    error_status: Option<StatusErrorType>,
    cont_c0: f64,
    cont_c1: f64,
    cont_c2: f64,
    cont_g1: f64,
    cont_g2: f64,
    courb_c1: f64,
    courb_c2: f64,
    g2_variation: f64,
    lambda1: f64,
    lambda2: f64,
}

impl CurveContinuity {
    /// `LocalAnalysis_CurveContinuity(Curv1, u1, Curv2, u2, Order, ..)`
    pub fn new(curv1: &HCurve, u1: f64, curv2: &HCurve, u2: f64, order: Shape, limits: CurveLimits) -> Result<Self> {
        let mut r = Self {
            limits,
            type_cont: order,
            is_done: true,
            error_status: None,
            cont_c0: 0.0,
            cont_c1: 0.0,
            cont_c2: 0.0,
            cont_g1: 0.0,
            cont_g2: 0.0,
            courb_c1: 0.0,
            courb_c2: 0.0,
            g2_variation: 0.0,
            lambda1: 0.0,
            lambda2: 0.0,
        };
        let n = match order {
            Shape::C0 => 0,
            Shape::C1 | Shape::G1 => 1,
            Shape::C2 | Shape::G2 => 2,
            _ => return Ok(r),
        };
        let mut c1 = CLProps::at(curv1, u1, n, limits.eps_nul)?;
        let mut c2 = CLProps::at(curv2, u2, n, limits.eps_nul)?;
        r.cont_c0 = c1.value().distance(c2.value());
        match order {
            Shape::C1 => r.curv_c1(&mut c1, &mut c2)?,
            Shape::C2 => {
                r.curv_c1(&mut c1, &mut c2)?;
                r.curv_c2(&mut c1, &mut c2)?;
            }
            Shape::G1 => r.curv_g1(&mut c1, &mut c2)?,
            Shape::G2 => {
                r.curv_g1(&mut c1, &mut c2)?;
                r.curv_g2(&mut c1, &mut c2)?;
            }
            _ => {}
        }
        Ok(r)
    }

    fn fail(&mut self, e: StatusErrorType) {
        self.is_done = false;
        self.error_status = Some(e);
    }

    /// `CurvC1`
    fn curv_c1(&mut self, curv1: &mut CLProps, curv2: &mut CLProps) -> Result<()> {
        let (v1, v2) = (curv1.d1()?, curv2.d1()?);
        let (norm1, norm2) = (v1.magnitude(), v2.magnitude());
        if norm1 > self.limits.eps_nul && norm2 > self.limits.eps_nul {
            self.lambda1 = if norm1 >= norm2 { norm2 / norm1 } else { norm1 / norm2 };
            self.cont_c1 = acute(v1.angle(&v2)?);
        } else {
            self.fail(StatusErrorType::NullFirstDerivative);
        }
        Ok(())
    }

    /// `CurvC2`
    fn curv_c2(&mut self, curv1: &mut CLProps, curv2: &mut CLProps) -> Result<()> {
        let (v1, v2) = (curv1.d1()?, curv2.d1()?);
        let (v12, v22) = (curv1.d2()?, curv2.d2()?);
        let (norm1, norm2) = (v1.magnitude(), v2.magnitude());
        let (norm12, norm22) = (v12.magnitude(), v22.magnitude());
        let eps = self.limits.eps_nul;
        if !(norm1 > eps && norm2 > eps) {
            self.fail(StatusErrorType::NullFirstDerivative);
        } else if !(norm12 > eps && norm22 > eps) {
            self.fail(StatusErrorType::NullSecondDerivative);
        } else {
            (self.lambda1, self.lambda2) =
                if norm1 >= norm2 { (norm2 / norm1, norm22 / norm12) } else { (norm1 / norm2, norm12 / norm22) };
            self.cont_c2 = acute(v12.angle(&v22)?);
        }
        Ok(())
    }

    /// `CurvG1`
    fn curv_g1(&mut self, curv1: &mut CLProps, curv2: &mut CLProps) -> Result<()> {
        if curv1.is_tangent_defined()? && curv2.is_tangent_defined()? {
            self.cont_g1 = acute(curv1.tangent()?.angle(&curv2.tangent()?));
        } else {
            self.fail(StatusErrorType::TangentNotDefined);
        }
        Ok(())
    }

    /// `CurvG2`
    fn curv_g2(&mut self, curv1: &mut CLProps, curv2: &mut CLProps) -> Result<()> {
        let epscrb = 8.0 * self.limits.eps_c0 / (self.limits.maxlen * self.limits.maxlen);
        if curv1.is_tangent_defined()? && curv2.is_tangent_defined()? {
            self.courb_c1 = curv1.curvature()?;
            self.courb_c2 = curv2.curvature()?;
            if self.courb_c1.abs() > epscrb && self.courb_c2.abs() > epscrb {
                self.cont_g2 = acute(curv1.normal()?.angle(&curv2.normal()?));
                self.g2_variation = (self.courb_c1 - self.courb_c2).abs() / (self.courb_c1 * self.courb_c2).sqrt();
            } else {
                self.fail(StatusErrorType::NormalNotDefined);
            }
        } else {
            self.fail(StatusErrorType::TangentNotDefined);
        }
        Ok(())
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }

    /// `StatusError()`: why it is not done.
    pub fn status_error(&self) -> Option<StatusErrorType> {
        self.error_status
    }

    fn done<T>(&self, v: T) -> Result<T> {
        if self.is_done {
            Ok(v)
        } else {
            Err(Error::NotDone("LocalAnalysis_CurveContinuity"))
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
        Ok(self.is_c0()? && (self.cont_c1 <= eps || (self.cont_c1 - PI).abs() <= eps))
    }

    pub fn is_c2(&self) -> Result<bool> {
        if !self.is_c1()? {
            return Ok(false);
        }
        let (e1, e2) = (self.limits.eps_c1, self.limits.eps_c2);
        if !(self.cont_c2 <= e2 || (self.cont_c2 - PI).abs() <= e2) {
            return Ok(false);
        }
        let epsil1 = 0.5 * e1 * e1 * self.lambda1;
        let epsil2 = 0.5 * e2 * e2 * self.lambda2;
        Ok((self.lambda1 * self.lambda1 - self.lambda2).abs() <= epsil1 * epsil1 + epsil2)
    }

    pub fn is_g1(&self) -> Result<bool> {
        let eps = self.limits.eps_g1;
        Ok(self.is_c0()? && (self.cont_g1 <= eps || (self.cont_g1 - PI).abs() <= eps))
    }

    pub fn is_g2(&self) -> Result<bool> {
        if !self.is_g1()? {
            return Ok(false);
        }
        let crbinf = 1.0 / self.limits.eps_c0;
        let crbnul = 8.0 * self.limits.eps_c0 / (self.limits.maxlen * self.limits.maxlen);
        // 0: no curvature, 1: a finite one, 2: an infinite one.
        let state = |c: f64| {
            if c > crbinf {
                2
            } else if c < crbnul {
                0
            } else {
                1
            }
        };
        let (ieta1, ieta2) = (state(self.courb_c1), state(self.courb_c2));
        if ieta1 != ieta2 {
            return Ok(false);
        }
        if ieta1 != 1 {
            return Ok(true);
        }
        let turns = (self.cont_g2 + self.limits.eps_g2) / PI;
        // `RealPart`: the part after the point.
        let eps = (turns.trunc() - turns).abs() * PI;
        Ok((eps - self.limits.eps_g2).abs() < self.limits.eps_g2 && self.g2_variation < self.limits.percent)
    }

    pub fn c0_value(&self) -> Result<f64> {
        self.done(self.cont_c0)
    }

    pub fn c1_angle(&self) -> Result<f64> {
        self.done(self.cont_c1)
    }

    pub fn c2_angle(&self) -> Result<f64> {
        self.done(self.cont_c2)
    }

    pub fn g1_angle(&self) -> Result<f64> {
        self.done(self.cont_g1)
    }

    pub fn g2_angle(&self) -> Result<f64> {
        self.done(self.cont_g2)
    }

    pub fn c1_ratio(&self) -> Result<f64> {
        self.done(self.lambda1)
    }

    pub fn c2_ratio(&self) -> Result<f64> {
        self.done(self.lambda2)
    }

    pub fn g2_curvature_variation(&self) -> Result<f64> {
        self.done(self.g2_variation)
    }
}
