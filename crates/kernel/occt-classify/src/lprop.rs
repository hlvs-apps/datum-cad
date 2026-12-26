// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomLProp_CLPropsBase in 2D (GeomLProp_CLProps.hxx, LProp_CurveUtils.hxx): local properties of a curve (tangent,
//! curvature, normal). [`CLPropsBase2d`] keeps no curve: every call names it (HLRBRep_CLProps, which outlives its
//! curves). [`CLProps2d`] is GeomLProp_CLProps2d, on a Geom2d curve, as BRepClass_Intersector::LocalGeometry uses it.
//! The derivatives come from the curve itself
//! (Geom2d_Curve::D1/D2/D3, not an adaptor), and asking for a higher order re-evaluates every derivative at that order
//! (EnsureDeriv), as OCCT does: Curvature then reads the D1/D2 of the last evaluation.

use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_gp::{Dir2d, Pnt2d, Vec2d};

use occt_gp::precision::REAL_LAST;

use crate::util::dir2d_nc;
use crate::{Error, Result};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Status {
    Undecided,
    Undefined,
    Defined,
}

/// The curve interface of LProp_CurveUtils (`Access`).
pub trait LPropCurve2d {
    fn first_parameter(&self) -> f64;
    fn last_parameter(&self) -> f64;
    fn d0(&self, u: f64) -> Result<Pnt2d>;
    /// EvalDerivatives: the point and as many derivatives as `order` says.
    fn derive(&self, u: f64, order: i32, pnt: &mut Pnt2d, deriv: &mut [Vec2d; 3]) -> Result<()>;
}

impl LPropCurve2d for HCurve2d {
    fn first_parameter(&self) -> f64 {
        GeomCurve2d::first_parameter(&**self)
    }
    fn last_parameter(&self) -> f64 {
        GeomCurve2d::last_parameter(&**self)
    }
    fn d0(&self, u: f64) -> Result<Pnt2d> {
        Ok(GeomCurve2d::d0(&**self, u)?)
    }
    fn derive(&self, u: f64, order: i32, pnt: &mut Pnt2d, deriv: &mut [Vec2d; 3]) -> Result<()> {
        let c = &**self;
        match order {
            0 => *pnt = GeomCurve2d::d0(c, u)?,
            1 => {
                let r = c.d1(u)?;
                *pnt = r.p;
                deriv[0] = r.d1;
            }
            2 => {
                let r = c.d2(u)?;
                *pnt = r.p;
                deriv[0] = r.d1;
                deriv[1] = r.d2;
            }
            3 => {
                let r = c.d3(u)?;
                *pnt = r.p;
                deriv[0] = r.d1;
                deriv[1] = r.d2;
                deriv[2] = r.d3;
            }
            _ => {}
        }
        Ok(())
    }
}

/// GeomLProp_CLPropsBase(N, Resolution)
#[derive(Clone, Debug)]
pub struct CLPropsBase2d {
    u: f64,
    der_order: i32,
    cn: i32,
    lin_tol: f64,
    pnt: Pnt2d,
    deriv: [Vec2d; 3],
    curvature: f64,
    tangent_status: Status,
    sig_order: i32,
}

impl CLPropsBase2d {
    pub fn new(n: i32, resolution: f64) -> Self {
        CLPropsBase2d {
            u: REAL_LAST,
            der_order: n,
            cn: 4,
            lin_tol: resolution,
            pnt: Pnt2d::default(),
            deriv: [Vec2d::default(); 3],
            curvature: 0.0,
            tangent_status: Status::Undecided,
            sig_order: 0,
        }
    }

    fn eval<C: LPropCurve2d + ?Sized>(&mut self, c: &C, order: i32) -> Result<()> {
        c.derive(self.u, order, &mut self.pnt, &mut self.deriv)
    }

    /// SetParameter(U)
    pub fn set_parameter<C: LPropCurve2d + ?Sized>(&mut self, c: &C, u: f64) -> Result<()> {
        self.u = u;
        self.eval(c, self.der_order)?;
        self.tangent_status = Status::Undecided;
        Ok(())
    }

    /// EnsureDeriv: raise the evaluation order to `req` (re-evaluating everything) and return that derivative.
    fn ensure<C: LPropCurve2d + ?Sized>(&mut self, c: &C, req: i32) -> Result<Vec2d> {
        if self.der_order < req {
            self.der_order = req;
            self.eval(c, req)?;
        }
        Ok(self.deriv[req as usize - 1])
    }

    /// IsTangentDefined()
    pub fn is_tangent_defined<C: LPropCurve2d + ?Sized>(&mut self, c: &C) -> Result<bool> {
        if self.tangent_status == Status::Undefined {
            return Ok(false);
        }
        if self.tangent_status >= Status::Defined {
            return Ok(true);
        }
        let tol_sq = self.lin_tol * self.lin_tol;
        let mut order = 0;
        while order < 4 {
            occt_parallel::tick();
            order += 1;
            if self.cn >= order {
                let v = match order {
                    1 => self.ensure(c, 1)?,
                    2 => self.ensure(c, 2)?,
                    3 => self.ensure(c, 3)?,
                    _ => {
                        self.tangent_status = Status::Undefined;
                        return Ok(false);
                    }
                };
                if v.square_magnitude() > tol_sq {
                    self.sig_order = order;
                    self.tangent_status = Status::Defined;
                    return Ok(true);
                }
            } else {
                self.tangent_status = Status::Undefined;
                return Ok(false);
            }
        }
        Ok(false)
    }

    /// Tangent(D): LProp_NotDefined when the tangent is not defined.
    pub fn tangent<C: LPropCurve2d + ?Sized>(&mut self, c: &C) -> Result<Dir2d> {
        if !self.is_tangent_defined(c)? {
            return Err(Error::LPropNotDefined);
        }
        if self.sig_order == 1 {
            let d = self.deriv[0];
            return Ok(dir2d_nc(d.x(), d.y()));
        }
        const DIVISION_FACTOR: f64 = 1.0e-3;
        const MIN_STEP: f64 = 1.0e-7;
        let usup = c.last_parameter();
        let uinf = c.first_parameter();
        let du = if usup >= REAL_LAST || uinf <= -REAL_LAST { 0.0 } else { usup - uinf };
        let delta = (du * DIVISION_FACTOR).max(MIN_STEP);
        let mut v = self.deriv[self.sig_order as usize - 1];
        let other = if self.u - uinf < delta { self.u + delta } else { self.u - delta };
        let p1 = c.d0(self.u.min(other))?;
        let p2 = c.d0(self.u.max(other))?;
        let chord = Vec2d::from_points(&p1, &p2);
        if v.dot(&chord) < 0.0 {
            v = v.reversed();
        }
        Ok(dir2d_nc(v.x(), v.y()))
    }

    /// Curvature(); RealLast() when the first significant derivative is not D1.
    pub fn curvature<C: LPropCurve2d + ?Sized>(&mut self, c: &C) -> Result<f64> {
        let _ = self.is_tangent_defined(c)?;
        if self.sig_order > 1 {
            return Ok(REAL_LAST);
        }
        let tol_sq = self.lin_tol * self.lin_tol;
        let d1 = self.deriv[0];
        let d2 = self.deriv[1];
        let dd1 = d1.square_magnitude();
        let dd2 = d2.square_magnitude();
        self.curvature = if dd2 <= tol_sq {
            0.0
        } else {
            let n = d1.cross_square_magnitude(&d2);
            let t = n / dd1 / dd2;
            if t <= tol_sq {
                0.0
            } else {
                n.sqrt() / dd1 / dd1.sqrt()
            }
        };
        Ok(self.curvature)
    }

    /// Value()
    pub fn value(&self) -> Pnt2d {
        self.pnt
    }

    /// CentreOfCurvature(P): LProp_NotDefined when the curvature is null.
    pub fn centre_of_curvature<C: LPropCurve2d + ?Sized>(&mut self, c: &C) -> Result<Pnt2d> {
        let k = self.curvature(c)?;
        if k.abs() <= self.lin_tol {
            return Err(Error::LPropNotDefined);
        }
        let (d1, d2) = (self.deriv[0], self.deriv[1]);
        let mut n = d2.multiplied(d1.dot(&d1)).subtracted(&d1.multiplied(d1.dot(&d2)));
        n.normalize()?;
        n.divide(k);
        Ok(self.pnt.translated(&n))
    }

    /// Normal(N): LProp_NotDefined when the curvature is null or infinite.
    pub fn normal<C: LPropCurve2d + ?Sized>(&mut self, c: &C) -> Result<Dir2d> {
        let k = self.curvature(c)?;
        if k == REAL_LAST || k.abs() <= self.lin_tol {
            return Err(Error::LPropNotDefined);
        }
        let d1 = self.deriv[0];
        let d2 = self.deriv[1];
        let a = d1.dot(&d1);
        let b = d1.dot(&d2);
        let n = d2.multiplied(a).subtracted(&d1.multiplied(b));
        Ok(dir2d_nc(n.x(), n.y()))
    }
}

/// GeomLProp_CLProps2d(C, U, N, Resolution)
pub struct CLProps2d<'a> {
    curve: &'a HCurve2d,
    base: CLPropsBase2d,
}

impl<'a> CLProps2d<'a> {
    pub fn new(curve: &'a HCurve2d, u: f64, n: i32, resolution: f64) -> Result<Self> {
        let mut base = CLPropsBase2d::new(n, resolution);
        base.set_parameter(curve, u)?;
        Ok(CLProps2d { curve, base })
    }
    pub fn set_parameter(&mut self, u: f64) -> Result<()> {
        self.base.set_parameter(self.curve, u)
    }
    /// Value()
    pub fn value(&self) -> Pnt2d {
        self.base.value()
    }
    pub fn is_tangent_defined(&mut self) -> Result<bool> {
        self.base.is_tangent_defined(self.curve)
    }
    pub fn tangent(&mut self) -> Result<Dir2d> {
        self.base.tangent(self.curve)
    }
    pub fn curvature(&mut self) -> Result<f64> {
        self.base.curvature(self.curve)
    }
    /// CentreOfCurvature(P)
    pub fn centre_of_curvature(&mut self) -> Result<Pnt2d> {
        self.base.centre_of_curvature(self.curve)
    }
    pub fn normal(&mut self) -> Result<Dir2d> {
        self.base.normal(self.curve)
    }
}
