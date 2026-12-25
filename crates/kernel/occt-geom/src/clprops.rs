// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomLProp_CLProps (GeomLProp_CLProps.hxx, LProp_CurveUtils.hxx): tangent, curvature, normal and centre of curvature
//! of a curve at one of its parameters.

use occt_gp::{Dir, Pnt, Vec3};

use crate::curve::{GeomCurve, HCurve};
use crate::error::{Error, Result};
use crate::types::{CurveD1, CurveD2, CurveD3};

/// What `GeomLProp_CLPropsBase` asks of a curve: a Geom_Curve, or an adaptor of a crate above this one.
pub trait LPropCurve: Clone {
    fn first_parameter(&self) -> f64;
    fn last_parameter(&self) -> f64;
    fn d0(&self, u: f64) -> Result<Pnt>;
    fn d1(&self, u: f64) -> Result<CurveD1>;
    fn d2(&self, u: f64) -> Result<CurveD2>;
    fn d3(&self, u: f64) -> Result<CurveD3>;
}

impl LPropCurve for HCurve {
    fn first_parameter(&self) -> f64 {
        GeomCurve::first_parameter(&**self)
    }
    fn last_parameter(&self) -> f64 {
        GeomCurve::last_parameter(&**self)
    }
    fn d0(&self, u: f64) -> Result<Pnt> {
        GeomCurve::d0(&**self, u)
    }
    fn d1(&self, u: f64) -> Result<CurveD1> {
        GeomCurve::d1(&**self, u)
    }
    fn d2(&self, u: f64) -> Result<CurveD2> {
        GeomCurve::d2(&**self, u)
    }
    fn d3(&self, u: f64) -> Result<CurveD3> {
        GeomCurve::d3(&**self, u)
    }
}

/// LProp_Status
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Status {
    Undecided,
    Undefined,
    Defined,
}

/// GeomLProp_CLProps, and BRepLProp_CLProps on a BRepAdaptor_Curve.
#[derive(Clone, Debug)]
pub struct CLProps<C = HCurve> {
    curve: C,
    u: f64,
    der_order: i32,
    lin_tol: f64,
    pnt: Pnt,
    deriv: [Vec3; 3],
    curvature: f64,
    tangent_status: Status,
    /// The order of the first derivative that is not null.
    significant: i32,
}

impl<C: LPropCurve> CLProps<C> {
    /// GeomLProp_CLProps(C, N, Resolution): derivatives up to the order `n` are computed together, `resolution` says
    /// which vectors are null. Call [`CLProps::set_parameter`] next.
    pub fn new(curve: &C, n: i32, resolution: f64) -> Self {
        CLProps {
            curve: curve.clone(),
            u: f64::MAX,
            der_order: n,
            lin_tol: resolution,
            pnt: Pnt::default(),
            deriv: [Vec3::default(); 3],
            curvature: 0.0,
            tangent_status: Status::Undecided,
            significant: 0,
        }
    }

    /// GeomLProp_CLProps(C, U, N, Resolution)
    pub fn at(curve: &C, u: f64, n: i32, resolution: f64) -> Result<Self> {
        let mut p = Self::new(curve, n, resolution);
        p.set_parameter(u)?;
        Ok(p)
    }

    /// LProp_CurveUtils::EvalDerivatives
    fn eval(&mut self) -> Result<()> {
        match self.der_order {
            0 => self.pnt = self.curve.d0(self.u)?,
            1 => {
                let d = self.curve.d1(self.u)?;
                (self.pnt, self.deriv[0]) = (d.p, d.d1);
            }
            2 => {
                let d = self.curve.d2(self.u)?;
                (self.pnt, self.deriv[0], self.deriv[1]) = (d.p, d.d1, d.d2);
            }
            3 => {
                let d = self.curve.d3(self.u)?;
                (self.pnt, self.deriv) = (d.p, [d.d1, d.d2, d.d3]);
            }
            _ => {}
        }
        Ok(())
    }

    /// SetParameter(U)
    pub fn set_parameter(&mut self, u: f64) -> Result<()> {
        self.u = u;
        self.eval()?;
        self.tangent_status = Status::Undecided;
        Ok(())
    }

    pub fn value(&self) -> &Pnt {
        &self.pnt
    }

    /// LProp_CurveUtils::EnsureDeriv: a higher order computes all derivatives again.
    fn derivative(&mut self, order: i32) -> Result<Vec3> {
        if self.der_order < order {
            self.der_order = order;
            self.eval()?;
        }
        Ok(self.deriv[order as usize - 1])
    }

    pub fn d1(&mut self) -> Result<Vec3> {
        self.derivative(1)
    }

    pub fn d2(&mut self) -> Result<Vec3> {
        self.derivative(2)
    }

    pub fn d3(&mut self) -> Result<Vec3> {
        self.derivative(3)
    }

    /// Is one of the first three derivatives not null?
    pub fn is_tangent_defined(&mut self) -> Result<bool> {
        match self.tangent_status {
            Status::Undefined => return Ok(false),
            Status::Defined => return Ok(true),
            Status::Undecided => {}
        }
        let tol_sq = self.lin_tol * self.lin_tol;
        for order in 1..=3 {
            if self.derivative(order)?.square_magnitude() > tol_sq {
                self.significant = order;
                self.tangent_status = Status::Defined;
                return Ok(true);
            }
        }
        self.tangent_status = Status::Undefined;
        Ok(false)
    }

    /// Tangent(D). LProp_NotDefined when there is none.
    pub fn tangent(&mut self) -> Result<Dir> {
        if !self.is_tangent_defined()? {
            return Err(Error::Failure("LProp_NotDefined"));
        }
        if self.significant == 1 {
            return Ok(Dir::from_vec(self.deriv[0])?);
        }
        // A derivative of a higher order has the direction of the curve or the other one: a chord tells.
        const DIVISION_FACTOR: f64 = 1.0e-3;
        const MIN_STEP: f64 = 1.0e-7;
        let usup = self.curve.last_parameter();
        let uinf = self.curve.first_parameter();
        let du = if usup >= f64::MAX || uinf <= f64::MIN { 0.0 } else { usup - uinf };
        let delta = f64::max(du * DIVISION_FACTOR, MIN_STEP);
        let mut v = self.deriv[self.significant as usize - 1];
        let other = if self.u - uinf < delta { self.u + delta } else { self.u - delta };
        let p1 = self.curve.d0(self.u.min(other))?;
        let p2 = self.curve.d0(self.u.max(other))?;
        if v.dot(&Vec3::from_points(&p1, &p2)) < 0.0 {
            v = v.reversed();
        }
        Ok(Dir::from_vec(v)?)
    }

    /// Curvature(): RealLast where the first derivative is null.
    pub fn curvature(&mut self) -> Result<f64> {
        self.is_tangent_defined()?;
        if self.significant > 1 {
            return Ok(f64::MAX);
        }
        self.curvature = compute_curvature(&self.deriv[0], &self.deriv[1], self.lin_tol * self.lin_tol);
        Ok(self.curvature)
    }

    /// Normal(N). LProp_NotDefined where the curvature is null or infinite.
    pub fn normal(&mut self) -> Result<Dir> {
        let curvature = self.curvature()?;
        if curvature == f64::MAX || curvature.abs() <= self.lin_tol {
            return Err(Error::Failure("CLProps::Normal(): Curvature is null or infinity"));
        }
        Ok(Dir::from_vec(self.toward_centre())?)
    }

    /// CentreOfCurvature(P). LProp_NotDefined where the curvature is null.
    pub fn centre_of_curvature(&mut self) -> Result<Pnt> {
        if self.curvature()?.abs() <= self.lin_tol {
            return Err(Error::Failure("LProp_NotDefined"));
        }
        let mut norm = self.toward_centre();
        // gp_Vec::Normalize does not test in the release build.
        norm.divide(norm.magnitude());
        norm.divide(self.curvature);
        Ok(self.pnt.translated(&norm))
    }

    /// D2 (D1 . D1) - D1 (D1 . D2)
    fn toward_centre(&self) -> Vec3 {
        let (d1, d2) = (&self.deriv[0], &self.deriv[1]);
        d2.multiplied(d1.dot(d1)).subtracted(&d1.multiplied(d1.dot(d2)))
    }
}

/// LProp_CurveUtils::ComputeCurvature
fn compute_curvature(d1: &Vec3, d2: &Vec3, tol_sq: f64) -> f64 {
    let dd1 = d1.square_magnitude();
    let dd2 = d2.square_magnitude();
    if dd2 <= tol_sq {
        return 0.0;
    }
    let n = d1.cross_square_magnitude(d2);
    let t = n / dd1 / dd2;
    if t <= tol_sq {
        return 0.0;
    }
    n.sqrt() / dd1 / dd1.sqrt()
}
