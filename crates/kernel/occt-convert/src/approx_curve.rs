// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomConvert_ApproxCurve and Geom2dConvert_ApproxCurve (ModelingData/TKGeomBase): a curve, or an adaptor of one, as
//! a B-spline within a tolerance, by AdvApprox, which cuts at the C2 breaks first and then at the C3 breaks.
//! Approx_Curve3d (TKGeomBase/Approx) is the same code as GeomConvert_ApproxCurve.

use crate::adv_approx::{ApproxAFunction, EvaluatorFunction, PrefAndRec};
use crate::{Error, Result};
use occt_geom::geom2d::{BSplineCurve2d, HCurve2d};
use occt_geom::{BSplineCurve, Geom2dAdaptorCurve, GeomAdaptorCurve, HCurve, Shape};

/// What the approximation asks of an Adaptor3d_Curve (D is 3) or of an Adaptor2d_Curve2d (D is 2).
pub trait Approximated<const D: usize>: Clone {
    type Error: From<Error>;
    fn range(&self) -> (f64, f64);
    fn breaks(&self, s: Shape) -> std::result::Result<Vec<f64>, Self::Error>;
    fn part(&self, first: f64, last: f64) -> std::result::Result<Self, Self::Error>;
    /// Value, and the last vector of D1 and D2.
    fn derivative(&self, u: f64, order: i32) -> std::result::Result<[f64; D], Self::Error>;
}

/// The methods of [`Approximated`] for an adaptor with the usual names.
#[macro_export]
macro_rules! approximated {
    ($adaptor:ty, $d:literal, $error:ty, $($x:ident),+) => {
        impl $crate::approx_curve::Approximated<$d> for $adaptor {
            type Error = $error;
            fn range(&self) -> (f64, f64) {
                (self.first_parameter(), self.last_parameter())
            }
            fn breaks(&self, s: occt_geom::Shape) -> std::result::Result<Vec<f64>, $error> {
                self.intervals(s)
            }
            fn part(&self, first: f64, last: f64) -> std::result::Result<Self, $error> {
                self.trim(first, last, occt_gp::precision::p_confusion())
            }
            fn derivative(&self, u: f64, order: i32) -> std::result::Result<[f64; $d], $error> {
                Ok(match order {
                    0 => {
                        let p = self.value(u)?;
                        [$(p.$x()),+]
                    }
                    1 => {
                        let v = self.d1(u)?.d1;
                        [$(v.$x()),+]
                    }
                    _ => {
                        let v = self.d2(u)?.d2;
                        [$(v.$x()),+]
                    }
                })
            }
        }
    };
}
mod adaptors {
    use occt_geom::{Error, Geom2dAdaptorCurve, GeomAdaptorCurve};
    approximated!(GeomAdaptorCurve, 3, Error, x, y, z);
    approximated!(Geom2dAdaptorCurve, 2, Error, x, y);
}

/// GeomConvert_ApproxCurve_Eval, Geom2dConvert_ApproxCurve_Eval, Approx_Curve3d_Eval and Approx_Curve2d_Eval.
pub struct Eval<const D: usize, A> {
    curve: A,
    range: [f64; 2],
    pub calls: usize,
}

impl<const D: usize, A: Approximated<D>> Eval<D, A> {
    pub fn new(curve: &A, first: f64, last: f64) -> Self {
        Eval { curve: curve.clone(), range: [first, last], calls: 0 }
    }
}

impl<const D: usize, A: Approximated<D>> EvaluatorFunction for Eval<D, A> {
    type Error = A::Error;
    fn evaluate(
        &mut self,
        dimension: i32,
        start_end: [f64; 2],
        parameter: f64,
        order: i32,
        result: &mut [f64],
    ) -> std::result::Result<i32, A::Error> {
        self.calls += 1;
        let mut code = i32::from(dimension != D as i32);
        if D == 2 && (parameter < start_end[0] || parameter > start_end[1]) {
            code = 2;
        }
        if start_end != self.range {
            self.curve = self.curve.part(start_end[0], start_end[1])?;
            self.range = start_end;
        }
        if (0..=2).contains(&order) {
            result[..D].copy_from_slice(&self.curve.derivative(parameter, order)?);
        } else {
            result[..D].fill(0.);
            code = 3;
        }
        Ok(code)
    }
}

/// Approximate: what AdvApprox makes of a curve, and how often it asked for a point.
fn approximate<const D: usize, A: Approximated<D>>(
    curve: &A,
    tolerance: f64,
    order: Shape,
    max_segments: i32,
    max_degree: i32,
) -> std::result::Result<(ApproxAFunction, usize), A::Error> {
    let (first, last) = curve.range();
    let cut = PrefAndRec::new(&curve.breaks(Shape::C2)?, &curve.breaks(Shape::C3)?, 5.)?;
    let mut f = Eval::new(curve, first, last);
    let (in_2d, in_3d, t) = (i32::from(D == 2), i32::from(D == 3), [tolerance]);
    let a = ApproxAFunction::with_cutting(
        0, in_2d, in_3d, &[], &t, &t, first, last, order, max_degree, max_segments, &mut f, &cut,
    )?;
    Ok((a, f.calls))
}

macro_rules! approx_curve {
    ($name:ident, $doc:literal, $d:literal, $curve:ty, $geom:ty, $adaptor:ty, $from:ident, $poles:ident) => {
        #[doc = $doc]
        #[derive(Clone, Debug)]
        pub struct $name {
            curve: Option<$curve>,
            is_done: bool,
            has_result: bool,
            max_error: f64,
            /// Not in OCCT: how often the curve was asked for a point or a derivative.
            pub evaluator_calls: usize,
        }

        impl $name {
            /// The constructor with a Geom curve.
            pub fn $from(curve: &$geom, tolerance: f64, order: Shape, max_segments: i32, max_degree: i32) -> Result<Self> {
                Self::new(&<$adaptor>::new(curve)?, tolerance, order, max_segments, max_degree)
            }
            /// The constructor with an adaptor.
            pub fn new<A: Approximated<$d>>(
                curve: &A,
                tolerance: f64,
                order: Shape,
                max_segments: i32,
                max_degree: i32,
            ) -> std::result::Result<Self, A::Error> {
                let (a, evaluator_calls) = approximate(curve, tolerance, order, max_segments, max_degree)?;
                let (is_done, has_result) = (a.is_done(), a.has_result());
                let (mut curve, mut max_error) = (None, 0.);
                if has_result {
                    let (knots, mults) = (a.knots().to_vec(), a.multiplicities().to_vec());
                    curve = Some(<$curve>::new(a.$poles(1), knots, mults, a.degree(), false)?);
                    max_error = a.max_error($d, 1)?;
                }
                Ok($name { curve, is_done, has_result, max_error, evaluator_calls })
            }
            pub fn curve(&self) -> Option<&$curve> {
                self.curve.as_ref()
            }
            pub fn into_curve(self) -> Option<$curve> {
                self.curve
            }
            pub fn is_done(&self) -> bool {
                self.is_done
            }
            pub fn has_result(&self) -> bool {
                self.has_result
            }
            pub fn max_error(&self) -> f64 {
                self.max_error
            }
        }
    };
}
approx_curve!(
    GeomConvertApproxCurve,
    "GeomConvert_ApproxCurve and Approx_Curve3d.",
    3,
    BSplineCurve,
    HCurve,
    GeomAdaptorCurve,
    from_curve,
    poles
);
approx_curve!(
    ApproxCurve2dConvert,
    "Geom2dConvert_ApproxCurve.",
    2,
    BSplineCurve2d,
    HCurve2d,
    Geom2dAdaptorCurve,
    from_geom,
    poles2d
);
