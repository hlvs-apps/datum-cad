// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Approx_Curve2d (TKGeomBase/Approx): a 2D curve as a B-spline with one tolerance for U and one for V. Approx_Curve3d
//! is GeomConvert_ApproxCurve of occt-convert.

use crate::adv_approx::{ApproxAFunction, PrefAndRec};
use crate::error::Result;
use occt_brepadaptor::Curve2dAdaptor;
use occt_convert::approx_curve::Eval;
use occt_geom::geom2d::BSplineCurve2d;
use occt_geom::Shape;
use occt_gp::{precision, Pnt2d};

pub use occt_convert::approx_curve::GeomConvertApproxCurve as ApproxCurve3d;

/// Approx_Curve2d
#[derive(Clone, Debug)]
pub struct ApproxCurve2d {
    curve: Option<BSplineCurve2d>,
    is_done: bool,
    has_result: bool,
    max_error_u: f64,
    max_error_v: f64,
    /// Not in OCCT: evaluator calls (the iteration count).
    pub evaluator_calls: usize,
}

impl ApproxCurve2d {
    /// Approx_Curve2d(C2D, First, Last, TolU, TolV, Continuity, MaxDegree, MaxSegments). As in OCCT the C2/C3
    /// breaks are those of the whole adaptor (its Trim result is discarded).
    pub fn new(c2d: &Curve2dAdaptor, first: f64, last: f64, tol_u: f64, tol_v: f64, continuity: Shape, max_degree: i32, max_segments: i32) -> Result<Self> {
        // OCCT: C2D->Trim(First, Last, PConfusion) with the result unused (it can still throw).
        let _ = c2d.trim(first, last, precision::p_confusion())?;
        let c2 = c2d.intervals(Shape::C2)?;
        let c3 = c2d.intervals(Shape::C3)?;
        let cut = PrefAndRec::new(&c2, &c3, 5.)?;
        let mut ev = Eval::new(c2d, first, last);
        let a = ApproxAFunction::with_cutting(2, 0, 0, &[tol_u, tol_v], &[], &[], first, last, continuity, max_degree, max_segments, &mut ev, &cut)?;
        let mut r = ApproxCurve2d {
            curve: None,
            is_done: a.is_done(),
            has_result: a.has_result(),
            max_error_u: 0.,
            max_error_v: 0.,
            evaluator_calls: ev.calls,
        };
        if r.has_result {
            let pu = a.poles1d(1);
            let pv = a.poles1d(2);
            let poles: Vec<Pnt2d> = pu.iter().zip(&pv).map(|(&u, &v)| Pnt2d::new(u, v)).collect();
            r.curve = Some(BSplineCurve2d::new(poles, a.knots().to_vec(), a.multiplicities().to_vec(), a.degree(), false)?);
            r.max_error_u = a.max_error(1, 1)?;
            r.max_error_v = a.max_error(1, 2)?;
        }
        Ok(r)
    }
    pub fn curve(&self) -> Option<&BSplineCurve2d> {
        self.curve.as_ref()
    }
    pub fn is_done(&self) -> bool {
        self.is_done
    }
    pub fn has_result(&self) -> bool {
        self.has_result
    }
    pub fn max_error_2d_u(&self) -> f64 {
        self.max_error_u
    }
    pub fn max_error_2d_v(&self) -> f64 {
        self.max_error_v
    }
}
