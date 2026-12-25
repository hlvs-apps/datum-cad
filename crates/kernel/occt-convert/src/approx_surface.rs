// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomConvert_ApproxSurface (TKGeomBase/GeomConvert): a surface as a B-spline surface within a tolerance, by
//! AdvApp2Var, cut at the C2 breaks first.

use std::cell::RefCell;

use occt_geom::{BSplineSurface, GeomAdaptorSurface, HSurface, Shape};
use occt_gp::Vec3;

use crate::adv_approx::PrefAndRec;
use crate::advapp2var::{ApproxAFunc2Var, EvalRequest, EvaluatorFunc2Var, IsoType, Tolerances};
use crate::Result;

/// What the approximation asks of an Adaptor3d_Surface.
pub trait ApproximatedSurface: Clone {
    /// The first U and V, and the last ones.
    fn range(&self) -> [[f64; 2]; 2];
    /// UIntervals or VIntervals.
    fn breaks(&self, along_u: bool, s: Shape) -> Result<Vec<f64>>;
    /// UTrim and VTrim.
    fn part(&self, u: [f64; 2], v: [f64; 2]) -> Result<Self>;
    /// Value, one vector of D1, D2 or D3, or DN. Of the third derivatives only the mixed ones are asked for.
    fn derivative(&self, u: f64, v: f64, nu: usize, nv: usize) -> Result<Vec3>;
}

/// The methods of [`ApproximatedSurface`] for an adaptor with the usual names; `$error` makes its errors ours.
#[macro_export]
macro_rules! approximated_surface {
    ($adaptor:ty, $error:expr) => {
        impl $crate::approx_surface::ApproximatedSurface for $adaptor {
            fn range(&self) -> [[f64; 2]; 2] {
                [[self.first_u_parameter(), self.first_v_parameter()], [self.last_u_parameter(), self.last_v_parameter()]]
            }
            fn breaks(&self, along_u: bool, s: occt_geom::Shape) -> occt_geom::Result<Vec<f64>> {
                if along_u { self.u_intervals(s) } else { self.v_intervals(s) }.map_err($error)
            }
            fn part(&self, u: [f64; 2], v: [f64; 2]) -> occt_geom::Result<Self> {
                let tol = occt_gp::precision::p_confusion();
                self.u_trim(u[0], u[1], tol).and_then(|s| s.v_trim(v[0], v[1], tol)).map_err($error)
            }
            fn derivative(&self, u: f64, v: f64, nu: usize, nv: usize) -> occt_geom::Result<occt_gp::Vec3> {
                match (nu, nv) {
                    (0, 0) => self.value(u, v).map(|p| occt_gp::Vec3::new(p.x(), p.y(), p.z())),
                    (1, 0) => self.d1(u, v).map(|d| d.d1u),
                    (0, 1) => self.d1(u, v).map(|d| d.d1v),
                    (2, 0) => self.d2(u, v).map(|d| d.d2u),
                    (1, 1) => self.d2(u, v).map(|d| d.d2uv),
                    (0, 2) => self.d2(u, v).map(|d| d.d2v),
                    (2, 1) => self.d3(u, v).map(|d| d.d3uuv),
                    (1, 2) => self.d3(u, v).map(|d| d.d3uvv),
                    _ => self.dn(u, v, nu as i32, nv as i32),
                }
                .map_err($error)
            }
        }
    };
}
approximated_surface!(GeomAdaptorSurface, |e| e);

/// GeomConvert_ApproxSurface_Eval. The adaptor is trimmed again at each call, and stays trimmed.
struct Eval<S> {
    adaptor: RefCell<S>,
}

impl<S: ApproximatedSurface> EvaluatorFunc2Var for Eval<S> {
    fn evaluate(&self, r: &EvalRequest, result: &mut [f64]) -> Result<i32> {
        let error_code = if r.dimension != 3 { 1 } else { 0 };
        let mut adaptor = self.adaptor.borrow_mut();
        *adaptor = adaptor.part(r.u_start_end, r.v_start_end)?;
        for (k, &par) in r.parameters.iter().enumerate() {
            let (u, v) = if r.favor_iso == 1 { (r.const_param, par) } else { (par, r.const_param) };
            // OCCT leaves the numbers as they are for a derivative that it does not know.
            if matches!((r.u_order, r.v_order), (3, 0) | (0, 3)) || r.u_order + r.v_order > 4 {
                continue;
            }
            let d = adaptor.derivative(u, v, r.u_order, r.v_order)?;
            let at = k * r.dimension;
            result[at..at + 3].copy_from_slice(&[d.x(), d.y(), d.z()]);
        }
        Ok(error_code)
    }
}

/// GeomConvert_ApproxSurface.
#[derive(Clone, Debug)]
pub struct ApproxSurface {
    surface: Option<BSplineSurface>,
    max_error: f64,
    is_done: bool,
    has_result: bool,
}

impl ApproxSurface {
    /// GeomConvert_ApproxSurface(Surf, Tol3d, UContinuity, VContinuity, MaxDegU, MaxDegV, MaxSegments, PrecisCode)
    pub fn new(
        surf: &HSurface,
        tol3d: f64,
        cont: [Shape; 2],
        max_deg: [usize; 2],
        max_segments: usize,
        precis_code: i32,
    ) -> Result<ApproxSurface> {
        Self::of_adaptor(&GeomAdaptorSurface::new(surf)?, tol3d, cont, max_deg, max_segments, precis_code)
    }

    /// The constructor on an Adaptor3d_Surface: GeomConvert_ApproxSurface::Approximate.
    pub fn of_adaptor<S: ApproximatedSurface>(
        surf: &S,
        tol3d: f64,
        cont: [Shape; 2],
        max_deg: [usize; 2],
        max_segments: usize,
        precis_code: i32,
    ) -> Result<ApproxSurface> {
        let [first, last] = surf.range();
        let u_dec = PrefAndRec::new(&surf.breaks(true, Shape::C2)?, &surf.breaks(true, Shape::C3)?, 5.)?;
        let v_dec = PrefAndRec::new(&surf.breaks(false, Shape::C2)?, &surf.breaks(false, Shape::C3)?, 5.)?;
        let tolerances =
            Tolerances { nb_sub_spaces: [0, 0, 1], inside: [&[], &[], &[tol3d]], on_front: [&[], &[], &[[tol3d; 4]]] };
        let eval = Eval { adaptor: RefCell::new(surf.clone()) };
        let approx = ApproxAFunc2Var::new(
            &tolerances,
            first,
            last,
            IsoType::IsoV,
            cont,
            precis_code,
            max_deg,
            max_segments,
            &eval,
            None,
            &u_dec,
            &v_dec,
        )?;
        let has_result = approx.has_result();
        Ok(ApproxSurface {
            surface: if has_result { Some(approx.surface(1)?.clone()) } else { None },
            max_error: if has_result { approx.max_error(3, 1)? } else { 0. },
            is_done: approx.is_done(),
            has_result,
        })
    }

    pub fn surface(&self) -> Option<&BSplineSurface> {
        self.surface.as_ref()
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
