// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomConvert_ApproxSurface (TKGeomBase/GeomConvert): a surface as a B-spline surface within a tolerance, by
//! AdvApp2Var, cut at the C2 breaks first. It lies here and not in `occt-convert` because the approximation does.

use std::cell::RefCell;

use occt_brepadaptor::SurfaceAdaptor;
use occt_geom::{BSplineSurface, GeomAdaptorSurface, HSurface, Shape};
use occt_gp::{precision, Vec3};

use crate::adv_approx::PrefAndRec;
use crate::advapp2var::{ApproxAFunc2Var, EvalRequest, EvaluatorFunc2Var, IsoType, Tolerances};
use crate::error::Result;

/// GeomConvert_ApproxSurface_Eval. The adaptor is trimmed again at each call, and stays trimmed.
struct Eval {
    adaptor: RefCell<SurfaceAdaptor>,
}

impl EvaluatorFunc2Var for Eval {
    fn evaluate(&self, r: &EvalRequest, result: &mut [f64]) -> Result<i32> {
        let error_code = if r.dimension != 3 { 1 } else { 0 };
        let mut adaptor = self.adaptor.borrow_mut();
        *adaptor = adaptor.u_trim(r.u_start_end[0], r.u_start_end[1], precision::p_confusion())?;
        *adaptor = adaptor.v_trim(r.v_start_end[0], r.v_start_end[1], precision::p_confusion())?;
        let mut put = |k: usize, v: Vec3| {
            let at = k * r.dimension;
            result[at..at + 3].copy_from_slice(&[v.x(), v.y(), v.z()]);
        };
        for (k, &par) in r.parameters.iter().enumerate() {
            let (u, v) = if r.favor_iso == 1 { (r.const_param, par) } else { (par, r.const_param) };
            match r.u_order + r.v_order {
                0 => {
                    let p = adaptor.value(u, v)?;
                    put(k, Vec3::new(p.x(), p.y(), p.z()));
                }
                1 => {
                    let d = adaptor.d1(u, v)?;
                    put(k, if r.u_order == 1 { d.d1u } else { d.d1v });
                }
                2 => {
                    let d = adaptor.d2(u, v)?;
                    match r.u_order {
                        2 => put(k, d.d2u),
                        1 => put(k, d.d2uv),
                        _ => put(k, d.d2v),
                    }
                }
                3 => {
                    let d = adaptor.d3(u, v)?;
                    match r.u_order {
                        2 => put(k, d.d3uuv),
                        1 => put(k, d.d3uvv),
                        _ => {}
                    }
                }
                4 => put(k, adaptor.dn(u, v, r.u_order as i32, r.v_order as i32)?),
                _ => {}
            }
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
        Self::of_adaptor(&SurfaceAdaptor::Geom(GeomAdaptorSurface::new(surf)?), tol3d, cont, max_deg, max_segments, precis_code)
    }

    /// The constructor on an Adaptor3d_Surface: GeomConvert_ApproxSurface::Approximate.
    pub fn of_adaptor(
        surf: &SurfaceAdaptor,
        tol3d: f64,
        cont: [Shape; 2],
        max_deg: [usize; 2],
        max_segments: usize,
        precis_code: i32,
    ) -> Result<ApproxSurface> {
        let first = [surf.first_u_parameter(), surf.first_v_parameter()];
        let last = [surf.last_u_parameter(), surf.last_v_parameter()];
        let u_c2 = surf.u_intervals(Shape::C2)?;
        let v_c2 = surf.v_intervals(Shape::C2)?;
        let u_c3 = surf.u_intervals(Shape::C3)?;
        let v_c3 = surf.v_intervals(Shape::C3)?;
        let u_dec = PrefAndRec::new(&u_c2, &u_c3, 5.)?;
        let v_dec = PrefAndRec::new(&v_c2, &v_c3, 5.)?;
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
