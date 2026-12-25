// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomConvert_ApproxSurface`: a B-spline surface that comes close to any surface.

use std::cell::RefCell;

use occt_approx2::adv_approx::PrefAndRec;
use occt_approx2::advapp2var::{ApproxAFunc2Var, EvalRequest, EvaluatorFunc2Var, IsoType, Tolerances};
use occt_brepadaptor::SurfaceAdaptor;
use occt_geom::{BSplineSurface, Shape};
use occt_gp::precision::p_confusion;

use crate::Result;

/// `GeomConvert_ApproxSurface_Eval`. The surface is trimmed to the patch of the last call, as in OCCT.
struct Eval {
    adaptor: RefCell<SurfaceAdaptor>,
}

impl EvaluatorFunc2Var for Eval {
    fn evaluate(&self, r: &EvalRequest, result: &mut [f64]) -> occt_approx2::Result<i32> {
        if r.dimension != 3 {
            return Ok(1);
        }
        let mut s = self.adaptor.borrow_mut();
        *s = s.u_trim(r.u_start_end[0], r.u_start_end[1], p_confusion())?;
        *s = s.v_trim(r.v_start_end[0], r.v_start_end[1], p_confusion())?;
        for (out, &par) in result.chunks_exact_mut(3).zip(r.parameters) {
            let (u, v) = if r.favor_iso == 1 { (r.const_param, par) } else { (par, r.const_param) };
            let c = match (r.u_order + r.v_order, r.u_order) {
                (0, _) => {
                    let p = s.value(u, v)?;
                    [p.x(), p.y(), p.z()]
                }
                (1, o) => {
                    let d = s.d1(u, v)?;
                    let w = if o == 1 { d.d1u } else { d.d1v };
                    [w.x(), w.y(), w.z()]
                }
                (2, o) => {
                    let d = s.d2(u, v)?;
                    let w = [d.d2v, d.d2uv, d.d2u][o];
                    [w.x(), w.y(), w.z()]
                }
                (3, o @ (1 | 2)) => {
                    let d = s.d3(u, v)?;
                    let w = if o == 2 { d.d3uuv } else { d.d3uvv };
                    [w.x(), w.y(), w.z()]
                }
                (4, _) => {
                    let w = s.dn(u, v, r.u_order as i32, r.v_order as i32)?;
                    [w.x(), w.y(), w.z()]
                }
                _ => continue,
            };
            out.copy_from_slice(&c);
        }
        Ok(0)
    }
}

/// `GeomConvert_ApproxSurface`.
pub struct GeomConvertApproxSurface {
    is_done: bool,
    surface: Option<BSplineSurface>,
    max_error: f64,
}

impl GeomConvertApproxSurface {
    pub fn new(
        surf: &SurfaceAdaptor,
        tol3d: f64,
        continuity: [Shape; 2],
        max_deg: [usize; 2],
        max_segments: usize,
        precis_code: i32,
    ) -> Result<Self> {
        let u_choice = PrefAndRec::new(&surf.u_intervals(Shape::C2)?, &surf.u_intervals(Shape::C3)?, 5.0)?;
        let v_choice = PrefAndRec::new(&surf.v_intervals(Shape::C2)?, &surf.v_intervals(Shape::C3)?, 5.0)?;
        let approx = ApproxAFunc2Var::new(
            &Tolerances { nb_sub_spaces: [0, 0, 1], inside: [&[], &[], &[tol3d]], on_front: [&[], &[], &[[tol3d; 4]]] },
            [surf.first_u_parameter(), surf.first_v_parameter()],
            [surf.last_u_parameter(), surf.last_v_parameter()],
            IsoType::IsoV,
            continuity,
            precis_code,
            max_deg,
            max_segments,
            &Eval { adaptor: RefCell::new(surf.clone()) },
            None,
            &u_choice,
            &v_choice,
        )?;
        let surface = if approx.has_result() { Some(approx.surface(1)?.clone()) } else { None };
        Ok(Self { is_done: approx.is_done(), surface, max_error: approx.max_error(3, 1)? })
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }

    pub fn has_result(&self) -> bool {
        self.surface.is_some()
    }

    pub fn surface(&self) -> Option<&BSplineSurface> {
        self.surface.as_ref()
    }

    pub fn max_error(&self) -> f64 {
        self.max_error
    }
}
