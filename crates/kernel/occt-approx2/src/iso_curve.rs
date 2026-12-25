// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom_Surface::UIso and VIso for every surface: those of Geom_OffsetSurface that OCCT approximates
//! (ModelingData/TKG3d/Geom/Geom_OffsetSurface.cxx) need AdvApprox, which lies above occt-geom.

use crate::adv_approx::{ApproxAFunction, EvaluatorFunction};
use crate::error::Result;
use occt_geom::{BSplineCurve, Curve, GeomSurface, Shape, Surface, TrimmedCurve};
use occt_gp::precision;
use std::sync::Arc;

/// Geom_OffsetSurface_UIsoEvaluator, Geom_OffsetSurface_VIsoEvaluator
struct IsoEvaluator<'a> {
    surface: &'a Surface,
    is_u: bool,
    param: f64,
}

impl EvaluatorFunction for IsoEvaluator<'_> {
    type Error = crate::Error;
    fn evaluate(&mut self, _: i32, _: [f64; 2], t: f64, derivative_request: i32, result: &mut [f64]) -> Result<i32> {
        let (u, v) = if self.is_u { (self.param, t) } else { (t, self.param) };
        let xyz = if derivative_request == 0 {
            self.surface.d0(u, v)?.xyz()
        } else {
            let d = self.surface.d1(u, v)?;
            if self.is_u { d.d1v } else { d.d1u }.xyz()
        };
        result[..3].copy_from_slice(&[xyz.x(), xyz.y(), xyz.z()]);
        Ok(0)
    }
}

/// UIso(param) with `is_u`, else VIso(param).
pub fn iso_curve(surface: &Surface, is_u: bool, param: f64) -> Result<Curve> {
    if let Surface::RectangularTrimmed(t) = surface {
        let c = iso_curve(t.basis_surface(), is_u, param)?;
        let (u1, u2, v1, v2) = t.bounds();
        let (is_trimmed, first, last) = if is_u { (t.is_v_trimmed(), v1, v2) } else { (t.is_u_trimmed(), u1, u2) };
        return Ok(if is_trimmed { Curve::Trimmed(TrimmedCurve::new(Arc::new(c), first, last, true, true)?) } else { c });
    }
    let iso = if is_u { surface.u_iso(param) } else { surface.v_iso(param) };
    let is_approximated = matches!(surface, Surface::Offset(_)) && matches!(iso, Err(occt_geom::Error::NotImplemented(_)));
    if !is_approximated {
        return Ok(iso?);
    }
    let (u1, u2, v1, v2) = surface.bounds();
    let (first, last) = if is_u { (v1, v2) } else { (u1, u2) };
    let mut evaluator = IsoEvaluator { surface, is_u, param };
    let tolerance = [precision::approximation()];
    let approx = ApproxAFunction::new(0, 0, 1, &[], &[], &tolerance, first, last, Shape::C1, 14, 100, &mut evaluator)?;
    let (knots, mults) = (approx.knots().to_vec(), approx.multiplicities().to_vec());
    Ok(Curve::BSpline(BSplineCurve::new(approx.poles(1), knots, mults, approx.degree(), false)?))
}
