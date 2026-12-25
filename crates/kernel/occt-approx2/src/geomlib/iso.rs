// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom_Surface::UIso and VIso for every surface. `occt-geom` lies below AdvApprox, with which Geom_OffsetSurface makes
//! its iso curves (Geom_OffsetSurface.cxx, Geom_OffsetSurface_UIsoEvaluator and _VIsoEvaluator): that part is here.

use std::sync::Arc;

use occt_geom::{BSplineCurve, Curve, GeomSurface, OffsetSurface, Shape, Surface, TrimmedCurve};
use occt_gp::precision;

use crate::adv_approx::{ApproxAFunction, EvaluatorFunction};
use crate::error::Result;

struct Eval<'a> {
    surface: &'a OffsetSurface,
    iso_par: f64,
    is_u: bool,
}

impl EvaluatorFunction for Eval<'_> {
    fn evaluate(&mut self, _: i32, _: [f64; 2], par: f64, order: i32, result: &mut [f64]) -> Result<i32> {
        let (u, v) = if self.is_u { (self.iso_par, par) } else { (par, self.iso_par) };
        if order == 0 {
            let p = self.surface.d0(u, v)?;
            result[..3].copy_from_slice(&[p.x(), p.y(), p.z()]);
        } else {
            let d = self.surface.d1(u, v)?;
            let d = if self.is_u { d.d1v } else { d.d1u };
            result[..3].copy_from_slice(&[d.x(), d.y(), d.z()]);
        }
        Ok(0)
    }
}

fn iso(s: &Surface, par: f64, is_u: bool) -> Result<Curve> {
    if let Surface::RectangularTrimmed(t) = s {
        let c = iso(t.basis_surface(), par, is_u)?;
        let (u1, u2, v1, v2) = t.bounds();
        let (trimmed, first, last) = if is_u { (t.is_v_trimmed(), v1, v2) } else { (t.is_u_trimmed(), u1, u2) };
        return Ok(if trimmed { Curve::Trimmed(TrimmedCurve::new(Arc::new(c), first, last, true, true)?) } else { c });
    }
    let direct = if is_u { s.u_iso(par) } else { s.v_iso(par) };
    let (Surface::Offset(o), Err(occt_geom::Error::NotImplemented(_))) = (s, &direct) else { return Ok(direct?) };
    let (u1, u2, v1, v2) = o.bounds();
    let (first, last) = if is_u { (v1, v2) } else { (u1, u2) };
    let mut ev = Eval { surface: o, iso_par: par, is_u };
    let a =
        ApproxAFunction::new(0, 0, 1, &[], &[], &[precision::approximation()], first, last, Shape::C1, 14, 100, &mut ev)?;
    Ok(Curve::BSpline(BSplineCurve::new(a.poles(1), a.knots().to_vec(), a.multiplicities().to_vec(), a.degree(), false)?))
}

/// Geom_Surface::UIso
pub fn u_iso(s: &Surface, u: f64) -> Result<Curve> {
    iso(s, u, true)
}

/// Geom_Surface::VIso
pub fn v_iso(s: &Surface, v: f64) -> Result<Curve> {
    iso(s, v, false)
}
