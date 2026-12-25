// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BndLib_Add3dCurve::Add` on the curve adaptor the intersection tools work with.

use occt_bnd::{geom_bnd_lib::add_curve_range, BndBox};
use occt_brepadaptor::CurveAdaptor;

use crate::error::Result;

/// `BndLib_Add3dCurve::Add(C, UMin, UMax, Tol, B)`.
pub fn add_curve_adaptor_range(c: &CurveAdaptor, u_min: f64, u_max: f64, tol: f64, b: &mut BndBox) -> Result<()> {
    Ok(add_curve_range(c, u_min, u_max, tol, b)?)
}
