// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom_Surface::UIso and VIso for every surface, those of offset surfaces included.

use occt_geom::{Curve, Surface};

use crate::error::Result;
use crate::iso_curve::iso_curve;

/// Geom_Surface::UIso
pub fn u_iso(s: &Surface, u: f64) -> Result<Curve> {
    iso_curve(s, true, u)
}

/// Geom_Surface::VIso
pub fn v_iso(s: &Surface, v: f64) -> Result<Curve> {
    iso_curve(s, false, v)
}
