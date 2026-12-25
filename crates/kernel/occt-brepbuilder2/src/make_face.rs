// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepLib_MakeFace on a surface with its natural bounds or with given ones, for offset surfaces, too: their iso lines
//! are approximated, so BRepLib::SameParameter sets the tolerances of the edges.

use occt_approx2::iso_curve::iso_curve;
use occt_brepbuilder::make_face::is_offset;
use occt_brepbuilder::MakeFace;
use occt_geom::{GeomSurface, HSurface};
use occt_gp::precision;
use occt_topo::Builder;

use crate::brep_lib::same_parameter::same_parameter_shape;
use crate::{Error, Result};

/// MakeFace(S, UMin, UMax, VMin, VMax, TolDegen).
pub fn surface_bounds(s: &HSurface, u1: f64, u2: f64, v1: f64, v2: f64, tol_degen: f64) -> Result<MakeFace> {
    let made = MakeFace::surface_bounds_with(s, u1, u2, v1, v2, tol_degen, |s, is_u, p| Ok::<_, Error>(iso_curve(s, is_u, p)?))?;
    if is_offset(s) && made.is_done() {
        same_parameter_shape(made.face_result()?.as_shape(), precision::confusion(), true)?;
    }
    Ok(made)
}

/// MakeFace(S, TolDegen): the whole surface.
pub fn surface(s: &HSurface, tol_degen: f64) -> Result<MakeFace> {
    let (u1, u2, v1, v2) = s.bounds();
    let made = surface_bounds(s, u1, u2, v1, v2, tol_degen)?;
    if made.is_done() {
        Builder.natural_restriction(made.face_result()?, true)?;
    }
    Ok(made)
}
