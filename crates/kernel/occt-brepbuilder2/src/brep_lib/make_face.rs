// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepLib_MakeFace on any surface: `occt-brepbuilder` makes the face, and the edges of a face on an offset surface,
//! whose iso curves are approximated, go through BRepLib::SameParameter.

use occt_brepbuilder::MakeFace;
use occt_geom::{GeomSurface, HSurface};
use occt_gp::precision;
use occt_topo::Builder;

use super::same_parameter_shape;
use crate::error::Result;

/// BRepLib_MakeFace(S, TolDegen): the whole surface.
pub fn make_face(s: &HSurface, tol_degen: f64) -> Result<MakeFace> {
    let (u1, u2, v1, v2) = s.bounds();
    let m = make_face_bounds(s, u1, u2, v1, v2, tol_degen)?;
    if m.is_done() {
        Builder.natural_restriction(m.face_result()?, true)?;
    }
    Ok(m)
}

/// BRepLib_MakeFace(S, UMin, UMax, VMin, VMax, TolDegen)
pub fn make_face_bounds(s: &HSurface, um: f64, uu: f64, vm: f64, vv: f64, tol_degen: f64) -> Result<MakeFace> {
    let m = MakeFace::before_same_parameter(s, um, uu, vm, vv, tol_degen)?;
    if m.is_done() && MakeFace::is_on_offset(s) {
        same_parameter_shape(m.face_result()?, precision::confusion(), true)?;
    }
    Ok(m)
}
