// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRep_Tool::CurveOnSurface` and `BRep_Tool::CurveOnPlane` with every projection. occt-topo lies below this crate: its
//! functions of these names find no curve where OCCT approximates one.

use std::sync::Arc;

use occt_geom::geom2d::HCurve2d;
use occt_geom::{GeomCurve, HSurface, Surface};
use occt_topo::brep::tool;
use occt_topo::{Edge, Face, Location};

use crate::{geom_proj_lib, Result};

/// `BRep_Tool::CurveOnPlane(E, S, L, First, Last)`: the projection of an edge onto a plane, with the range of the edge.
/// `None` when the surface is no plane or the edge has no curve in space.
pub fn curve_on_plane(e: &Edge, s: &HSurface, l: &Location) -> Result<(Option<HCurve2d>, f64, f64)> {
    let gp = match &**s {
        Surface::Plane(p) => *p,
        Surface::RectangularTrimmed(t) => match &**t.basis_surface() {
            Surface::Plane(p) => *p,
            _ => return Ok((None, 0.0, 0.0)),
        },
        _ => return Ok((None, 0.0, 0.0)),
    };
    let (c3d, cloc, first, last) = tool::curve(e);
    let Some(mut c3d) = c3d else { return Ok((None, 0.0, 0.0)) };
    let cloc = cloc.predivided(l);
    let (mut f, mut la) = (first, last);
    if !cloc.is_identity() {
        let t = cloc.transformation();
        let tc = c3d.transformed(t)?;
        f = tc.transformed_parameter(f, t);
        la = tc.transformed_parameter(la, t);
        c3d = Arc::new(tc);
    }
    Ok((geom_proj_lib::curve_on_plane(&c3d, f, la, &gp)?, first, last))
}

/// `BRep_Tool::CurveOnSurface(E, F, First, Last)`: the pcurve of an edge on a face, or its projection when the face is
/// plane.
pub fn curve_on_surface(e: &Edge, f: &Face) -> Result<(Option<HCurve2d>, f64, f64)> {
    let (pc, first, last, _) = tool::curve_on_surface(e, f);
    if pc.is_some() {
        return Ok((pc, first, last));
    }
    match tool::surface(f) {
        (Some(s), l) => curve_on_plane(e, &s, &l),
        (None, _) => Ok((None, 0.0, 0.0)),
    }
}
