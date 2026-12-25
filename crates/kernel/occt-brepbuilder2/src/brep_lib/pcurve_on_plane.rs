// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepLib::BuildPCurveForEdgeOnPlane` (BRepLib_1.cxx).

use occt_geom::geom2d::HCurve2d;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Face};

/// The curve of the edge on a plane, when it is computed on the way and not stored with the edge.
pub fn missing_pcurve_on_plane(e: &Edge, f: &Face) -> Option<HCurve2d> {
    match bt::curve_on_surface(e, f) {
        (Some(c), _, _, false) => Some(c),
        _ => None,
    }
}

/// Stores that curve with the edge.
pub fn build_pcurve_for_edge_on_plane(e: &Edge, f: &Face) -> occt_topo::Result<()> {
    if let Some(c) = missing_pcurve_on_plane(e, f) {
        Builder.update_edge_pcurve_face(e, Some(c), f, bt::tolerance_edge(e))?;
    }
    Ok(())
}
