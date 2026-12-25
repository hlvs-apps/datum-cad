// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepTools (ModelingData/TKBRep/BRepTools/BRepTools.cxx): what it does with the triangulations and polygons of a
//! shape: Clean and Triangulation.

use crate::brep::tool as bt;
use crate::error::Result;
use crate::top_abs::ShapeEnum;
use crate::top_exp::Explorer;
use crate::top_loc::Location;
use crate::top_tools::MapOfShape;
use crate::topods::{Builder, Edge, Face, Shape};

/// BRepTools::Clean(S, Force): takes the triangulations off the faces, and the polygons off the edges. Faces without a
/// surface and edges without a curve keep theirs, as nobody could make them again. With `force` also polygons on
/// triangulations that no face of `s` has.
pub fn clean(s: &Shape, force: bool) -> Result<()> {
    if s.is_null() {
        return Ok(());
    }
    let b = Builder;
    let mut seen = MapOfShape::default();
    for f in Explorer::new(s, ShapeEnum::Face, ShapeEnum::Shape) {
        if !seen.add(&f.located(Location::default())) {
            continue;
        }
        let f = Face::from_shape_unchecked(f);
        let (t, l) = bt::triangulation(&f);
        if t.is_none() || !bt::is_geometric_face(&f) {
            continue;
        }
        for e in Explorer::new(&f, ShapeEnum::Edge, ShapeEnum::Shape) {
            b.update_edge_polygon_on_triangulation(&Edge::from_shape_unchecked(e), None, t.as_ref(), &l)?;
        }
        b.update_face_triangulation(&f, None, true)?;
    }
    for e in Explorer::new(s, ShapeEnum::Edge, ShapeEnum::Shape) {
        let e = Edge::from_shape_unchecked(e.located(Location::default()));
        if !seen.add(&e) || !bt::is_geometric_edge(&e) {
            continue;
        }
        if bt::polygon3d(&e).0.is_some() {
            b.update_edge_polygon3d(&e, None, &Location::default())?;
        }
        if force {
            if let Some(ts) = e.tshape() {
                if let Some(mut te) = ts.edge_mesh_mut() {
                    te.curves.retain(|cr| !cr.is_polygon_on_triangulation());
                }
                ts.set_modified(true);
            }
        }
    }
    Ok(())
}

/// BRepTools::Triangulation(S, LinDefl, CheckFreeEdges): whether each face has a triangulation with a deflection of at
/// most `lin_defl` and each of its edges a polygon on that; with `check_free_edges` also the edges outside the faces.
pub fn triangulation(s: &Shape, lin_defl: f64, check_free_edges: bool) -> bool {
    for f in Explorer::new(s, ShapeEnum::Face, ShapeEnum::Shape) {
        let (t, l) = bt::triangulation(&Face::from_shape_unchecked(f.clone()));
        if t.as_ref().is_none_or(|t| t.read().deflection > lin_defl) {
            return false;
        }
        for e in Explorer::new(&f, ShapeEnum::Edge, ShapeEnum::Shape) {
            if bt::polygon_on_triangulation(&Edge::from_shape_unchecked(e), t.as_ref(), &l).is_none() {
                return false;
            }
        }
    }
    if !check_free_edges {
        return true;
    }
    for e in Explorer::new(s, ShapeEnum::Edge, ShapeEnum::Face) {
        // (OCCT looks for a polygon on a null triangulation where there is none in space: there is never one.)
        if bt::polygon3d(&Edge::from_shape_unchecked(e)).0.is_none_or(|p| p.deflection > lin_defl) {
            return false;
        }
    }
    true
}
