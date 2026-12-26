// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBndLib::Add / AddClose (ModelingData/TKTopAlgo/BRepBndLib/BRepBndLib.cxx, OCCT 8.0.2) and
//! Poly_Triangulation::MinMax. BRepTools::UVBounds, on which BRepAdaptor_Surface stands, is in `occt-bndbase` and given
//! out here too; BRepBndLib::AddOptimal and AddOBB are in `occt-brepbnd`.

use crate::error::Result;
use crate::geom_bnd_lib::add_curve;
use crate::geom_bnd_surface::add_surface;
use crate::BndBox;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, CurveAdaptor, SurfaceAdaptor};
use occt_geom::SurfaceType;
use occt_gp::{Pnt, Trsf, TrsfForm};
use occt_topo::brep::tool as bt;
use occt_topo::poly::Triangulation;
use occt_topo::top_abs::ShapeEnum;
use occt_topo::top_exp::Explorer;
use occt_topo::topods::{Edge, Face, Shape, Vertex};

pub use occt_bndbase::uv_bounds::{add_uv_bounds, add_uv_bounds_edge, uv_bounds};

/// BndLib_Add3dCurve::Add(BRepAdaptor_Curve(E), Tol, B).
fn add_edge(e: &Edge, tol: f64, b: &mut BndBox) -> Result<()> {
    add_curve(&CurveAdaptor::from(BRepAdaptorCurve::new(e)?), tol, b)
}

/// BndLib_AddSurface::Add(BRepAdaptor_Surface(F), Tol, B).
fn add_face_surface(f: &Face, tol: f64, b: &mut BndBox) -> Result<()> {
    add_surface(&adaptor(f, true)?, tol, b)
}

fn adaptor(f: &Face, restriction: bool) -> Result<SurfaceAdaptor> {
    Ok(BRepAdaptorSurface::new(f, restriction)?.to_surface())
}

// ------------------------------------------------------------------------------------------- BRepBndLib

/// Poly_Triangulation::MinMax(Box, Trsf, IsAccurate): false where there is nothing to add. A stored range does for a
/// transformation that turns nothing, and with `is_accurate` false for any.
pub fn min_max(t: &Triangulation, b: &mut BndBox, trsf: &Trsf, is_accurate: bool) -> bool {
    let turns_nothing =
        matches!(trsf.form(), TrsfForm::Identity | TrsfForm::Translation | TrsfForm::PntMirror | TrsfForm::Scale);
    let mut own = BndBox::new();
    match &t.cached_min_max {
        Some((lo, hi)) if !t.has_geometry() || !is_accurate || turns_nothing => {
            own.add_pnt(lo);
            own.add_pnt(hi);
            own = own.transformed(trsf);
        }
        _ => t.nodes.iter().for_each(|p| own.add_pnt(&p.transformed(trsf))),
    }
    if own.is_void() {
        return false;
    }
    b.add(&own);
    true
}

/// The points of an edge and their deflection: of its own polygon, else of its first polygon on a triangulation. `None`
/// where it has none.
pub fn polygon_of_edge(e: &Edge) -> Option<(Vec<Pnt>, f64)> {
    if let (Some(p), l) = bt::polygon3d(e) {
        if !p.nodes.is_empty() {
            return Some((p.nodes.iter().map(|q| q.transformed(l.transformation())).collect(), p.deflection));
        }
    }
    let (Some(p), Some(t), l) = bt::polygon_on_triangulation_index(e, 1)? else { return None };
    let t = t.read();
    if t.nodes.is_empty() {
        return None;
    }
    Some((p.nodes.iter().filter_map(|&n| t.node(n)).map(|q| q.transformed(l.transformation())).collect(), p.deflection))
}

/// BRepBndLib::Add(S, B, useTriangulation): with `use_triangulation` the box of the meshes, where the faces and free edges
/// have one, enlarged by their deflections.
pub fn add(s: &Shape, b: &mut BndBox, use_triangulation: bool) -> Result<()> {
    let mut ex = Explorer::find(s, ShapeEnum::Face);
    while ex.more() {
        occt_parallel::tick();
        let f = Face::from_shape_unchecked(ex.current().clone());
        let (gs_opt, _) = bt::surface(&f);
        if use_triangulation || gs_opt.is_none() {
            if let (Some(t), l) = bt::triangulation(&f) {
                let t = t.read();
                if min_max(&t, b, l.transformation(), false) {
                    b.enlarge(t.deflection + bt::tolerance_face(&f));
                    ex.next();
                    continue;
                }
            }
        }
        if gs_opt.is_some() {
            let ftol = bt::tolerance_face(&f);
            if adaptor(&f, false)?.get_type()? != SurfaceType::Plane {
                add_face_surface(&f, ftol, b)?;
            } else {
                let mut ex2 = Explorer::find(f.as_shape(), ShapeEnum::Edge);
                if !ex2.more() {
                    add_face_surface(&f, ftol, b)?;
                } else {
                    while ex2.more() {
                        occt_parallel::tick();
                        let e = Edge::from_shape_unchecked(ex2.current().clone());
                        if bt::is_geometric_edge(&e) {
                            add_edge(&e, bt::tolerance_edge(&e), b)?;
                        }
                        ex2.next();
                    }
                    b.enlarge(ftol);
                }
            }
        }
        ex.next();
    }
    let mut ex = Explorer::new(s, ShapeEnum::Edge, ShapeEnum::Face);
    while ex.more() {
        occt_parallel::tick();
        let e = Edge::from_shape_unchecked(ex.current().clone());
        let is_geometric = bt::is_geometric_edge(&e);
        let polygon = if use_triangulation || !is_geometric { polygon_of_edge(&e) } else { None };
        if let Some((points, deflection)) = polygon {
            points.iter().for_each(|p| b.add_pnt(p));
            b.enlarge(deflection + bt::tolerance_edge(&e));
        } else if is_geometric {
            add_edge(&e, bt::tolerance_edge(&e), b)?;
        }
        ex.next();
    }
    let mut ex = Explorer::new(s, ShapeEnum::Vertex, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        let v = Vertex::from_shape_unchecked(ex.current().clone());
        b.add_pnt(&bt::pnt(&v));
        b.enlarge(bt::tolerance_vertex(&v));
        ex.next();
    }
    Ok(())
}

/// BRepBndLib::AddClose(S, B): the edges' curves without tolerance, and the free vertices.
pub fn add_close(s: &Shape, b: &mut BndBox) -> Result<()> {
    let mut ex = Explorer::find(s, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        let e = Edge::from_shape_unchecked(ex.current().clone());
        if bt::is_geometric_edge(&e) {
            add_edge(&e, 0., b)?;
        }
        ex.next();
    }
    let mut ex = Explorer::new(s, ShapeEnum::Vertex, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        b.add_pnt(&bt::pnt(&Vertex::from_shape_unchecked(ex.current().clone())));
        ex.next();
    }
    Ok(())
}
