// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_ShapeTool.{hxx,cxx}`.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_geom::{HCurve, HSurface};
use occt_gp::{Dir, Pnt};
use occt_topo::{Edge, Face, Shape, ShapeEnum};

use crate::error::{Error, Result};
use std::sync::Arc;

use occt_topo::brep::tool as brep_tool;
use occt_topo::topods;

/// `Tolerance(S)`: of a face, an edge or a vertex; 0 for a null shape.
pub fn tolerance(s: &Shape) -> Result<f64> {
    if s.is_null() {
        return Ok(0.0);
    }
    Ok(match s.shape_type() {
        ShapeEnum::Face => brep_tool::tolerance_face(&topods::face(s)?),
        ShapeEnum::Edge => brep_tool::tolerance_edge(&topods::edge(s)?),
        ShapeEnum::Vertex => brep_tool::tolerance_vertex(&topods::vertex(s)?),
        _ => return Err(Error::Program("TopOpeBRepTool_ShapeTool : Shape has no tolerance")),
    })
}

/// `Pnt(S)`: the point of a vertex.
pub fn pnt(s: &Shape) -> Result<Pnt> {
    if s.is_null() || s.shape_type() != ShapeEnum::Vertex {
        return Err(Error::Program("TopOpeBRepTool_ShapeTool::Pnt"));
    }
    Ok(brep_tool::pnt(&topods::vertex(s)?))
}

/// `BASISCURVE(C)`: the curve without offsets and trims.
pub fn basis_curve(c: &HCurve) -> HCurve {
    let mut c = Arc::clone(c);
    loop {
        let next = match &*c {
            occt_geom::Curve::Offset(o) => Arc::clone(o.basis_curve()),
            occt_geom::Curve::Trimmed(t) => Arc::clone(t.basis_curve()),
            _ => return c,
        };
        c = next;
    }
}

/// `BASISCURVE(E)`: `None` for an edge without a 3D curve.
pub fn basis_curve_of_edge(e: &Edge) -> Result<Option<HCurve>> {
    Ok(brep_tool::curve_transformed(e)?.0.as_ref().map(basis_curve))
}

/// `BASISSURFACE(S)`: the surface without offsets and trims.
pub fn basis_surface(s: &HSurface) -> HSurface {
    let mut s = Arc::clone(s);
    loop {
        let next = match &*s {
            occt_geom::Surface::Offset(o) => Arc::clone(o.basis_surface()),
            occt_geom::Surface::RectangularTrimmed(t) => Arc::clone(t.basis_surface()),
            _ => return s,
        };
        s = next;
    }
}

/// `BASISSURFACE(F)`: without the location of the face.
pub fn basis_surface_of_face(f: &Face) -> Option<HSurface> {
    brep_tool::surface(f).0.as_ref().map(basis_surface)
}

/// `TopOpeBRepTool_ShapeTool::AdjustOnPeriodic`, TopOpeBRepTool_ShapeTool.cxx line 207.
pub fn adjust_on_periodic(f: &Shape, u: &mut f64, v: &mut f64) -> Result<()> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::AdjustOnPeriodic"))
}

/// `TopOpeBRepTool_ShapeTool::ShapesSameOriented`, TopOpeBRepTool_ShapeTool.cxx line 394.
pub fn shapes_same_oriented(s1: &Shape, s2: &Shape) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::ShapesSameOriented"))
}

/// `TopOpeBRepTool_ShapeTool::SurfacesSameOriented`, TopOpeBRepTool_ShapeTool.cxx line 444.
pub fn surfaces_same_oriented(s1: &BRepAdaptorSurface, sref: &BRepAdaptorSurface) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::SurfacesSameOriented"))
}

/// `TopOpeBRepTool_ShapeTool::FacesSameOriented`, TopOpeBRepTool_ShapeTool.cxx line 522.
pub fn faces_same_oriented(s1: &Shape, sref: &Shape) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::FacesSameOriented"))
}

/// `TopOpeBRepTool_ShapeTool::CurvesSameOriented`, TopOpeBRepTool_ShapeTool.cxx line 549.
pub fn curves_same_oriented(c1: &BRepAdaptorCurve, cref: &BRepAdaptorCurve) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::CurvesSameOriented"))
}

/// `TopOpeBRepTool_ShapeTool::EdgesSameOriented`, TopOpeBRepTool_ShapeTool.cxx line 588.
pub fn edges_same_oriented(s1: &Shape, sref: &Shape) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::EdgesSameOriented"))
}

/// `TopOpeBRepTool_ShapeTool::EdgeData`, TopOpeBRepTool_ShapeTool.cxx line 613.
pub fn edge_data(bac: &BRepAdaptorCurve, p: f64, t: &mut Dir, n: &mut Dir, c: &mut f64) -> Result<f64> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::EdgeData"))
}

/// `TopOpeBRepTool_ShapeTool::EdgeData`, TopOpeBRepTool_ShapeTool.cxx line 640.
pub fn edge_data_of_edge(e: &Shape, p: f64, t: &mut Dir, n: &mut Dir, c: &mut f64) -> Result<f64> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::EdgeData"))
}

/// `TopOpeBRepTool_ShapeTool::Resolution3dU`, TopOpeBRepTool_ShapeTool.cxx line 653.
pub fn resolution3d_u(su: &HSurface, tol2d: f64) -> Result<f64> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::Resolution3dU"))
}

/// `TopOpeBRepTool_ShapeTool::Resolution3dV`, TopOpeBRepTool_ShapeTool.cxx line 665.
pub fn resolution3d_v(su: &HSurface, tol2d: f64) -> Result<f64> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::Resolution3dV"))
}

/// `TopOpeBRepTool_ShapeTool::Resolution3d`, TopOpeBRepTool_ShapeTool.cxx line 677.
pub fn resolution3d(su: &HSurface, tol2d: f64) -> Result<f64> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::Resolution3d"))
}

/// `TopOpeBRepTool_ShapeTool::Resolution3d`, TopOpeBRepTool_ShapeTool.cxx line 688.
pub fn resolution3d_of_face(f: &Face, tol2d: f64) -> Result<f64> {
    Err(Error::NotImplemented("TopOpeBRepTool_ShapeTool::Resolution3d"))
}
