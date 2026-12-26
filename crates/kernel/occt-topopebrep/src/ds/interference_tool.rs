// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_InterferenceTool.{hxx,cxx}`.

use occt_geom::geom2d::HCurve2d;

use super::{
    CurvePointInterference, EdgeVertexInterference, FaceEdgeInterference, SolidSurfaceInterference,
    SurfaceCurveInterference,
};
use crate::ds::{Config, HInterference, Kind, Transition};
use crate::error::{Error, Result};

/// `TopOpeBRepDS_InterferenceTool::MakeEdgeInterference`, TopOpeBRepDS_InterferenceTool.cxx line 29.
pub fn make_edge_interference(t: &Transition, sk: Kind, si: i32, gk: Kind, gi: i32, p: f64) -> Result<HInterference> {
    Ok(CurvePointInterference::new(*t, sk, si, gk, gi, p))
}

/// `TopOpeBRepDS_InterferenceTool::MakeCurveInterference`, TopOpeBRepDS_InterferenceTool.cxx line 42.
pub fn make_curve_interference(t: &Transition, sk: Kind, si: i32, gk: Kind, gi: i32, p: f64) -> HInterference {
    CurvePointInterference::new(*t, sk, si, gk, gi, p)
}

/// `TopOpeBRepDS_InterferenceTool::DuplicateCurvePointInterference`, TopOpeBRepDS_InterferenceTool.cxx line 56: with
/// the complement of the transition.
pub fn duplicate_curve_point_interference(i: &HInterference) -> Result<HInterference> {
    let p = parameter(i)?;
    let i = i.get();
    Ok(CurvePointInterference::new(
        i.transition().complement(),
        i.support_type(),
        i.support(),
        i.geometry_type(),
        i.geometry(),
        p,
    ))
}

/// `TopOpeBRepDS_InterferenceTool::MakeFaceCurveInterference`, TopOpeBRepDS_InterferenceTool.cxx line 68.
pub fn make_face_curve_interference(t: Transition, face_i: i32, curve_i: i32, pc: Option<HCurve2d>) -> HInterference {
    SurfaceCurveInterference::new(t, Kind::Face, face_i, Kind::Curve, curve_i, pc)
}

/// `TopOpeBRepDS_InterferenceTool::MakeSolidSurfaceInterference`, TopOpeBRepDS_InterferenceTool.cxx line 84.
pub fn make_solid_surface_interference(t: Transition, solid_i: i32, surface_i: i32) -> HInterference {
    SolidSurfaceInterference::new(t, Kind::Solid, solid_i, Kind::Surface, surface_i)
}

/// `TopOpeBRepDS_InterferenceTool::MakeEdgeVertexInterference`, TopOpeBRepDS_InterferenceTool.cxx line 98.
pub fn make_edge_vertex_interference(
    t: Transition,
    edge_i: i32,
    vertex_i: i32,
    vertex_is_bound: bool,
    c: Config,
    param: f64,
) -> HInterference {
    EdgeVertexInterference::new(t, edge_i, vertex_i, vertex_is_bound, c, param)
}

/// `TopOpeBRepDS_InterferenceTool::MakeFaceEdgeInterference`, TopOpeBRepDS_InterferenceTool.cxx line 118.
pub fn make_face_edge_interference(
    t: Transition,
    face_i: i32,
    edge_i: i32,
    edge_is_bound: bool,
    c: Config,
) -> HInterference {
    FaceEdgeInterference::new(t, face_i, edge_i, edge_is_bound, c)
}

/// `TopOpeBRepDS_InterferenceTool::Parameter(I)`, TopOpeBRepDS_InterferenceTool.cxx line 132: only for a
/// `CurvePointInterference`.
pub fn parameter(i: &HInterference) -> Result<f64> {
    i.get()
        .as_curve_point()
        .map(|c| c.parameter())
        .ok_or(Error::NullObject("TopOpeBRepDS_InterferenceTool::Parameter"))
}

/// `TopOpeBRepDS_InterferenceTool::Parameter(I, Par)`, TopOpeBRepDS_InterferenceTool.cxx line 141: only for a
/// `CurvePointInterference`.
pub fn set_parameter(i: &HInterference, par: f64) -> Result<()> {
    i.change(|i| i.as_curve_point_mut().map(|c| c.set_parameter(par)))
        .ok_or(Error::NullObject("TopOpeBRepDS_InterferenceTool::Parameter"))
}
