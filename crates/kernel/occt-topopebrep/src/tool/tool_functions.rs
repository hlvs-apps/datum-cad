// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_TOOL.{hxx,cxx}`: the functions of `TopOpeBRepTool_TOOL` that `HBuilder` and `ChFi3d` reach

use occt_brepadaptor::BRepAdaptorCurve;
use occt_geom::geom2d::HCurve2d;
use occt_gp::{Dir, Dir2d, Pnt2d, Vec2d, Vec3};
use occt_topo::{Edge, Face, Shape, Vertex};

use crate::error::{Error, Result};

/// `CheckEdgeLength`, TopOpeBRepTool_TOOL.cxx line 96.
pub(crate) fn check_edge_length(e: &Edge) -> Result<bool> {
    Err(Error::NotImplemented("CheckEdgeLength"))
}

/// `TopOpeBRepTool_TOOL::ClosedE`, TopOpeBRepTool_TOOL.cxx line 256.
pub fn closed_e(e: &Edge, vclo: &mut Vertex) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_TOOL::ClosedE"))
}

/// `FUN_tool_sortVonE`, TopOpeBRepTool_TOOL.cxx line 436.
pub(crate) fn fun_tool_sort_von_e(lov: &mut Vec<Shape>, e: &Edge) -> Result<()> {
    Err(Error::NotImplemented("FUN_tool_sortVonE"))
}

/// `TopOpeBRepTool_TOOL::SplitE`, TopOpeBRepTool_TOOL.cxx line 473.
pub fn split_e(eanc: &Edge, splits: &mut Vec<Shape>) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_TOOL::SplitE"))
}

/// `TopOpeBRepTool_TOOL::TggeomE`, TopOpeBRepTool_TOOL.cxx line 665.
pub fn tggeom_e_on_curve(par: f64, bc: &BRepAdaptorCurve, tg: &mut Vec3) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_TOOL::TggeomE"))
}

/// `TopOpeBRepTool_TOOL::TggeomE`, TopOpeBRepTool_TOOL.cxx line 697.
pub fn tggeom_e(par: f64, e: &Edge, tg: &mut Vec3) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_TOOL::TggeomE"))
}

/// `TopOpeBRepTool_TOOL::UVISO`, TopOpeBRepTool_TOOL.cxx line 1191.
pub fn uviso(pc: &HCurve2d, iso_u: &mut bool, iso_v: &mut bool, d2d: &mut Dir2d, o2d: &mut Pnt2d) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_TOOL::UVISO"))
}

/// `TopOpeBRepTool_TOOL::TrslUVModifE`, TopOpeBRepTool_TOOL.cxx line 1319.
pub fn trsl_uv_modif_e(t2d: &Vec2d, f: &Face, e: &mut Edge) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_TOOL::TrslUVModifE"))
}

/// `TopOpeBRepTool_TOOL::Nt`, TopOpeBRepTool_TOOL.cxx line 1548.
pub fn nt(uv: &Pnt2d, f: &Face, normt: &mut Dir) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_TOOL::Nt"))
}

/// `FUN_ngF`, TopOpeBRepTool_TOOL.cxx line 1566.
pub(crate) fn fun_ng_f(uv: &Pnt2d, f: &Face, ng_f: &mut Vec3) -> Result<bool> {
    Err(Error::NotImplemented("FUN_ngF"))
}

/// `TopOpeBRepTool_TOOL::NggeomF`, TopOpeBRepTool_TOOL.cxx line 1654.
pub fn nggeom_f(uv: &Pnt2d, f: &Face, ng: &mut Vec3) -> Result<bool> {
    Err(Error::NotImplemented("TopOpeBRepTool_TOOL::NggeomF"))
}

/// `TopOpeBRepTool_TOOL::minDUV`, TopOpeBRepTool_TOOL.cxx line 1852.
pub fn min_duv(f: &Face) -> Result<f64> {
    Err(Error::NotImplemented("TopOpeBRepTool_TOOL::minDUV"))
}
