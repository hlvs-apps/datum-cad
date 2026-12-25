// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_TOOL.{hxx,cxx}`: the functions of `TopOpeBRepTool_TOOL` that `HBuilder` and `ChFi3d` reach

use occt_brepadaptor::BRepAdaptorCurve;
use occt_geom::geom2d::HCurve2d;
use occt_gp::{precision, Dir, Dir2d, Pnt2d, Vec2d, Vec3};
use occt_topo::brep::tool as bt;
use occt_topo::{top_exp, Edge, Face, IndexedMapOfShape, Shape, ShapeEnum, Vertex};

use crate::error::{Error, Result};

/// `CheckEdgeLength`: is an edge with one vertex longer than nothing?
pub(crate) fn check_edge_length(e: &Edge) -> Result<bool> {
    let bc = BRepAdaptorCurve::new(e)?;
    let mut a_m = IndexedMapOfShape::new();
    top_exp::map_shapes(e, ShapeEnum::Vertex, &mut a_m);
    if a_m.extent() != 1 {
        return Ok(true);
    }
    const N: i32 = 10;
    let (f, l) = (bc.first_parameter(), bc.last_parameter());
    let dt = (l - f) / f64::from(N);
    let mut ln = 0.0;
    let mut p1 = bc.d0(f)?;
    for i in 1..=N {
        let p2 = bc.d0(if i == N { l } else { f + f64::from(i) * dt })?;
        ln += p1.distance(&p2);
        p1 = p2;
    }
    Ok(ln > precision::confusion())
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

/// `TopOpeBRepTool_TOOL::TggeomE`: the tangent at the parameter, which has to be on the curve.
pub fn tggeom_e_on_curve(par: f64, bc: &BRepAdaptorCurve, tg: &mut Vec3) -> Result<bool> {
    let (f, l) = (bc.first_parameter(), bc.last_parameter());
    let tolp = bc.resolution(bc.tolerance())?;
    let onf = (f - par).abs() < tolp;
    let onl = (l - par).abs() < tolp;
    let inbounds = f < par && par < l;
    if !inbounds && !onf && !onl {
        return Ok(false);
    }
    *tg = bc.d1(par)?.d1;
    tg.normalize()?;
    Ok(true)
}

/// `TopOpeBRepTool_TOOL::TggeomE` of an edge. False for a degenerated one and one without length.
pub fn tggeom_e(par: f64, e: &Edge, tg: &mut Vec3) -> Result<bool> {
    if bt::degenerated(e) || !check_edge_length(e)? {
        return Ok(false);
    }
    tggeom_e_on_curve(par, &BRepAdaptorCurve::new(e)?, tg)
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
