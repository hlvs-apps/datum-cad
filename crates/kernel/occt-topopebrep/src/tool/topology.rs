// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_TOPOLOGY.{hxx,cxx}`: the functions of the file that `HBuilder` reaches

use occt_brepadaptor::BRepAdaptorCurve;
use occt_gp::{Pnt, Pnt2d, Vec3};
use occt_topo::{Edge, Face, Orientation, Shape, ShapeEnum};

use crate::error::{Error, Result};

/// `FUN_tool_value`, TopOpeBRepTool_TOPOLOGY.cxx line 313.
pub fn fun_tool_value_on_edge(par: f64, e: &Edge, p: &mut Pnt) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_value"))
}

/// `FUN_tool_value`, TopOpeBRepTool_TOPOLOGY.cxx line 328.
pub fn fun_tool_value_on_face(uv: &Pnt2d, f: &Face, p: &mut Pnt) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_value"))
}

/// `FUN_tool_orientEinF`, TopOpeBRepTool_TOPOLOGY.cxx line 401.
pub fn fun_tool_orient_e_in_f(e: &Edge, f: &Face, ori_ein_f: &mut Orientation) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_orientEinF"))
}

/// `FUN_tool_orientEinFFORWARD`, TopOpeBRepTool_TOPOLOGY.cxx line 421.
pub fn fun_tool_orient_e_in_f_forward(e: &Edge, f: &Face, ori_ein_f: &mut Orientation) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_orientEinFFORWARD"))
}

/// `FUN_tool_nggeomF`, TopOpeBRepTool_TOPOLOGY.cxx line 460.
pub fn fun_tool_nggeom_f(p2d: &Pnt2d, f: &Face) -> Result<Vec3> {
    Err(Error::NotImplemented("FUN_tool_nggeomF"))
}

/// `FUN_tool_plane`, TopOpeBRepTool_TOPOLOGY.cxx line 681.
pub fn fun_tool_plane(f: &Shape) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_plane"))
}

/// `FUN_tool_closedS`, TopOpeBRepTool_TOPOLOGY.cxx line 697.
pub fn fun_tool_closed_s_periods(
    f: &Shape,
    uclosed: &mut bool,
    uperiod: &mut f64,
    vclosed: &mut bool,
    vperiod: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_closedS"))
}

/// `FUN_tool_closedS`, TopOpeBRepTool_TOPOLOGY.cxx line 714.
pub fn fun_tool_closed_s(f: &Shape) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_closedS"))
}

/// `FUN_tool_parE`, TopOpeBRepTool_TOPOLOGY.cxx line 932.
pub fn fun_tool_par_e_with_tol(e0: &Edge, par0: f64, e: &Edge, par: &mut f64, tol: f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_parE"))
}

/// `FUN_tool_parE`, TopOpeBRepTool_TOPOLOGY.cxx line 956.
pub fn fun_tool_par_e(e0: &Edge, par0: f64, e: &Edge, par: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_parE"))
}

/// `FUN_tool_parF`, TopOpeBRepTool_TOPOLOGY.cxx line 969.
pub fn fun_tool_par_f_with_tol(e: &Edge, par: f64, f: &Face, uv: &mut Pnt2d, tol3d: f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_parF"))
}

/// `FUN_tool_parF`, TopOpeBRepTool_TOPOLOGY.cxx line 994.
pub fn fun_tool_par_f(e: &Edge, par: f64, f: &Face, uv: &mut Pnt2d) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_parF"))
}

/// `FUN_tool_paronEF`, TopOpeBRepTool_TOPOLOGY.cxx line 1005.
pub fn fun_tool_paron_ef_with_tol(e: &Edge, par: f64, f: &Face, uv: &mut Pnt2d, tol3d: f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_paronEF"))
}

/// `FUN_tool_paronEF`, TopOpeBRepTool_TOPOLOGY.cxx line 1028.
pub fn fun_tool_paron_ef(e: &Edge, par: f64, f: &Face, uv: &mut Pnt2d) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_paronEF"))
}

/// `FUN_tool_findPinBAC`, TopOpeBRepTool_TOPOLOGY.cxx line 1113.
pub fn fun_tool_find_pin_bac(bac: &BRepAdaptorCurve, p: &mut Pnt, par: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_findPinBAC"))
}

/// `FUN_tool_findparinBAC`, TopOpeBRepTool_TOPOLOGY.cxx line 1121.
pub fn fun_tool_findpar_in_bac(bac: &BRepAdaptorCurve, par: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_findparinBAC"))
}

/// `FUN_tool_findPinE`, TopOpeBRepTool_TOPOLOGY.cxx line 1138.
pub fn fun_tool_find_pin_e(e: &Shape, p: &mut Pnt, par: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_findPinE"))
}

/// `FUN_tool_maxtol`, TopOpeBRepTool_TOPOLOGY.cxx line 1148.
pub fn fun_tool_maxtol_of_type(s: &Shape, typ: ShapeEnum, maxtol: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_maxtol"))
}

/// `FUN_tool_maxtol`, TopOpeBRepTool_TOPOLOGY.cxx line 1183.
pub fn fun_tool_maxtol(s: &Shape) -> Result<f64> {
    Err(Error::NotImplemented("FUN_tool_maxtol"))
}

/// `FUN_tool_pcurveonF`, TopOpeBRepTool_TOPOLOGY.cxx line 1347.
pub fn fun_tool_pcurveon_f(f: &Face, e: &mut Edge) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_pcurveonF"))
}

/// `FUN_tool_curvesSO`, TopOpeBRepTool_TOPOLOGY.cxx line 1443.
pub fn fun_tool_curves_so_at(e1: &Edge, p1: f64, e2: &Edge, p2: f64, so: &mut bool) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_curvesSO"))
}

/// `FUN_tool_curvesSO`, TopOpeBRepTool_TOPOLOGY.cxx line 1481.
pub fn fun_tool_curves_so_near(e1: &Edge, p1: f64, e2: &Edge, so: &mut bool) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_curvesSO"))
}

/// `FUN_tool_curvesSO`, TopOpeBRepTool_TOPOLOGY.cxx line 1498.
pub fn fun_tool_curves_so(e1: &Edge, e2: &Edge, so: &mut bool) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_curvesSO"))
}

/// `FUN_ds_CopyEdge`, TopOpeBRepTool_TOPOLOGY.cxx line 1573.
pub fn fun_ds_copy_edge(ein: &Shape, eou: &mut Shape) -> Result<()> {
    Err(Error::NotImplemented("FUN_ds_CopyEdge"))
}

/// `FUN_ds_Parameter`, TopOpeBRepTool_TOPOLOGY.cxx line 1585.
pub fn fun_ds_parameter(e: &Shape, v: &Shape, p: f64) -> Result<()> {
    Err(Error::NotImplemented("FUN_ds_Parameter"))
}
