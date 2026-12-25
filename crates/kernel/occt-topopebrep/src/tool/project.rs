// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_PROJECT.{hxx,cxx}`.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::HSurface;
use occt_gp::{Pnt, Pnt2d};
use occt_topo::{Edge, Face};

use crate::error::{Error, Result};

/// `FUN_tool_getindex(ponc)`: which of the distances is the smallest, from 1; `None` where the C++ gives 0.
pub fn fun_tool_getindex(square_distances: &[f64]) -> Option<usize> {
    let mut best: Option<(usize, f64)> = None;
    for (i, &d) in square_distances.iter().enumerate() {
        if best.is_none_or(|(_, b)| d < b) {
            best = Some((i + 1, d));
        }
    }
    best.map(|(i, _)| i)
}

/// `FUN_tool_bounds`: the range of the edge.
pub fn fun_tool_bounds(e: &Edge, f: &mut f64, l: &mut f64) -> Result<()> {
    let bac = BRepAdaptorCurve::new(e)?;
    *f = bac.first_parameter();
    *l = bac.last_parameter();
    Ok(())
}

/// `FUN_tool_projPonC`, TopOpeBRepTool_PROJECT.cxx line 77.
pub fn fun_tool_proj_pon_c_in_range(
    p: &Pnt,
    tole: f64,
    bac: &BRepAdaptorCurve,
    pmin: f64,
    pmax: f64,
    param: &mut f64,
    dist: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_projPonC"))
}

/// `FUN_tool_projPonC`, TopOpeBRepTool_PROJECT.cxx line 132.
pub fn fun_tool_proj_pon_c(p: &Pnt, bac: &BRepAdaptorCurve, param: &mut f64, dist: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_projPonC"))
}

/// `FUN_tool_projPonS`, TopOpeBRepTool_PROJECT.cxx line 225.
/// C++ defaults: `an_ext_flag = Extrema_ExtFlag_MINMAX`, `an_ext_algo = Extrema_ExtAlgo_Grad`.
pub fn fun_tool_proj_pon_s(
    p: &Pnt,
    s: &HSurface,
    uv: &mut Pnt2d,
    dist: &mut f64,
    an_ext_flag: ExtFlag,
    an_ext_algo: ExtAlgo,
) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_projPonS"))
}

/// `FUN_tool_projPonE`, TopOpeBRepTool_PROJECT.cxx line 260.
pub fn fun_tool_proj_pon_e_with_tol(p: &Pnt, tole: f64, e: &Edge, param: &mut f64, dist: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_projPonE"))
}

/// `FUN_tool_projPonE`, TopOpeBRepTool_PROJECT.cxx line 293.
pub fn fun_tool_proj_pon_e(p: &Pnt, e: &Edge, param: &mut f64, dist: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_projPonE"))
}

/// `FUN_tool_projPonboundedF`, TopOpeBRepTool_PROJECT.cxx line 304.
pub fn fun_tool_proj_pon_bounded_f(p: &Pnt, f: &Face, uv: &mut Pnt2d, dist: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_projPonboundedF"))
}

/// `FUN_tool_projPonF`, TopOpeBRepTool_PROJECT.cxx line 350.
/// C++ defaults: `an_ext_flag = Extrema_ExtFlag_MINMAX`, `an_ext_algo = Extrema_ExtAlgo_Grad`.
pub fn fun_tool_proj_pon_f(
    p: &Pnt,
    f: &Face,
    uv: &mut Pnt2d,
    dist: &mut f64,
    an_ext_flag: ExtFlag,
    an_ext_algo: ExtAlgo,
) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_projPonF"))
}
