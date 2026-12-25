// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_GEOMETRY.{hxx,cxx}`.

use occt_geom::geom2d::HCurve2d;
use occt_geom::HSurface;
use occt_gp::{Dir, Pnt2d};

use crate::error::{Error, Result};

/// `BASISCURVE2D`, TopOpeBRepTool_GEOMETRY.cxx line 35.
pub fn basis_curve2d(c: &HCurve2d) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("BASISCURVE2D"))
}

/// `FUN_tool_ngS`, TopOpeBRepTool_GEOMETRY.cxx line 113.
pub fn fun_tool_ng_s(p2d: &Pnt2d, s: &HSurface) -> Result<Dir> {
    Err(Error::NotImplemented("FUN_tool_ngS"))
}

/// `FUN_tool_closed`, TopOpeBRepTool_GEOMETRY.cxx line 327.
pub fn fun_tool_closed(
    s: &HSurface,
    uclosed: &mut bool,
    uperiod: &mut f64,
    vclosed: &mut bool,
    vperiod: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("FUN_tool_closed"))
}
