// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_2d.{hxx,cxx}`: curves of edges on faces, found or made.
//!
//! `GLOBAL_F2D` and the maps of the C++, which remember the curves made, have the life of a thread there: a port keeps
//! them in a `thread_local`

use occt_geom::geom2d::HCurve2d;
use occt_topo::{Edge, Face};

use crate::error::{Error, Result};
use crate::tool::C2DF;

/// `FC2D_FancestorE`, TopOpeBRepTool_2d.cxx line 61.
pub(crate) fn fc2d_fancestor_e(e: &Edge) -> Result<Face> {
    Err(Error::NotImplemented("FC2D_FancestorE"))
}

/// `FC2D_HasC3D`, TopOpeBRepTool_2d.cxx line 137.
pub fn fc2d_has_c3d(e: &Edge) -> Result<bool> {
    Err(Error::NotImplemented("FC2D_HasC3D"))
}

/// `FC2D_HasCurveOnSurface`, TopOpeBRepTool_2d.cxx line 147.
pub fn fc2d_has_curve_on_surface(e: &Edge, f: &Face) -> Result<bool> {
    Err(Error::NotImplemented("FC2D_HasCurveOnSurface"))
}

/// `FC2D_HasOldCurveOnSurface`, TopOpeBRepTool_2d.cxx line 157.
pub fn fc2d_has_old_curve_on_surface(
    e: &Edge,
    f: &Face,
    c2d: &mut Option<HCurve2d>,
    f2d: &mut f64,
    l2d: &mut f64,
    tol: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("FC2D_HasOldCurveOnSurface"))
}

/// `FC2D_HasOldCurveOnSurface`, TopOpeBRepTool_2d.cxx line 171.
pub fn fc2d_has_old_curve_on_surface_of(e: &Edge, f: &Face, c2d: &mut Option<HCurve2d>) -> Result<bool> {
    Err(Error::NotImplemented("FC2D_HasOldCurveOnSurface"))
}

/// `FC2D_PNewCurveOnSurface`, TopOpeBRepTool_2d.cxx line 181.
pub(crate) fn fc2d_p_new_curve_on_surface(e: &Edge, f: &Face) -> Result<Option<C2DF>> {
    Err(Error::NotImplemented("FC2D_PNewCurveOnSurface"))
}

/// `FC2D_HasNewCurveOnSurface`, TopOpeBRepTool_2d.cxx line 207.
pub fn fc2d_has_new_curve_on_surface(
    e: &Edge,
    f: &Face,
    c2d: &mut Option<HCurve2d>,
    f2d: &mut f64,
    l2d: &mut f64,
    tol: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("FC2D_HasNewCurveOnSurface"))
}

/// `FC2D_HasNewCurveOnSurface`, TopOpeBRepTool_2d.cxx line 223.
pub fn fc2d_has_new_curve_on_surface_of(e: &Edge, f: &Face, c2d: &mut Option<HCurve2d>) -> Result<bool> {
    Err(Error::NotImplemented("FC2D_HasNewCurveOnSurface"))
}

/// `FC2D_AddNewCurveOnSurface`, TopOpeBRepTool_2d.cxx line 233.
pub fn fc2d_add_new_curve_on_surface(c2d: &HCurve2d, e: &Edge, f: &Face, f2d: f64, l2d: f64, tol: f64) -> Result<i32> {
    Err(Error::NotImplemented("FC2D_AddNewCurveOnSurface"))
}

/// `FC2D_make2d`, TopOpeBRepTool_2d.cxx line 264.
pub(crate) fn fc2d_make2d(
    e: &Edge,
    f: &Face,
    f2d: &mut f64,
    l2d: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("FC2D_make2d"))
}

/// `FC2D_MakeCurveOnSurface`, TopOpeBRepTool_2d.cxx line 342.
/// C++ defaults: `trim3d = false`.
pub fn fc2d_make_curve_on_surface(
    e: &Edge,
    f: &Face,
    first: &mut f64,
    l: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("FC2D_MakeCurveOnSurface"))
}

/// `FC2D_CurveOnSurface`, TopOpeBRepTool_2d.cxx line 356.
/// C++ defaults: `trim3d = false`.
pub fn fc2d_curve_on_surface(
    e: &Edge,
    f: &Face,
    first: &mut f64,
    l: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("FC2D_CurveOnSurface"))
}

/// `FC2D_EditableCurveOnSurface`, TopOpeBRepTool_2d.cxx line 379.
/// C++ defaults: `trim3d = false`.
pub fn fc2d_editable_curve_on_surface(
    e: &Edge,
    f: &Face,
    first: &mut f64,
    l: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("FC2D_EditableCurveOnSurface"))
}

/// `FC2D_translate`, TopOpeBRepTool_2d.cxx line 410.
pub(crate) fn fc2d_translate(c2d: &mut HCurve2d, e: &Edge, f: &Face, ef: &Edge) -> Result<()> {
    Err(Error::NotImplemented("FC2D_translate"))
}

/// `FC2D_make2d`, TopOpeBRepTool_2d.cxx line 458.
pub(crate) fn fc2d_make2d_beside(
    e: &Edge,
    f: &Face,
    ef: &Edge,
    f2d: &mut f64,
    l2d: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("FC2D_make2d"))
}

/// `FC2D_CurveOnSurface`, TopOpeBRepTool_2d.cxx line 538.
/// C++ defaults: `trim3d = false`.
pub fn fc2d_curve_on_surface_beside(
    e: &Edge,
    f: &Face,
    ef: &Edge,
    f2d: &mut f64,
    l2d: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("FC2D_CurveOnSurface"))
}
