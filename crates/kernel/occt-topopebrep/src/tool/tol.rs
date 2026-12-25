// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_tol.{hxx,cxx}`: the functions of the file that `HBuilder` reaches

use occt_bnd::BndBox;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_topo::Face;

use crate::error::{Error, Result};

/// `FTOL_FaceTolerances`, TopOpeBRepTool_tol.cxx line 41.
pub fn ftol_face_tolerances(
    b1: &BndBox,
    b2: &BndBox,
    my_face1: &Face,
    my_face2: &Face,
    my_surface1: &BRepAdaptorSurface,
    my_surface2: &BRepAdaptorSurface,
    my_tol1: &mut f64,
    my_tol2: &mut f64,
    deflection: &mut f64,
    max_uv: &mut f64,
) -> Result<()> {
    Err(Error::NotImplemented("FTOL_FaceTolerances"))
}

/// `FTOL_FaceTolerances3d`, TopOpeBRepTool_tol.cxx line 221.
pub fn ftol_face_tolerances3d(my_face1: &Face, my_face2: &Face, tol: &mut f64) -> Result<()> {
    Err(Error::NotImplemented("FTOL_FaceTolerances3d"))
}
