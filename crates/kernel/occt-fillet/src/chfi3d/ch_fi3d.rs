// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d.{hxx,cxx}`.

use occt_blend::chfids::TypeOfConcavity;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::Shape as GeomAbsShape;
use occt_gp::Pnt2d;
use occt_topo::{Edge, Face, Orientation};

use crate::error::{Error, Result};

/// `ChFi3d::DefineConnectType`, ChFi3d.cxx line 40.
pub fn define_connect_type(
    e: &Edge,
    f1: &Face,
    f2: &Face,
    sin_tol: f64,
    correct_point: bool,
) -> Result<TypeOfConcavity> {
    Err(Error::NotImplemented("ChFi3d::DefineConnectType"))
}

/// `ChFi3d::IsTangentFaces`, ChFi3d.cxx line 160.
/// C++ defaults: `the_order = GeomAbs_G1`.
pub fn is_tangent_faces(the_edge: &Edge, the_face1: &Face, the_face2: &Face, the_order: GeomAbsShape) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d::IsTangentFaces"))
}

/// `ChFi3d::ConcaveSide`, ChFi3d.cxx line 302.
pub fn concave_side(
    s1: &BRepAdaptorSurface,
    s2: &BRepAdaptorSurface,
    e: &Edge,
    or1: &mut Orientation,
    or2: &mut Orientation,
) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d::ConcaveSide"))
}

/// `ChFi3d::NextSide`, ChFi3d.cxx line 537.
pub fn next_side(
    or1: &mut Orientation,
    or2: &mut Orientation,
    or_save1: Orientation,
    or_save2: Orientation,
    choix_save: i32,
) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d::NextSide"))
}

/// `ChFi3d::NextSide`, ChFi3d.cxx line 606.
pub fn next_side_of_face(or: &mut Orientation, or_save: Orientation, or_face: Orientation) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d::NextSide"))
}

/// `ChFi3d::SameSide`, ChFi3d.cxx line 622.
pub fn same_side(
    or: Orientation,
    or_save1: Orientation,
    or_save2: Orientation,
    or_face1: Orientation,
    or_face2: Orientation,
) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d::SameSide"))
}

/// `Correct2dPoint`, ChFi3d.cxx line 650.
pub fn correct2d_point(the_f: &Face, the_p2d: &mut Pnt2d) -> Result<()> {
    Err(Error::NotImplemented("Correct2dPoint"))
}
