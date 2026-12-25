// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_ChBuilder_C3.cxx`: three chamfers at a vertex.

use occt_blend::chfids::HSurfData;
use occt_geom::geom2d::HCurve2d;
use occt_geom::{GeomAdaptorSurface, HCurve, HSurface};
use occt_gp::{Pnt, Pnt2d, Vec3};
use occt_topopebrep::ds::DataStructure;

use super::Builder;
use crate::error::{Error, Result};

/// `CoPlanar`, ChFi3d_ChBuilder_C3.cxx line 64.
pub(crate) fn co_planar(pnt_a: &Pnt, pnt_b: &Pnt, pnt_c: &Pnt, pnt_d: &Pnt) -> Result<bool> {
    Err(Error::NotImplemented("CoPlanar"))
}

/// `BoundSurf`, ChFi3d_ChBuilder_C3.cxx line 96.
pub(crate) fn bound_surf(s: &HSurface, pdeb: &Pnt2d, pfin: &Pnt2d) -> Result<GeomAdaptorSurface> {
    Err(Error::NotImplemented("BoundSurf"))
}

/// `ComputeIntersection`, ChFi3d_ChBuilder_C3.cxx line 131.
pub(crate) fn compute_intersection(
    dstr: &DataStructure,
    sd: &HSurfData,
    sd_coin: &HSurfData,
    pdeb: &Pnt,
    p2ddeb: &Pnt2d,
    pfin: &Pnt,
    p2dfin: &Pnt2d,
    gc: &mut Option<HCurve>,
    pc1: &mut Option<HCurve2d>,
    pc2: &mut Option<HCurve2d>,
    derudeb: &mut Vec3,
    dervdeb: &mut Vec3,
    ptcoindeb: &mut Pnt2d,
    tol3d: f64,
    tol2d: f64,
    tolreached: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("ComputeIntersection"))
}

impl Builder {
    /// `ChFi3d_ChBuilder::PerformThreeCorner`, ChFi3d_ChBuilder_C3.cxx line 202.
    pub fn ch_perform_three_corner(&mut self, jndex: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::PerformThreeCorner"))
    }
}
