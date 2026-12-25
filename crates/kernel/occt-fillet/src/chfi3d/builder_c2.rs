// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_C2.cxx`: two stripes that end at a vertex, by intersection.

use occt_geom::{GeomAdaptorCurve, GeomAdaptorSurface};

use super::Builder;
use crate::error::{Error, Result};

/// `Reduce`, ChFi3d_Builder_C2.cxx line 62.
pub(crate) fn reduce_surfaces(
    p1: f64,
    p2: f64,
    hs1: &mut GeomAdaptorSurface,
    hs2: &mut GeomAdaptorSurface,
) -> Result<()> {
    Err(Error::NotImplemented("Reduce"))
}

/// `Reduce`, ChFi3d_Builder_C2.cxx line 85.
pub(crate) fn reduce_curve(p1: f64, p2: f64, hc: &mut GeomAdaptorCurve) -> Result<()> {
    Err(Error::NotImplemented("Reduce"))
}

impl Builder {
    /// `ChFi3d_Builder::PerformTwoCornerbyInter`, ChFi3d_Builder_C2.cxx line 108.
    pub fn perform_two_corner_by_inter(&mut self, index: i32) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformTwoCornerbyInter"))
    }

    /// `ChFi3d_Builder::UpdateTolesp`, ChFi3d_Builder_C2.cxx line 814.
    pub fn update_tolesp(&mut self) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::UpdateTolesp"))
    }
}
