// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopTrans_SurfaceTransition.{hxx,cxx}` of `TKGeomAlgo`, which only `TopOpeBRepDS_FaceInterferenceTool` uses here.

use occt_gp::Dir;
use occt_topo::{Orientation, State};

use crate::error::{Error, Result};

/// The states before and after a curve on a reference surface, from the surfaces that meet at the curve.
#[derive(Clone, Debug)]
pub struct SurfaceTransition {
    tgt: Dir,
    norm: Dir,
    beafter: Dir,
    curv_ref: f64,
    ang: [[f64; 2]; 2],
    curv: [[f64; 2]; 2],
    ori: [[Orientation; 2]; 2],
    is_defined: bool,
    touch_flag: bool,
}

impl Default for SurfaceTransition {
    fn default() -> Self {
        Self::new()
    }
}

impl SurfaceTransition {
    /// `TopTrans_SurfaceTransition()`.
    pub fn new() -> Self {
        Self {
            tgt: Dir::DX,
            norm: Dir::DX,
            beafter: Dir::DX,
            curv_ref: 0.0,
            ang: [[0.0; 2]; 2],
            curv: [[0.0; 2]; 2],
            ori: [[Orientation::Forward; 2]; 2],
            is_defined: false,
            touch_flag: false,
        }
    }

    /// `TopTrans_SurfaceTransition::Reset(Tgt, Norm, MaxD, MinD, MaxCurv, MinCurv)`.
    pub fn reset(
        &mut self,
        tgt: &Dir,
        norm: &Dir,
        max_d: &Dir,
        min_d: &Dir,
        max_curv: f64,
        min_curv: f64,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopTrans_SurfaceTransition::Reset"))
    }

    /// `TopTrans_SurfaceTransition::Reset(Tgt, Norm)`: the reference surface is flat.
    pub fn reset_flat(&mut self, tgt: &Dir, norm: &Dir) -> Result<()> {
        Err(Error::NotImplemented("TopTrans_SurfaceTransition::Reset"))
    }

    /// `TopTrans_SurfaceTransition::Compare(Tole, Norm, MaxD, MinD, MaxCurv, MinCurv, S, O)`.
    pub fn compare(
        &mut self,
        tole: f64,
        norm: &Dir,
        max_d: &Dir,
        min_d: &Dir,
        max_curv: f64,
        min_curv: f64,
        s: Orientation,
        o: Orientation,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopTrans_SurfaceTransition::Compare"))
    }

    /// `TopTrans_SurfaceTransition::Compare(Tole, Norm, S, O)`: the surface is flat.
    pub fn compare_flat(&mut self, tole: f64, norm: &Dir, s: Orientation, o: Orientation) -> Result<()> {
        Err(Error::NotImplemented("TopTrans_SurfaceTransition::Compare"))
    }

    /// `TopTrans_SurfaceTransition::StateBefore()`.
    pub fn state_before(&self) -> Result<State> {
        Err(Error::NotImplemented("TopTrans_SurfaceTransition::StateBefore"))
    }

    /// `TopTrans_SurfaceTransition::StateAfter()`.
    pub fn state_after(&self) -> Result<State> {
        Err(Error::NotImplemented("TopTrans_SurfaceTransition::StateAfter"))
    }
}
