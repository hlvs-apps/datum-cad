// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_FilBuilder_C3.cxx`: three fillets at a vertex.

use occt_blend::chfids::HStripe;
use occt_gp::Vec3;
use occt_topo::Face;
use occt_topopebrep::ds::DataStructure;

use super::Builder;
use crate::error::{Error, Result};

/// `SearchPivot`, ChFi3d_FilBuilder_C3.cxx line 78.
pub(crate) fn search_pivot(s: &mut [i32], u: &[[f64; 3]; 3], t: f64) -> Result<i32> {
    Err(Error::NotImplemented("SearchPivot"))
}

/// `SearchFD`, ChFi3d_FilBuilder_C3.cxx line 109.
pub(crate) fn search_fd(
    dstr: &DataStructure,
    cd1: &HStripe,
    cd2: &HStripe,
    sens1: i32,
    sens2: i32,
    i1: &mut i32,
    i2: &mut i32,
    p1: &mut f64,
    p2: &mut f64,
    ind1: i32,
    ind2: i32,
    face: &mut Face,
    sameside: &mut bool,
    jf1: &mut i32,
    jf2: &mut i32,
) -> Result<bool> {
    Err(Error::NotImplemented("SearchFD"))
}

/// `ToricCorner`, ChFi3d_FilBuilder_C3.cxx line 219.
pub(crate) fn toric_corner(f: &Face, rd: f64, rf: f64, v: &Vec3) -> Result<bool> {
    Err(Error::NotImplemented("ToricCorner"))
}

impl Builder {
    /// `ChFi3d_FilBuilder::PerformThreeCorner`, ChFi3d_FilBuilder_C3.cxx line 241.
    pub fn fil_perform_three_corner(&mut self, jndex: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::PerformThreeCorner"))
    }
}
