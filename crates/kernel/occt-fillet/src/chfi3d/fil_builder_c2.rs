// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_FilBuilder_C2.cxx`: two fillets at a vertex.

use occt_blend::chfids::HStripe;
use occt_brepadaptor::BRepAdaptorSurface;

use super::Builder;
use crate::error::{Error, Result};

/// `ToricRotule`, ChFi3d_FilBuilder_C2.cxx line 87.
pub(crate) fn toric_rotule(
    fac: &BRepAdaptorSurface,
    s1: &BRepAdaptorSurface,
    s2: &BRepAdaptorSurface,
    c1: &HStripe,
    c2: &HStripe,
) -> Result<bool> {
    Err(Error::NotImplemented("ToricRotule"))
}

/// `RemoveSD`, ChFi3d_FilBuilder_C2.cxx line 123.
pub(crate) fn remove_sd(stripe: &mut HStripe, num1: i32, num2: i32) -> Result<()> {
    Err(Error::NotImplemented("RemoveSD"))
}

impl Builder {
    /// `ChFi3d_FilBuilder::PerformTwoCorner`, ChFi3d_FilBuilder_C2.cxx line 143.
    pub fn fil_perform_two_corner(&mut self, index: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::PerformTwoCorner"))
    }
}
