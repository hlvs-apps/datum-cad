// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_ChBuilder_C2.cxx`: two chamfers at a vertex.

use super::Builder;
use crate::error::Result;

impl Builder {
    /// `ChFi3d_ChBuilder::PerformTwoCorner`, ChFi3d_ChBuilder_C2.cxx line 21: two chamfers at a vertex.
    pub fn ch_perform_two_corner(&mut self, index: i32) -> Result<()> {
        self.perform_two_corner_by_inter(index)?;
        Ok(())
    }
}
