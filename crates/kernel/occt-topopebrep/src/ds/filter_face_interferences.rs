// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_FilterFaceInterferences.cxx`.

use crate::ds::{DataMapOfShapeListOfShapeOn1State, Filter};
use crate::error::{Error, Result};

impl Filter<'_> {
    /// `TopOpeBRepDS_Filter::ProcessFaceInterferences`, TopOpeBRepDS_FilterFaceInterferences.cxx line 37.
    pub fn process_face_interferences_of(&mut self, six: i32, m_esp: &DataMapOfShapeListOfShapeOn1State) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_Filter::ProcessFaceInterferences"))
    }
}
