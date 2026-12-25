// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_BuildFaces.cxx`.

use std::rc::Rc;

use crate::build::Builder;
use crate::ds::HDataStructure;
use crate::error::{Error, Result};

impl Builder {
    /// `TopOpeBRepBuild_Builder::BuildFaces`, TopOpeBRepBuild_BuildFaces.cxx line 40.
    pub fn build_faces_of_surface(&mut self, i_s: i32, hds: &Rc<HDataStructure>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::BuildFaces"))
    }

    /// `TopOpeBRepBuild_Builder::BuildFaces`, TopOpeBRepBuild_BuildFaces.cxx line 99.
    pub fn build_faces(&mut self, hds: &Rc<HDataStructure>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::BuildFaces"))
    }
}
