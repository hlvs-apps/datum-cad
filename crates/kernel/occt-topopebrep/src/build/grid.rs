// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Grid.cxx`: the functions of the file that `HBuilder` reaches

use occt_topo::Shape;

use crate::build::Builder;
use crate::error::{Error, Result};

impl Builder {
    /// `TopOpeBRepBuild_Builder::GFindSamDom`, TopOpeBRepBuild_Grid.cxx line 182.
    pub fn g_find_sam_dom_of(&self, s: &Shape, l1: &mut Vec<Shape>, l2: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::GFindSamDom"))
    }

    /// `TopOpeBRepBuild_Builder::GFindSamDom`, TopOpeBRepBuild_Grid.cxx line 197.
    pub fn g_find_sam_dom(&self, l1: &mut Vec<Shape>, l2: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::GFindSamDom"))
    }

    /// `TopOpeBRepBuild_Builder::GContains`, TopOpeBRepBuild_Grid.cxx line 421.
    pub fn g_contains(s: &Shape, l: &[Shape]) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::GContains"))
    }

    /// `TopOpeBRepBuild_Builder::GCopyList`, TopOpeBRepBuild_Grid.cxx line 441.
    pub fn g_copy_list_range(lin: &[Shape], i1: i32, i2: i32, lou: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::GCopyList"))
    }

    /// `TopOpeBRepBuild_Builder::GCopyList`, TopOpeBRepBuild_Grid.cxx line 459.
    pub fn g_copy_list(lin: &[Shape], lou: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::GCopyList"))
    }
}
