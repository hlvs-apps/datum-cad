// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Builder1.{hxx,cxx}`: what `HBuilder::Perform(HDS)` and `MergeSolid` reach.
//!
//! Everything else of the class, and all of `TopOpeBRepBuild_Builder1_1.cxx` and `_2.cxx`, serves `Perform(HDS, S1, S2)`
//! for a boolean of two bodies, which `ChFi3d` never calls. `Clear` only calls that of the base class, so the virtual
//! call in `Builder::Perform` needs no detour here.

use std::ops::{Deref, DerefMut};
use std::rc::Rc;

use super::Builder;
use crate::ds::{BuildTool, HDataStructure};
use crate::error::Result;

/// The builder that `HBuilder` holds.
pub struct Builder1(Builder);

impl Deref for Builder1 {
    type Target = Builder;
    fn deref(&self) -> &Builder {
        &self.0
    }
}

impl DerefMut for Builder1 {
    fn deref_mut(&mut self) -> &mut Builder {
        &mut self.0
    }
}

impl Builder1 {
    /// `TopOpeBRepBuild_Builder1(BT)`.
    pub fn new(bt: &BuildTool) -> Self {
        Builder1(Builder::new(bt))
    }

    /// `Clear()`.
    pub fn clear(&mut self) -> Result<()> {
        self.0.clear()
    }

    /// `Perform(HDS)`.
    pub fn perform(&mut self, hds: &Rc<HDataStructure>) -> Result<()> {
        self.0.perform(hds)
    }
}
