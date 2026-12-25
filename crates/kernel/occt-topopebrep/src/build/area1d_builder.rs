// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Area1dBuilder.{hxx,cxx}`.

use crate::build::{AreaBuilder, HLoop, LoopClassifier, Loops};
use crate::error::{Error, Result};

/// Areas on an edge, bounded by vertices.
#[derive(Clone, Debug, Default)]
pub struct Area1dBuilder {
    pub(crate) base: AreaBuilder,
}

impl std::ops::Deref for Area1dBuilder {
    type Target = AreaBuilder;
    fn deref(&self) -> &AreaBuilder {
        &self.base
    }
}

impl std::ops::DerefMut for Area1dBuilder {
    fn deref_mut(&mut self) -> &mut AreaBuilder {
        &mut self.base
    }
}

impl Area1dBuilder {
    pub fn new() -> Self {
        Self::default()
    }
}

impl Area1dBuilder {
    /// `TopOpeBRepBuild_Area1dBuilder::InitAreaBuilder`, TopOpeBRepBuild_Area1dBuilder.cxx line 67.
    /// C++ defaults: `force_class = false`.
    pub fn init_area_builder(
        &mut self,
        ls: &mut dyn Loops,
        lc: &mut dyn LoopClassifier,
        force_class: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Area1dBuilder::InitAreaBuilder"))
    }

    /// `TopOpeBRepBuild_Area1dBuilder::ADD_Loop_TO_LISTOFLoop`, TopOpeBRepBuild_Area1dBuilder.cxx line 302.
    /// C++ defaults: `s = nullptr`.
    pub fn add_loop_to_list_of_loop(&self, l: &HLoop, lol: &mut Vec<HLoop>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Area1dBuilder::ADD_Loop_TO_LISTOFLoop"))
    }

    /// `TopOpeBRepBuild_Area1dBuilder::REM_Loop_FROM_LISTOFLoop`, TopOpeBRepBuild_Area1dBuilder.cxx line 329.
    /// C++ defaults: `s = nullptr`.
    pub fn rem_loop_from_list_of_loop(&self, it: usize, a: &mut Vec<HLoop>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Area1dBuilder::REM_Loop_FROM_LISTOFLoop"))
    }

    /// `TopOpeBRepBuild_Area1dBuilder::ADD_LISTOFLoop_TO_LISTOFLoop`, TopOpeBRepBuild_Area1dBuilder.cxx line 368.
    /// C++ defaults: `s = nullptr`, `s1 = nullptr`, `s2 = nullptr`.
    pub fn add_list_of_loop_to_list_of_loop(&self, a1: &mut Vec<HLoop>, a2: &mut Vec<HLoop>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Area1dBuilder::ADD_LISTOFLoop_TO_LISTOFLoop"))
    }
}
