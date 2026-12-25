// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Area3dBuilder.{hxx,cxx}`.

use crate::build::{AreaBuilder, LoopClassifier, Loops};
use crate::error::{Error, Result};

/// Areas in space, bounded by shells.
#[derive(Clone, Debug, Default)]
pub struct Area3dBuilder {
    pub(crate) base: AreaBuilder,
}

impl std::ops::Deref for Area3dBuilder {
    type Target = AreaBuilder;
    fn deref(&self) -> &AreaBuilder {
        &self.base
    }
}

impl std::ops::DerefMut for Area3dBuilder {
    fn deref_mut(&mut self) -> &mut AreaBuilder {
        &mut self.base
    }
}

impl Area3dBuilder {
    pub fn new() -> Self {
        Self::default()
    }
}

impl Area3dBuilder {
    /// `TopOpeBRepBuild_Area3dBuilder::InitAreaBuilder`, TopOpeBRepBuild_Area3dBuilder.cxx line 37.
    /// C++ defaults: `force_class = false`.
    pub fn init_area_builder(
        &mut self,
        ls: &mut dyn Loops,
        lc: &mut dyn LoopClassifier,
        force_class: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Area3dBuilder::InitAreaBuilder"))
    }
}
