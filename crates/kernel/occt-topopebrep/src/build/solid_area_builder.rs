// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_SolidAreaBuilder.{hxx,cxx}`.

use crate::build::{Area3dBuilder, LoopClassifier, Loops};
use crate::error::{Error, Result};

/// The solids of a set of shells and faces.
#[derive(Clone, Debug, Default)]
pub struct SolidAreaBuilder {
    pub(crate) base: Area3dBuilder,
}

impl std::ops::Deref for SolidAreaBuilder {
    type Target = Area3dBuilder;
    fn deref(&self) -> &Area3dBuilder {
        &self.base
    }
}

impl std::ops::DerefMut for SolidAreaBuilder {
    fn deref_mut(&mut self) -> &mut Area3dBuilder {
        &mut self.base
    }
}

impl SolidAreaBuilder {
    pub fn new() -> Self {
        Self::default()
    }
}

impl SolidAreaBuilder {
    /// `TopOpeBRepBuild_SolidAreaBuilder::InitSolidAreaBuilder`, TopOpeBRepBuild_SolidAreaBuilder.cxx line 37.
    /// C++ defaults: `force_class = false`.
    pub fn init_solid_area_builder(
        &mut self,
        ls: &mut dyn Loops,
        lc: &mut dyn LoopClassifier,
        force_class: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidAreaBuilder::InitSolidAreaBuilder"))
    }
}
