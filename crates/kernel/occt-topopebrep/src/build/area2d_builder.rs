// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Area2dBuilder.{hxx,cxx}`.

use crate::build::{AreaBuilder, LoopClassifier, Loops};
use crate::error::Result;

/// Areas on a face, bounded by wires.
#[derive(Clone, Debug, Default)]
pub struct Area2dBuilder {
    pub(crate) base: AreaBuilder,
}

impl std::ops::Deref for Area2dBuilder {
    type Target = AreaBuilder;
    fn deref(&self) -> &AreaBuilder {
        &self.base
    }
}

impl std::ops::DerefMut for Area2dBuilder {
    fn deref_mut(&mut self) -> &mut AreaBuilder {
        &mut self.base
    }
}

impl Area2dBuilder {
    pub fn new() -> Self {
        Self::default()
    }
}

impl Area2dBuilder {
    /// `InitAreaBuilder`: as the one of the base class; boundary loops alone make one area. C++ default: `force_class` =
    /// false.
    pub fn init_area_builder(
        &mut self,
        ls: &mut dyn Loops,
        lc: &mut dyn LoopClassifier,
        force_class: bool,
    ) -> Result<()> {
        let boundaryloops = self.base.make_areas(ls, lc, force_class)?;
        if !boundaryloops.is_empty() && self.base.area.is_empty() {
            self.base.area.push(boundaryloops);
        }
        self.base.init_area();
        Ok(())
    }
}
