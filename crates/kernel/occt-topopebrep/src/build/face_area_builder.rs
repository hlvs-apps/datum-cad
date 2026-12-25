// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_FaceAreaBuilder.{hxx,cxx}`.

use crate::build::{Area2dBuilder, LoopClassifier, Loops};
use crate::error::{Error, Result};

/// The faces of a set of wires and edges.
#[derive(Clone, Debug, Default)]
pub struct FaceAreaBuilder {
    pub(crate) base: Area2dBuilder,
}

impl std::ops::Deref for FaceAreaBuilder {
    type Target = Area2dBuilder;
    fn deref(&self) -> &Area2dBuilder {
        &self.base
    }
}

impl std::ops::DerefMut for FaceAreaBuilder {
    fn deref_mut(&mut self) -> &mut Area2dBuilder {
        &mut self.base
    }
}

impl FaceAreaBuilder {
    pub fn new() -> Self {
        Self::default()
    }
}

impl FaceAreaBuilder {
    /// `TopOpeBRepBuild_FaceAreaBuilder::InitFaceAreaBuilder`, TopOpeBRepBuild_FaceAreaBuilder.cxx line 36.
    /// C++ defaults: `force_class = false`.
    pub fn init_face_area_builder(
        &mut self,
        ls: &mut dyn Loops,
        lc: &mut dyn LoopClassifier,
        force_class: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceAreaBuilder::InitFaceAreaBuilder"))
    }
}
