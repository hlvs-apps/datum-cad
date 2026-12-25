// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_SolidBuilder.{hxx,cxx}`.

use occt_topo::Shape;

use crate::build::{BlockBuilder, BlockIterator, LoopSet, ShapeSetClass, ShellFaceSet, SolidAreaBuilder};
use crate::error::{Error, Result};

/// Builds the solids that a set of shells and faces bounds.
#[derive(Clone, Debug, Default)]
pub struct SolidBuilder {
    loop_set: LoopSet,
    block_iterator: BlockIterator,
    block_builder: BlockBuilder,
    solid_area_builder: SolidAreaBuilder,
}

impl SolidBuilder {
    pub fn new() -> Self {
        Self::default()
    }
}

impl SolidBuilder {
    /// `TopOpeBRepBuild_SolidBuilder::TopOpeBRepBuild_SolidBuilder`, TopOpeBRepBuild_SolidBuilder.cxx line 28.
    /// C++ defaults: `force_class = false`.
    pub fn from_shell_face_set(sfs: &mut ShellFaceSet, force_class: bool) -> Result<Self> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::TopOpeBRepBuild_SolidBuilder"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::InitSolidBuilder`, TopOpeBRepBuild_SolidBuilder.cxx line 36.
    pub fn init_solid_builder(&mut self, sfs: &mut ShellFaceSet, force_class: bool) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::InitSolidBuilder"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::InitSolid`, TopOpeBRepBuild_SolidBuilder.cxx line 48.
    pub fn init_solid(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::InitSolid"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::MoreSolid`, TopOpeBRepBuild_SolidBuilder.cxx line 56.
    pub fn more_solid(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::MoreSolid"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::NextSolid`, TopOpeBRepBuild_SolidBuilder.cxx line 64.
    pub fn next_solid(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::NextSolid"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::InitShell`, TopOpeBRepBuild_SolidBuilder.cxx line 71.
    pub fn init_shell(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::InitShell"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::MoreShell`, TopOpeBRepBuild_SolidBuilder.cxx line 79.
    pub fn more_shell(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::MoreShell"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::NextShell`, TopOpeBRepBuild_SolidBuilder.cxx line 87.
    pub fn next_shell(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::NextShell"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::IsOldShell`, TopOpeBRepBuild_SolidBuilder.cxx line 94.
    pub fn is_old_shell(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::IsOldShell"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::OldShell`, TopOpeBRepBuild_SolidBuilder.cxx line 103.
    pub fn old_shell(&self) -> Result<Shape> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::OldShell"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::InitFace`, TopOpeBRepBuild_SolidBuilder.cxx line 112.
    pub fn init_face(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::InitFace"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::MoreFace`, TopOpeBRepBuild_SolidBuilder.cxx line 130.
    pub fn more_face(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::MoreFace"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::NextFace`, TopOpeBRepBuild_SolidBuilder.cxx line 138.
    pub fn next_face(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::NextFace"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::Face`, TopOpeBRepBuild_SolidBuilder.cxx line 145.
    pub fn face(&self) -> Result<Shape> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::Face"))
    }

    /// `TopOpeBRepBuild_SolidBuilder::MakeLoops`, TopOpeBRepBuild_SolidBuilder.cxx line 156.
    pub fn make_loops(&mut self, ss: &mut dyn ShapeSetClass) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_SolidBuilder::MakeLoops"))
    }
}
