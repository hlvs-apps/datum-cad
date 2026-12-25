// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_FaceBuilder.{hxx,cxx}`.

use occt_topo::{Face, IndexedDataMapOfShape, Shape};

use crate::build::{BlockBuilder, BlockIterator, FaceAreaBuilder, LoopSet, ShapeSetClass, WireEdgeSet};
use crate::error::{Error, Result};

/// Builds the faces that a set of wires and edges bounds on a face.
#[derive(Clone, Default)]
pub struct FaceBuilder {
    face: Face,
    loop_set: LoopSet,
    block_iterator: BlockIterator,
    block_builder: BlockBuilder,
    face_area_builder: FaceAreaBuilder,
    mosi: IndexedDataMapOfShape<i32>,
}

impl FaceBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Face()`.
    pub fn face(&self) -> &Face {
        &self.face
    }
}

impl FaceBuilder {
    /// `TopOpeBRepBuild_FaceBuilder::TopOpeBRepBuild_FaceBuilder`, TopOpeBRepBuild_FaceBuilder.cxx line 63.
    /// C++ defaults: `force_class = false`.
    pub fn from_wire_edge_set(wes: &mut WireEdgeSet, f: &Shape, force_class: bool) -> Result<Self> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::TopOpeBRepBuild_FaceBuilder"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::InitFaceBuilder`, TopOpeBRepBuild_FaceBuilder.cxx line 72.
    pub fn init_face_builder(&mut self, wes: &mut WireEdgeSet, f: &Shape, force_class: bool) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::InitFaceBuilder"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::InitFace`, TopOpeBRepBuild_FaceBuilder.cxx line 458.
    pub fn init_face(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::InitFace"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::MoreFace`, TopOpeBRepBuild_FaceBuilder.cxx line 466.
    pub fn more_face(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::MoreFace"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::NextFace`, TopOpeBRepBuild_FaceBuilder.cxx line 474.
    pub fn next_face(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::NextFace"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::InitWire`, TopOpeBRepBuild_FaceBuilder.cxx line 481.
    pub fn init_wire(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::InitWire"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::MoreWire`, TopOpeBRepBuild_FaceBuilder.cxx line 489.
    pub fn more_wire(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::MoreWire"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::NextWire`, TopOpeBRepBuild_FaceBuilder.cxx line 497.
    pub fn next_wire(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::NextWire"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::IsOldWire`, TopOpeBRepBuild_FaceBuilder.cxx line 504.
    pub fn is_old_wire(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::IsOldWire"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::OldWire`, TopOpeBRepBuild_FaceBuilder.cxx line 513.
    pub fn old_wire(&self) -> Result<Shape> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::OldWire"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::FindNextValidElement`, TopOpeBRepBuild_FaceBuilder.cxx line 522.
    pub fn find_next_valid_element(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::FindNextValidElement"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::InitEdge`, TopOpeBRepBuild_FaceBuilder.cxx line 545.
    pub fn init_edge(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::InitEdge"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::MoreEdge`, TopOpeBRepBuild_FaceBuilder.cxx line 564.
    pub fn more_edge(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::MoreEdge"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::NextEdge`, TopOpeBRepBuild_FaceBuilder.cxx line 572.
    pub fn next_edge(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::NextEdge"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::Edge`, TopOpeBRepBuild_FaceBuilder.cxx line 580.
    pub fn edge(&self) -> Result<Shape> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::Edge"))
    }

    /// `TopOpeBRepBuild_FaceBuilder::MakeLoops`, TopOpeBRepBuild_FaceBuilder.cxx line 633.
    pub fn make_loops(&mut self, ss: &mut dyn ShapeSetClass) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_FaceBuilder::MakeLoops"))
    }
}
