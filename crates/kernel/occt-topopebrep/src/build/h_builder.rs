// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_HBuilder.{hxx,cxx}`: the functions that `ChFi3d` uses, and `MergeShapes`.
//!
//! The C++ holds the object behind a handle; `ChFi3d_Builder` is its only owner, so here it is a member there.

use std::rc::Rc;

use occt_topo::{Shape, State};

use super::Builder1;
use crate::ds::{BuildTool, HDataStructure};
use crate::error::Result;

/// Makes the new shapes of a data structure and merges them into the old ones.
pub struct HBuilder {
    builder: Builder1,
}

impl HBuilder {
    /// `new TopOpeBRepBuild_HBuilder(BT)`.
    pub fn new(bt: &BuildTool) -> Self {
        Self { builder: Builder1::new(bt) }
    }

    pub fn build_tool(&self) -> &BuildTool {
        self.builder.build_tool()
    }

    pub fn change_build_tool(&mut self) -> &mut BuildTool {
        self.builder.change_build_tool()
    }

    /// `Perform(HDS)`: makes the vertices, edges and faces of the new geometry.
    pub fn perform(&mut self, hds: &Rc<HDataStructure>) -> Result<()> {
        self.builder.perform(hds)
    }

    /// `DataStructure()`: `None` before `Perform`.
    pub fn data_structure(&self) -> Option<&Rc<HDataStructure>> {
        self.builder.data_structure()
    }

    /// `Clear()`.
    pub fn clear(&mut self) -> Result<()> {
        self.builder.clear()
    }

    /// `MergeSolid(S, ToBuild)`: puts the parts of `S` with this state together with the new faces.
    pub fn merge_solid(&mut self, s: &Shape, to_build: State) -> Result<()> {
        self.builder.merge_solid(s, to_build)
    }

    /// `MergeShapes(S1, ToBuild1, S2, ToBuild2)`: puts the parts of both shapes with these states together. Only the
    /// general way: `Perform(HDS, S1, S2)`, which finds the special cases of two bodies, has no port.
    pub fn merge_shapes(&mut self, s1: &Shape, to_build1: State, s2: &Shape, to_build2: State) -> Result<()> {
        self.builder.merge_shapes(s1, to_build1, s2, to_build2)
    }

    /// `IsSplit(S, ToBuild)`.
    pub fn is_split(&self, s: &Shape, to_build: State) -> bool {
        self.builder.is_split(s, to_build)
    }

    /// `Splits(S, ToBuild)`: the parts of `S` with this state.
    pub fn splits(&self, s: &Shape, to_build: State) -> &[Shape] {
        self.builder.splits(s, to_build)
    }

    /// `Merged(S, ToBuild)`: the shapes that `S` became.
    pub fn merged(&self, s: &Shape, to_build: State) -> &[Shape] {
        self.builder.merged(s, to_build)
    }

    /// `NewVertex(I)`: the vertex made at a point of the data structure.
    pub fn new_vertex(&self, i: i32) -> Result<&Shape> {
        self.builder.new_vertex(i)
    }

    /// `NewEdges(I)`: the edges made on a curve of the data structure.
    pub fn new_edges(&self, i: i32) -> &[Shape] {
        self.builder.new_edges(i)
    }

    /// `NewFaces(I)`: the faces made on a surface of the data structure.
    pub fn new_faces(&self, i: i32) -> Result<&[Shape]> {
        self.builder.new_faces(i)
    }
}
