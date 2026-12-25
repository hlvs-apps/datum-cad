// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Merge.cxx`.

use occt_topo::{Shape, State};

use crate::build::{Builder, EdgeBuilder, FaceBuilder, SolidBuilder};
use crate::ds::ListOfShapeOn1State;
use crate::error::{Error, Result};

impl Builder {
    /// `Merged(S, ToBuild)`: the shapes that `S` became.
    pub fn merged(&self, s: &Shape, to_build: State) -> &[Shape] {
        let m = match to_build {
            State::Out => &self.merged_out,
            State::In => &self.merged_in,
            State::On => &self.merged_on,
            State::Unknown => return &[],
        };
        m.seek(s).map_or(&[], |l| l.list_on_state())
    }

    pub fn change_merged(&mut self, s: &Shape, to_build: State) -> &mut Vec<Shape> {
        let m = match to_build {
            State::Out => &mut self.merged_out,
            State::In => &mut self.merged_in,
            State::On => &mut self.merged_on,
            State::Unknown => return &mut self.empty_shape_list,
        };
        let i = m.add(s, ListOfShapeOn1State::new());
        m.change_from_index(i).change_list_on_state()
    }

    /// `MergeSolid(S, ToBuild)`.
    pub fn merge_solid(&mut self, s: &Shape, to_build: State) -> Result<()> {
        self.merge_shapes(s, to_build, &Shape::default(), to_build)
    }
}

/// `CorrectEdgeOrientation`, TopOpeBRepBuild_Merge.cxx line 48.
pub(crate) fn correct_edge_orientation(a_wire: &mut Shape) -> Result<()> {
    Err(Error::NotImplemented("CorrectEdgeOrientation"))
}

/// `CorrectUnclosedWire`, TopOpeBRepBuild_Merge.cxx line 138.
pub(crate) fn correct_unclosed_wire(a_wire: &mut Shape) -> Result<()> {
    Err(Error::NotImplemented("CorrectUnclosedWire"))
}

impl Builder {
    /// `TopOpeBRepBuild_Builder::MergeShapes`, TopOpeBRepBuild_Merge.cxx line 173.
    pub fn merge_shapes(&mut self, s1: &Shape, to_build1: State, s2: &Shape, to_build2: State) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::MergeShapes"))
    }

    /// `TopOpeBRepBuild_Builder::MakeSolids`, TopOpeBRepBuild_Merge.cxx line 373.
    pub fn make_solids(&mut self, sobu: &mut SolidBuilder, l: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::MakeSolids"))
    }

    /// `TopOpeBRepBuild_Builder::MakeShells`, TopOpeBRepBuild_Merge.cxx line 408.
    pub fn make_shells(&mut self, sobu: &mut SolidBuilder, l: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::MakeShells"))
    }

    /// `TopOpeBRepBuild_Builder::MakeFaces`, TopOpeBRepBuild_Merge.cxx line 434.
    pub fn make_faces(&mut self, a_face: &Shape, fabu: &mut FaceBuilder, l: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::MakeFaces"))
    }

    /// `TopOpeBRepBuild_Builder::MakeEdges`, TopOpeBRepBuild_Merge.cxx line 515.
    pub fn make_edges(&mut self, an_edge: &Shape, edbu: &mut EdgeBuilder, l: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::MakeEdges"))
    }
}
