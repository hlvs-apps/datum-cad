// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_FaceBuilder.{hxx,cxx}`.

use occt_topo::{topods, Face, IndexedDataMapOfShape, Shape};

use crate::build::{
    BlockBuilder, BlockIterator, FaceAreaBuilder, Loop, LoopSet, ShapeSetClass, WireEdgeClassifier, WireEdgeSet,
};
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
    /// `TopOpeBRepBuild_FaceBuilder(WES, F, ForceClass)`. C++ default: `force_class` = false.
    pub fn from_wire_edge_set(wes: &mut WireEdgeSet, f: &Shape, force_class: bool) -> Result<Self> {
        let mut b = Self::new();
        b.init_face_builder(wes, f, force_class)?;
        Ok(b)
    }

    /// `InitFaceBuilder`: finds which wires and edges bound which face. `force_class`: the wires are classified like
    /// blocks of edges, so that one inside another is its hole.
    pub fn init_face_builder(&mut self, wes: &mut WireEdgeSet, f: &Shape, force_class: bool) -> Result<()> {
        self.face = topods::face(f)?;
        self.make_loops(wes)?;
        let mut wec = WireEdgeClassifier::new(f, &self.block_builder)?;
        self.face_area_builder.init_face_area_builder(&mut self.loop_set, &mut wec, force_class)
    }

    /// `InitFace`: the number of faces.
    pub fn init_face(&mut self) -> i32 {
        self.face_area_builder.init_area()
    }

    pub fn more_face(&self) -> bool {
        self.face_area_builder.more_area()
    }

    pub fn next_face(&mut self) {
        self.face_area_builder.next_area();
    }

    /// `InitWire`: the number of wires of the current face.
    pub fn init_wire(&mut self) -> i32 {
        self.face_area_builder.init_loop()
    }

    pub fn more_wire(&self) -> bool {
        self.face_area_builder.more_loop()
    }

    pub fn next_wire(&mut self) {
        self.face_area_builder.next_loop();
    }

    /// `IsOldWire`: is the current wire one that was given, and not a block of edges?
    pub fn is_old_wire(&self) -> Result<bool> {
        Ok(self.face_area_builder.current_loop()?.get().is_shape())
    }

    /// `OldWire`.
    pub fn old_wire(&self) -> Result<Shape> {
        Ok(self.face_area_builder.current_loop()?.get().shape().clone())
    }

    /// `FindNextValidElement`: goes on to an element that was not taken out.
    pub fn find_next_valid_element(&mut self) {
        while self.block_iterator.more() && !self.block_builder.element_is_valid(self.block_iterator.value()) {
            self.block_iterator.next();
        }
    }

    /// `InitEdge`: the number of edges of the current wire, which has to be a block of edges.
    pub fn init_edge(&mut self) -> Result<i32> {
        let l = self.face_area_builder.current_loop()?.get();
        if l.is_shape() {
            return Err(Error::Domain("TopOpeBRepBuild_FaceBuilder:InitEdge"));
        }
        self.block_iterator = *l.block_iterator();
        self.block_iterator.initialize();
        self.find_next_valid_element();
        Ok(self.block_iterator.extent())
    }

    pub fn more_edge(&self) -> bool {
        self.block_iterator.more()
    }

    pub fn next_edge(&mut self) {
        self.block_iterator.next();
        self.find_next_valid_element();
    }

    /// `Edge()`.
    pub fn edge(&self) -> Result<Shape> {
        if !self.block_iterator.more() {
            return Err(Error::Failure("OutOfRange"));
        }
        let i = self.block_iterator.value();
        if !self.block_builder.element_is_valid(i) {
            return Err(Error::Failure("Edge not Valid"));
        }
        Ok(self.block_builder.element(i)?.clone())
    }

    /// `MakeLoops`: one loop for each shape of the set, then one for each block of connected elements.
    pub fn make_loops(&mut self, ss: &mut dyn ShapeSetClass) -> Result<()> {
        self.block_builder.make_block(ss)?;
        let ll = self.loop_set.change_list_of_loop();
        ll.clear();
        ss.base_mut().init_shapes();
        while ss.base().more_shapes() {
            ll.push(Loop::new(ss.base().shape()?));
            ss.base_mut().next_shape();
        }
        self.block_builder.init_block();
        while self.block_builder.more_block() {
            ll.push(Loop::from_block(self.block_builder.block_iterator()?));
            self.block_builder.next_block();
        }
        Ok(())
    }
}
