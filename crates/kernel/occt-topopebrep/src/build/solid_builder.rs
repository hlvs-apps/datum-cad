// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_SolidBuilder.{hxx,cxx}`.

use occt_topo::Shape;

use crate::build::{
    BlockBuilder, BlockIterator, Loop, LoopSet, ShapeSetClass, ShellFaceClassifier, ShellFaceSet, SolidAreaBuilder,
};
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
    /// `TopOpeBRepBuild_SolidBuilder(SFS, ForceClass = false)`.
    pub fn from_shell_face_set(sfs: &mut ShellFaceSet, force_class: bool) -> Result<Self> {
        let mut b = Self::new();
        b.init_solid_builder(sfs, force_class)?;
        Ok(b)
    }

    /// `InitSolidBuilder`: finds which shells and faces bound which solid.
    pub fn init_solid_builder(&mut self, sfs: &mut ShellFaceSet, force_class: bool) -> Result<()> {
        self.make_loops(sfs)?;
        let mut sfc = ShellFaceClassifier::new(&self.block_builder);
        self.solid_area_builder.init_solid_area_builder(&mut self.loop_set, &mut sfc, force_class)
    }

    /// `InitSolid`: the number of solids.
    pub fn init_solid(&mut self) -> i32 {
        self.solid_area_builder.init_area()
    }

    pub fn more_solid(&self) -> bool {
        self.solid_area_builder.more_area()
    }

    pub fn next_solid(&mut self) {
        self.solid_area_builder.next_area();
    }

    /// `InitShell`: the number of shells of the current solid.
    pub fn init_shell(&mut self) -> i32 {
        self.solid_area_builder.init_loop()
    }

    pub fn more_shell(&self) -> bool {
        self.solid_area_builder.more_loop()
    }

    pub fn next_shell(&mut self) {
        self.solid_area_builder.next_loop();
    }

    /// `IsOldShell`: is the current shell one that was given, and not a block of faces?
    pub fn is_old_shell(&self) -> Result<bool> {
        Ok(self.solid_area_builder.current_loop()?.get().is_shape())
    }

    /// `OldShell`.
    pub fn old_shell(&self) -> Result<Shape> {
        Ok(self.solid_area_builder.current_loop()?.get().shape().clone())
    }

    /// `InitFace`: the number of faces of the current shell, which has to be a block of faces.
    pub fn init_face(&mut self) -> Result<i32> {
        let l = self.solid_area_builder.current_loop()?.get();
        if l.is_shape() {
            return Err(Error::Domain("TopOpeBRepBuild_SolidBuilder:InitFace"));
        }
        self.block_iterator = *l.block_iterator();
        self.block_iterator.initialize();
        Ok(self.block_iterator.extent())
    }

    pub fn more_face(&self) -> bool {
        self.block_iterator.more()
    }

    pub fn next_face(&mut self) {
        self.block_iterator.next();
    }

    /// `Face()`.
    pub fn face(&self) -> Result<Shape> {
        Ok(self.block_builder.element_at(&self.block_iterator)?.clone())
    }

    /// `MakeLoops`: one loop for each shape of the set, then one for each block of connected elements.
    pub fn make_loops(&mut self, ss: &mut dyn ShapeSetClass) -> Result<()> {
        make_loops(&mut self.block_builder, &mut self.loop_set, ss)
    }
}

/// `MakeLoops` of `TopOpeBRepBuild_SolidBuilder` and `TopOpeBRepBuild_FaceBuilder`.
pub(crate) fn make_loops(bb: &mut BlockBuilder, loop_set: &mut LoopSet, ss: &mut dyn ShapeSetClass) -> Result<()> {
    bb.make_block(ss)?;
    let ll = loop_set.change_list_of_loop();
    ll.clear();
    ss.base_mut().init_shapes();
    while ss.base().more_shapes() {
        occt_parallel::tick();
        ll.push(Loop::new(ss.base().shape()?));
        ss.base_mut().next_shape();
    }
    bb.init_block();
    while bb.more_block() {
        occt_parallel::tick();
        ll.push(Loop::from_block(bb.block_iterator()?));
        bb.next_block();
    }
    Ok(())
}
