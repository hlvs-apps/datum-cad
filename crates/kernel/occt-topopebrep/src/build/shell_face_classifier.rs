// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_ShellFaceClassifier.{hxx,cxx}`.

use occt_gp::Pnt;
use occt_topo::{IndexedDataMapOfShape, Shape, Shell, State};

use super::composite_compare;
use crate::build::{BlockBuilder, CompositeClassifier, HLoop, LoopClassifier};
use crate::error::{Error, Result};
use crate::tool::SolidClassifier;

/// Classifies shells and blocks of faces in space.
pub struct ShellFaceClassifier<'a> {
    block_builder: &'a BlockBuilder,
    first_compare: bool,
    point3d: Pnt,
    shell: Shell,
    solid_classifier: SolidClassifier,
    face_shell_map: IndexedDataMapOfShape<Shape>,
    shape: Shape,
}

impl LoopClassifier for ShellFaceClassifier<'_> {
    fn compare(&mut self, l1: &HLoop, l2: &HLoop) -> Result<State> {
        composite_compare(self, l1, l2)
    }
}

impl CompositeClassifier for ShellFaceClassifier<'_> {
    fn block_builder(&self) -> &BlockBuilder {
        self.block_builder
    }

    /// `TopOpeBRepBuild_ShellFaceClassifier::CompareShapes`, line 49.
    fn compare_shapes(&mut self, b1: &Shape, b2: &Shape) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_ShellFaceClassifier::CompareShapes"))
    }

    /// `TopOpeBRepBuild_ShellFaceClassifier::CompareElementToShape`, line 67.
    fn compare_element_to_shape(&mut self, f: &Shape, s: &Shape) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_ShellFaceClassifier::CompareElementToShape"))
    }

    /// `TopOpeBRepBuild_ShellFaceClassifier::ResetShape`, line 85.
    fn reset_shape(&mut self, s: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_ShellFaceClassifier::ResetShape"))
    }

    /// `TopOpeBRepBuild_ShellFaceClassifier::ResetElement`, line 98.
    fn reset_element(&mut self, f: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_ShellFaceClassifier::ResetElement"))
    }

    /// `TopOpeBRepBuild_ShellFaceClassifier::CompareElement`, line 128.
    fn compare_element(&mut self, f: &Shape) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_ShellFaceClassifier::CompareElement"))
    }

    /// `TopOpeBRepBuild_ShellFaceClassifier::State`, line 179.
    fn state(&mut self) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_ShellFaceClassifier::State"))
    }
}

impl<'a> ShellFaceClassifier<'a> {
    /// `TopOpeBRepBuild_ShellFaceClassifier::TopOpeBRepBuild_ShellFaceClassifier`, TopOpeBRepBuild_ShellFaceClassifier.cxx line 33.
    pub fn new(bb: &BlockBuilder) -> Result<Self> {
        Err(Error::NotImplemented("TopOpeBRepBuild_ShellFaceClassifier::TopOpeBRepBuild_ShellFaceClassifier"))
    }
}
