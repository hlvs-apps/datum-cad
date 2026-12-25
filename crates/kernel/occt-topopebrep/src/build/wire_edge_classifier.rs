// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_WireEdgeClassifier.{hxx,cxx}`.

use occt_gp::{Pnt2d, Vec3};
use occt_topo::{Edge, Shape, State, Vertex};

use crate::build::{BlockBuilder, CompositeClassifier, HLoop, LoopClassifier};
use crate::error::{Error, Result};

/// Classifies wires and blocks of edges on a face.
///
/// `myFPC` of the C++, a `BRepClass_FacePassiveClassifier`, has no port yet: the class that ports `ResetElement` adds
/// it (`occt_classify::brep_class::FClass2d` is the same algorithm).
#[derive(Clone, Debug)]
pub struct WireEdgeClassifier<'a> {
    block_builder: &'a BlockBuilder,
    first_compare: bool,
    point2d: Pnt2d,
    shape: Shape,
}

impl LoopClassifier for WireEdgeClassifier<'_> {
    /// `TopOpeBRepBuild_WireEdgeClassifier::Compare`, TopOpeBRepBuild_WireEdgeClassifier.cxx line 62.
    fn compare(&mut self, l1: &HLoop, l2: &HLoop) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeClassifier::Compare"))
    }
}

impl CompositeClassifier for WireEdgeClassifier<'_> {
    fn block_builder(&self) -> &BlockBuilder {
        self.block_builder
    }

    /// `TopOpeBRepBuild_WireEdgeClassifier::CompareShapes`, line 232.
    fn compare_shapes(&mut self, b1: &Shape, b2: &Shape) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeClassifier::CompareShapes"))
    }

    /// `TopOpeBRepBuild_WireEdgeClassifier::CompareElementToShape`, line 389.
    fn compare_element_to_shape(&mut self, e: &Shape, b: &Shape) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeClassifier::CompareElementToShape"))
    }

    /// `TopOpeBRepBuild_WireEdgeClassifier::ResetShape`, line 406.
    fn reset_shape(&mut self, b: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeClassifier::ResetShape"))
    }

    /// `TopOpeBRepBuild_WireEdgeClassifier::ResetElement`, line 425.
    fn reset_element(&mut self, e: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeClassifier::ResetElement"))
    }

    /// `TopOpeBRepBuild_WireEdgeClassifier::CompareElement`, line 466.
    fn compare_element(&mut self, e: &Shape) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeClassifier::CompareElement"))
    }

    /// `TopOpeBRepBuild_WireEdgeClassifier::State`, line 523.
    fn state(&mut self) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeClassifier::State"))
    }
}

/// `FUN_tgINE`, TopOpeBRepBuild_WireEdgeClassifier.cxx line 212.
pub(crate) fn fun_tg_ine(v: &Vertex, vl: &Vertex, e: &Edge) -> Result<Vec3> {
    Err(Error::NotImplemented("FUN_tgINE"))
}

impl<'a> WireEdgeClassifier<'a> {
    /// `TopOpeBRepBuild_WireEdgeClassifier::TopOpeBRepBuild_WireEdgeClassifier`, TopOpeBRepBuild_WireEdgeClassifier.cxx line 52.
    pub fn new(f: &Shape, bb: &BlockBuilder) -> Result<Self> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeClassifier::TopOpeBRepBuild_WireEdgeClassifier"))
    }

    /// `TopOpeBRepBuild_WireEdgeClassifier::LoopToShape`, TopOpeBRepBuild_WireEdgeClassifier.cxx line 167.
    pub fn loop_to_shape(&mut self, l: &HLoop) -> Result<Shape> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeClassifier::LoopToShape"))
    }
}
