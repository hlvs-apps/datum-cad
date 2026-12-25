// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_EdgeBuilder.{hxx,cxx}`.

use occt_topo::Shape;

use crate::build::{Area1dBuilder, LoopClassifier, Loops, PaveClassifier, PaveSet};
use crate::error::{Error, Result};

/// The edges between the vertices of a set.
#[derive(Clone, Debug, Default)]
pub struct EdgeBuilder {
    pub(crate) base: Area1dBuilder,
}

impl std::ops::Deref for EdgeBuilder {
    type Target = Area1dBuilder;
    fn deref(&self) -> &Area1dBuilder {
        &self.base
    }
}

impl std::ops::DerefMut for EdgeBuilder {
    fn deref_mut(&mut self) -> &mut Area1dBuilder {
        &mut self.base
    }
}

impl EdgeBuilder {
    pub fn new() -> Self {
        Self::default()
    }
}

impl EdgeBuilder {
    /// `TopOpeBRepBuild_EdgeBuilder::TopOpeBRepBuild_EdgeBuilder`, TopOpeBRepBuild_EdgeBuilder.cxx line 27.
    /// C++ defaults: `force_class = false`.
    pub fn from_pave_set(ls: &mut PaveSet, lc: &mut PaveClassifier, force_class: bool) -> Result<Self> {
        Err(Error::NotImplemented("TopOpeBRepBuild_EdgeBuilder::TopOpeBRepBuild_EdgeBuilder"))
    }

    /// `TopOpeBRepBuild_EdgeBuilder::InitEdgeBuilder`, TopOpeBRepBuild_EdgeBuilder.cxx line 36.
    /// C++ defaults: `force_class = false`.
    pub fn init_edge_builder(
        &mut self,
        ls: &mut dyn Loops,
        lc: &mut dyn LoopClassifier,
        force_class: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_EdgeBuilder::InitEdgeBuilder"))
    }

    /// `TopOpeBRepBuild_EdgeBuilder::InitEdge`, TopOpeBRepBuild_EdgeBuilder.cxx line 45.
    pub fn init_edge(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_EdgeBuilder::InitEdge"))
    }

    /// `TopOpeBRepBuild_EdgeBuilder::MoreEdge`, TopOpeBRepBuild_EdgeBuilder.cxx line 52.
    pub fn more_edge(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_EdgeBuilder::MoreEdge"))
    }

    /// `TopOpeBRepBuild_EdgeBuilder::NextEdge`, TopOpeBRepBuild_EdgeBuilder.cxx line 60.
    pub fn next_edge(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_EdgeBuilder::NextEdge"))
    }

    /// `TopOpeBRepBuild_EdgeBuilder::InitVertex`, TopOpeBRepBuild_EdgeBuilder.cxx line 67.
    pub fn init_vertex(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_EdgeBuilder::InitVertex"))
    }

    /// `TopOpeBRepBuild_EdgeBuilder::MoreVertex`, TopOpeBRepBuild_EdgeBuilder.cxx line 74.
    pub fn more_vertex(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_EdgeBuilder::MoreVertex"))
    }

    /// `TopOpeBRepBuild_EdgeBuilder::NextVertex`, TopOpeBRepBuild_EdgeBuilder.cxx line 82.
    pub fn next_vertex(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_EdgeBuilder::NextVertex"))
    }

    /// `TopOpeBRepBuild_EdgeBuilder::Vertex`, TopOpeBRepBuild_EdgeBuilder.cxx line 89.
    pub fn vertex(&self) -> Result<Shape> {
        Err(Error::NotImplemented("TopOpeBRepBuild_EdgeBuilder::Vertex"))
    }

    /// `TopOpeBRepBuild_EdgeBuilder::Parameter`, TopOpeBRepBuild_EdgeBuilder.cxx line 99.
    pub fn parameter(&self) -> Result<f64> {
        Err(Error::NotImplemented("TopOpeBRepBuild_EdgeBuilder::Parameter"))
    }
}
