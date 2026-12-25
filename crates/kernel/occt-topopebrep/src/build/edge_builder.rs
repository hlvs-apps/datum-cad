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
    /// `TopOpeBRepBuild_EdgeBuilder(LS, LC, ForceClass = false)`.
    pub fn from_pave_set(ls: &mut PaveSet, lc: &mut PaveClassifier, force_class: bool) -> Result<Self> {
        let mut b = Self::new();
        b.init_edge_builder(ls, lc, force_class)?;
        Ok(b)
    }

    /// `InitEdgeBuilder`. C++ default: `force_class` = false.
    pub fn init_edge_builder(
        &mut self,
        ls: &mut dyn Loops,
        lc: &mut dyn LoopClassifier,
        force_class: bool,
    ) -> Result<()> {
        self.base.init_area_builder(ls, lc, force_class)
    }

    pub fn init_edge(&mut self) {
        self.init_area();
    }

    pub fn more_edge(&self) -> bool {
        self.more_area()
    }

    pub fn next_edge(&mut self) {
        self.next_area();
    }

    /// `InitVertex`: starts to go through the vertices of the current edge.
    pub fn init_vertex(&mut self) {
        self.init_loop();
    }

    pub fn more_vertex(&self) -> bool {
        self.more_loop()
    }

    pub fn next_vertex(&mut self) {
        self.next_loop();
    }

    /// `Vertex()`.
    pub fn vertex(&self) -> Result<Shape> {
        let l = self.current_loop()?.get();
        let pave = l.as_pave().ok_or(Error::NullObject("TopOpeBRepBuild_EdgeBuilder::Vertex"))?;
        Ok(pave.vertex().clone())
    }

    /// `Parameter()`: that of the current vertex.
    pub fn parameter(&self) -> Result<f64> {
        let l = self.current_loop()?.get();
        let pave = l.as_pave().ok_or(Error::NullObject("TopOpeBRepBuild_EdgeBuilder::Parameter"))?;
        Ok(pave.parameter())
    }
}
