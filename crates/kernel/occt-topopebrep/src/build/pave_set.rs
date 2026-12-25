// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_PaveSet.{hxx,cxx}`.

use occt_topo::{Edge, Shape};

use crate::build::{HLoop, HPave, Loops};
use crate::error::{Error, Result};
use occt_topo::topods;

/// The vertices on an edge, sorted by their parameter: a `TopOpeBRepBuild_LoopSet` that overrides all of it.
#[derive(Clone, Debug)]
pub struct PaveSet {
    edge: Edge,
    vertices: Vec<HPave>,
    /// The place of `myVerticesIt` in `vertices`.
    vertices_index: usize,
    has_equal_parameters: bool,
    equal_parameters: f64,
    closed: bool,
    prepare_done: bool,
    remove_pv: bool,
}

impl PaveSet {
    /// `TopOpeBRepBuild_PaveSet(E)`.
    pub fn new(e: &Shape) -> Result<Self> {
        Ok(Self {
            edge: topods::edge(e)?,
            vertices: Vec::new(),
            vertices_index: 0,
            has_equal_parameters: false,
            equal_parameters: 0.0,
            closed: false,
            prepare_done: false,
            remove_pv: true,
        })
    }

    pub fn remove_pv(&mut self, b: bool) {
        self.remove_pv = b;
    }

    /// `Append(PV)`.
    pub fn append(&mut self, pv: HPave) {
        self.vertices.push(pv);
        self.prepare_done = false;
    }

    /// `Edge()`.
    pub fn edge(&self) -> &Edge {
        &self.edge
    }

    pub fn equal_parameters(&self) -> f64 {
        if self.has_equal_parameters {
            self.equal_parameters
        } else {
            0.0
        }
    }
}

impl Loops for PaveSet {
    /// `TopOpeBRepBuild_PaveSet::InitLoop`, TopOpeBRepBuild_PaveSet.cxx line 323.
    fn init_loop(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveSet::InitLoop"))
    }

    fn more_loop(&self) -> bool {
        self.vertices_index < self.vertices.len()
    }

    fn next_loop(&mut self) -> Result<()> {
        self.vertices_index += 1;
        Ok(())
    }

    fn current_loop(&self) -> Result<HLoop> {
        self.vertices.get(self.vertices_index).cloned().ok_or(Error::NoSuchObject("TopOpeBRepBuild_PaveSet::Loop"))
    }
}

/// `FUN_islook`, TopOpeBRepBuild_PaveSet.cxx line 131.
pub(crate) fn fun_islook(e: &Edge) -> Result<bool> {
    Err(Error::NotImplemented("FUN_islook"))
}

impl PaveSet {
    /// `TopOpeBRepBuild_PaveSet::SortPave`, TopOpeBRepBuild_PaveSet.cxx line 64.
    pub fn sort_pave(list: &[HPave], sorted_list: &mut Vec<HPave>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveSet::SortPave"))
    }

    /// `TopOpeBRepBuild_PaveSet::Prepare`, TopOpeBRepBuild_PaveSet.cxx line 144.
    pub fn prepare(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveSet::Prepare"))
    }

    /// `TopOpeBRepBuild_PaveSet::HasEqualParameters`, TopOpeBRepBuild_PaveSet.cxx line 363.
    pub fn has_equal_parameters(&mut self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveSet::HasEqualParameters"))
    }

    /// `TopOpeBRepBuild_PaveSet::ClosedVertices`, TopOpeBRepBuild_PaveSet.cxx line 462.
    pub fn closed_vertices(&mut self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveSet::ClosedVertices"))
    }
}
