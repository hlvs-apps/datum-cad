// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_LoopSet.{hxx,cxx}`.

use super::{HLoop, ListOfLoop};
use crate::error::{Error, Result};

/// The virtual functions of `TopOpeBRepBuild_LoopSet`, which `TopOpeBRepBuild_PaveSet` overrides.
pub trait Loops {
    fn init_loop(&mut self) -> Result<()>;
    fn more_loop(&self) -> bool;
    fn next_loop(&mut self) -> Result<()>;
    /// `Loop()`.
    fn current_loop(&self) -> Result<HLoop>;
}

/// A list of loops with a place in it.
#[derive(Clone, Debug, Default)]
pub struct LoopSet {
    list: ListOfLoop,
    index: usize,
}

impl LoopSet {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn change_list_of_loop(&mut self) -> &mut ListOfLoop {
        &mut self.list
    }
}

impl Loops for LoopSet {
    fn init_loop(&mut self) -> Result<()> {
        self.index = 0;
        Ok(())
    }

    fn more_loop(&self) -> bool {
        self.index < self.list.len()
    }

    fn next_loop(&mut self) -> Result<()> {
        self.index += 1;
        Ok(())
    }

    fn current_loop(&self) -> Result<HLoop> {
        self.list.get(self.index).cloned().ok_or(Error::NoSuchObject("TopOpeBRepBuild_LoopSet::Loop"))
    }
}
