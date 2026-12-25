// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_AreaBuilder.{hxx,cxx}`.

use occt_topo::State;

use crate::build::{HLoop, ListOfLoop, LoopClassifier, LoopEnum, Loops};
use crate::error::{Error, Result};

/// Puts the loops of a set together to areas: each area is the list of the loops that bound it.
#[derive(Clone, Debug, Default)]
pub struct AreaBuilder {
    pub(crate) area: Vec<ListOfLoop>,
    /// The place of `myAreaIterator` in `area`.
    pub(crate) area_index: usize,
    /// The place of `myLoopIterator` in the current area.
    pub(crate) loop_index: usize,
    pub(crate) unknown_raise: bool,
}

impl AreaBuilder {
    /// `TopOpeBRepBuild_AreaBuilder()`.
    pub fn new() -> Self {
        Self::default()
    }
}

impl AreaBuilder {
    /// `TopOpeBRepBuild_AreaBuilder::CompareLoopWithListOfLoop`, TopOpeBRepBuild_AreaBuilder.cxx line 59.
    pub fn compare_loop_with_list_of_loop(
        &self,
        lc: &mut dyn LoopClassifier,
        l: &HLoop,
        lol: &[HLoop],
        what: LoopEnum,
    ) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::CompareLoopWithListOfLoop"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::Atomize`, TopOpeBRepBuild_AreaBuilder.cxx line 111.
    pub fn atomize(&self, state: &mut State, newstate: State) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::Atomize"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::InitAreaBuilder`, TopOpeBRepBuild_AreaBuilder.cxx line 125.
    /// C++ defaults: `force_class = false`.
    pub fn init_area_builder(
        &mut self,
        ls: &mut dyn Loops,
        lc: &mut dyn LoopClassifier,
        force_class: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::InitAreaBuilder"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::InitArea`, TopOpeBRepBuild_AreaBuilder.cxx line 334.
    pub fn init_area(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::InitArea"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::MoreArea`, TopOpeBRepBuild_AreaBuilder.cxx line 344.
    pub fn more_area(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::MoreArea"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::NextArea`, TopOpeBRepBuild_AreaBuilder.cxx line 352.
    pub fn next_area(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::NextArea"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::InitLoop`, TopOpeBRepBuild_AreaBuilder.cxx line 360.
    pub fn init_loop(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::InitLoop"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::MoreLoop`, TopOpeBRepBuild_AreaBuilder.cxx line 378.
    pub fn more_loop(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::MoreLoop"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::NextLoop`, TopOpeBRepBuild_AreaBuilder.cxx line 386.
    pub fn next_loop(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::NextLoop"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::Loop`, TopOpeBRepBuild_AreaBuilder.cxx line 393.
    pub fn current_loop(&self) -> Result<HLoop> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::Loop"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::ADD_Loop_TO_LISTOFLoop`, TopOpeBRepBuild_AreaBuilder.cxx line 401.
    /// C++ defaults: `s = nullptr`.
    pub fn add_loop_to_list_of_loop(&self, l: &HLoop, lol: &mut Vec<HLoop>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::ADD_Loop_TO_LISTOFLoop"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::REM_Loop_FROM_LISTOFLoop`, TopOpeBRepBuild_AreaBuilder.cxx line 411.
    /// C++ defaults: `s = nullptr`.
    pub fn rem_loop_from_list_of_loop(&self, it: usize, a: &mut Vec<HLoop>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::REM_Loop_FROM_LISTOFLoop"))
    }

    /// `TopOpeBRepBuild_AreaBuilder::ADD_LISTOFLoop_TO_LISTOFLoop`, TopOpeBRepBuild_AreaBuilder.cxx line 421.
    /// C++ defaults: `s = nullptr`, `s1 = nullptr`, `s2 = nullptr`.
    pub fn add_list_of_loop_to_list_of_loop(&self, a1: &mut Vec<HLoop>, a2: &mut Vec<HLoop>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_AreaBuilder::ADD_LISTOFLoop_TO_LISTOFLoop"))
    }
}
