// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_GridSS.cxx`: the functions of the file that `HBuilder` reaches

use std::rc::Rc;

use occt_gp::Pnt;
use occt_topo::{Edge, Face, Shape};

use crate::build::Builder;
use crate::ds::{HDataStructure, HInterference};
use crate::error::{Error, Result};

/// `FUN_getG`, TopOpeBRepBuild_GridSS.cxx line 89.
pub(crate) fn fun_get_g(p: &Pnt, li: &[HInterference], hds: &Rc<HDataStructure>, i_einterf: &mut i32) -> Result<i32> {
    Err(Error::NotImplemented("FUN_getG"))
}

/// `FUN_EPIforEvisoONperiodicF`, TopOpeBRepBuild_GridSS.cxx line 138.
pub(crate) fn fun_epi_for_eviso_on_periodic_f(
    e: &Edge,
    f: &Face,
    ep_ilist: &[HInterference],
    hds: &Rc<HDataStructure>,
    lo_cpi: &mut Vec<HInterference>,
) -> Result<bool> {
    Err(Error::NotImplemented("FUN_EPIforEvisoONperiodicF"))
}

/// `FUN_getEPI`, TopOpeBRepBuild_GridSS.cxx line 236.
pub(crate) fn fun_get_epi(li: &[HInterference], epi: &mut Vec<HInterference>) -> Result<()> {
    Err(Error::NotImplemented("FUN_getEPI"))
}

/// `FUN_getEPIonEds`, TopOpeBRepBuild_GridSS.cxx line 262.
pub(crate) fn fun_get_epi_on_eds(for_: &Shape, hds: &Rc<HDataStructure>, epi: &mut Vec<HInterference>) -> Result<()> {
    Err(Error::NotImplemented("FUN_getEPIonEds"))
}

/// `FUN_SplitEvisoONperiodicF`, TopOpeBRepBuild_GridSS.cxx line 1184.
pub(crate) fn fun_split_eviso_on_periodic_f(hds: &Rc<HDataStructure>, ff: &Shape) -> Result<bool> {
    Err(Error::NotImplemented("FUN_SplitEvisoONperiodicF"))
}

impl Builder {
    /// `TopOpeBRepBuild_Builder::SplitEvisoONperiodicF`, TopOpeBRepBuild_GridSS.cxx line 1314.
    pub fn split_eviso_on_periodic_f(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::SplitEvisoONperiodicF"))
    }
}
