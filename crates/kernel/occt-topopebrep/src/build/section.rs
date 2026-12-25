// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Section.cxx`: the functions of the file that `HBuilder` reaches

use occt_geom::HCurve;
use occt_gp::{Pnt, Pnt2d};
use occt_topo::{Edge, Face, Shape, State};

use crate::build::{Builder, ShapeListOfShape};
use crate::error::{Error, Result};

impl Builder {
    /// `InitSection()`.
    pub fn init_section(&mut self) {
        self.section_done = false;
        self.section.clear();
        self.split_section_edges_done = false;
        self.split_on.clear();
    }
}

/// `FUN_periodicS`, TopOpeBRepBuild_Section.cxx line 85.
pub(crate) fn fun_periodic_s(f: &Shape) -> Result<bool> {
    Err(Error::NotImplemented("FUN_periodicS"))
}

/// `FUN_periodic`, TopOpeBRepBuild_Section.cxx line 116.
pub(crate) fn fun_periodic(f: &Face, uper: &mut bool, vper: &mut bool) -> Result<bool> {
    Err(Error::NotImplemented("FUN_periodic"))
}

/// `FUN_onboundsper`, TopOpeBRepBuild_Section.cxx line 125.
pub(crate) fn fun_onboundsper(uv: &Pnt2d, f: &Face) -> Result<bool> {
    Err(Error::NotImplemented("FUN_onboundsper"))
}

/// `FUN_onboundsper`, TopOpeBRepBuild_Section.cxx line 158.
pub(crate) fn fun_onboundsper_of_edge(e: &Edge, f: &Face, uv: &mut Pnt2d) -> Result<bool> {
    Err(Error::NotImplemented("FUN_onboundsper"))
}

/// `FUN_PinC`, TopOpeBRepBuild_Section.cxx line 178.
pub(crate) fn fun_pin_c(p: &Pnt, c: &HCurve, pmin: f64, pmax: f64, tol: f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_PinC"))
}

/// `FUN_PinE`, TopOpeBRepBuild_Section.cxx line 200.
pub(crate) fn fun_pin_e(p: &Pnt, e: &Edge) -> Result<bool> {
    Err(Error::NotImplemented("FUN_PinE"))
}

/// `FUN_EstaEE`, TopOpeBRepBuild_Section.cxx line 214.
pub(crate) fn fun_esta_ee(e: &Edge, sta: State, ee: &Edge) -> Result<bool> {
    Err(Error::NotImplemented("FUN_EstaEE"))
}

/// `FUN_selLEE`, TopOpeBRepBuild_Section.cxx line 259.
pub(crate) fn fun_sel_lee(le: &mut Vec<Shape>, e: &Edge, sta: State, l_esta: &mut Vec<Shape>) -> Result<()> {
    Err(Error::NotImplemented("FUN_selLEE"))
}

/// `FUN_FindEinSLOS`, TopOpeBRepBuild_Section.cxx line 284.
pub fn fun_find_ein_slos(e: &Shape, loslos: &[ShapeListOfShape]) -> Result<bool> {
    Err(Error::NotImplemented("FUN_FindEinSLOS"))
}

impl Builder {
    /// `TopOpeBRepBuild_Builder::SplitSectionEdges`, TopOpeBRepBuild_Section.cxx line 304.
    pub fn split_section_edges(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::SplitSectionEdges"))
    }

    /// `TopOpeBRepBuild_Builder::SplitSectionEdge`, TopOpeBRepBuild_Section.cxx line 928.
    pub fn split_section_edge(&mut self, ea: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::SplitSectionEdge"))
    }
}
