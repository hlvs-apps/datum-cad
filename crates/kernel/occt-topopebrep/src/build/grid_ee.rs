// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_GridEE.cxx`: the functions of the file that `HBuilder` reaches

use std::rc::Rc;

use occt_topo::{Edge, Shape, ShapeEnum, Vertex};

use crate::build::{Builder, GTopo, PaveSet};
use crate::ds::{HDataStructure, HInterference, PointIterator};
use crate::error::{Error, Result};

/// `FUN_MoreSHAINT`, TopOpeBRepBuild_GridEE.cxx line 218.
pub(crate) fn fun_more_shaint(e_pit: &mut PointIterator, sha: ShapeEnum) -> Result<bool> {
    Err(Error::NotImplemented("FUN_MoreSHAINT"))
}

/// `FUN_isonbound`, TopOpeBRepBuild_GridEE.cxx line 304.
pub(crate) fn fun_isonbound(hds: &Rc<HDataStructure>, i: &HInterference) -> Result<bool> {
    Err(Error::NotImplemented("FUN_isonbound"))
}

impl Builder {
    /// `TopOpeBRepBuild_Builder::GFillEdgePVS`, TopOpeBRepBuild_GridEE.cxx line 198.
    pub fn g_fill_edge_pvs(&mut self, e: &Shape, le2: &[Shape], g: &GTopo, pvs: &mut PaveSet) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::GFillEdgePVS"))
    }

    /// `TopOpeBRepBuild_Builder::GFillPointTopologyPVS`, TopOpeBRepBuild_GridEE.cxx line 331.
    pub fn g_fill_point_topology_pvs(&mut self, e: &Shape, g: &GTopo, pvs: &mut PaveSet) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::GFillPointTopologyPVS"))
    }

    /// `TopOpeBRepBuild_Builder::GFillPointTopologyPVS`, TopOpeBRepBuild_GridEE.cxx line 779.
    pub fn g_fill_point_topology_pvs_at(
        &self,
        e: &Shape,
        e_pit: &PointIterator,
        g1: &GTopo,
        pvs: &mut PaveSet,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::GFillPointTopologyPVS"))
    }

    /// `TopOpeBRepBuild_Builder::GParamOnReference`, TopOpeBRepBuild_GridEE.cxx line 1062.
    pub fn g_param_on_reference(&self, v: &Vertex, e: &Edge, p: &mut f64) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::GParamOnReference"))
    }
}
