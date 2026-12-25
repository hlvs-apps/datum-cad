// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_FIR.{hxx,cxx}`.

use std::rc::Rc;

use occt_gp::Pnt;
use occt_topo::{Edge, IndexedDataMapOfShape, Shape, State};

use crate::ds::{
    DataMapOfShapeListOfShapeOn1State, DataStructure, FaceInterferenceTool, HDataStructure, HInterference, ShapeData,
};
use crate::error::{Error, Result};

/// Reduces the interferences of the faces.
#[derive(Clone, Debug)]
pub struct Fir {
    hds: Rc<HDataStructure>,
}

impl Fir {
    /// `TopOpeBRepDS_FIR(HDS)`.
    pub fn new(hds: &Rc<HDataStructure>) -> Self {
        Self { hds: Rc::clone(hds) }
    }
}

/// `FUN_isPonF`, TopOpeBRepDS_FIR.cxx line 37.
pub fn fun_is_pon_f(lif: &[HInterference], p: &Pnt, bds: &DataStructure, e: &Edge) -> Result<bool> {
    Err(Error::NotImplemented("FUN_isPonF"))
}

/// `FUN_findPonF`, TopOpeBRepDS_FIR.cxx line 73.
pub fn fun_find_pon_f(
    e: &Edge,
    bds: &DataStructure,
    lif: &[HInterference],
    p: &mut Pnt,
    par: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("FUN_findPonF"))
}

/// `FDS_ADDEDGE`, TopOpeBRepDS_FIR.cxx line 159.
pub(crate) fn fds_add_edge(
    fi_tool: &mut FaceInterferenceTool,
    fi: &Shape,
    f: &Shape,
    ecpx: &Shape,
    is_e_gsp: bool,
    i: &HInterference,
) -> Result<()> {
    Err(Error::NotImplemented("FDS_ADDEDGE"))
}

/// `FUN_reduceEDGEgeometry1`, TopOpeBRepDS_FIR.cxx line 174.
pub fn fun_reduce_edge_geometry1(
    li: &mut Vec<HInterference>,
    bds: &DataStructure,
    i_fi: i32,
    i_eg: i32,
    e_gsp: &Shape,
    m_esp: &DataMapOfShapeListOfShapeOn1State,
) -> Result<()> {
    Err(Error::NotImplemented("FUN_reduceEDGEgeometry1"))
}

/// `FUN_GmapS`, TopOpeBRepDS_FIR.cxx line 318.
pub fn fun_gmap_s(
    li: &mut Vec<HInterference>,
    bds: &DataStructure,
    mosd: &mut IndexedDataMapOfShape<ShapeData>,
) -> Result<()> {
    Err(Error::NotImplemented("FUN_GmapS"))
}

/// `FUN_stateedgeface`, TopOpeBRepDS_FIR.cxx line 346.
pub fn fun_stateedgeface(e: &Shape, f: &Shape, p: &mut Pnt) -> Result<State> {
    Err(Error::NotImplemented("FUN_stateedgeface"))
}

/// `FUN_reduceEDGEgeometry`, TopOpeBRepDS_FIR.cxx line 369.
pub fn fun_reduce_edge_geometry(
    li: &mut Vec<HInterference>,
    bds: &DataStructure,
    i_fi: i32,
    m_esp: &DataMapOfShapeListOfShapeOn1State,
) -> Result<()> {
    Err(Error::NotImplemented("FUN_reduceEDGEgeometry"))
}

impl Fir {
    /// `TopOpeBRepDS_FIR::ProcessFaceInterferences`, TopOpeBRepDS_FIR.cxx line 524.
    pub fn process_face_interferences(&mut self, m: &DataMapOfShapeListOfShapeOn1State) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_FIR::ProcessFaceInterferences"))
    }

    /// `TopOpeBRepDS_FIR::ProcessFaceInterferences`, TopOpeBRepDS_FIR.cxx line 547.
    pub fn process_face_interferences_of(&mut self, six: i32, m_esp: &DataMapOfShapeListOfShapeOn1State) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_FIR::ProcessFaceInterferences"))
    }
}
