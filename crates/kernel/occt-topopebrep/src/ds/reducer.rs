// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Reducer.{hxx,cxx}`.

use std::rc::Rc;

use crate::ds::{DataMapOfShapeListOfShapeOn1State, Eir, Fir, HDataStructure};
use crate::error::Result;

/// Reduces the interferences of the edges and faces.
#[derive(Clone, Debug)]
pub struct Reducer {
    hds: Rc<HDataStructure>,
}

impl Reducer {
    /// `TopOpeBRepDS_Reducer(HDS)`.
    pub fn new(hds: &Rc<HDataStructure>) -> Self {
        Self { hds: Rc::clone(hds) }
    }
}

impl Reducer {
    /// `TopOpeBRepDS_Reducer::ProcessEdgeInterferences`, TopOpeBRepDS_Reducer.cxx line 30.
    pub fn process_edge_interferences(&mut self) -> Result<()> {
        Eir::new(&self.hds).process_edge_interferences()
    }

    /// `TopOpeBRepDS_Reducer::ProcessFaceInterferences`, TopOpeBRepDS_Reducer.cxx line 38.
    pub fn process_face_interferences(&mut self, m: &DataMapOfShapeListOfShapeOn1State) -> Result<()> {
        Fir::new(&self.hds).process_face_interferences(m)
    }
}
