// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_connex.{hxx,cxx}`.

use std::rc::Rc;

use occt_topo::Shape;

use crate::ds::HDataStructure;
use crate::error::{Error, Result};

/// `FDSCNX_EdgeConnexityShapeIndex`, TopOpeBRepDS_connex.cxx line 60.
pub fn fdscnx_edge_connexity_shape_index(e: &Shape, hds: &Rc<HDataStructure>, si: i32) -> Result<Vec<Shape>> {
    Err(Error::NotImplemented("FDSCNX_EdgeConnexityShapeIndex"))
}

/// `FDSCNX_EdgeConnexitySameShape`, TopOpeBRepDS_connex.cxx line 103.
pub fn fdscnx_edge_connexity_same_shape(s: &Shape, hds: &Rc<HDataStructure>) -> Result<Vec<Shape>> {
    Err(Error::NotImplemented("FDSCNX_EdgeConnexitySameShape"))
}

/// `FDSCNX_HasConnexFace`, TopOpeBRepDS_connex.cxx line 222.
pub fn fdscnx_has_connex_face(s: &Shape, hds: &Rc<HDataStructure>) -> Result<bool> {
    Err(Error::NotImplemented("FDSCNX_HasConnexFace"))
}
