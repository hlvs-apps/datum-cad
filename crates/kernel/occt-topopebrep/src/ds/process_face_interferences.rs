// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_ProcessFaceInterferences.cxx`.

use occt_topo::{Edge, Face};

use crate::ds::{DataMapOfShapeListOfShapeOn1State, DataStructure, HInterference, Transition};
use crate::error::{Error, Result};
use crate::tool::ShapeClassifier;

/// `FUN_mkTonF`, TopOpeBRepDS_ProcessFaceInterferences.cxx line 69.
pub fn fun_mk_ton_f(f: &Face, fs: &Face, e: &Edge, t: &mut Transition) -> Result<bool> {
    Err(Error::NotImplemented("FUN_mkTonF"))
}

/// `FUN_resolveFUNKNOWN`, TopOpeBRepDS_ProcessFaceInterferences.cxx line 280.
pub fn fun_resolve_funknown(
    li: &mut Vec<HInterference>,
    bds: &DataStructure,
    six: i32,
    m_esp: &DataMapOfShapeListOfShapeOn1State,
    p_classif: Option<&mut ShapeClassifier>,
) -> Result<()> {
    Err(Error::NotImplemented("FUN_resolveFUNKNOWN"))
}
