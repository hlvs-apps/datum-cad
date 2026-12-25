// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_redu.cxx`.

use occt_topo::State;

use crate::ds::{DataStructure, HInterference};
use crate::error::{Error, Result};

/// `FUN_scanloi`, TopOpeBRepDS_redu.cxx line 35.
pub fn fun_scanloi(
    l_i: &[HInterference],
    l_for: &mut Vec<HInterference>,
    for_: &mut i32,
    l_rev: &mut Vec<HInterference>,
    rev: &mut i32,
    l_int: &mut Vec<HInterference>,
    int: &mut i32,
    l_ext: &mut Vec<HInterference>,
    ext: &mut i32,
) -> Result<()> {
    Err(Error::NotImplemented("FUN_scanloi"))
}

/// `FUN_ds_GetTr`, TopOpeBRepDS_redu.cxx line 181.
pub fn fun_ds_get_tr(
    bds: &DataStructure,
    ise: i32,
    g: i32,
    lig: &[HInterference],
    stb: &mut State,
    isb: &mut i32,
    bdim: &mut i32,
    sta: &mut State,
    isa: &mut i32,
    adim: &mut i32,
) -> Result<bool> {
    Err(Error::NotImplemented("FUN_ds_GetTr"))
}
