// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_ProcessInterferencesTool.{hxx,cxx}`.

use occt_topo::{Orientation, ShapeEnum};

use crate::ds::{DataStructure, HInterference, Kind, Transition};
use crate::error::{Error, Result};

/// `MakeEPVInterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 52.
pub fn make_epv_interference(t: &Transition, si: i32, gi: i32, p: f64, gk: Kind, b: bool) -> Result<HInterference> {
    Err(Error::NotImplemented("MakeEPVInterference"))
}

/// `FUN_selectTRASHAinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 111.
pub fn fun_select_trash_ainterference(
    l1: &mut Vec<HInterference>,
    sha2: ShapeEnum,
    l2: &mut Vec<HInterference>,
) -> Result<i32> {
    Err(Error::NotImplemented("FUN_selectTRASHAinterference"))
}

/// `FUN_selectTRAUNKinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 173.
pub fn fun_select_traun_kinterference(l1: &mut Vec<HInterference>, l2: &mut Vec<HInterference>) -> Result<i32> {
    Err(Error::NotImplemented("FUN_selectTRAUNKinterference"))
}

/// `FUN_selectTRAORIinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 200.
pub fn fun_select_traor_iinterference(
    l1: &mut Vec<HInterference>,
    o: Orientation,
    l2: &mut Vec<HInterference>,
) -> Result<i32> {
    Err(Error::NotImplemented("FUN_selectTRAORIinterference"))
}

/// `FUN_selectGKinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 229.
pub fn fun_select_g_kinterference(l1: &mut Vec<HInterference>, gk: Kind, l2: &mut Vec<HInterference>) -> Result<i32> {
    Err(Error::NotImplemented("FUN_selectGKinterference"))
}

/// `FUN_selectSKinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 254.
pub fn fun_select_s_kinterference(l1: &mut Vec<HInterference>, sk: Kind, l2: &mut Vec<HInterference>) -> Result<i32> {
    Err(Error::NotImplemented("FUN_selectSKinterference"))
}

/// `FUN_transitionSTATEEQUAL`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 367.
pub fn fun_transition_stateequal(t1: &Transition, t2: &Transition) -> Result<bool> {
    Err(Error::NotImplemented("FUN_transitionSTATEEQUAL"))
}

/// `FUN_transitionSHAPEEQUAL`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 376.
pub fn fun_transition_shapeequal(t1: &Transition, t2: &Transition) -> Result<bool> {
    Err(Error::NotImplemented("FUN_transitionSHAPEEQUAL"))
}

/// `FUN_transitionINDEXEQUAL`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 385.
pub fn fun_transition_indexequal(t1: &Transition, t2: &Transition) -> Result<bool> {
    Err(Error::NotImplemented("FUN_transitionINDEXEQUAL"))
}

/// `FUN_reducedoublons`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 394.
pub fn fun_reducedoublons(li: &mut Vec<HInterference>, bds: &DataStructure, six: i32) -> Result<()> {
    Err(Error::NotImplemented("FUN_reducedoublons"))
}

/// `FUN_unkeepUNKNOWN`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 501.
pub fn fun_unkeep_unknown(li: &mut Vec<HInterference>, bds: &DataStructure, six: i32) -> Result<()> {
    Err(Error::NotImplemented("FUN_unkeepUNKNOWN"))
}
