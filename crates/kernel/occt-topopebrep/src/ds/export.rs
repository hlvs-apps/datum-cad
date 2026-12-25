// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_EXPORT.{hxx,cxx}`: the functions of the file that `HBuilder` reaches

use std::rc::Rc;

use occt_topo::{Shape, ShapeEnum};

use crate::ds::{Config, DataStructure, HDataStructure, HInterference, Kind};
use crate::error::{Error, Result};

/// `FDS_copy`, TopOpeBRepDS_EXPORT.cxx line 79.
pub fn fds_copy(li: &[HInterference], lii: &mut Vec<HInterference>) -> Result<()> {
    Err(Error::NotImplemented("FDS_copy"))
}

/// `FDS_assign`, TopOpeBRepDS_EXPORT.cxx line 101.
pub fn fds_assign(li: &[HInterference], lii: &mut Vec<HInterference>) -> Result<()> {
    Err(Error::NotImplemented("FDS_assign"))
}

/// `FDS_Tdata`, TopOpeBRepDS_EXPORT.cxx line 144.
pub fn fds_tdata(i: &HInterference, sb: &mut ShapeEnum, ib: &mut i32, sa: &mut ShapeEnum, ia: &mut i32) -> Result<()> {
    Err(Error::NotImplemented("FDS_Tdata"))
}

/// `FDS_data`, TopOpeBRepDS_EXPORT.cxx line 164.
pub fn fds_data(i: &HInterference, gt1: &mut Kind, g1: &mut i32, st1: &mut Kind, s1: &mut i32) -> Result<()> {
    Err(Error::NotImplemented("FDS_data"))
}

/// `FDS_Idata`, TopOpeBRepDS_EXPORT.cxx line 205.
pub fn fds_idata(
    i: &HInterference,
    sb: &mut ShapeEnum,
    ib: &mut i32,
    sa: &mut ShapeEnum,
    ia: &mut i32,
    gt1: &mut Kind,
    g1: &mut i32,
    st1: &mut Kind,
    s1: &mut i32,
) -> Result<()> {
    Err(Error::NotImplemented("FDS_Idata"))
}

/// `FDS_Parameter`, TopOpeBRepDS_EXPORT.cxx line 478.
pub fn fds_parameter(i: &HInterference) -> Result<f64> {
    Err(Error::NotImplemented("FDS_Parameter"))
}

/// `FDS_HasSameDomain3d`, TopOpeBRepDS_EXPORT.cxx line 498.
/// C++ defaults: `plsd = nullptr`.
pub fn fds_has_same_domain3d(bds: &DataStructure, e: &Shape, plsd: Option<&mut Vec<Shape>>) -> Result<bool> {
    Err(Error::NotImplemented("FDS_HasSameDomain3d"))
}

/// `FDS_Config3d`, TopOpeBRepDS_EXPORT.cxx line 539.
pub fn fds_config3d(e1: &Shape, e2: &Shape, c: &mut Config) -> Result<bool> {
    Err(Error::NotImplemented("FDS_Config3d"))
}

/// `FDS_HasSameDomain2d`, TopOpeBRepDS_EXPORT.cxx line 577.
/// C++ defaults: `plsd = nullptr`.
pub fn fds_has_same_domain2d(bds: &DataStructure, e: &Shape, plsd: Option<&mut Vec<Shape>>) -> Result<bool> {
    Err(Error::NotImplemented("FDS_HasSameDomain2d"))
}

/// `FUN_ds_getoov`, TopOpeBRepDS_EXPORT.cxx line 647.
pub fn fun_ds_getoov(v: &Shape, bds: &DataStructure, oov: &mut Shape) -> Result<bool> {
    Err(Error::NotImplemented("FUN_ds_getoov"))
}

/// `FUN_ds_getoov`, TopOpeBRepDS_EXPORT.cxx line 671.
pub fn fun_ds_getoov_in_hds(v: &Shape, hds: &Rc<HDataStructure>, oov: &mut Shape) -> Result<bool> {
    Err(Error::NotImplemented("FUN_ds_getoov"))
}

/// `FUN_ds_hasI2d`, TopOpeBRepDS_EXPORT.cxx line 1997.
pub fn fun_ds_has_i2d(eix: i32, lli: &[HInterference], li2d: &mut Vec<HInterference>) -> Result<i32> {
    Err(Error::NotImplemented("FUN_ds_hasI2d"))
}
