// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_SpKP.cxx`: surfaces known in advance, cut at the bounds of the faces

use std::collections::BTreeMap;

use occt_blend::chfids::{ChFiDSCommonPoint, ChFiDSFaceInterference, HSpine, HSurfData};
use occt_brepadaptor::{BRepAdaptorCurve, SurfaceAdaptor};
use occt_topo::{Edge, Orientation, Vertex};
use occt_topopebrep::ds::DataStructure;

use super::Builder;
use crate::brep_top_adaptor::{HArc, TopolTool};
use crate::error::{Error, Result};
use crate::geom2d_hatch::{Domain, Hatcher, PointOnElement};

/// `CompTra`, ChFi3d_Builder_SpKP.cxx line 70.
pub(crate) fn comp_tra(o1: Orientation, o2: Orientation, isfirst: bool) -> Result<Orientation> {
    Err(Error::NotImplemented("CompTra"))
}

/// `CompCommonPoint`, ChFi3d_Builder_SpKP.cxx line 89.
pub(crate) fn comp_common_point(
    fil_point: &mut ChFiDSCommonPoint,
    arc: &Edge,
    pe: &PointOnElement,
    or: Orientation,
) -> Result<()> {
    Err(Error::NotImplemented("CompCommonPoint"))
}

/// `CpInterf`, ChFi3d_Builder_SpKP.cxx line 116.
pub(crate) fn cp_interf(dstr: &DataStructure, fi: &ChFiDSFaceInterference) -> Result<ChFiDSFaceInterference> {
    Err(Error::NotImplemented("CpInterf"))
}

/// `CpSD`, ChFi3d_Builder_SpKP.cxx line 144.
pub(crate) fn cp_sd(dstr: &DataStructure, data: &HSurfData) -> Result<HSurfData> {
    Err(Error::NotImplemented("CpSD"))
}

/// `AdjustParam`, ChFi3d_Builder_SpKP.cxx line 162.
pub(crate) fn adjust_param(dom: &Domain, f: &mut f64, l: &mut f64, wref: f64, period: f64, pitol: f64) -> Result<bool> {
    Err(Error::NotImplemented("AdjustParam"))
}

/// `ComputeAbscissa`, ChFi3d_Builder_SpKP.cxx line 202.
pub(crate) fn compute_abscissa(c: &BRepAdaptorCurve, u: f64) -> Result<f64> {
    Err(Error::NotImplemented("ComputeAbscissa"))
}

/// `ParamOnSpine`, ChFi3d_Builder_SpKP.cxx line 217.
pub(crate) fn param_on_spine(
    dstr: &DataStructure,
    ptg: f64,
    cd: &HSurfData,
    spine: &HSpine,
    iedge: i32,
    intf: bool,
    intl: bool,
    tol: f64,
    pok: &mut bool,
) -> Result<f64> {
    Err(Error::NotImplemented("ParamOnSpine"))
}

/// `YaUnVoisin`, ChFi3d_Builder_SpKP.cxx line 336.
pub(crate) fn ya_un_voisin(spine: &HSpine, iedge: i32, ivois: &mut i32, isfirst: bool) -> Result<bool> {
    Err(Error::NotImplemented("YaUnVoisin"))
}

/// `ResetProl`, ChFi3d_Builder_SpKP.cxx line 510.
pub(crate) fn reset_prol(
    dstr: &DataStructure,
    cd: &HSurfData,
    spine: &HSpine,
    iedge: i32,
    isfirst: bool,
) -> Result<f64> {
    Err(Error::NotImplemented("ResetProl"))
}

/// `Tri`, ChFi3d_Builder_SpKP.cxx line 548.
pub(crate) fn tri(
    h: &Hatcher,
    i_h: i32,
    ind: &mut [i32],
    wref: f64,
    period: f64,
    pitol: f64,
    nbdom: &mut i32,
) -> Result<bool> {
    Err(Error::NotImplemented("Tri"))
}

/// `FillSD`, ChFi3d_Builder_SpKP.cxx line 627.
pub(crate) fn fill_sd(
    dstr: &DataStructure,
    cd: &mut HSurfData,
    m: &mut BTreeMap<i32, HArc>,
    dom: &Domain,
    pon_h: f64,
    is_first: bool,
    ons: i32,
    pitol: f64,
    bout: &Vertex,
) -> Result<()> {
    Err(Error::NotImplemented("FillSD"))
}

impl Builder {
    /// `ChFi3d_Builder::Trunc`, ChFi3d_Builder_SpKP.cxx line 371.
    pub fn trunc(
        &mut self,
        sd: &HSurfData,
        spine: &HSpine,
        s1: &SurfaceAdaptor,
        s2: &SurfaceAdaptor,
        iedge: i32,
        isfirst: bool,
        cntl_fi_on_s: i32,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::Trunc"))
    }

    /// `ChFi3d_Builder::SplitKPart`, ChFi3d_Builder_SpKP.cxx line 749.
    pub fn split_kpart(
        &mut self,
        data: &HSurfData,
        set_data: &mut Vec<HSurfData>,
        spine: &HSpine,
        iedge: i32,
        s1: &SurfaceAdaptor,
        i1: &mut TopolTool,
        s2: &SurfaceAdaptor,
        i2: &mut TopolTool,
        intf: &mut bool,
        intl: &mut bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::SplitKPart"))
    }
}
