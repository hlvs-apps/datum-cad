// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_6.cxx`: the approximation of a line of contacts, and its simulation

use std::sync::Arc;

use occt_blend::blend::{
    BlendCurvPointFuncInv, BlendFuncInv, BlendFunction, BlendPoint, BlendRstRstFunction, BlendSurfCurvFuncInv,
    BlendSurfPointFuncInv, BlendSurfRstFunction,
};
use occt_blend::chfids::{ChFiDSCommonPoint, ChFiDSMap, HElSpine, HSpine, HSurfData};
use occt_brepadaptor::{Curve2dAdaptor, SurfaceAdaptor};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{Geom2dAdaptorCurve, HSurface};
use occt_geomfill::app_blend::AppBlendApprox;
use occt_math::Vector;
use occt_topo::{Edge, Face, MapOfShape, Orientation, Shape, Vertex};

use super::Builder;
use crate::brep_blend::Line;
use crate::brep_top_adaptor::TopolTool;
use crate::error::{Error, Result};

/// `SearchIndex`, ChFi3d_Builder_6.cxx line 94.
pub(crate) fn search_index(value: f64, lin: &mut Option<Arc<Line>>) -> Result<i32> {
    Err(Error::NotImplemented("SearchIndex"))
}

/// `nbedconnex`, ChFi3d_Builder_6.cxx line 107.
pub(crate) fn nbedconnex(l: &[Shape]) -> Result<i32> {
    Err(Error::NotImplemented("nbedconnex"))
}

/// `IsVois`, ChFi3d_Builder_6.cxx line 132.
pub(crate) fn is_vois(
    e: &Edge,
    vref: &Vertex,
    ve_map: &ChFiDSMap,
    done: &mut MapOfShape,
    prof: i32,
    profmax: i32,
) -> Result<bool> {
    Err(Error::NotImplemented("IsVois"))
}

/// `IsObst`, ChFi3d_Builder_6.cxx line 195.
pub(crate) fn is_obst(cp: &ChFiDSCommonPoint, vref: &Vertex, ve_map: &ChFiDSMap) -> Result<bool> {
    Err(Error::NotImplemented("IsObst"))
}

/// `CompParam`, ChFi3d_Builder_6.cxx line 209.
pub(crate) fn comp_param(
    carc: &Geom2dAdaptorCurve,
    ctg: &HCurve2d,
    parc: &mut f64,
    ptg: &mut f64,
    prefarc: f64,
    preftg: f64,
) -> Result<()> {
    Err(Error::NotImplemented("CompParam"))
}

/// `CompBlendPoint`, ChFi3d_Builder_6.cxx line 310.
pub(crate) fn comp_blend_point(
    v: &Vertex,
    e: &Edge,
    w: f64,
    f1: &Face,
    f2: &Face,
    bp: &mut BlendPoint,
) -> Result<bool> {
    Err(Error::NotImplemented("CompBlendPoint"))
}

/// `UpdateLine`, ChFi3d_Builder_6.cxx line 346.
pub(crate) fn update_line(line: &mut Option<Arc<Line>>, isfirst: bool) -> Result<()> {
    Err(Error::NotImplemented("UpdateLine"))
}

impl Builder {
    /// `ChFi3d_Builder::CompleteData`, ChFi3d_Builder_6.cxx line 395.
    pub fn complete_data_of_surface(
        &mut self,
        data: &mut HSurfData,
        surfcoin: &HSurface,
        s1: &SurfaceAdaptor,
        pc1: &HCurve2d,
        s2: &SurfaceAdaptor,
        pc2: &HCurve2d,
        or: Orientation,
        on1: bool,
        gd1: bool,
        gd2: bool,
        gf1: bool,
        gf2: bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::CompleteData"))
    }

    /// `ChFi3d_Builder::CompleteData`, ChFi3d_Builder_6.cxx line 516.
    /// C++ defaults: `reversed = false`.
    pub fn complete_data(
        &mut self,
        data: &mut HSurfData,
        func: &mut dyn BlendFunction,
        lin: &mut Option<Arc<Line>>,
        s1: &SurfaceAdaptor,
        s2: &SurfaceAdaptor,
        or1: Orientation,
        gd1: bool,
        gd2: bool,
        gf1: bool,
        gf2: bool,
        reversed: bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::CompleteData"))
    }

    /// `ChFi3d_Builder::CompleteData`, ChFi3d_Builder_6.cxx line 559.
    pub fn complete_data_rst(
        &mut self,
        data: &mut HSurfData,
        func: &mut dyn BlendSurfRstFunction,
        lin: &mut Option<Arc<Line>>,
        s1: &SurfaceAdaptor,
        s2: &SurfaceAdaptor,
        or: Orientation,
        reversed: bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::CompleteData"))
    }

    /// `ChFi3d_Builder::CompleteData`, ChFi3d_Builder_6.cxx line 596.
    pub fn complete_data_rst_rst(
        &mut self,
        data: &mut HSurfData,
        func: &mut dyn BlendRstRstFunction,
        lin: &mut Option<Arc<Line>>,
        s1: &SurfaceAdaptor,
        s2: &SurfaceAdaptor,
        or: Orientation,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::CompleteData"))
    }

    /// `ChFi3d_Builder::StoreData`, ChFi3d_Builder_6.cxx line 631.
    /// C++ defaults: `reversed = false`.
    pub fn store_data(
        &mut self,
        data: &mut HSurfData,
        approx: &dyn AppBlendApprox,
        lin: &Arc<Line>,
        s1: &SurfaceAdaptor,
        s2: &SurfaceAdaptor,
        or1: Orientation,
        gd1: bool,
        gd2: bool,
        gf1: bool,
        gf2: bool,
        reversed: bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::StoreData"))
    }

    /// `ChFi3d_Builder::ComputeData`, ChFi3d_Builder_6.cxx line 1012.
    pub fn compute_data_rst(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        lin: &mut Option<Arc<Line>>,
        s1: &SurfaceAdaptor,
        i1: &mut TopolTool,
        s2: &SurfaceAdaptor,
        pc2: &Curve2dAdaptor,
        i2: &mut TopolTool,
        decroch: &mut bool,
        func: &mut dyn BlendSurfRstFunction,
        f_inv: &mut dyn BlendFuncInv,
        f_inv_p: &mut dyn BlendSurfPointFuncInv,
        f_inv_c: &mut dyn BlendSurfCurvFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        soldep: &Vector,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::ComputeData"))
    }

    /// `ChFi3d_Builder::ComputeData`, ChFi3d_Builder_6.cxx line 1178.
    pub fn compute_data_rst_rst(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        lin: &mut Option<Arc<Line>>,
        s1: &SurfaceAdaptor,
        pc1: &Curve2dAdaptor,
        i1: &mut TopolTool,
        decroch1: &mut bool,
        s2: &SurfaceAdaptor,
        pc2: &Curve2dAdaptor,
        i2: &mut TopolTool,
        decroch2: &mut bool,
        func: &mut dyn BlendRstRstFunction,
        f_inv1: &mut dyn BlendSurfCurvFuncInv,
        f_inv_p1: &mut dyn BlendCurvPointFuncInv,
        f_inv2: &mut dyn BlendSurfCurvFuncInv,
        f_inv_p2: &mut dyn BlendCurvPointFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        soldep: &Vector,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p1: bool,
        rec_rst1: bool,
        rec_p2: bool,
        rec_rst2: bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::ComputeData"))
    }

    /// `ChFi3d_Builder::SimulData`, ChFi3d_Builder_6.cxx line 1349.
    pub fn simul_data_rst(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        lin: &mut Option<Arc<Line>>,
        s1: &SurfaceAdaptor,
        i1: &mut TopolTool,
        s2: &SurfaceAdaptor,
        pc2: &Curve2dAdaptor,
        i2: &mut TopolTool,
        decroch: &mut bool,
        func: &mut dyn BlendSurfRstFunction,
        f_inv: &mut dyn BlendFuncInv,
        f_inv_p: &mut dyn BlendSurfPointFuncInv,
        f_inv_c: &mut dyn BlendSurfCurvFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        soldep: &Vector,
        nb_sec_min: i32,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::SimulData"))
    }

    /// `ChFi3d_Builder::SimulData`, ChFi3d_Builder_6.cxx line 1509.
    pub fn simul_data_rst_rst(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        lin: &mut Option<Arc<Line>>,
        s1: &SurfaceAdaptor,
        pc1: &Curve2dAdaptor,
        i1: &mut TopolTool,
        decroch1: &mut bool,
        s2: &SurfaceAdaptor,
        pc2: &Curve2dAdaptor,
        i2: &mut TopolTool,
        decroch2: &mut bool,
        func: &mut dyn BlendRstRstFunction,
        f_inv1: &mut dyn BlendSurfCurvFuncInv,
        f_inv_p1: &mut dyn BlendCurvPointFuncInv,
        f_inv2: &mut dyn BlendSurfCurvFuncInv,
        f_inv_p2: &mut dyn BlendCurvPointFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        soldep: &Vector,
        nb_sec_min: i32,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p1: bool,
        rec_rst1: bool,
        rec_p2: bool,
        rec_rst2: bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::SimulData"))
    }

    /// `ChFi3d_Builder::ComputeData`, ChFi3d_Builder_6.cxx line 1677.
    /// C++ defaults: `rec_on_s1 = false`, `rec_on_s2 = false`.
    pub fn compute_data(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        lin: &mut Option<Arc<Line>>,
        s1: &SurfaceAdaptor,
        i1: &mut TopolTool,
        s2: &SurfaceAdaptor,
        i2: &mut TopolTool,
        func: &mut dyn BlendFunction,
        f_inv: &mut dyn BlendFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tolguide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        soldep: &Vector,
        intf: &mut i32,
        intl: &mut i32,
        gd1: &mut bool,
        gd2: &mut bool,
        gf1: &mut bool,
        gf2: &mut bool,
        rec_on_s1: bool,
        rec_on_s2: bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::ComputeData"))
    }

    /// `ChFi3d_Builder::SimulData`, ChFi3d_Builder_6.cxx line 2512.
    /// C++ defaults: `rec_on_s1 = false`, `rec_on_s2 = false`.
    pub fn simul_data(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        additional_h_guide: &HElSpine,
        lin: &mut Option<Arc<Line>>,
        s1: &SurfaceAdaptor,
        i1: &mut TopolTool,
        s2: &SurfaceAdaptor,
        i2: &mut TopolTool,
        func: &mut dyn BlendFunction,
        f_inv: &mut dyn BlendFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tolguide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        soldep: &Vector,
        nb_sec_min: i32,
        rec_on_s1: bool,
        rec_on_s2: bool,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::SimulData"))
    }
}
