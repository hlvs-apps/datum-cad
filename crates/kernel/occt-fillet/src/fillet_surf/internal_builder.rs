// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `FilletSurf_InternalBuilder.{hxx,cxx}`.

use occt_blend::chfids::{HElSpine, HSpine, HSurfData};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{HCurve, HSurface, Shape as GeomAbsShape};
use occt_gp::Pln;
use occt_math::Vector;
use occt_topo::{Face, Shape};

use super::StatusType;
use crate::brep_top_adaptor::TopolTool;
use crate::chfi3d::{Builder, FilBuilder, FilletShape};
use crate::error::{Error, Result};
use std::ops::{Deref, DerefMut};

/// `FilletSurf_InternalBuilder`: the surfaces of a fillet of constant radius along a chain of edges, without a new shape.
pub struct InternalBuilder(FilBuilder);

impl Deref for InternalBuilder {
    type Target = FilBuilder;
    fn deref(&self) -> &FilBuilder {
        &self.0
    }
}

impl DerefMut for InternalBuilder {
    fn deref_mut(&mut self) -> &mut FilBuilder {
        &mut self.0
    }
}

impl InternalBuilder {
    /// `FilletSurf_InternalBuilder(S, FShape = ChFi3d_Polynomial, Ta = 1.0e-2, Tapp3d = 1.0e-4, Tapp2d = 1.0e-5)`.
    pub fn new(s: &Shape, f_shape: FilletShape, ta: f64, tapp3d: f64, tapp2d: f64) -> Self {
        let mut b = InternalBuilder(FilBuilder::new_fillet_surf(s, f_shape, ta));
        b.set_params(ta, tapp3d, tapp2d, tapp3d, tapp2d, 1.0e-3);
        b.set_continuity(GeomAbsShape::C2, ta);
        b
    }
}

/// `isinlist`, FilletSurf_InternalBuilder.cxx line 59.
pub(crate) fn isinlist(e: &Shape, l: &[Shape]) -> Result<bool> {
    Err(Error::NotImplemented("isinlist"))
}

/// `IntPlanEdge`, FilletSurf_InternalBuilder.cxx line 72.
pub(crate) fn int_plan_edge(ed: &mut BRepAdaptorCurve, p: &Pln, w: &mut f64, tol3d: f64) -> Result<bool> {
    Err(Error::NotImplemented("IntPlanEdge"))
}

/// `ComputeEdgeParameter`, FilletSurf_InternalBuilder.cxx line 140.
pub(crate) fn compute_edge_parameter(spine: &HSpine, ind: i32, pelsp: f64, ped: &mut f64, tol3d: f64) -> Result<bool> {
    Err(Error::NotImplemented("ComputeEdgeParameter"))
}

impl InternalBuilder {
    /// `FilletSurf_InternalBuilder::Add`, FilletSurf_InternalBuilder.cxx line 180.
    pub fn add(&mut self, e: &[Shape], r: f64) -> Result<i32> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::Add"))
    }

    /// `FilletSurf_InternalBuilder::Perform`, FilletSurf_InternalBuilder.cxx line 321.
    pub fn perform(&mut self) -> Result<()> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::Perform"))
    }

    /// `FilletSurf_InternalBuilder::Done`, FilletSurf_InternalBuilder.cxx line 599.
    pub fn done(&self) -> Result<bool> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::Done"))
    }

    /// `FilletSurf_InternalBuilder::NbSurface`, FilletSurf_InternalBuilder.cxx line 609.
    pub fn nb_surface(&self) -> Result<i32> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::NbSurface"))
    }

    /// `FilletSurf_InternalBuilder::SurfaceFillet`, FilletSurf_InternalBuilder.cxx line 619.
    pub fn surface_fillet(&self, index: i32) -> Result<Option<HSurface>> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::SurfaceFillet"))
    }

    /// `FilletSurf_InternalBuilder::TolApp3d`, FilletSurf_InternalBuilder.cxx line 631.
    pub fn tol_app3d(&self, index: i32) -> Result<f64> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::TolApp3d"))
    }

    /// `FilletSurf_InternalBuilder::SupportFace1`, FilletSurf_InternalBuilder.cxx line 642.
    pub fn support_face1(&self, index: i32) -> Result<Face> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::SupportFace1"))
    }

    /// `FilletSurf_InternalBuilder::SupportFace2`, FilletSurf_InternalBuilder.cxx line 653.
    pub fn support_face2(&self, index: i32) -> Result<Face> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::SupportFace2"))
    }

    /// `FilletSurf_InternalBuilder::CurveOnFace1`, FilletSurf_InternalBuilder.cxx line 665.
    pub fn curve_on_face1(&self, index: i32) -> Result<Option<HCurve>> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::CurveOnFace1"))
    }

    /// `FilletSurf_InternalBuilder::CurveOnFace2`, FilletSurf_InternalBuilder.cxx line 676.
    pub fn curve_on_face2(&self, index: i32) -> Result<Option<HCurve>> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::CurveOnFace2"))
    }

    /// `FilletSurf_InternalBuilder::PCurveOnFace1`, FilletSurf_InternalBuilder.cxx line 686.
    pub fn pcurve_on_face1(&self, index: i32) -> Result<Option<HCurve2d>> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::PCurveOnFace1"))
    }

    /// `FilletSurf_InternalBuilder::PCurve1OnFillet`, FilletSurf_InternalBuilder.cxx line 696.
    pub fn pcurve1_on_fillet(&self, index: i32) -> Result<Option<HCurve2d>> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::PCurve1OnFillet"))
    }

    /// `FilletSurf_InternalBuilder::PCurveOnFace2`, FilletSurf_InternalBuilder.cxx line 705.
    pub fn pcurve_on_face2(&self, index: i32) -> Result<Option<HCurve2d>> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::PCurveOnFace2"))
    }

    /// `FilletSurf_InternalBuilder::PCurve2OnFillet`, FilletSurf_InternalBuilder.cxx line 714.
    pub fn pcurve2_on_fillet(&self, index: i32) -> Result<Option<HCurve2d>> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::PCurve2OnFillet"))
    }

    /// `FilletSurf_InternalBuilder::FirstParameter`, FilletSurf_InternalBuilder.cxx line 724.
    pub fn first_parameter(&self) -> Result<f64> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::FirstParameter"))
    }

    /// `FilletSurf_InternalBuilder::LastParameter`, FilletSurf_InternalBuilder.cxx line 747.
    pub fn last_parameter(&self) -> Result<f64> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::LastParameter"))
    }

    /// `FilletSurf_InternalBuilder::StartSectionStatus`, FilletSurf_InternalBuilder.cxx line 777.
    pub fn start_section_status(&self) -> Result<StatusType> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::StartSectionStatus"))
    }

    /// `FilletSurf_InternalBuilder::EndSectionStatus`, FilletSurf_InternalBuilder.cxx line 807.
    pub fn end_section_status(&self) -> Result<StatusType> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::EndSectionStatus"))
    }

    /// `FilletSurf_InternalBuilder::Simulate`, FilletSurf_InternalBuilder.cxx line 832.
    pub fn simulate(&mut self) -> Result<()> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::Simulate"))
    }

    /// `FilletSurf_InternalBuilder::NbSection`, FilletSurf_InternalBuilder.cxx line 853.
    pub fn nb_section(&self, index_surf: i32) -> Result<i32> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::NbSection"))
    }

    /// `FilletSurf_InternalBuilder::Section`, FilletSurf_InternalBuilder.cxx line 864.
    pub fn section(&self, index_surf: i32, index_sec: i32) -> Result<HCurve> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::Section"))
    }
}

impl Builder {
    /// `FilletSurf_InternalBuilder::PerformSurf`, FilletSurf_InternalBuilder.cxx line 341.
    pub fn fillet_surf_perform_surf(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        s1: &BRepAdaptorSurface,
        i1: &mut TopolTool,
        s2: &BRepAdaptorSurface,
        i2: &mut TopolTool,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_on_s1: bool,
        rec_on_s2: bool,
        soldep: &Vector,
        intf: &mut i32,
        intl: &mut i32,
    ) -> Result<bool> {
        Err(Error::NotImplemented("FilletSurf_InternalBuilder::PerformSurf"))
    }
}
