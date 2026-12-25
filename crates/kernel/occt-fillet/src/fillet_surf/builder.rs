// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `FilletSurf_Builder.{hxx,cxx}`.

use occt_geom::geom2d::HCurve2d;
use occt_geom::{HCurve, HSurface};
use occt_topo::{Face, Shape};

use super::{ErrorTypeStatus, InternalBuilder, StatusDone, StatusType};
use crate::error::{Error, Result};

/// `FilletSurf_Builder`: the surfaces of a fillet, with their curves on the faces, for one who puts the shape together
/// himself.
pub struct FilletSurfBuilder {
    int_build: InternalBuilder,
    is_done: StatusDone,
    error_status: ErrorTypeStatus,
}

impl FilletSurfBuilder {
    /// `IsDone()`.
    pub fn is_done(&self) -> StatusDone {
        self.is_done
    }

    /// `StatusError()`: why it is not done.
    pub fn status_error(&self) -> ErrorTypeStatus {
        self.error_status
    }
}

impl FilletSurfBuilder {
    /// `FilletSurf_Builder::FilletSurf_Builder`, FilletSurf_Builder.cxx line 32.
    /// C++ defaults: `ta = 1.0e-2`, `tapp3d = 1.0e-4`, `tapp2d = 1.0e-5`.
    pub fn new(s: &Shape, e: &[Shape], r: f64, ta: f64, tapp3d: f64, tapp2d: f64) -> Result<Self> {
        Err(Error::NotImplemented("FilletSurf_Builder::FilletSurf_Builder"))
    }

    /// `FilletSurf_Builder::Perform`, FilletSurf_Builder.cxx line 73.
    pub fn perform(&mut self) -> Result<()> {
        Err(Error::NotImplemented("FilletSurf_Builder::Perform"))
    }

    /// `FilletSurf_Builder::NbSurface`, FilletSurf_Builder.cxx line 118.
    pub fn nb_surface(&self) -> Result<i32> {
        Err(Error::NotImplemented("FilletSurf_Builder::NbSurface"))
    }

    /// `FilletSurf_Builder::SurfaceFillet`, FilletSurf_Builder.cxx line 132.
    pub fn surface_fillet(&self, index: i32) -> Result<Option<HSurface>> {
        Err(Error::NotImplemented("FilletSurf_Builder::SurfaceFillet"))
    }

    /// `FilletSurf_Builder::TolApp3d`, FilletSurf_Builder.cxx line 145.
    pub fn tol_app3d(&self, index: i32) -> Result<f64> {
        Err(Error::NotImplemented("FilletSurf_Builder::TolApp3d"))
    }

    /// `FilletSurf_Builder::SupportFace1`, FilletSurf_Builder.cxx line 158.
    pub fn support_face1(&self, index: i32) -> Result<Face> {
        Err(Error::NotImplemented("FilletSurf_Builder::SupportFace1"))
    }

    /// `FilletSurf_Builder::SupportFace2`, FilletSurf_Builder.cxx line 171.
    pub fn support_face2(&self, index: i32) -> Result<Face> {
        Err(Error::NotImplemented("FilletSurf_Builder::SupportFace2"))
    }

    /// `FilletSurf_Builder::CurveOnFace1`, FilletSurf_Builder.cxx line 184.
    pub fn curve_on_face1(&self, index: i32) -> Result<Option<HCurve>> {
        Err(Error::NotImplemented("FilletSurf_Builder::CurveOnFace1"))
    }

    /// `FilletSurf_Builder::CurveOnFace2`, FilletSurf_Builder.cxx line 197.
    pub fn curve_on_face2(&self, index: i32) -> Result<Option<HCurve>> {
        Err(Error::NotImplemented("FilletSurf_Builder::CurveOnFace2"))
    }

    /// `FilletSurf_Builder::PCurveOnFace1`, FilletSurf_Builder.cxx line 210.
    pub fn pcurve_on_face1(&self, index: i32) -> Result<Option<HCurve2d>> {
        Err(Error::NotImplemented("FilletSurf_Builder::PCurveOnFace1"))
    }

    /// `FilletSurf_Builder::PCurve1OnFillet`, FilletSurf_Builder.cxx line 223.
    pub fn pcurve1_on_fillet(&self, index: i32) -> Result<Option<HCurve2d>> {
        Err(Error::NotImplemented("FilletSurf_Builder::PCurve1OnFillet"))
    }

    /// `FilletSurf_Builder::PCurveOnFace2`, FilletSurf_Builder.cxx line 236.
    pub fn pcurve_on_face2(&self, index: i32) -> Result<Option<HCurve2d>> {
        Err(Error::NotImplemented("FilletSurf_Builder::PCurveOnFace2"))
    }

    /// `FilletSurf_Builder::PCurve2OnFillet`, FilletSurf_Builder.cxx line 249.
    pub fn pcurve2_on_fillet(&self, index: i32) -> Result<Option<HCurve2d>> {
        Err(Error::NotImplemented("FilletSurf_Builder::PCurve2OnFillet"))
    }

    /// `FilletSurf_Builder::FirstParameter`, FilletSurf_Builder.cxx line 262.
    pub fn first_parameter(&self) -> Result<f64> {
        Err(Error::NotImplemented("FilletSurf_Builder::FirstParameter"))
    }

    /// `FilletSurf_Builder::LastParameter`, FilletSurf_Builder.cxx line 275.
    pub fn last_parameter(&self) -> Result<f64> {
        Err(Error::NotImplemented("FilletSurf_Builder::LastParameter"))
    }

    /// `FilletSurf_Builder::StartSectionStatus`, FilletSurf_Builder.cxx line 294.
    pub fn start_section_status(&self) -> Result<StatusType> {
        Err(Error::NotImplemented("FilletSurf_Builder::StartSectionStatus"))
    }

    /// `FilletSurf_Builder::EndSectionStatus`, FilletSurf_Builder.cxx line 313.
    pub fn end_section_status(&self) -> Result<StatusType> {
        Err(Error::NotImplemented("FilletSurf_Builder::EndSectionStatus"))
    }

    /// `FilletSurf_Builder::Simulate`, FilletSurf_Builder.cxx line 326.
    pub fn simulate(&mut self) -> Result<()> {
        Err(Error::NotImplemented("FilletSurf_Builder::Simulate"))
    }

    /// `FilletSurf_Builder::NbSection`, FilletSurf_Builder.cxx line 348.
    pub fn nb_section(&self, index_surf: i32) -> Result<i32> {
        Err(Error::NotImplemented("FilletSurf_Builder::NbSection"))
    }

    /// `FilletSurf_Builder::Section`, FilletSurf_Builder.cxx line 367.
    pub fn section(&self, index_surf: i32, index_sec: i32) -> Result<HCurve> {
        Err(Error::NotImplemented("FilletSurf_Builder::Section"))
    }
}
