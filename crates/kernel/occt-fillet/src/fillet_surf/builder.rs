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
use crate::chfi3d::FilletShape;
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
        let mut int_build = InternalBuilder::new(s, FilletShape::Polynomial, ta, tapp3d, tapp2d);
        let (is_done, error_status) = match int_build.add(e, r)? {
            0 => (StatusDone::IsOk, ErrorTypeStatus::EmptyList),
            2 => (StatusDone::IsNotOk, ErrorTypeStatus::EdgeNotG1),
            3 => (StatusDone::IsNotOk, ErrorTypeStatus::FacesNotG1),
            4 => (StatusDone::IsNotOk, ErrorTypeStatus::EdgeNotOnShape),
            5 => (StatusDone::IsNotOk, ErrorTypeStatus::NotSharpEdge),
            _ => (StatusDone::IsNotOk, ErrorTypeStatus::EmptyList),
        };
        Ok(Self { int_build, is_done, error_status })
    }

    /// `FilletSurf_Builder::Perform`, FilletSurf_Builder.cxx line 73.
    pub fn perform(&mut self) -> Result<()> {
        if self.is_done == StatusDone::IsOk {
            self.int_build.perform()?;
            if !self.int_build.done() {
                let partial = self.int_build.nb_surface()? != 0;
                self.is_done = if partial { StatusDone::IsPartial } else { StatusDone::IsNotOk };
                self.error_status = ErrorTypeStatus::PbFilletCompute;
            }
        }
        Ok(())
    }

    /// What throws `StdFail_NotDone` when there is no result.
    fn result(&self, what: &'static str) -> Result<&InternalBuilder> {
        if self.is_done == StatusDone::IsNotOk {
            return Err(Error::NotDone(what));
        }
        Ok(&self.int_build)
    }

    /// The same for the surface with an index from 1.
    fn of_surface(&self, index: i32, what: &'static str) -> Result<&InternalBuilder> {
        if index < 1 || index > self.nb_surface()? {
            return Err(Error::OutOfRange(what));
        }
        Ok(&self.int_build)
    }

    /// `FilletSurf_Builder::NbSurface`, FilletSurf_Builder.cxx line 118: gives the number of NUBS surfaces of the Fillet.
    pub fn nb_surface(&self) -> Result<i32> {
        self.result("FilletSurf_Builder::NbSurface")?.nb_surface()
    }

    /// `FilletSurf_Builder::SurfaceFillet`, FilletSurf_Builder.cxx line 132: gives the NUBS surface of index Index.
    pub fn surface_fillet(&self, index: i32) -> Result<Option<HSurface>> {
        self.of_surface(index, "FilletSurf_Builder::SurfaceFillet")?.surface_fillet(index)
    }

    /// `FilletSurf_Builder::TolApp3d`, FilletSurf_Builder.cxx line 145: gives the 3d tolerance reached during
    /// approximation.
    pub fn tol_app3d(&self, index: i32) -> Result<f64> {
        self.of_surface(index, "FilletSurf_Builder::TolApp3d")?.tol_app3d(index)
    }

    /// `FilletSurf_Builder::SupportFace1`, FilletSurf_Builder.cxx line 158: the first support face relative to
    /// SurfaceFillet(Index).
    pub fn support_face1(&self, index: i32) -> Result<Face> {
        self.of_surface(index, "FilletSurf_Builder::SupportFace1")?.support_face1(index)
    }

    /// `FilletSurf_Builder::SupportFace2`, FilletSurf_Builder.cxx line 171.
    pub fn support_face2(&self, index: i32) -> Result<Face> {
        self.of_surface(index, "FilletSurf_Builder::SupportFace2")?.support_face2(index)
    }

    /// `FilletSurf_Builder::CurveOnFace1`, FilletSurf_Builder.cxx line 184: gives the 3d curve of SurfaceFillet(Index) on
    /// SupportFace1(Index).
    pub fn curve_on_face1(&self, index: i32) -> Result<Option<HCurve>> {
        self.of_surface(index, "FilletSurf_Builder::CurveOnFace1")?.curve_on_face1(index)
    }

    /// `FilletSurf_Builder::CurveOnFace2`, FilletSurf_Builder.cxx line 197.
    pub fn curve_on_face2(&self, index: i32) -> Result<Option<HCurve>> {
        self.of_surface(index, "FilletSurf_Builder::CurveOnFace2")?.curve_on_face2(index)
    }

    /// `FilletSurf_Builder::PCurveOnFace1`, FilletSurf_Builder.cxx line 210: gives the PCurve associated to
    /// CurveOnFace1(Index) on the support face.
    pub fn pcurve_on_face1(&self, index: i32) -> Result<Option<HCurve2d>> {
        self.of_surface(index, "FilletSurf_Builder::PCurveOnFace1")?.pcurve_on_face1(index)
    }

    /// `FilletSurf_Builder::PCurve1OnFillet`, FilletSurf_Builder.cxx line 223: gives the PCurve associated to
    /// CurveOnFace1(Index) on the Fillet.
    pub fn pcurve1_on_fillet(&self, index: i32) -> Result<Option<HCurve2d>> {
        self.of_surface(index, "FilletSurf_Builder::PCurve1OnFillet")?.pcurve1_on_fillet(index)
    }

    /// `FilletSurf_Builder::PCurveOnFace2`, FilletSurf_Builder.cxx line 236.
    pub fn pcurve_on_face2(&self, index: i32) -> Result<Option<HCurve2d>> {
        self.of_surface(index, "FilletSurf_Builder::PCurveOnFace2")?.pcurve_on_face2(index)
    }

    /// `FilletSurf_Builder::PCurve2OnFillet`, FilletSurf_Builder.cxx line 249.
    pub fn pcurve2_on_fillet(&self, index: i32) -> Result<Option<HCurve2d>> {
        self.of_surface(index, "FilletSurf_Builder::PCurve2OnFillet")?.pcurve2_on_fillet(index)
    }

    /// `FilletSurf_Builder::FirstParameter`, FilletSurf_Builder.cxx line 262: gives the parameter of the fillet on the
    /// first edge.
    pub fn first_parameter(&self) -> Result<f64> {
        self.result("FilletSurf_Builder::FirstParameter")?.first_parameter()
    }

    /// `FilletSurf_Builder::LastParameter`, FilletSurf_Builder.cxx line 275: gives the parameter of the fillet on the last
    /// edge.
    pub fn last_parameter(&self) -> Result<f64> {
        self.result("FilletSurf_Builder::LastParameter")?.last_parameter()
    }

    /// `FilletSurf_Builder::StartSectionStatus`, FilletSurf_Builder.cxx line 294.
    pub fn start_section_status(&self) -> Result<StatusType> {
        self.result("FilletSurf_Builder::StartSectionStatus")?.start_section_status()
    }

    /// `FilletSurf_Builder::EndSectionStatus`, FilletSurf_Builder.cxx line 313.
    pub fn end_section_status(&self) -> Result<StatusType> {
        self.result("FilletSurf_Builder::StartSectionStatus")?.end_section_status()
    }

    /// `FilletSurf_Builder::Simulate`, FilletSurf_Builder.cxx line 326: computes only the sections used in the computation
    /// of the fillet.
    pub fn simulate(&mut self) -> Result<()> {
        if self.is_done == StatusDone::IsOk {
            self.int_build.simulate()?;
            if !self.int_build.done() {
                self.is_done = StatusDone::IsNotOk;
                self.error_status = ErrorTypeStatus::PbFilletCompute;
            }
        }
        Ok(())
    }

    /// `FilletSurf_Builder::NbSection`, FilletSurf_Builder.cxx line 348: gives the number of sections relative to
    /// SurfaceFillet(IndexSurf).
    pub fn nb_section(&self, index_surf: i32) -> Result<i32> {
        self.of_surface(index_surf, "FilletSurf_Builder::NbSection")?.nb_section(index_surf)
    }

    /// `FilletSurf_Builder::Section`, FilletSurf_Builder.cxx line 367: gives the arc of circle corresponding to section
    /// number IndexSec of SurfaceFillet(IndexSurf).
    pub fn section(&self, index_surf: i32, index_sec: i32) -> Result<HCurve> {
        let b = self.of_surface(index_surf, "FilletSurf_Builder::Section NbSurface")?;
        if index_sec < 1 || index_sec > self.nb_section(index_surf)? {
            return Err(Error::OutOfRange("FilletSurf_Builder::Section NbSection"));
        }
        b.section(index_surf, index_sec)
    }
}
