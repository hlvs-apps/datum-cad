// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_CurveTool.{hxx,cxx}`.

use occt_geom::geom2d::HCurve2d;
use occt_geom::HCurve;
use occt_topo::{Face, Shape};

use crate::error::{Error, Result};
use crate::tool::GeomTool;
use occt_extrema::proj_lib::projected_curve::ProjectedCurve;

/// Makes the curves of an intersection line.
///
/// Of the file, the static functions around `BRepApprox_Approx` (`CheckApproxResults` line 142,
/// `MakeCurve3DfromWLineApprox` line 230, `MakeCurve2DfromWLineApproxAndPlane` line 253, `MakeCurve2DfromWLineApprox`
/// line 276) have no declaration: `MakeCurves` calls them, and `BRepApprox_Approx` has no port.
#[derive(Clone, Copy, Debug, Default)]
pub struct CurveTool {
    geom_tool: GeomTool,
}

impl CurveTool {
    /// `TopOpeBRepTool_CurveTool(GT)`.
    pub fn new(gt: &GeomTool) -> Self {
        Self { geom_tool: *gt }
    }

    pub fn change_geom_tool(&mut self) -> &mut GeomTool {
        &mut self.geom_tool
    }

    pub fn get_geom_tool(&self) -> &GeomTool {
        &self.geom_tool
    }

    pub fn set_geom_tool(&mut self, gt: &GeomTool) {
        self.geom_tool = *gt;
    }
}

/// `MakePCurve`, TopOpeBRepTool_CurveTool.cxx line 111.
pub fn make_pcurve(pc: &ProjectedCurve) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("MakePCurve"))
}

/// `CheckPCurve`, TopOpeBRepTool_CurveTool.cxx line 166.
pub(crate) fn check_p_curve(a_pc: &HCurve2d, a_face: &Face) -> Result<bool> {
    Err(Error::NotImplemented("CheckPCurve"))
}

impl CurveTool {
    /// `TopOpeBRepTool_CurveTool::MakeCurves`, TopOpeBRepTool_CurveTool.cxx line 300.
    pub fn make_curves(
        &self,
        parmin: f64,
        parmax: f64,
        c3d: &HCurve,
        pc1: Option<&HCurve2d>,
        pc2: Option<&HCurve2d>,
        s1: &Shape,
        s2: &Shape,
        c3dnew: &mut Option<HCurve>,
        pc1new: &mut Option<HCurve2d>,
        pc2new: &mut Option<HCurve2d>,
        tol_reached3d: &mut f64,
        tol_reached2d: &mut f64,
    ) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepTool_CurveTool::MakeCurves"))
    }

    /// `TopOpeBRepTool_CurveTool::MakePCurveOnFace`, TopOpeBRepTool_CurveTool.cxx line 1040.
    /// C++ defaults: `first = 0.0`, `last = 0.0`.
    pub fn make_pcurve_on_face(
        s: &Shape,
        c3d: &HCurve,
        tol_reached2d: &mut f64,
        first: f64,
        last: f64,
    ) -> Result<Option<HCurve2d>> {
        Err(Error::NotImplemented("TopOpeBRepTool_CurveTool::MakePCurveOnFace"))
    }
}
