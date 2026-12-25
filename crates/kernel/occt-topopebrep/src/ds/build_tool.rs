// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_BuildTool.{hxx,cxx}`.

use std::rc::Rc;

use occt_geom::geom2d::HCurve2d;
use occt_geom::{HCurve, HSurface};
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Builder as BRepBuilder, Edge, Face, Location, Orientation, Shape, Vertex};

use crate::ds::{Curve, DataStructure, HDataStructure, Point, Surface};
use crate::error::{Error, Result};
use crate::tool::{CurveTool, GeomTool, OutCurveType};

/// Makes and changes the shapes of the result.
#[derive(Clone, Debug)]
pub struct BuildTool {
    curve_tool: CurveTool,
    over_write: bool,
    translate: bool,
}

impl BuildTool {
    /// `TopOpeBRepDS_BuildTool(GT)`.
    pub fn new(gt: &GeomTool) -> Self {
        Self { curve_tool: CurveTool::new(gt), over_write: true, translate: true }
    }

    pub fn get_geom_tool(&self) -> &GeomTool {
        self.curve_tool.get_geom_tool()
    }

    pub fn change_geom_tool(&mut self) -> &mut GeomTool {
        self.curve_tool.change_geom_tool()
    }

    /// `OverWrite()`.
    pub fn over_write(&self) -> bool {
        self.over_write
    }

    /// `OverWrite(O)`.
    pub fn set_over_write(&mut self, o: bool) {
        self.over_write = o;
    }

    /// `Translate()`.
    pub fn translate(&self) -> bool {
        self.translate
    }

    /// `Translate(T)`.
    pub fn set_translate(&mut self, t: bool) {
        self.translate = t;
    }

    /// `Approximation()`.
    pub fn approximation(&self) -> bool {
        self.get_geom_tool().type_c3d() != OutCurveType::BSpline1
    }
}

/// `FUN_UisoLineOnSphe`, TopOpeBRepDS_BuildTool.cxx line 62.
pub fn fun_uiso_line_on_sphe(f: &Shape, pc: &HCurve2d) -> Result<bool> {
    Err(Error::NotImplemented("FUN_UisoLineOnSphe"))
}

/// `FUN_getUV`, TopOpeBRepDS_BuildTool.cxx line 557.
pub fn fun_get_uv(surf: &HSurface, c3d: &HCurve, par3d: f64, u0: &mut f64, v0: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_getUV"))
}

/// `FUN_makeUisoLineOnSphe`, TopOpeBRepDS_BuildTool.cxx line 602.
pub fn fun_make_uiso_line_on_sphe(f: &Face, c3d: &HCurve, pc_new: &mut HCurve2d, tol3d: f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_makeUisoLineOnSphe"))
}

/// `TopOpeBRepDS_SetThePCurve`, TopOpeBRepDS_BuildTool.cxx line 1149.
pub fn set_the_pcurve(b: &BRepBuilder, e: &mut Edge, f: &Face, o: Orientation, c: &HCurve2d) -> Result<()> {
    Err(Error::NotImplemented("TopOpeBRepDS_SetThePCurve"))
}

impl BuildTool {
    /// `TopOpeBRepDS_BuildTool::MakeVertex`, TopOpeBRepDS_BuildTool.cxx line 150.
    pub fn make_vertex(&self, v: &mut Shape, p: &Point) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::MakeVertex"))
    }

    /// `TopOpeBRepDS_BuildTool::MakeEdge`, TopOpeBRepDS_BuildTool.cxx line 214.
    pub fn make_edge_in_ds(&self, e: &mut Shape, c: &Curve, bds: &DataStructure) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::MakeEdge"))
    }

    /// `TopOpeBRepDS_BuildTool::MakeEdge`, TopOpeBRepDS_BuildTool.cxx line 249.
    pub fn make_edge_from_curve(&self, e: &mut Shape, c: &HCurve, tol: f64) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::MakeEdge"))
    }

    /// `TopOpeBRepDS_BuildTool::MakeWire`, TopOpeBRepDS_BuildTool.cxx line 265.
    pub fn make_wire(&self, w: &mut Shape) -> Result<()> {
        *w = BRepBuilder.make_wire().into_shape();
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::MakeFace`, TopOpeBRepDS_BuildTool.cxx line 272.
    pub fn make_face(&self, f: &mut Shape, s: &Surface) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::MakeFace"))
    }

    /// `TopOpeBRepDS_BuildTool::MakeShell`, TopOpeBRepDS_BuildTool.cxx line 279.
    pub fn make_shell(&self, sh: &mut Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::MakeShell"))
    }

    /// `TopOpeBRepDS_BuildTool::MakeSolid`, TopOpeBRepDS_BuildTool.cxx line 286.
    pub fn make_solid(&self, s: &mut Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::MakeSolid"))
    }

    /// `TopOpeBRepDS_BuildTool::CopyEdge`, TopOpeBRepDS_BuildTool.cxx line 293.
    pub fn copy_edge(&self, ein: &Shape, eou: &mut Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::CopyEdge"))
    }

    /// `TopOpeBRepDS_BuildTool::GetOrientedEdgeVertices`, TopOpeBRepDS_BuildTool.cxx line 320.
    pub fn get_oriented_edge_vertices(
        &self,
        e: &mut Edge,
        vmin: &mut Vertex,
        vmax: &mut Vertex,
        parmin: &mut f64,
        parmax: &mut f64,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::GetOrientedEdgeVertices"))
    }

    /// `TopOpeBRepDS_BuildTool::UpdateEdgeCurveTol`, TopOpeBRepDS_BuildTool.cxx line 343.
    pub fn update_edge_curve_tol(
        &self,
        f1: &Face,
        f2: &Face,
        e: &mut Edge,
        c3dnew: &HCurve,
        tol3d: f64,
        tol2d1: f64,
        tol2d2: f64,
        newtol: &mut f64,
        newparmin: &mut f64,
        newparmax: &mut f64,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::UpdateEdgeCurveTol"))
    }

    /// `TopOpeBRepDS_BuildTool::ApproxCurves`, TopOpeBRepDS_BuildTool.cxx line 471.
    pub fn approx_curves(&self, c: &Curve, e: &mut Edge, inew_c: &mut i32, hds: &Rc<HDataStructure>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::ApproxCurves"))
    }

    /// `TopOpeBRepDS_BuildTool::ComputePCurves`, TopOpeBRepDS_BuildTool.cxx line 654.
    pub fn compute_pcurves(
        &self,
        c: &Curve,
        e: &mut Edge,
        new_c: &mut Curve,
        comppc1: bool,
        comppc2: bool,
        compc3d: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::ComputePCurves"))
    }

    /// `TopOpeBRepDS_BuildTool::PutPCurves`, TopOpeBRepDS_BuildTool.cxx line 793.
    pub fn put_pcurves(&self, new_c: &Curve, e: &mut Edge, comppc1: bool, comppc2: bool) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::PutPCurves"))
    }

    /// `TopOpeBRepDS_BuildTool::RecomputeCurves`, TopOpeBRepDS_BuildTool.cxx line 816.
    pub fn recompute_curves(
        &self,
        c: &Curve,
        old_e: &Edge,
        e: &mut Edge,
        inew_c: &mut i32,
        hds: &Rc<HDataStructure>,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::RecomputeCurves"))
    }

    /// `TopOpeBRepDS_BuildTool::CopyFace`, TopOpeBRepDS_BuildTool.cxx line 895.
    pub fn copy_face(&self, fin: &Shape, fou: &mut Shape) -> Result<()> {
        *fou = fin.empty_copied();
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::AddEdgeVertex`, TopOpeBRepDS_BuildTool.cxx line 915.
    pub fn add_edge_vertex(&self, e: &mut Shape, v: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::AddEdgeVertex"))
    }

    /// `TopOpeBRepDS_BuildTool::AddWireEdge`, TopOpeBRepDS_BuildTool.cxx line 922.
    pub fn add_wire_edge(&self, w: &mut Shape, e: &Shape) -> Result<()> {
        Ok(BRepBuilder.add(w, e)?)
    }

    /// `TopOpeBRepDS_BuildTool::AddFaceWire`, TopOpeBRepDS_BuildTool.cxx line 929.
    pub fn add_face_wire(&self, f: &mut Shape, w: &Shape) -> Result<()> {
        Ok(BRepBuilder.add(f, w)?)
    }

    /// `TopOpeBRepDS_BuildTool::AddShellFace`, TopOpeBRepDS_BuildTool.cxx line 936.
    pub fn add_shell_face(&self, sh: &mut Shape, f: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::AddShellFace"))
    }

    /// `TopOpeBRepDS_BuildTool::AddSolidShell`, TopOpeBRepDS_BuildTool.cxx line 943.
    pub fn add_solid_shell(&self, s: &mut Shape, sh: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::AddSolidShell"))
    }

    /// `TopOpeBRepDS_BuildTool::Parameter`, TopOpeBRepDS_BuildTool.cxx line 950.
    pub fn parameter(&self, e: &Shape, v: &Shape, p: f64) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::Parameter"))
    }

    /// `TopOpeBRepDS_BuildTool::Range`, TopOpeBRepDS_BuildTool.cxx line 997.
    pub fn range(&self, e: &Shape, first: f64, last: f64) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::Range"))
    }

    /// `TopOpeBRepDS_BuildTool::UpdateEdge`, TopOpeBRepDS_BuildTool.cxx line 1006.
    pub fn update_edge(&self, ein: &Shape, eou: &mut Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::UpdateEdge"))
    }

    /// `TopOpeBRepDS_BuildTool::Parameter`, TopOpeBRepDS_BuildTool.cxx line 1058.
    pub fn parameter_on_curve(&self, c: &Curve, e: &mut Shape, v: &mut Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::Parameter"))
    }

    /// `TopOpeBRepDS_BuildTool::Curve3D`, TopOpeBRepDS_BuildTool.cxx line 1069.
    pub fn curve3d(&self, e: &mut Shape, c: &HCurve, tol: f64) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::Curve3D"))
    }

    /// `TopOpeBRepDS_BuildTool::TranslateOnPeriodic`, TopOpeBRepDS_BuildTool.cxx line 1078.
    pub fn translate_on_periodic(&self, f: &mut Shape, e: &mut Shape, pc: &mut Option<HCurve2d>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::TranslateOnPeriodic"))
    }

    /// `TopOpeBRepDS_BuildTool::PCurve`, TopOpeBRepDS_BuildTool.cxx line 1188.
    pub fn pcurve(&self, f: &mut Shape, e: &mut Shape, pc: &HCurve2d) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::PCurve"))
    }

    /// `TopOpeBRepDS_BuildTool::PCurve`, TopOpeBRepDS_BuildTool.cxx line 1243.
    pub fn pcurve_of_curve(&self, f: &mut Shape, e: &mut Shape, cds: &Curve, pc: &HCurve2d) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::PCurve"))
    }

    /// `TopOpeBRepDS_BuildTool::Orientation`, TopOpeBRepDS_BuildTool.cxx line 1294.
    pub fn set_orientation(&self, s: &mut Shape, o: Orientation) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::Orientation"))
    }

    /// `TopOpeBRepDS_BuildTool::Orientation`, TopOpeBRepDS_BuildTool.cxx line 1301.
    pub fn orientation(&self, s: &Shape) -> Result<Orientation> {
        Err(Error::NotImplemented("TopOpeBRepDS_BuildTool::Orientation"))
    }

    /// `TopOpeBRepDS_BuildTool::Closed`, TopOpeBRepDS_BuildTool.cxx line 1308.
    pub fn closed(&self, s: &mut Shape, b: bool) -> Result<()> {
        s.set_closed(b);
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::UpdateSurface`, TopOpeBRepDS_BuildTool.cxx line 1320.
    pub fn update_surface(&self, f: &Shape, su: &HSurface) -> Result<()> {
        let f = topods::face(f)?;
        Ok(BRepBuilder.update_face(&f, Some(su.clone()), &Location::default(), bt::tolerance_face(&f))?)
    }

    /// `TopOpeBRepDS_BuildTool::UpdateSurface`, TopOpeBRepDS_BuildTool.cxx line 1329.
    pub fn update_surface_of_edge(&self, e: &Shape, old_f: &Shape, new_f: &Shape) -> Result<()> {
        let (e, old_f) = (topods::edge(e)?, topods::face(old_f)?);
        let pc = bt::curve_on_surface(&e, &old_f).0;
        let tol = bt::tolerance_face(&old_f);
        Ok(BRepBuilder.update_edge_pcurve_face(&e, pc, &topods::face(new_f)?, tol)?)
    }
}
