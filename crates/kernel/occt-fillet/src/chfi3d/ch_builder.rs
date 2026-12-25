// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_ChBuilder.{hxx,cxx}`: chamfers

use std::rc::Rc;

use occt_blend::chfids::{ChFiDSCircSection, ChFiDSMap, ChamfMethod, ChamfMode, HElSpine, HSpine, HStripe, HSurfData};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_math::Vector;
use occt_topo::{Edge, Face, Shape, State, Vertex};

use super::{Builder, BuilderKind};
use crate::brep_top_adaptor::TopolTool;
use crate::error::{Error, Result};
use std::ops::{Deref, DerefMut};

/// `ChFi3d_ChBuilder`: chamfers.
pub struct ChBuilder(Builder);

impl Deref for ChBuilder {
    type Target = Builder;
    fn deref(&self) -> &Builder {
        &self.0
    }
}

impl DerefMut for ChBuilder {
    fn deref_mut(&mut self) -> &mut Builder {
        &mut self.0
    }
}

impl ChBuilder {
    /// `ChFi3d_ChBuilder(S, Ta = 1.0e-2)`.
    pub fn new(s: &Shape, ta: f64) -> Self {
        ChBuilder(Builder::new(s, ta, BuilderKind::Ch(ChamfMode::ClassicChamfer)))
    }

    /// `SetMode(theMode)`.
    pub fn set_mode(&mut self, mode: ChamfMode) {
        self.0.kind = BuilderKind::Ch(mode);
    }

    /// `Mode()`.
    pub fn mode(&self) -> Result<ChamfMode> {
        self.0.ch_mode()
    }
}

impl Builder {
    /// `myMode` of `ChFi3d_ChBuilder`.
    pub(crate) fn ch_mode(&self) -> Result<ChamfMode> {
        match self.kind {
            BuilderKind::Ch(mode) => Ok(mode),
            _ => Err(Error::Domain("ChFi3d_ChBuilder: a builder of fillets")),
        }
    }
}

/// `SearchCommonFaces`, ChFi3d_ChBuilder.cxx line 67.
pub fn search_common_faces(ef_map: &ChFiDSMap, e: &Edge, f1: &mut Face, f2: &mut Face) -> Result<()> {
    Err(Error::NotImplemented("SearchCommonFaces"))
}

/// `ExtentSpineOnCommonFace`, ChFi3d_ChBuilder.cxx line 105.
pub fn extent_spine_on_common_face(
    spine1: &mut HSpine,
    spine2: &mut HSpine,
    v: &Vertex,
    dis1: f64,
    dis2: f64,
    isfirst1: bool,
    isfirst2: bool,
) -> Result<()> {
    Err(Error::NotImplemented("ExtentSpineOnCommonFace"))
}

impl ChBuilder {
    /// `ChFi3d_ChBuilder::Add`, ChFi3d_ChBuilder.cxx line 201.
    pub fn add_edge(&mut self, e: &Edge) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::Add"))
    }

    /// `ChFi3d_ChBuilder::Add`, ChFi3d_ChBuilder.cxx line 232.
    pub fn add(&mut self, dis: f64, e: &Edge) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::Add"))
    }

    /// `ChFi3d_ChBuilder::SetDist`, ChFi3d_ChBuilder.cxx line 268.
    pub fn set_dist(&mut self, dis: f64, ic: i32, f: &Face) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::SetDist"))
    }

    /// `ChFi3d_ChBuilder::GetDist`, ChFi3d_ChBuilder.cxx line 312.
    pub fn get_dist(&self, ic: i32, dis: &mut f64) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::GetDist"))
    }

    /// `ChFi3d_ChBuilder::Add`, ChFi3d_ChBuilder.cxx line 326.
    pub fn add_dists(&mut self, dis1: f64, dis2: f64, e: &Edge, f: &Face) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::Add"))
    }

    /// `ChFi3d_ChBuilder::SetDists`, ChFi3d_ChBuilder.cxx line 368.
    pub fn set_dists(&mut self, dis1: f64, dis2: f64, ic: i32, f: &Face) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::SetDists"))
    }

    /// `ChFi3d_ChBuilder::Dists`, ChFi3d_ChBuilder.cxx line 428.
    pub fn dists(&self, ic: i32, dis1: &mut f64, dis2: &mut f64) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::Dists"))
    }

    /// `ChFi3d_ChBuilder::AddDA`, ChFi3d_ChBuilder.cxx line 445.
    pub fn add_da(&mut self, dis1: f64, angle: f64, e: &Edge, f: &Face) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::AddDA"))
    }

    /// `ChFi3d_ChBuilder::SetDistAngle`, ChFi3d_ChBuilder.cxx line 480.
    pub fn set_dist_angle(&mut self, dis: f64, angle: f64, ic: i32, f: &Face) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::SetDistAngle"))
    }

    /// `ChFi3d_ChBuilder::GetDistAngle`, ChFi3d_ChBuilder.cxx line 530.
    pub fn get_dist_angle(&self, ic: i32, dis: &mut f64, angle: &mut f64) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::GetDistAngle"))
    }

    /// `ChFi3d_ChBuilder::IsChamfer`, ChFi3d_ChBuilder.cxx line 546.
    pub fn is_chamfer(&self, ic: i32) -> Result<ChamfMethod> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::IsChamfer"))
    }

    /// `ChFi3d_ChBuilder::ResetContour`, ChFi3d_ChBuilder.cxx line 564.
    pub fn reset_contour(&mut self, ic: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::ResetContour"))
    }

    /// `ChFi3d_ChBuilder::Simulate`, ChFi3d_ChBuilder.cxx line 576.
    pub fn simulate(&mut self, ic: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::Simulate"))
    }

    /// `ChFi3d_ChBuilder::NbSurf`, ChFi3d_ChBuilder.cxx line 614.
    pub fn nb_surf(&self, ic: i32) -> Result<i32> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::NbSurf"))
    }

    /// `ChFi3d_ChBuilder::Sect`, ChFi3d_ChBuilder.cxx line 631.
    pub fn sect(&self, ic: i32, is: i32) -> Result<Option<Rc<Vec<ChFiDSCircSection>>>> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::Sect"))
    }
}

impl Builder {
    /// `ChFi3d_ChBuilder::SimulKPart`, ChFi3d_ChBuilder.cxx line 655.
    pub fn ch_simul_kpart(&self, sd: &HSurfData) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::SimulKPart"))
    }

    /// `ChFi3d_ChBuilder::SimulSurf`, ChFi3d_ChBuilder.cxx line 717.
    pub fn ch_simul_surf(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        s1: &BRepAdaptorSurface,
        i1: &mut TopolTool,
        s2: &BRepAdaptorSurface,
        i2: &mut TopolTool,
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
        Err(Error::NotImplemented("ChFi3d_ChBuilder::SimulSurf"))
    }

    /// `ChFi3d_ChBuilder::PerformFirstSection`, ChFi3d_ChBuilder.cxx line 1319.
    pub fn ch_perform_first_section(
        &self,
        spine: &HSpine,
        h_guide: &HElSpine,
        choix: i32,
        s1: &mut BRepAdaptorSurface,
        s2: &mut BRepAdaptorSurface,
        i1: &mut TopolTool,
        i2: &mut TopolTool,
        par: f64,
        sol_dep: &mut Vector,
        pos1: &mut State,
        pos2: &mut State,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::PerformFirstSection"))
    }

    /// `ChFi3d_ChBuilder::PerformSurf`, ChFi3d_ChBuilder.cxx line 1618.
    pub fn ch_perform_surf(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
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
        Err(Error::NotImplemented("ChFi3d_ChBuilder::PerformSurf"))
    }

    /// `ChFi3d_ChBuilder::ExtentOneCorner`, ChFi3d_ChBuilder.cxx line 1953.
    pub fn ch_extent_one_corner(&mut self, v: &Vertex, s: &HStripe) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::ExtentOneCorner"))
    }

    /// `ChFi3d_ChBuilder::ExtentTwoCorner`, ChFi3d_ChBuilder.cxx line 1982.
    pub fn ch_extent_two_corner(&mut self, v: &Vertex, ls: &[HStripe]) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::ExtentTwoCorner"))
    }

    /// `ChFi3d_ChBuilder::ExtentThreeCorner`, ChFi3d_ChBuilder.cxx line 2111.
    pub fn ch_extent_three_corner(&mut self, v: &Vertex, ls: &[HStripe]) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::ExtentThreeCorner"))
    }

    /// `ChFi3d_ChBuilder::SetRegul`, ChFi3d_ChBuilder.cxx line 2218.
    pub fn ch_set_regul(&mut self) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::SetRegul"))
    }

    /// `ChFi3d_ChBuilder::ConexFaces`, ChFi3d_ChBuilder.cxx line 2283.
    pub fn ch_conex_faces(&self, spine: &HSpine, i_edge: i32, f1: &mut Face, f2: &mut Face) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_ChBuilder::ConexFaces"))
    }
}
