// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_FilBuilder.{hxx,cxx}`: fillets.

use std::rc::Rc;
use std::sync::Arc;

use occt_blend::blend_func::SectionShape;
use occt_blend::chfids::{ChFiDSCircSection, ChFiDSFilSpine, HElSpine, HSpine, HStripe, HSurfData};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_geomfill::law::HLawFunction;
use occt_gp::XY;
use occt_math::Vector;
use occt_topo::{Edge, Orientation, Shape, State, Vertex};

use super::{Builder, BuilderKind, FilletShape};
use crate::brep_blend::{HArc, HDomain, Line};
use crate::error::{Error, Result};
use std::ops::{Deref, DerefMut};

/// `ChFi3d_FilBuilder`: fillets.
pub struct FilBuilder(Builder);

impl Deref for FilBuilder {
    type Target = Builder;
    fn deref(&self) -> &Builder {
        &self.0
    }
}

impl DerefMut for FilBuilder {
    fn deref_mut(&mut self) -> &mut Builder {
        &mut self.0
    }
}

fn section_shape(f_shape: FilletShape) -> SectionShape {
    match f_shape {
        FilletShape::Rational => SectionShape::Rational,
        FilletShape::QuasiAngular => SectionShape::QuasiAngular,
        FilletShape::Polynomial => SectionShape::Polynomial,
    }
}

impl FilBuilder {
    /// `ChFi3d_FilBuilder(S, FShape = ChFi3d_Rational, Ta = 1.0e-2)`.
    pub fn new(s: &Shape, f_shape: FilletShape, ta: f64) -> Self {
        FilBuilder(Builder::new(s, ta, BuilderKind::Fil(section_shape(f_shape))))
    }

    /// The base class part of the constructor of `FilletSurf_InternalBuilder`.
    pub(crate) fn new_fillet_surf(s: &Shape, f_shape: FilletShape, ta: f64) -> Self {
        FilBuilder(Builder::new(s, ta, BuilderKind::FilletSurf(section_shape(f_shape))))
    }

    /// `SetFilletShape(FShape)`.
    pub fn set_fillet_shape(&mut self, f_shape: FilletShape) {
        if let BuilderKind::Fil(s) | BuilderKind::FilletSurf(s) = &mut self.0.kind {
            *s = section_shape(f_shape);
        }
    }

    /// `GetFilletShape()`.
    pub fn get_fillet_shape(&self) -> FilletShape {
        match self.0.fil_shape() {
            Ok(SectionShape::QuasiAngular) => FilletShape::QuasiAngular,
            Ok(SectionShape::Polynomial) => FilletShape::Polynomial,
            _ => FilletShape::Rational,
        }
    }
}

impl Builder {
    /// `myShape` of `ChFi3d_FilBuilder`.
    pub(crate) fn fil_shape(&self) -> Result<SectionShape> {
        match self.kind {
            BuilderKind::Fil(s) | BuilderKind::FilletSurf(s) => Ok(s),
            BuilderKind::Ch(_) => Err(Error::Domain("ChFi3d_FilBuilder: a builder of chamfers")),
        }
    }
}

/// `MaxRad`, ChFi3d_FilBuilder.cxx line 77.
pub(crate) fn max_rad(fsp: &ChFiDSFilSpine, e: &Edge) -> Result<f64> {
    Err(Error::NotImplemented("MaxRad"))
}

/// `SimulParams`, ChFi3d_FilBuilder.cxx line 112.
pub(crate) fn simul_params(
    h_guide: &HElSpine,
    fsp: &ChFiDSFilSpine,
    max_step: &mut f64,
    fleche: &mut f64,
) -> Result<()> {
    Err(Error::NotImplemented("SimulParams"))
}

impl FilBuilder {
    /// `ChFi3d_FilBuilder::Add`, ChFi3d_FilBuilder.cxx line 197.
    pub fn add_edge(&mut self, e: &Edge) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::Add"))
    }

    /// `ChFi3d_FilBuilder::Add`, ChFi3d_FilBuilder.cxx line 222.
    pub fn add(&mut self, radius: f64, e: &Edge) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::Add"))
    }

    /// `ChFi3d_FilBuilder::SetRadius`, ChFi3d_FilBuilder.cxx line 234.
    pub fn set_radius_law(&mut self, c: &HLawFunction, ic: i32, iin_c: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SetRadius"))
    }

    /// `ChFi3d_FilBuilder::IsConstant`, ChFi3d_FilBuilder.cxx line 245.
    pub fn is_constant(&mut self, ic: i32) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::IsConstant"))
    }

    /// `ChFi3d_FilBuilder::Radius`, ChFi3d_FilBuilder.cxx line 257.
    pub fn radius(&mut self, ic: i32) -> Result<f64> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::Radius"))
    }

    /// `ChFi3d_FilBuilder::ResetContour`, ChFi3d_FilBuilder.cxx line 269.
    pub fn reset_contour(&mut self, ic: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::ResetContour"))
    }

    /// `ChFi3d_FilBuilder::SetRadius`, ChFi3d_FilBuilder.cxx line 280.
    pub fn set_radius_on_edge(&mut self, radius: f64, ic: i32, e: &Edge) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SetRadius"))
    }

    /// `ChFi3d_FilBuilder::UnSet`, ChFi3d_FilBuilder.cxx line 291.
    pub fn unset_edge(&mut self, ic: i32, e: &Edge) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::UnSet"))
    }

    /// `ChFi3d_FilBuilder::SetRadius`, ChFi3d_FilBuilder.cxx line 302.
    pub fn set_radius_on_vertex(&mut self, radius: f64, ic: i32, v: &Vertex) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SetRadius"))
    }

    /// `ChFi3d_FilBuilder::UnSet`, ChFi3d_FilBuilder.cxx line 313.
    pub fn unset_vertex(&mut self, ic: i32, v: &Vertex) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::UnSet"))
    }

    /// `ChFi3d_FilBuilder::SetRadius`, ChFi3d_FilBuilder.cxx line 324.
    pub fn set_radius(&mut self, uand_r: &XY, ic: i32, iin_c: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SetRadius"))
    }

    /// `ChFi3d_FilBuilder::IsConstant`, ChFi3d_FilBuilder.cxx line 335.
    pub fn is_constant_on_edge(&mut self, ic: i32, e: &Edge) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::IsConstant"))
    }

    /// `ChFi3d_FilBuilder::Radius`, ChFi3d_FilBuilder.cxx line 347.
    pub fn radius_on_edge(&mut self, ic: i32, e: &Edge) -> Result<f64> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::Radius"))
    }

    /// `ChFi3d_FilBuilder::GetBounds`, ChFi3d_FilBuilder.cxx line 359.
    pub fn get_bounds(&mut self, ic: i32, e: &Edge, f: &mut f64, l: &mut f64) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::GetBounds"))
    }

    /// `ChFi3d_FilBuilder::GetLaw`, ChFi3d_FilBuilder.cxx line 376.
    pub fn get_law(&mut self, ic: i32, e: &Edge) -> Result<HLawFunction> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::GetLaw"))
    }

    /// `ChFi3d_FilBuilder::SetLaw`, ChFi3d_FilBuilder.cxx line 388.
    pub fn set_law(&mut self, ic: i32, e: &Edge, l: &HLawFunction) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SetLaw"))
    }

    /// `ChFi3d_FilBuilder::Simulate`, ChFi3d_FilBuilder.cxx line 402.
    pub fn simulate(&mut self, ic: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::Simulate"))
    }

    /// `ChFi3d_FilBuilder::NbSurf`, ChFi3d_FilBuilder.cxx line 439.
    pub fn nb_surf(&self, ic: i32) -> Result<i32> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::NbSurf"))
    }

    /// `ChFi3d_FilBuilder::Sect`, ChFi3d_FilBuilder.cxx line 455.
    pub fn sect(&self, ic: i32, is: i32) -> Result<Option<Rc<Vec<ChFiDSCircSection>>>> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::Sect"))
    }
}

impl Builder {
    /// `ChFi3d_FilBuilder::SimulKPart`, ChFi3d_FilBuilder.cxx line 475.
    pub fn fil_simul_kpart(&self, sd: &HSurfData) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SimulKPart"))
    }

    /// `ChFi3d_FilBuilder::SimulSurf`, ChFi3d_FilBuilder.cxx line 558.
    pub fn fil_simul_surf(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        s1: &BRepAdaptorSurface,
        i1: &HDomain,
        s2: &BRepAdaptorSurface,
        i2: &HDomain,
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
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SimulSurf"))
    }

    /// `ChFi3d_FilBuilder::SimulSurf`, ChFi3d_FilBuilder.cxx line 788.
    pub fn fil_simul_surf_rst1(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        pc1: &HArc,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &HArc,
        decroch1: &mut bool,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        or2: Orientation,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
        soldep: &Vector,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SimulSurf"))
    }

    /// `ChFi3d_FilBuilder::SimulSurf`, ChFi3d_FilBuilder.cxx line 1020.
    pub fn fil_simul_surf_rst2(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        pc2: &HArc,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &HArc,
        decroch2: &mut bool,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
        soldep: &Vector,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SimulSurf"))
    }

    /// `ChFi3d_FilBuilder::SimulSurf`, ChFi3d_FilBuilder.cxx line 1252.
    pub fn fil_simul_surf_rst_rst(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        pc1: &HArc,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &HArc,
        decroch1: &mut bool,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        pc2: &HArc,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &HArc,
        decroch2: &mut bool,
        or2: Orientation,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p1: bool,
        rec_rst1: bool,
        rec_p2: bool,
        rec_rst2: bool,
        soldep: &Vector,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SimulSurf"))
    }

    /// `ChFi3d_FilBuilder::PerformFirstSection`, ChFi3d_FilBuilder.cxx line 1500.
    pub fn fil_perform_first_section(
        &self,
        spine: &HSpine,
        h_guide: &HElSpine,
        choix: i32,
        s1: &mut BRepAdaptorSurface,
        s2: &mut BRepAdaptorSurface,
        i1: &HDomain,
        i2: &HDomain,
        par: f64,
        sol_dep: &mut Vector,
        pos1: &mut State,
        pos2: &mut State,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::PerformFirstSection"))
    }

    /// `ChFi3d_FilBuilder::PerformSurf`, ChFi3d_FilBuilder.cxx line 1538.
    pub fn fil_perform_surf(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        s1: &BRepAdaptorSurface,
        i1: &HDomain,
        s2: &BRepAdaptorSurface,
        i2: &HDomain,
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
        Err(Error::NotImplemented("ChFi3d_FilBuilder::PerformSurf"))
    }

    /// `ChFi3d_FilBuilder::PerformSurf`, ChFi3d_FilBuilder.cxx line 1721.
    pub fn fil_perform_surf_rst1(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        pc1: &HArc,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &HArc,
        decroch1: &mut bool,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        or2: Orientation,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
        soldep: &Vector,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::PerformSurf"))
    }

    /// `ChFi3d_FilBuilder::PerformSurf`, ChFi3d_FilBuilder.cxx line 1894.
    pub fn fil_perform_surf_rst2(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        pc2: &HArc,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &HArc,
        decroch2: &mut bool,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
        soldep: &Vector,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::PerformSurf"))
    }

    /// `ChFi3d_FilBuilder::PerformSurf`, ChFi3d_FilBuilder.cxx line 2068.
    pub fn fil_perform_surf_rst_rst(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        pc1: &HArc,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &HArc,
        decroch1: &mut bool,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        pc2: &HArc,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &HArc,
        decroch2: &mut bool,
        or2: Orientation,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p1: bool,
        rec_rst1: bool,
        rec_p2: bool,
        rec_rst2: bool,
        soldep: &Vector,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::PerformSurf"))
    }

    /// `ChFi3d_FilBuilder::SplitSurf`, ChFi3d_FilBuilder.cxx line 2274.
    pub fn fil_split_surf(&mut self, seq_data: &mut Vec<HSurfData>, line: &Arc<Line>) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SplitSurf"))
    }

    /// `ChFi3d_FilBuilder::ExtentOneCorner`, ChFi3d_FilBuilder.cxx line 2440.
    pub fn fil_extent_one_corner(&mut self, v: &Vertex, s: &HStripe) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::ExtentOneCorner"))
    }

    /// `ChFi3d_FilBuilder::ExtentTwoCorner`, ChFi3d_FilBuilder.cxx line 2473.
    pub fn fil_extent_two_corner(&mut self, v: &Vertex, ls: &[HStripe]) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::ExtentTwoCorner"))
    }

    /// `ChFi3d_FilBuilder::ExtentThreeCorner`, ChFi3d_FilBuilder.cxx line 2546.
    pub fn fil_extent_three_corner(&mut self, v: &Vertex, ls: &[HStripe]) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::ExtentThreeCorner"))
    }

    /// `ChFi3d_FilBuilder::SetRegul`, ChFi3d_FilBuilder.cxx line 2595.
    pub fn fil_set_regul(&mut self) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_FilBuilder::SetRegul"))
    }
}
