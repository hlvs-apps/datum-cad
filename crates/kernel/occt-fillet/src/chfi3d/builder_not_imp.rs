// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The virtual functions of `ChFi3d_Builder`: each calls the version of the class that `kind` names.
//!
//! In the C++ `ChFi3d_Builder_NotImp.cxx` holds the versions of the base class, which throw; a class that does not
//! override one, or overrides it to throw, gives [`Error::Domain`] here.

use occt_blend::chfids::{HElSpine, HSpine, HStripe, HSurfData};
use occt_brepadaptor::{BRepAdaptorCurve2d, BRepAdaptorSurface};
use occt_math::Vector;
use occt_topo::{Orientation, State, Vertex};

use super::{Builder, BuilderKind};
use crate::brep_top_adaptor::TopolTool;
use crate::error::{Error, Result};

impl Builder {
    /// `ChFi3d_Builder::SimulKPart`.
    pub fn simul_kpart(&self, sd: &HSurfData) -> Result<()> {
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_simul_kpart(sd),
            BuilderKind::Ch(_) => self.ch_simul_kpart(sd),
        }
    }

    /// `ChFi3d_Builder::SimulSurf`.
    pub fn simul_surf(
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
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_simul_surf(
                data, h_guide, spine, choix, s1, i1, s2, i2, tol_guide, first, last, inside, appro, forward, rec_on_s1,
                rec_on_s2, soldep, intf, intl,
            ),
            BuilderKind::Ch(_) => self.ch_simul_surf(
                data, h_guide, spine, choix, s1, i1, s2, i2, tol_guide, first, last, inside, appro, forward, rec_on_s1,
                rec_on_s2, soldep, intf, intl,
            ),
        }
    }

    /// `ChFi3d_Builder::SimulSurf`.
    pub fn simul_surf_rst1(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &mut TopolTool,
        pc1: &BRepAdaptorCurve2d,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &BRepAdaptorCurve2d,
        decroch1: &mut bool,
        hs2: &BRepAdaptorSurface,
        i2: &mut TopolTool,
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
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_simul_surf_rst1(
                data, h_guide, spine, choix, hs1, i1, pc1, h_sref1, p_cref1, decroch1, hs2, i2, or2, fleche, tol_guide,
                first, last, inside, appro, forward, rec_p, rec_s, rec_rst, soldep,
            ),
            BuilderKind::Ch(_) => Err(Error::Domain("SimulSurf Not Implemented")),
        }
    }

    /// `ChFi3d_Builder::SimulSurf`.
    pub fn simul_surf_rst2(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &mut TopolTool,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &mut TopolTool,
        pc2: &BRepAdaptorCurve2d,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &BRepAdaptorCurve2d,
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
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_simul_surf_rst2(
                data, h_guide, spine, choix, hs1, i1, or1, hs2, i2, pc2, h_sref2, p_cref2, decroch2, fleche, tol_guide,
                first, last, inside, appro, forward, rec_p, rec_s, rec_rst, soldep,
            ),
            BuilderKind::Ch(_) => Err(Error::Domain("SimulSurf Not Implemented")),
        }
    }

    /// `ChFi3d_Builder::SimulSurf`.
    pub fn simul_surf_rst_rst(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &mut TopolTool,
        pc1: &BRepAdaptorCurve2d,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &BRepAdaptorCurve2d,
        decroch1: &mut bool,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &mut TopolTool,
        pc2: &BRepAdaptorCurve2d,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &BRepAdaptorCurve2d,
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
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_simul_surf_rst_rst(
                data, h_guide, spine, choix, hs1, i1, pc1, h_sref1, p_cref1, decroch1, or1, hs2, i2, pc2, h_sref2,
                p_cref2, decroch2, or2, fleche, tol_guide, first, last, inside, appro, forward, rec_p1, rec_rst1,
                rec_p2, rec_rst2, soldep,
            ),
            BuilderKind::Ch(_) => Err(Error::Domain("SimulSurf Not Implemented")),
        }
    }

    /// `ChFi3d_Builder::PerformFirstSection`.
    pub fn perform_first_section(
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
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => {
                self.fil_perform_first_section(spine, h_guide, choix, s1, s2, i1, i2, par, sol_dep, pos1, pos2)
            }
            BuilderKind::Ch(_) => {
                self.ch_perform_first_section(spine, h_guide, choix, s1, s2, i1, i2, par, sol_dep, pos1, pos2)
            }
        }
    }

    /// `ChFi3d_Builder::PerformSurf`.
    pub fn perform_surf(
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
        match self.kind {
            BuilderKind::Fil(_) => self.fil_perform_surf(
                seq_data, h_guide, spine, choix, s1, i1, s2, i2, max_step, fleche, tol_guide, first, last, inside,
                appro, forward, rec_on_s1, rec_on_s2, soldep, intf, intl,
            ),
            BuilderKind::FilletSurf(_) => self.fillet_surf_perform_surf(
                seq_data, h_guide, spine, choix, s1, i1, s2, i2, max_step, fleche, tol_guide, first, last, inside,
                appro, forward, rec_on_s1, rec_on_s2, soldep, intf, intl,
            ),
            BuilderKind::Ch(_) => self.ch_perform_surf(
                seq_data, h_guide, spine, choix, s1, i1, s2, i2, max_step, fleche, tol_guide, first, last, inside,
                appro, forward, rec_on_s1, rec_on_s2, soldep, intf, intl,
            ),
        }
    }

    /// `ChFi3d_Builder::PerformSurf`.
    pub fn perform_surf_rst1(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &mut TopolTool,
        pc1: &BRepAdaptorCurve2d,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &BRepAdaptorCurve2d,
        decroch1: &mut bool,
        hs2: &BRepAdaptorSurface,
        i2: &mut TopolTool,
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
        match self.kind {
            BuilderKind::Fil(_) => self.fil_perform_surf_rst1(
                seq_data, h_guide, spine, choix, hs1, i1, pc1, h_sref1, p_cref1, decroch1, hs2, i2, or2, max_step,
                fleche, tol_guide, first, last, inside, appro, forward, rec_p, rec_s, rec_rst, soldep,
            ),
            BuilderKind::FilletSurf(_) | BuilderKind::Ch(_) => Err(Error::Domain("PerformSurf Not Implemented")),
        }
    }

    /// `ChFi3d_Builder::PerformSurf`.
    pub fn perform_surf_rst2(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &mut TopolTool,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &mut TopolTool,
        pc2: &BRepAdaptorCurve2d,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &BRepAdaptorCurve2d,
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
        match self.kind {
            BuilderKind::Fil(_) => self.fil_perform_surf_rst2(
                seq_data, h_guide, spine, choix, hs1, i1, or1, hs2, i2, pc2, h_sref2, p_cref2, decroch2, max_step,
                fleche, tol_guide, first, last, inside, appro, forward, rec_p, rec_s, rec_rst, soldep,
            ),
            BuilderKind::FilletSurf(_) | BuilderKind::Ch(_) => Err(Error::Domain("PerformSurf Not Implemented")),
        }
    }

    /// `ChFi3d_Builder::PerformSurf`.
    pub fn perform_surf_rst_rst(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &mut TopolTool,
        pc1: &BRepAdaptorCurve2d,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &BRepAdaptorCurve2d,
        decroch1: &mut bool,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &mut TopolTool,
        pc2: &BRepAdaptorCurve2d,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &BRepAdaptorCurve2d,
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
        match self.kind {
            BuilderKind::Fil(_) => self.fil_perform_surf_rst_rst(
                seq_data, h_guide, spine, choix, hs1, i1, pc1, h_sref1, p_cref1, decroch1, or1, hs2, i2, pc2, h_sref2,
                p_cref2, decroch2, or2, max_step, fleche, tol_guide, first, last, inside, appro, forward, rec_p1,
                rec_rst1, rec_p2, rec_rst2, soldep,
            ),
            BuilderKind::FilletSurf(_) | BuilderKind::Ch(_) => Err(Error::Domain("PerformSurf Not Implemented")),
        }
    }

    /// `ChFi3d_Builder::PerformTwoCorner`.
    pub fn perform_two_corner(&mut self, index: i32) -> Result<()> {
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_perform_two_corner(index),
            BuilderKind::Ch(_) => self.ch_perform_two_corner(index),
        }
    }

    /// `ChFi3d_Builder::PerformThreeCorner`.
    pub fn perform_three_corner(&mut self, jndex: i32) -> Result<()> {
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_perform_three_corner(jndex),
            BuilderKind::Ch(_) => self.ch_perform_three_corner(jndex),
        }
    }

    /// `ChFi3d_Builder::ExtentOneCorner`.
    pub fn extent_one_corner(&mut self, v: &Vertex, s: &HStripe) -> Result<()> {
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_extent_one_corner(v, s),
            BuilderKind::Ch(_) => self.ch_extent_one_corner(v, s),
        }
    }

    /// `ChFi3d_Builder::ExtentTwoCorner`.
    pub fn extent_two_corner(&mut self, v: &Vertex, ls: &[HStripe]) -> Result<()> {
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_extent_two_corner(v, ls),
            BuilderKind::Ch(_) => self.ch_extent_two_corner(v, ls),
        }
    }

    /// `ChFi3d_Builder::ExtentThreeCorner`.
    pub fn extent_three_corner(&mut self, v: &Vertex, ls: &[HStripe]) -> Result<()> {
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_extent_three_corner(v, ls),
            BuilderKind::Ch(_) => self.ch_extent_three_corner(v, ls),
        }
    }

    /// `ChFi3d_Builder::SetRegul`.
    pub fn set_regul(&mut self) -> Result<()> {
        match self.kind {
            BuilderKind::Fil(_) | BuilderKind::FilletSurf(_) => self.fil_set_regul(),
            BuilderKind::Ch(_) => self.ch_set_regul(),
        }
    }
}
