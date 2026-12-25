// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_GeomTool.{hxx,cxx}`.

use occt_gp::precision;

use super::OutCurveType;

/// Which curves of an intersection line are computed, how, and to what tolerance.
#[derive(Clone, Copy, Debug)]
pub struct GeomTool {
    type_c3d: OutCurveType,
    comp_c3d: bool,
    comp_pc1: bool,
    comp_pc2: bool,
    tol3d: f64,
    tol2d: f64,
    nb_pnt_max: i32,
}

impl Default for GeomTool {
    /// `TopOpeBRepTool_GeomTool()`: `BSPLINE1`, and all three curves.
    fn default() -> Self {
        Self::new(OutCurveType::BSpline1, true, true, true)
    }
}

impl GeomTool {
    /// `TopOpeBRepTool_GeomTool(TypeC3D = BSPLINE1, CompC3D = true, CompPC1 = true, CompPC2 = true)`.
    pub fn new(type_c3d: OutCurveType, comp_c3d: bool, comp_pc1: bool, comp_pc2: bool) -> Self {
        Self {
            type_c3d,
            comp_c3d,
            comp_pc1,
            comp_pc2,
            tol3d: precision::approximation(),
            tol2d: precision::p_approximation(),
            nb_pnt_max: 30,
        }
    }

    /// `Define(TypeC3D, CompC3D, CompPC1, CompPC2)`.
    pub fn define(&mut self, type_c3d: OutCurveType, comp_c3d: bool, comp_pc1: bool, comp_pc2: bool) {
        self.type_c3d = type_c3d;
        self.comp_c3d = comp_c3d;
        self.comp_pc1 = comp_pc1;
        self.comp_pc2 = comp_pc2;
    }

    /// `Define(TypeC3D)`.
    pub fn define_type(&mut self, type_c3d: OutCurveType) {
        self.type_c3d = type_c3d;
    }

    pub fn define_curves(&mut self, comp_c3d: bool) {
        self.comp_c3d = comp_c3d;
    }

    pub fn define_pcurves1(&mut self, comp_pc1: bool) {
        self.comp_pc1 = comp_pc1;
    }

    pub fn define_pcurves2(&mut self, comp_pc2: bool) {
        self.comp_pc2 = comp_pc2;
    }

    /// `GetTolerances(tol3d, tol2d)`.
    pub fn get_tolerances(&self) -> (f64, f64) {
        (self.tol3d, self.tol2d)
    }

    pub fn set_tolerances(&mut self, tol3d: f64, tol2d: f64) {
        self.tol3d = tol3d;
        self.tol2d = tol2d;
    }

    pub fn nb_pnt_max(&self) -> i32 {
        self.nb_pnt_max
    }

    pub fn set_nb_pnt_max(&mut self, n: i32) {
        self.nb_pnt_max = n;
    }

    pub fn type_c3d(&self) -> OutCurveType {
        self.type_c3d
    }

    pub fn comp_c3d(&self) -> bool {
        self.comp_c3d
    }

    pub fn comp_pc1(&self) -> bool {
        self.comp_pc1
    }

    pub fn comp_pc2(&self) -> bool {
        self.comp_pc2
    }
}
