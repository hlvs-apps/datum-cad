// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_2.cxx`: `PerformSetOfSurf` and what it calls: the walk along the guideline.
//!
//! `Projection` (line 325) has the `Extrema_ExtPC` of its curve as an argument in the C++; here it makes one

use std::rc::Rc;

use occt_blend::chfids::{ChFiDSCommonPoint, ChFiDSMap, HElSpine, HSpine, HStripe, HSurfData};
use occt_bnd::BndBox;
use occt_brepadaptor::{BRepAdaptorCurve2d, BRepAdaptorSurface, CurveAdaptor};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{GeomAdaptorSurface, HCurve};
use occt_gp::{Pnt, Pnt2d, Vec3};
use occt_math::Vector;
use occt_topo::{Edge, Face, Orientation, Shape, Vertex};
use occt_topopebrep::ds::{DataStructure, HDataStructure};

use super::Builder;
use crate::brep_top_adaptor::TopolTool;
use crate::error::{Error, Result};

/// `getCurveOnSurface`, ChFi3d_Builder_2.cxx line 79.
pub(crate) fn get_curve_on_surface(the_edge: &Edge, the_face: &Face) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("getCurveOnSurface"))
}

/// `ChFi3d_CoupeParPlan`, ChFi3d_Builder_2.cxx line 104.
pub(crate) fn coupe_par_plan(
    compoint1: &ChFiDSCommonPoint,
    compoint2: &ChFiDSCommonPoint,
    h_conge: &mut GeomAdaptorSurface,
    uv1: &Pnt2d,
    uv2: &Pnt2d,
    tol3d: f64,
    tol2d: f64,
    c3d: &mut Option<HCurve>,
    pcurve: &mut Option<HCurve2d>,
    tolreached: &mut f64,
    pardeb: &mut f64,
    parfin: &mut f64,
    plane: &mut bool,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_CoupeParPlan"))
}

/// `isTangentToArc`, ChFi3d_Builder_2.cxx line 197.
pub(crate) fn is_tangent_to_arc(a_common_point: &ChFiDSCommonPoint, an_angular_tolerance: f64) -> Result<bool> {
    Err(Error::NotImplemented("isTangentToArc"))
}

/// `BonVoisin`, ChFi3d_Builder_2.cxx line 218.
pub(crate) fn bon_voisin(
    point: &Pnt,
    hs: &mut BRepAdaptorSurface,
    f: &mut Face,
    plane: &mut GeomAdaptorSurface,
    cured: &Edge,
    x_dep: &mut f64,
    y_dep: &mut f64,
    ef_map: &ChFiDSMap,
    tol3d: f64,
) -> Result<bool> {
    Err(Error::NotImplemented("BonVoisin"))
}

/// `Projection`, ChFi3d_Builder_2.cxx line 325.
pub(crate) fn projection(p: &Pnt, c: &CurveAdaptor, w: &mut f64, tol: f64) -> Result<bool> {
    Err(Error::NotImplemented("Projection"))
}

/// `TgtKP`, ChFi3d_Builder_2.cxx line 378.
pub(crate) fn tgt_kp(
    cd: &HSurfData,
    spine: &HSpine,
    iedge: i32,
    isfirst: bool,
    ped: &mut Pnt,
    ded: &mut Vec3,
) -> Result<()> {
    Err(Error::NotImplemented("TgtKP"))
}

/// `IsInput`, ChFi3d_Builder_2.cxx line 404.
pub(crate) fn is_input(vec: &Vec3, ve: &Vertex, fa: &Face) -> Result<bool> {
    Err(Error::NotImplemented("IsInput"))
}

/// `IsG1`, ChFi3d_Builder_2.cxx line 480.
pub(crate) fn is_g1(the_map: &ChFiDSMap, e: &Edge, f_ref: &Face, f_voi: &mut Face) -> Result<bool> {
    Err(Error::NotImplemented("IsG1"))
}

/// `SearchFaceOnV`, ChFi3d_Builder_2.cxx line 537.
pub(crate) fn search_face_on_v(
    pc: &ChFiDSCommonPoint,
    f_ref: &Face,
    ve_map: &ChFiDSMap,
    ef_map: &ChFiDSMap,
    f1: &mut Face,
    f2: &mut Face,
) -> Result<i32> {
    Err(Error::NotImplemented("SearchFaceOnV"))
}

/// `ChangeTransition`, ChFi3d_Builder_2.cxx line 603.
pub(crate) fn change_transition(
    precedant: &ChFiDSCommonPoint,
    courant: &mut ChFiDSCommonPoint,
    face_index: i32,
    ds: &Rc<HDataStructure>,
) -> Result<()> {
    Err(Error::NotImplemented("ChangeTransition"))
}

/// `ChFi3d_BuildPlane`, ChFi3d_Builder_2.cxx line 1118.
pub(crate) fn build_plane(
    dstr: &DataStructure,
    hs: &mut BRepAdaptorSurface,
    pons: &mut Pnt2d,
    sd: &HSurfData,
    isfirst: bool,
    ons: i32,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_BuildPlane"))
}

/// `ChFi3d_SingularExtremity`, ChFi3d_Builder_2.cxx line 1707.
pub(crate) fn singular_extremity(
    stripe: &mut HStripe,
    dstr: &DataStructure,
    vtx: &Vertex,
    tol3d: f64,
    tol2d: f64,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_SingularExtremity"))
}

/// `IsFree`, ChFi3d_Builder_2.cxx line 1816.
pub(crate) fn is_free(e: &Shape, ef_map: &ChFiDSMap) -> Result<bool> {
    Err(Error::NotImplemented("IsFree"))
}

/// `ChFi3d_MakeExtremities`, ChFi3d_Builder_2.cxx line 1838.
pub(crate) fn make_extremities(
    stripe: &mut HStripe,
    dstr: &DataStructure,
    ef_map: &ChFiDSMap,
    tol3d: f64,
    tol2d: f64,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_MakeExtremities"))
}

/// `ChFi3d_Purge`, ChFi3d_Builder_2.cxx line 2119.
pub(crate) fn purge(
    stripe: &mut HStripe,
    sd: &mut HSurfData,
    v_ref: &ChFiDSCommonPoint,
    isfirst: bool,
    ons: i32,
    intf: &mut i32,
    intl: &mut i32,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_Purge"))
}

/// `InsertAfter`, ChFi3d_Builder_2.cxx line 2180.
pub(crate) fn insert_after(stripe: &mut HStripe, ref_: &mut HSurfData, item: &mut HSurfData) -> Result<()> {
    Err(Error::NotImplemented("InsertAfter"))
}

/// `RemoveSD`, ChFi3d_Builder_2.cxx line 2208.
pub(crate) fn remove_sd(stripe: &mut HStripe, prev: &mut HSurfData, next: &mut HSurfData) -> Result<()> {
    Err(Error::NotImplemented("RemoveSD"))
}

/// `InsertBefore`, ChFi3d_Builder_2.cxx line 2251.
pub(crate) fn insert_before(stripe: &mut HStripe, ref_: &mut HSurfData, item: &mut HSurfData) -> Result<()> {
    Err(Error::NotImplemented("InsertBefore"))
}

/// `ChFi3d_BoxDiag`, ChFi3d_Builder_2.cxx line 3354.
pub(crate) fn box_diag(box_: &BndBox) -> Result<f64> {
    Err(Error::NotImplemented("ChFi3d_BoxDiag"))
}

impl Builder {
    /// `ChFi3d_Builder::CallPerformSurf`, ChFi3d_Builder_2.cxx line 640.
    pub fn call_perform_surf(
        &mut self,
        stripe: &mut HStripe,
        simul: bool,
        seq_sd: &mut Vec<HSurfData>,
        sd: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        hs1: &BRepAdaptorSurface,
        hs3: Option<&BRepAdaptorSurface>,
        pp1: &Pnt2d,
        pp3: &Pnt2d,
        it1: &mut TopolTool,
        hs2: &BRepAdaptorSurface,
        hs4: Option<&BRepAdaptorSurface>,
        pp2: &Pnt2d,
        pp4: &Pnt2d,
        it2: &mut TopolTool,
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
        soldep: &mut Vector,
        intf: &mut i32,
        intl: &mut i32,
        surf1: &mut BRepAdaptorSurface,
        surf2: &mut BRepAdaptorSurface,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::CallPerformSurf"))
    }

    /// `ChFi3d_Builder::StripeOrientations`, ChFi3d_Builder_2.cxx line 831.
    pub fn stripe_orientations(
        &self,
        spine: &HSpine,
        or1: &mut Orientation,
        or2: &mut Orientation,
        choix_conge: &mut i32,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::StripeOrientations"))
    }

    /// `ChFi3d_Builder::ConexFaces`, ChFi3d_Builder_2.cxx line 864.
    pub fn conex_faces(
        &self,
        spine: &HSpine,
        i_edge: i32,
        hs1: &mut BRepAdaptorSurface,
        hs2: &mut BRepAdaptorSurface,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::ConexFaces"))
    }

    /// `ChFi3d_Builder::StartSol`, ChFi3d_Builder_2.cxx line 905.
    pub fn start_sol(
        &self,
        stripe: &HStripe,
        h_guide: &HElSpine,
        hs1: &mut BRepAdaptorSurface,
        hs2: &mut BRepAdaptorSurface,
        i1: &mut TopolTool,
        i2: &mut TopolTool,
        p1: &mut Pnt2d,
        p2: &mut Pnt2d,
        first: &mut f64,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::StartSol"))
    }

    /// `ChFi3d_Builder::StartSol`, ChFi3d_Builder_2.cxx line 1167.
    pub fn start_sol_beside(
        &self,
        spine: &HSpine,
        hs: &mut BRepAdaptorSurface,
        pons: &mut Pnt2d,
        hc: &mut Option<BRepAdaptorCurve2d>,
        w: &mut f64,
        sd: &HSurfData,
        isfirst: bool,
        ons: i32,
        h_sref: &mut BRepAdaptorSurface,
        h_cref: &mut BRepAdaptorCurve2d,
        rec_p: &mut bool,
        rec_s: &mut bool,
        rec_rst: &mut bool,
        c1obstacle: &mut bool,
        hs_bis: &mut Option<BRepAdaptorSurface>,
        p_bis: &mut Pnt2d,
        decroch: bool,
        vref: &Vertex,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::StartSol"))
    }

    /// `ChFi3d_Builder::SearchFace`, ChFi3d_Builder_2.cxx line 1595.
    pub fn search_face(&self, spine: &HSpine, pc: &ChFiDSCommonPoint, f_ref: &Face, f_voi: &mut Face) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::SearchFace"))
    }

    /// `ChFi3d_Builder::PerformSetOfSurfOnElSpine`, ChFi3d_Builder_2.cxx line 2279.
    /// C++ defaults: `simul = false`.
    pub fn perform_set_of_surf_on_el_spine(
        &mut self,
        h_guide: &HElSpine,
        stripe: &mut HStripe,
        it1: &mut TopolTool,
        it2: &mut TopolTool,
        simul: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformSetOfSurfOnElSpine"))
    }

    /// `ChFi3d_Builder::PerformSetOfKPart`, ChFi3d_Builder_2.cxx line 3076.
    /// C++ defaults: `simul = false`.
    pub fn perform_set_of_kpart(&mut self, stripe: &mut HStripe, simul: bool) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformSetOfKPart"))
    }

    /// `ChFi3d_Builder::PerformSetOfKGen`, ChFi3d_Builder_2.cxx line 3370.
    /// C++ defaults: `simul = false`.
    pub fn perform_set_of_kgen(&mut self, stripe: &mut HStripe, simul: bool) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformSetOfKGen"))
    }

    /// `ChFi3d_Builder::PerformSetOfSurf`, ChFi3d_Builder_2.cxx line 3954.
    /// C++ defaults: `simul = false`.
    pub fn perform_set_of_surf(&mut self, stripe: &mut HStripe, simul: bool) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformSetOfSurf"))
    }
}
