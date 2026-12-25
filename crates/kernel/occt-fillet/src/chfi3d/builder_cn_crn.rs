// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_CnCrn.cxx`: more than three stripes at a vertex, by a plate.
//!
//! `ParametrePlate` (line 1084) takes a `GeomPlate_BuildPlateSurface`: it is declared with the port, when
//! `occt-geomplate` is there.

use occt_blend::chfids::{ChFiDSMap, ChFiDSStripeMap, HStripe};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{GeomAdaptorSurface, HCurve, HSurface};
use occt_gp::{Pnt2d, Vec3};
use occt_topo::{Edge, Face, Orientation, Shape, Vertex};
use occt_topopebrep::ds::DataStructure;

use super::Builder;
use crate::error::{Error, Result};

/// `ChFi3d_SurfType`: which index of a surface `SurfIndex` gives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfType {
    Surface,
    Face1,
    Face2,
}

/// `Indices`, ChFi3d_Builder_CnCrn.cxx line 128.
pub(crate) fn indices(n: i32, ic: i32, icplus: &mut i32, icmoins: &mut i32) -> Result<()> {
    Err(Error::NotImplemented("Indices"))
}

/// `Calcul_Param`, ChFi3d_Builder_CnCrn.cxx line 150.
pub(crate) fn calcul_param(stripe: &HStripe, jfposit: i32, indice: i32, isfirst: bool, param: &mut f64) -> Result<()> {
    Err(Error::NotImplemented("Calcul_Param"))
}

/// `Calcul_P2dOnSurf`, ChFi3d_Builder_CnCrn.cxx line 168.
pub(crate) fn calcul_p2d_on_surf(
    stripe: &HStripe,
    jfposit: i32,
    indice: i32,
    param: f64,
    p2: &mut Pnt2d,
) -> Result<()> {
    Err(Error::NotImplemented("Calcul_P2dOnSurf"))
}

/// `Calcul_C2dOnFace`, ChFi3d_Builder_CnCrn.cxx line 187.
pub(crate) fn calcul_c2d_on_face(
    stripe: &HStripe,
    jfposit: i32,
    indice: i32,
    c2d: &mut Option<HCurve2d>,
) -> Result<()> {
    Err(Error::NotImplemented("Calcul_C2dOnFace"))
}

/// `Calcul_Orientation`, ChFi3d_Builder_CnCrn.cxx line 205.
pub(crate) fn calcul_orientation(stripe: &HStripe, jfposit: i32, indice: i32, orient: &mut Orientation) -> Result<()> {
    Err(Error::NotImplemented("Calcul_Orientation"))
}

/// `RemoveSD`, ChFi3d_Builder_CnCrn.cxx line 222.
pub(crate) fn remove_sd(stripe: &mut HStripe, num1: i32, num2: i32) -> Result<()> {
    Err(Error::NotImplemented("RemoveSD"))
}

/// `cherche_edge1`, ChFi3d_Builder_CnCrn.cxx line 245.
pub(crate) fn cherche_edge1(f1: &Face, f2: &Face, edge: &mut Edge) -> Result<()> {
    Err(Error::NotImplemented("cherche_edge1"))
}

/// `CurveHermite`, ChFi3d_Builder_CnCrn.cxx line 283.
pub(crate) fn curve_hermite(
    dstr: &DataStructure,
    c_dicmoins: &HStripe,
    jficmoins: i32,
    icmoins: i32,
    picmoins: f64,
    sensicmoins: i32,
    sharpicmoins: bool,
    eviveicmoins: &Edge,
    c_dicplus: &HStripe,
    jficplus: i32,
    icplus: i32,
    picplus: f64,
    sensicplus: i32,
    sharpicplus: bool,
    eviveicplus: &Edge,
    nbface: i32,
    ecom: &mut Vec<Shape>,
    face: &[Shape],
    proj2d: &mut Vec<HCurve2d>,
    cproj: &mut Vec<HCurve>,
    eproj: &mut Vec<Shape>,
    param: &mut Vec<f64>,
    error: &mut f64,
) -> Result<()> {
    Err(Error::NotImplemented("CurveHermite"))
}

/// `CalculDroite`, ChFi3d_Builder_CnCrn.cxx line 534.
pub(crate) fn calcul_droite(p2d1: &Pnt2d, xdir: f64, ydir: f64, pcurve: &mut Option<HCurve2d>) -> Result<()> {
    Err(Error::NotImplemented("CalculDroite"))
}

/// `CalculBatten`, ChFi3d_Builder_CnCrn.cxx line 550.
pub(crate) fn calcul_batten(
    a_surf: &GeomAdaptorSurface,
    face: &Face,
    xdir: f64,
    ydir: f64,
    p2d1: &Pnt2d,
    p2d2: &Pnt2d,
    contraint1: bool,
    contraint2: bool,
    curv2d1: &mut Option<HCurve2d>,
    curv2d2: &mut Option<HCurve2d>,
    picicplus: f64,
    picplusic: f64,
    inverseic: bool,
    inverseicplus: bool,
    pcurve: &mut Option<HCurve2d>,
) -> Result<()> {
    Err(Error::NotImplemented("CalculBatten"))
}

/// `OrientationIcNonVive`, ChFi3d_Builder_CnCrn.cxx line 685.
pub(crate) fn orientation_ic_non_vive(
    c_dic: &HStripe,
    jfic: i32,
    icicplus: i32,
    sensic: i32,
    orien: &mut Orientation,
) -> Result<()> {
    Err(Error::NotImplemented("OrientationIcNonVive"))
}

/// `OrientationIcplusNonVive`, ChFi3d_Builder_CnCrn.cxx line 723.
pub(crate) fn orientation_icplus_non_vive(
    c_dicplus: &HStripe,
    jficplus: i32,
    icplusic: i32,
    sensicplus: i32,
    orien: &mut Orientation,
) -> Result<()> {
    Err(Error::NotImplemented("OrientationIcplusNonVive"))
}

/// `OrientationAreteViveConsecutive`, ChFi3d_Builder_CnCrn.cxx line 762.
pub(crate) fn orientation_arete_vive_consecutive(
    fviveicicplus: &Shape,
    eviveic: &Shape,
    v1: &Vertex,
    orien: &mut Orientation,
) -> Result<()> {
    Err(Error::NotImplemented("OrientationAreteViveConsecutive"))
}

/// `PerformTwoCornerSameExt`, ChFi3d_Builder_CnCrn.cxx line 813.
pub(crate) fn perform_two_corner_same_ext(
    dstr: &DataStructure,
    stripe1: &HStripe,
    index1: i32,
    sens1: i32,
    stripe2: &HStripe,
    index2: i32,
    sens2: i32,
    trouve: &mut bool,
) -> Result<()> {
    Err(Error::NotImplemented("PerformTwoCornerSameExt"))
}

/// `CpOnEdge`, ChFi3d_Builder_CnCrn.cxx line 958.
pub(crate) fn cp_on_edge(
    stripe: &HStripe,
    num: i32,
    isfirst: bool,
    eadj1: &Edge,
    eadj2: &Edge,
    compoint: &mut bool,
) -> Result<()> {
    Err(Error::NotImplemented("CpOnEdge"))
}

/// `RemoveSurfData`, ChFi3d_Builder_CnCrn.cxx line 991.
pub(crate) fn remove_surf_data(
    my_v_data_map: &ChFiDSStripeMap,
    my_ef_map: &ChFiDSMap,
    edgecouture: &Edge,
    facecouture: &Face,
    v1: &Vertex,
) -> Result<()> {
    Err(Error::NotImplemented("RemoveSurfData"))
}

/// `SummarizeNormal`, ChFi3d_Builder_CnCrn.cxx line 1113.
pub(crate) fn summarize_normal(v1: &Vertex, fcur: &Face, ecur: &Edge, sum_face_normal_at_v1: &mut Vec3) -> Result<()> {
    Err(Error::NotImplemented("SummarizeNormal"))
}

/// `SurfIndex`, ChFi3d_Builder_CnCrn.cxx line 1152.
pub(crate) fn surf_index(
    stripe_array1: &[HStripe],
    stripe_index: i32,
    surf_data_index: i32,
    surf_type: SurfType,
) -> Result<i32> {
    Err(Error::NotImplemented("SurfIndex"))
}

/// `PlateOrientation`, ChFi3d_Builder_CnCrn.cxx line 1180.
pub(crate) fn plate_orientation(
    the_plate_surf: &HSurface,
    the_pc_arr: &[HCurve2d],
    the_ref_dir: &Vec3,
) -> Result<Orientation> {
    Err(Error::NotImplemented("PlateOrientation"))
}

impl Builder {
    /// `ChFi3d_Builder::PerformMoreThreeCorner`, ChFi3d_Builder_CnCrn.cxx line 1237.
    pub fn perform_more_three_corner(&mut self, jndex: i32, nconges: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformMoreThreeCorner"))
    }
}
