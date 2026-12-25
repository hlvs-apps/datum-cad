// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_0.{hxx,cxx}`: the functions that all builders use.
//!
//! `ChFi3d_BoundFac` and `ChFi3d_BoundSrf` are one template in the C++ (`ChFi3d_BoundSrfImpl`, line 159, with
//! `ChFi3d_BaseSurface` and `ChFi3d_ApplyBounds`): that part is up to the port.
//!
//! The header also declares `ChFi3d_EnlargeFace`, which has no body in OCCT.

use occt_blend::chfids::{
    ChFiDSCommonPoint, ChFiDSFaceInterference, ChFiDSMap, ChFiDSRegul, HElSpine, HSpine, HStripe, HSurfData,
    State as ChFiDSState,
};
use occt_bnd::BndBox;
use occt_brepadaptor::{BRepAdaptorSurface, CurveAdaptor, SurfaceAdaptor};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{BSplineCurve, GeomAdaptorSurface, HCurve, HSurface, Shape as GeomAbsShape};
use occt_gp::{Dir2d, Pnt, Pnt2d, Vec2d, Vec3};
use occt_intss::intsurf::TypeTrans;
use occt_topo::{Edge, Face, Orientation, Shape, Vertex};
use occt_topopebrep::ds::{DataStructure, HInterference};

use crate::brep_blend::Extremity;
use crate::error::{Error, Result};
use crate::geom_fill::HBoundary;

/// `ChFi3d_InPeriod`, ChFi3d_Builder_0.cxx line 95.
pub fn in_period(u: f64, u_first: f64, u_last: f64, eps: f64) -> Result<f64> {
    Err(Error::NotImplemented("ChFi3d_InPeriod"))
}

/// `ChFi3d_Boite`, ChFi3d_Builder_0.cxx line 244.
pub fn boite(p1: &Pnt2d, p2: &Pnt2d, mu: &mut f64, mu_2: &mut f64, mv: &mut f64, mv_2: &mut f64) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_Boite"))
}

/// `ChFi3d_Boite`, ChFi3d_Builder_0.cxx line 261.
pub fn boite_of_four(
    p1: &Pnt2d,
    p2: &Pnt2d,
    p3: &Pnt2d,
    p4: &Pnt2d,
    du: &mut f64,
    dv: &mut f64,
    mu: &mut f64,
    mu_2: &mut f64,
    mv: &mut f64,
    mv_2: &mut f64,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_Boite"))
}

/// `Geometry`, ChFi3d_Builder_0.cxx line 291.
pub(crate) fn geometry(dstr: &DataStructure, ind: i32) -> Result<Option<SurfaceAdaptor>> {
    Err(Error::NotImplemented("Geometry"))
}

/// `ChFi3d_SetPointTolerance`, ChFi3d_Builder_0.cxx line 321.
pub fn set_point_tolerance(dstr: &DataStructure, box_: &BndBox, ip: i32) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_SetPointTolerance"))
}

/// `ChFi3d_EnlargeBox`, ChFi3d_Builder_0.cxx line 337.
pub fn enlarge_box_by_curve(c: &HCurve, wd: f64, wf: f64, box1: &mut BndBox, box2: &mut BndBox) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_EnlargeBox"))
}

/// `ChFi3d_EnlargeBox`, ChFi3d_Builder_0.cxx line 349.
pub fn enlarge_box_by_pcurve(
    s: &SurfaceAdaptor,
    pc: &HCurve2d,
    wd: f64,
    wf: f64,
    box1: &mut BndBox,
    box2: &mut BndBox,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_EnlargeBox"))
}

/// `ChFi3d_EnlargeBox`, ChFi3d_Builder_0.cxx line 365.
pub fn enlarge_box_by_edge(e: &Edge, lf: &[Shape], w: f64, box_: &mut BndBox) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_EnlargeBox"))
}

/// `ChFi3d_EnlargeBox`, ChFi3d_Builder_0.cxx line 387. The stripe may be null.
pub fn enlarge_box_by_surf_data(
    dstr: &DataStructure,
    st: Option<&HStripe>,
    sd: &HSurfData,
    b1: &mut BndBox,
    b2: &mut BndBox,
    isfirst: bool,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_EnlargeBox"))
}

/// `ChFi3d_conexfaces`, ChFi3d_Builder_0.cxx line 475.
pub fn conexfaces(e: &Edge, f1: &mut Face, f2: &mut Face, ef_map: &ChFiDSMap) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_conexfaces"))
}

/// `ChFi3d_EdgeState`, ChFi3d_Builder_0.cxx line 508.
pub fn edge_state(e: &[Edge], ef_map: &ChFiDSMap) -> Result<ChFiDSState> {
    Err(Error::NotImplemented("ChFi3d_EdgeState"))
}

/// `ChFi3d_evalconti`, ChFi3d_Builder_0.cxx line 583.
pub fn evalconti(e: &Edge, f1: &Face, f2: &Face) -> Result<GeomAbsShape> {
    Err(Error::NotImplemented("ChFi3d_evalconti"))
}

/// `ChFi3d_KParticular`, ChFi3d_Builder_0.cxx line 606.
pub fn kparticular(spine: &HSpine, ie: i32, s1: &BRepAdaptorSurface, s2: &BRepAdaptorSurface) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_KParticular"))
}

/// `ChFi3d_BoundFac`, ChFi3d_Builder_0.cxx line 693.
/// C++ defaults: `checknaturalbounds = true`.
pub fn bound_fac(
    s: &mut BRepAdaptorSurface,
    uumin: f64,
    uumax: f64,
    vvmin: f64,
    vvmax: f64,
    checknaturalbounds: bool,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_BoundFac"))
}

/// `ChFi3d_BoundSrf`, ChFi3d_Builder_0.cxx line 708.
/// C++ defaults: `checknaturalbounds = true`.
pub fn bound_srf(
    s: &mut GeomAdaptorSurface,
    uumin: f64,
    uumax: f64,
    vvmin: f64,
    vvmax: f64,
    checknaturalbounds: bool,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_BoundSrf"))
}

/// `ChFi3d_InterPlaneEdge`, ChFi3d_Builder_0.cxx line 720.
pub fn inter_plane_edge(plan: &SurfaceAdaptor, c: &CurveAdaptor, w: &mut f64, sens: bool, tolc: f64) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_InterPlaneEdge"))
}

/// `ChFi3d_ExtrSpineCarac`, ChFi3d_Builder_0.cxx line 775.
pub fn extr_spine_carac(
    dstr: &DataStructure,
    cd: &HStripe,
    i: i32,
    p: f64,
    jf: i32,
    sens: i32,
    p_2: &mut Pnt,
    v: &mut Vec3,
    r: &mut f64,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ExtrSpineCarac"))
}

/// `ChFi3d_CircularSpine`, ChFi3d_Builder_0.cxx line 848.
pub fn circular_spine(
    w_first: &mut f64,
    w_last: &mut f64,
    pdeb: &Pnt,
    vdeb: &Vec3,
    pfin: &Pnt,
    vfin: &Vec3,
    rad: f64,
) -> Result<Option<HCurve>> {
    Err(Error::NotImplemented("ChFi3d_CircularSpine"))
}

/// `ChFi3d_Spine`, ChFi3d_Builder_0.cxx line 890.
pub fn spine_curve(pd: &Pnt, vd: &mut Vec3, pf: &Pnt, vf: &mut Vec3, r: f64) -> Result<HCurve> {
    Err(Error::NotImplemented("ChFi3d_Spine"))
}

/// `ChFi3d_IsInFront`, ChFi3d_Builder_0.cxx line 911.
/// C++ defaults: `check2d_distance = false`, `enlarge = false`.
pub fn is_in_front(
    dstr: &DataStructure,
    cd1: &HStripe,
    cd2: &HStripe,
    i1: i32,
    i2: i32,
    sens1: i32,
    sens2: i32,
    p1: &mut f64,
    p2: &mut f64,
    face: &mut Face,
    sameside: &mut bool,
    jf1: &mut i32,
    jf2: &mut i32,
    visavis: &mut bool,
    vtx: &Vertex,
    check2d_distance: bool,
    enlarge: bool,
) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_IsInFront"))
}

/// `recadre`, ChFi3d_Builder_0.cxx line 1224.
pub(crate) fn recadre(p: f64, ref_: f64, sens: i32, first: f64, last: f64) -> Result<f64> {
    Err(Error::NotImplemented("recadre"))
}

/// `ChFi3d_IntTraces`, ChFi3d_Builder_0.cxx line 1236.
/// C++ defaults: `check2d_distance = false`, `enlarge = false`.
pub fn int_traces(
    fd1: &HSurfData,
    pref1: f64,
    p1: &mut f64,
    jf1: i32,
    sens1: i32,
    fd2: &HSurfData,
    pref2: f64,
    p2: &mut f64,
    jf2: i32,
    sens2: i32,
    ref_p2d: &Pnt2d,
    check2d_distance: bool,
    enlarge: bool,
) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_IntTraces"))
}

/// `ChFi3d_Coefficient`, ChFi3d_Builder_0.cxx line 1453.
pub fn coefficient(v3d: &Vec3, d1u: &Vec3, d1v: &Vec3, du: &mut f64, dv: &mut f64) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_Coefficient"))
}

/// `ChFi3d_ReparamPcurv`, ChFi3d_Builder_0.cxx line 1474.
pub fn reparam_pcurv(uf: f64, ul: f64, pcurv: &mut Option<HCurve2d>) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ReparamPcurv"))
}

/// `ChFi3d_ProjectPCurv`, ChFi3d_Builder_0.cxx line 1516.
pub fn project_pcurv(
    h_cg: &CurveAdaptor,
    h_sg: &SurfaceAdaptor,
    pcurv: &mut Option<HCurve2d>,
    tol: f64,
    tolreached: &mut f64,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ProjectPCurv"))
}

/// `ChFi3d_CheckSameParameter`, ChFi3d_Builder_0.cxx line 1567.
pub fn check_same_parameter(
    c3d: &CurveAdaptor,
    pcurv: &mut Option<HCurve2d>,
    s: &SurfaceAdaptor,
    tol3d: f64,
    tolreached: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_CheckSameParameter"))
}

/// `ChFi3d_SameParameter`, ChFi3d_Builder_0.cxx line 1604.
pub fn same_parameter(
    c3d: &CurveAdaptor,
    pcurv: &mut Option<HCurve2d>,
    s: &SurfaceAdaptor,
    tol3d: f64,
    tolreached: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_SameParameter"))
}

/// `ChFi3d_SameParameter`, ChFi3d_Builder_0.cxx line 1631.
pub fn same_parameter_geom(
    c3d: &HCurve,
    pcurv: &mut Option<HCurve2d>,
    s: &HSurface,
    pardeb: f64,
    parfin: f64,
    tol3d: f64,
    tolreached: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_SameParameter"))
}

/// `ChFi3d_ComputePCurv`, ChFi3d_Builder_0.cxx line 1650.
/// C++ defaults: `reverse = false`.
pub fn compute_pcurv(
    c3d: &CurveAdaptor,
    uv1: &Pnt2d,
    uv2: &Pnt2d,
    pcurv: &mut Option<HCurve2d>,
    s: &SurfaceAdaptor,
    pardeb: f64,
    parfin: f64,
    tol3d: f64,
    tolreached: &mut f64,
    reverse: bool,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ComputePCurv"))
}

/// `ChFi3d_ComputePCurv`, ChFi3d_Builder_0.cxx line 1671.
/// C++ defaults: `reverse = false`.
pub fn compute_pcurv_geom(
    c3d: &HCurve,
    uv1: &Pnt2d,
    uv2: &Pnt2d,
    pcurv: &mut Option<HCurve2d>,
    s: &HSurface,
    pardeb: f64,
    parfin: f64,
    tol3d: f64,
    tolreached: &mut f64,
    reverse: bool,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ComputePCurv"))
}

/// `ChFi3d_ComputePCurv`, ChFi3d_Builder_0.cxx line 1692.
/// C++ defaults: `reverse = false`.
pub fn compute_pcurv_uv(
    uv1: &Pnt2d,
    uv2: &Pnt2d,
    pcurv: &mut Option<HCurve2d>,
    pardeb: f64,
    parfin: f64,
    reverse: bool,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ComputePCurv"))
}

/// `ChFi3d_mkbound`, ChFi3d_Builder_0.cxx line 1752.
pub fn mkbound_vec2d(
    fac: &SurfaceAdaptor,
    curv: &mut Option<HCurve2d>,
    sens1: i32,
    pfac1: &Pnt2d,
    vfac1: &Vec2d,
    sens2: i32,
    pfac2: &Pnt2d,
    vfac2: &Vec2d,
    t3d: f64,
    ta: f64,
) -> Result<HBoundary> {
    Err(Error::NotImplemented("ChFi3d_mkbound"))
}

/// `ChFi3d_mkbound`, ChFi3d_Builder_0.cxx line 1779.
pub fn mkbound_vec(
    surf: &SurfaceAdaptor,
    curv: &mut Option<HCurve2d>,
    sens1: i32,
    p1: &Pnt2d,
    v1: &mut Vec3,
    sens2: i32,
    p2: &Pnt2d,
    v2: &mut Vec3,
    t3d: f64,
    ta: f64,
) -> Result<HBoundary> {
    Err(Error::NotImplemented("ChFi3d_mkbound"))
}

/// `ChFi3d_mkbound`, ChFi3d_Builder_0.cxx line 1804.
/// C++ defaults: `isfreeboundary = false`.
pub fn mkbound_geom(
    s: &HSurface,
    p1: &Pnt2d,
    p2: &Pnt2d,
    t3d: f64,
    ta: f64,
    isfreeboundary: bool,
) -> Result<HBoundary> {
    Err(Error::NotImplemented("ChFi3d_mkbound"))
}

/// `ChFi3d_mkbound`, ChFi3d_Builder_0.cxx line 1817.
/// C++ defaults: `isfreeboundary = false`.
pub fn mkbound_points(
    hs: &SurfaceAdaptor,
    p1: &Pnt2d,
    p2: &Pnt2d,
    t3d: f64,
    ta: f64,
    isfreeboundary: bool,
) -> Result<HBoundary> {
    Err(Error::NotImplemented("ChFi3d_mkbound"))
}

/// `ChFi3d_mkbound`, ChFi3d_Builder_0.cxx line 1833.
/// C++ defaults: `isfreeboundary = false`.
pub fn mkbound_curve(
    hs: &SurfaceAdaptor,
    curv: &HCurve2d,
    t3d: f64,
    ta: f64,
    isfreeboundary: bool,
) -> Result<HBoundary> {
    Err(Error::NotImplemented("ChFi3d_mkbound"))
}

/// `ChFi3d_mkbound`, ChFi3d_Builder_0.cxx line 1851.
/// C++ defaults: `isfreeboundary = false`.
pub fn mkbound_points_curve(
    fac: &SurfaceAdaptor,
    curv: &mut Option<HCurve2d>,
    p1: &Pnt2d,
    p2: &Pnt2d,
    t3d: f64,
    ta: f64,
    isfreeboundary: bool,
) -> Result<HBoundary> {
    Err(Error::NotImplemented("ChFi3d_mkbound"))
}

/// `ChFi3d_BuildPCurve`, ChFi3d_Builder_0.cxx line 1868.
/// C++ defaults: `redresse = true`.
pub fn build_pcurve_dir(
    p1: &Pnt2d,
    d1: &mut Dir2d,
    p2: &Pnt2d,
    d2: &mut Dir2d,
    redresse: bool,
) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("ChFi3d_BuildPCurve"))
}

/// `ChFi3d_BuildPCurve`, ChFi3d_Builder_0.cxx line 1903.
/// C++ defaults: `redresse = false`.
pub fn build_pcurve_vec2d(
    surf: &SurfaceAdaptor,
    p1: &Pnt2d,
    v1: &Vec2d,
    p2: &Pnt2d,
    v2: &Vec2d,
    redresse: bool,
) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("ChFi3d_BuildPCurve"))
}

/// `ChFi3d_BuildPCurve`, ChFi3d_Builder_0.cxx line 1940.
/// C++ defaults: `redresse = false`.
pub fn build_pcurve_vec(
    surf: &SurfaceAdaptor,
    p1: &Pnt2d,
    v1: &Vec3,
    p2: &Pnt2d,
    v2: &Vec3,
    redresse: bool,
) -> Result<Option<HCurve2d>> {
    Err(Error::NotImplemented("ChFi3d_BuildPCurve"))
}

/// `ChFi3d_ComputeArete`, ChFi3d_Builder_0.cxx line 1986.
pub fn compute_arete(
    p1: &ChFiDSCommonPoint,
    uv1: &Pnt2d,
    p2: &ChFiDSCommonPoint,
    uv2: &Pnt2d,
    surf: &HSurface,
    c3d: &mut Option<HCurve>,
    pcurv: &mut Option<HCurve2d>,
    pardeb: &mut f64,
    parfin: &mut f64,
    tol3d: f64,
    tol2d: f64,
    tolreached: &mut f64,
    i_flag: i32,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ComputeArete"))
}

/// `ChFi3d_FilCurveInDS`, ChFi3d_Builder_0.cxx line 2158.
pub fn fil_curve_in_ds(icurv: i32, isurf: i32, pcurv: Option<&HCurve2d>, et: Orientation) -> Result<HInterference> {
    Err(Error::NotImplemented("ChFi3d_FilCurveInDS"))
}

/// `ChFi3d_TrsfTrans`, ChFi3d_Builder_0.cxx line 2176.
pub fn trsf_trans(t1: TypeTrans) -> Result<Orientation> {
    Err(Error::NotImplemented("ChFi3d_TrsfTrans"))
}

/// `ChFi3d_FilCommonPoint`, ChFi3d_Builder_0.cxx line 2195.
pub fn fil_common_point(
    sp: &Extremity,
    trans_line: TypeTrans,
    start: bool,
    cp: &mut ChFiDSCommonPoint,
    tol: f64,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_FilCommonPoint"))
}

/// `ChFi3d_SolidIndex`, ChFi3d_Builder_0.cxx line 2302.
pub fn solid_index(
    sp: &HSpine,
    dstr: &DataStructure,
    map_e_so: &mut ChFiDSMap,
    map_e_sh: &mut ChFiDSMap,
) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d_SolidIndex"))
}

/// `ChFi3d_IndexPointInDS`, ChFi3d_Builder_0.cxx line 2327.
pub fn index_point_in_ds(p1: &ChFiDSCommonPoint, dstr: &DataStructure) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d_IndexPointInDS"))
}

/// `ChFi3d_FilPointInDS`, ChFi3d_Builder_0.cxx line 2343.
/// C++ defaults: `is_vertex = false`.
pub fn fil_point_in_ds(et: Orientation, ic: i32, ip: i32, par: f64, is_vertex: bool) -> Result<HInterference> {
    Err(Error::NotImplemented("ChFi3d_FilPointInDS"))
}

/// `ChFi3d_FilVertexInDS`, ChFi3d_Builder_0.cxx line 2373.
pub fn fil_vertex_in_ds(et: Orientation, ic: i32, ip: i32, par: f64) -> Result<HInterference> {
    Err(Error::NotImplemented("ChFi3d_FilVertexInDS"))
}

/// `ChFi3d_Orientation`, ChFi3d_Builder_0.cxx line 2395.
pub(crate) fn orientation_in_list(
    li: &[HInterference],
    igros: i32,
    ipetit: i32,
    or: &mut Orientation,
    isvertex: bool,
    aprendre: bool,
) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_Orientation"))
}

/// `ChFi3d_Contains`, ChFi3d_Builder_0.cxx line 2447.
pub(crate) fn contains_in_list(
    li: &[HInterference],
    igros: i32,
    ipetit: i32,
    isvertex: bool,
    aprendre: bool,
) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_Contains"))
}

/// `QueryAddVertexInEdge`, ChFi3d_Builder_0.cxx line 2459.
pub(crate) fn query_add_vertex_in_edge(
    li: &mut Vec<HInterference>,
    ic: i32,
    iv: i32,
    par: f64,
    or: Orientation,
) -> Result<()> {
    Err(Error::NotImplemented("QueryAddVertexInEdge"))
}

/// `CutEdge`, ChFi3d_Builder_0.cxx line 2490.
pub(crate) fn cut_edge(v: &Vertex, sd: &HSurfData, dstr: &DataStructure, ons: i32) -> Result<()> {
    Err(Error::NotImplemented("CutEdge"))
}

/// `findIndexPoint`, ChFi3d_Builder_0.cxx line 2525.
pub(crate) fn find_index_point(dstr: &DataStructure, fd: &HSurfData, on_s: i32, ipoin: &mut i32) -> Result<bool> {
    Err(Error::NotImplemented("findIndexPoint"))
}

/// `ChFi3d_FilDS`, ChFi3d_Builder_0.cxx line 2567.
pub fn fil_ds(
    solid_index: i32,
    cor_dat: &HStripe,
    dstr: &DataStructure,
    reglist: &mut Vec<ChFiDSRegul>,
    tol3d: f64,
    tol2d: f64,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_FilDS"))
}

/// `ChFi3d_StripeEdgeInter`, ChFi3d_Builder_0.cxx line 3354.
pub fn stripe_edge_inter(the_stripe1: &HStripe, the_stripe2: &HStripe, dstr: &DataStructure, tol2d: f64) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_StripeEdgeInter"))
}

/// `ChFi3d_IndexOfSurfData`, ChFi3d_Builder_0.cxx line 3448.
pub fn index_of_surf_data(v1: &Vertex, cd: &HStripe, sens: &mut i32) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d_IndexOfSurfData"))
}

/// `ChFi3d_EdgeFromV1`, ChFi3d_Builder_0.cxx line 3497.
pub fn edge_from_v1(v1: &Vertex, cd: &HStripe, sens: &mut i32) -> Result<Edge> {
    Err(Error::NotImplemented("ChFi3d_EdgeFromV1"))
}

/// `ChFi3d_ConvTol2dToTol3d`, ChFi3d_Builder_0.cxx line 3542.
pub fn conv_tol2d_to_tol3d(s: &SurfaceAdaptor, tol2d: f64) -> Result<f64> {
    Err(Error::NotImplemented("ChFi3d_ConvTol2dToTol3d"))
}

/// `ChFi3d_EvalTolReached`, ChFi3d_Builder_0.cxx line 3557.
pub fn eval_tol_reached(
    s1: &SurfaceAdaptor,
    pc1: &HCurve2d,
    s2: &SurfaceAdaptor,
    pc2: &HCurve2d,
    c: &HCurve,
) -> Result<f64> {
    Err(Error::NotImplemented("ChFi3d_EvalTolReached"))
}

/// `trsfsurf`, ChFi3d_Builder_0.cxx line 3602.
pub fn trsfsurf(hs: &SurfaceAdaptor) -> Result<Option<HSurface>> {
    Err(Error::NotImplemented("trsfsurf"))
}

/// `CurveCleaner`, ChFi3d_Builder_0.cxx line 3665.
pub(crate) fn curve_cleaner(bs: &mut BSplineCurve, tol: f64, mult_min: i32) -> Result<()> {
    Err(Error::NotImplemented("CurveCleaner"))
}

/// `ChFi3d_ComputeCurves`, ChFi3d_Builder_0.cxx line 3696.
/// C++ defaults: `whole_curv = true`.
pub fn compute_curves(
    s1: &SurfaceAdaptor,
    s2: &SurfaceAdaptor,
    pardeb: &[f64],
    parfin: &[f64],
    c3d: &mut Option<HCurve>,
    pc1: &mut Option<HCurve2d>,
    pc2: &mut Option<HCurve2d>,
    tol3d: f64,
    tol2d: f64,
    tolreached: &mut f64,
    whole_curv: bool,
) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_ComputeCurves"))
}

/// `ChFi3d_IntCS`, ChFi3d_Builder_0.cxx line 4304.
pub fn int_cs(s: &SurfaceAdaptor, c: &CurveAdaptor, p2d_s: &mut Pnt2d, wc: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_IntCS"))
}

/// `ChFi3d_ComputesIntPC`, ChFi3d_Builder_0.cxx line 4391.
pub fn computes_int_pc(
    fi1: &ChFiDSFaceInterference,
    fi2: &ChFiDSFaceInterference,
    hs1: &GeomAdaptorSurface,
    hs2: &GeomAdaptorSurface,
    u_int1: &mut f64,
    u_int2: &mut f64,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ComputesIntPC"))
}

/// `ChFi3d_ComputesIntPC`, ChFi3d_Builder_0.cxx line 4404.
pub fn computes_int_pc_point(
    fi1: &ChFiDSFaceInterference,
    fi2: &ChFiDSFaceInterference,
    hs1: &GeomAdaptorSurface,
    hs2: &GeomAdaptorSurface,
    u_int1: &mut f64,
    u_int2: &mut f64,
    p: &mut Pnt,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ComputesIntPC"))
}

/// `ChFi3d_BoundSurf`, ChFi3d_Builder_0.cxx line 4455.
pub fn bound_surf(dstr: &DataStructure, fd1: &HSurfData, i_fa_co1: i32, i_fa_arc1: i32) -> Result<GeomAdaptorSurface> {
    Err(Error::NotImplemented("ChFi3d_BoundSurf"))
}

/// `ChFi3d_SearchPivot`, ChFi3d_Builder_0.cxx line 4511.
pub fn search_pivot(s: &mut [i32], u: &[[f64; 3]; 3], t: f64) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d_SearchPivot"))
}

/// `ChFi3d_SearchFD`, ChFi3d_Builder_0.cxx line 4551.
pub fn search_fd(
    dstr: &DataStructure,
    cd1: &HStripe,
    cd2: &HStripe,
    sens1: i32,
    sens2: i32,
    i1: &mut i32,
    i2: &mut i32,
    p1: &mut f64,
    p2: &mut f64,
    ind1: i32,
    ind2: i32,
    face: &mut Face,
    sameside: &mut bool,
    jf1: &mut i32,
    jf2: &mut i32,
) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_SearchFD"))
}

/// `ChFi3d_Parameters`, ChFi3d_Builder_0.cxx line 4673.
pub fn parameters(s: &HSurface, p3d: &Pnt, u: &mut f64, v: &mut f64) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_Parameters"))
}

/// `ChFi3d_TrimCurve`, ChFi3d_Builder_0.cxx line 4715.
pub fn trim_curve(gc: &HCurve, first_p: &Pnt, last_p: &Pnt, gtc: &mut Option<HCurve>) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_TrimCurve"))
}

/// `GoodExt`, ChFi3d_Builder_0.cxx line 4775.
pub(crate) fn good_ext(c: &HCurve, v: &Vec3, f: f64, l: f64, a: f64) -> Result<bool> {
    Err(Error::NotImplemented("GoodExt"))
}

/// `ChFi3d_IsG2Closed`, ChFi3d_Builder_0.cxx line 4799.
pub(crate) fn is_g2_closed(the_curve: &HCurve, the_tolerance: f64) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_IsG2Closed"))
}

/// `ChFi3d_PerformElSpine`, ChFi3d_Builder_0.cxx line 4813.
/// C++ defaults: `is_offset = false`.
pub fn perform_el_spine(
    hes: &mut HElSpine,
    spine: &mut HSpine,
    continuity: GeomAbsShape,
    tol: f64,
    is_offset: bool,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_PerformElSpine"))
}

/// `ChFi3d_cherche_face1`, ChFi3d_Builder_0.cxx line 5351.
pub fn cherche_face1(map: &[Shape], f1: &Face, f: &mut Face) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_cherche_face1"))
}

/// `ChFi3d_cherche_element`, ChFi3d_Builder_0.cxx line 5378.
pub fn cherche_element(v: &Vertex, e1: &Edge, f1: &Face, e: &mut Edge, vtx: &mut Vertex) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_cherche_element"))
}

/// `ChFi3d_cherche_edge`, ChFi3d_Builder_0.cxx line 5427.
pub fn cherche_edge(v: &Vertex, e1: &[Shape], f1: &Face, e: &mut Edge, vtx: &mut Vertex) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_cherche_edge"))
}

/// `ChFi3d_nbface`, ChFi3d_Builder_0.cxx line 5485.
pub fn nbface(map_vf: &[Shape]) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d_nbface"))
}

/// `ChFi3d_edge_common_faces`, ChFi3d_Builder_0.cxx line 5515.
pub fn edge_common_faces(map_ef: &[Shape], f1: &mut Face, f2: &mut Face) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_edge_common_faces"))
}

/// `ChFi3d_AngleEdge`, ChFi3d_Builder_0.cxx line 5544.
pub fn angle_edge(vtx: &Vertex, e1: &Edge, e2: &Edge) -> Result<f64> {
    Err(Error::NotImplemented("ChFi3d_AngleEdge"))
}

/// `ChFi3d_ChercheBordsLibres`, ChFi3d_Builder_0.cxx line 5574.
pub fn cherche_bords_libres(
    my_ve_map: &ChFiDSMap,
    v1: &Vertex,
    bordlibre: &mut bool,
    edgelibre1: &mut Edge,
    edgelibre2: &mut Edge,
) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ChercheBordsLibres"))
}

/// `ChFi3d_NbNotDegeneratedEdges`, ChFi3d_Builder_0.cxx line 5636.
pub fn nb_not_degenerated_edges(vtx: &Vertex, ve_map: &ChFiDSMap) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d_NbNotDegeneratedEdges"))
}

/// `ChFi3d_NbSharpEdges`, ChFi3d_Builder_0.cxx line 5656.
pub fn nb_sharp_edges(vtx: &Vertex, ve_map: &ChFiDSMap, ef_map: &ChFiDSMap) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d_NbSharpEdges"))
}

/// `ChFi3d_NumberOfEdges`, ChFi3d_Builder_0.cxx line 5685.
pub fn number_of_edges(vtx: &Vertex, ve_map: &ChFiDSMap) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d_NumberOfEdges"))
}

/// `ChFi3d_NumberOfSharpEdges`, ChFi3d_Builder_0.cxx line 5708.
pub fn number_of_sharp_edges(vtx: &Vertex, ve_map: &ChFiDSMap, e_fmap: &ChFiDSMap) -> Result<i32> {
    Err(Error::NotImplemented("ChFi3d_NumberOfSharpEdges"))
}

/// `ChFi3d_cherche_vertex`, ChFi3d_Builder_0.cxx line 5733.
pub fn cherche_vertex(e1: &Edge, e2: &Edge, vertex: &mut Vertex, trouve: &mut bool) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_cherche_vertex"))
}

/// `ChFi3d_Couture`, ChFi3d_Builder_0.cxx line 5767.
pub fn couture(f: &Face, couture: &mut bool, edgecouture: &mut Edge) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_Couture"))
}

/// `ChFi3d_CoutureOnVertex`, ChFi3d_Builder_0.cxx line 5790.
pub fn couture_on_vertex(f: &Face, v: &Vertex, couture: &mut bool, edgecouture: &mut Edge) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_CoutureOnVertex"))
}

/// `ChFi3d_IsPseudoSeam`, ChFi3d_Builder_0.cxx line 5822.
pub fn is_pseudo_seam(e: &Edge, f: &Face) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_IsPseudoSeam"))
}

/// `ChFi3d_ApproxByC2`, ChFi3d_Builder_0.cxx line 5852.
pub fn approx_by_c2(c: &HCurve) -> Result<BSplineCurve> {
    Err(Error::NotImplemented("ChFi3d_ApproxByC2"))
}

/// `ChFi3d_IsSmooth`, ChFi3d_Builder_0.cxx line 5872.
pub fn is_smooth(c: &HCurve) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_IsSmooth"))
}
