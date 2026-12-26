// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_0.{hxx,cxx}`: the functions that all builders use.
//!
//! The header also declares `ChFi3d_EnlargeFace`, which has no body in OCCT.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_approx::bspl_compute_line::ParametrizationType;
use occt_approx::points_to_bspline;
use occt_approx2::approx_same_parameter::SameParameter;
use occt_approx2::geomlib;
use occt_blend::chfids::{
    ChFiDSCommonPoint, ChFiDSFaceInterference, ChFiDSMap, ChFiDSRegul, HElSpine, HSpine, HStripe, HSurfData,
    State as ChFiDSState,
};
use occt_blend::chfikpart::fcts as chfikpart_fcts;
use occt_bnd::{BndBox, BndBox2d};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_brepbuilder::tools as brep_tools;
use occt_brepbuilder2::brep_lib;
use occt_brepbuilder2::gcpnts::AbscissaPoint;
use occt_brepbuilder2::local_analysis_curve::{CurveContinuity, CurveLimits};
use occt_bspl::bsplclib;
use occt_convert::concat::c0_bspline_to_c1_angular;
use occt_convert::geom_convert::CompCurveToBSplineCurve;
use occt_convert::ParameterisationType;
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_extrema2::curve::AdCurve;
use occt_extrema2::ext_ps::ProjectPointOnSurf;
use occt_extrema2::gen_ext_ps::ExtAlgo;
use occt_extrema2::int_cs::HInter;
use occt_extrema2::locate_ext_cc::LocateExtCC;
use occt_geom::geom2d::{
    BSplineCurve2d, BezierCurve2d, Circle2d, Curve2d, Ellipse2d, GeomCurve2d, HCurve2d, Hyperbola2d, Line2d, Parabola2d,
    TrimmedCurve2d,
};
use occt_geom::CLProps;
use occt_geom::{
    BSplineCurve, BezierCurve, Circle, Curve, CurveType, Ellipse, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface,
    GeomCurve, GeomSurface, HCurve, HSurface, Line, RectangularTrimmedSurface, Shape as GeomAbsShape, Surface, SurfaceType,
    TrimmedCurve,
};
use occt_geomfill::law::LawFunction;
use occt_geomint::{IntSS, WLApprox};
use occt_gp::{elclib, elslib, gp, gp2d, precision, Ax1, Ax2, Circ, Dir2d, Pln, Pnt, Pnt2d, Vec2d, Vec3};
use occt_int2d::curve_tool::CurveTool;
use occt_int2d::GInter;
use occt_intana::{QuadQuadGeo, ResultType};
use occt_intss::intpatch::line::LineTrans;
use occt_intss::intpatch::wline::WLine;
use occt_intss::intsurf::{LineOn2S, TypeTrans};
use occt_intss::intwalk::pwalking::PWalking;
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{
    top_exp, topods, Builder as BRepBuilder, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, State,
    Vertex,
};
use occt_topopebrep::ds::{
    Curve as DSCurve, CurvePointInterference, DataStructure, HInterference, Kind, Point as DSPoint, SolidSurfaceInterference,
    SurfaceCurveInterference, Transition,
};
use occt_topopebrep::Handle;

use super::ch_fi3d;
use super::unchecked::{self, normalize};
use crate::brep_blend::Extremity;
use crate::error::{Error, Result};
use crate::geom_fill::{Boundary, HBoundary};

/// A handle that the C++ uses without a look whether it is null.
pub(crate) fn there<T>(h: Option<T>, what: &'static str) -> Result<T> {
    h.ok_or(Error::NoSuchObject(what))
}

/// `BRep_Tool::Pnt(V)`.
pub(crate) fn vertex_pnt(v: &Vertex) -> Result<Pnt> {
    if v.is_null() {
        return Err(Error::NoSuchObject("BRep_Tool:: TopoDS_Vertex hasn't gp_Pnt"));
    }
    Ok(brep_tool::pnt(v))
}

/// `BRep_Tool::Parameter(V, E)`.
pub(crate) fn vertex_parameter(v: &Vertex, e: &Edge) -> Result<f64> {
    if v.is_null() || e.is_null() {
        return Err(Error::NoSuchObject("BRep_Tool::Parameter: no vertex or no edge"));
    }
    Ok(brep_tool::parameter(v, e)?)
}

/// The surface of a data structure, `DStr.Surface(I).Surface()`, where it must be there.
fn ds_surface(dstr: &DataStructure, i: i32) -> Result<HSurface> {
    there(dstr.surface(i).surface().cloned(), "TopOpeBRepDS_Surface without a surface")
}

/// Value `I`, from 1, of a set of surfaces of a stripe.
fn surf_data(cd: &HStripe, i: i32) -> Result<HSurfData> {
    let i = usize::try_from(i).ok().and_then(|i| i.checked_sub(1));
    i.and_then(|i| cd.get().set_of_surf_data().get(i).cloned())
        .ok_or(Error::OutOfRange("ChFiDS_Stripe::SetOfSurfData()->Value"))
}

/// The curve of an interference on its surface, where it must be there.
fn on_surf(fi: &ChFiDSFaceInterference) -> Result<&HCurve2d> {
    there(fi.p_curve_on_surf(), "ChFiDS_FaceInterference without a curve on the surface")
}

/// `ChFi3d_InPeriod`, ChFi3d_Builder_0.cxx line 95.
pub fn in_period(u: f64, u_first: f64, u_last: f64, eps: f64) -> Result<f64> {
    if !(u_last - u_first > 0.0 && u.is_finite()) {
        // The C++ never ends here.
        return Err(Error::Domain("ChFi3d_InPeriod: no period"));
    }
    Ok(chfikpart_fcts::in_period(u, u_first, u_last, eps)?)
}

/// `GeomAdaptor_Surface` or `BRepAdaptor_Surface`, as `ChFi3d_BoundSrfImpl` takes them.
trait BoundedAdaptor {
    /// `ChFi3d_BaseSurface`.
    fn base_surface(&self) -> Option<HSurface>;
    /// `ChFi3d_ApplyBounds`.
    fn apply_bounds(&mut self, s: &HSurface, u_first: f64, u_last: f64, v_first: f64, v_last: f64) -> Result<()>;
    fn u_resolution(&self, r3d: f64) -> f64;
    fn v_resolution(&self, r3d: f64) -> f64;
    fn is_u_periodic(&self) -> bool;
    fn is_v_periodic(&self) -> bool;
}

impl BoundedAdaptor for GeomAdaptorSurface {
    fn base_surface(&self) -> Option<HSurface> {
        self.surface().cloned()
    }
    fn apply_bounds(&mut self, s: &HSurface, u_first: f64, u_last: f64, v_first: f64, v_last: f64) -> Result<()> {
        let (tol_u, tol_v) = (self.tolerance_u(), self.tolerance_v());
        Ok(self.load_with_bounds(s, u_first, u_last, v_first, v_last, tol_u, tol_v)?)
    }
    fn u_resolution(&self, r3d: f64) -> f64 {
        GeomAdaptorSurface::u_resolution(self, r3d)
    }
    fn v_resolution(&self, r3d: f64) -> f64 {
        GeomAdaptorSurface::v_resolution(self, r3d)
    }
    fn is_u_periodic(&self) -> bool {
        GeomAdaptorSurface::is_u_periodic(self)
    }
    fn is_v_periodic(&self) -> bool {
        GeomAdaptorSurface::is_v_periodic(self)
    }
}

impl BoundedAdaptor for BRepAdaptorSurface {
    fn base_surface(&self) -> Option<HSurface> {
        self.geom_surface().cloned()
    }
    fn apply_bounds(&mut self, s: &HSurface, u_first: f64, u_last: f64, v_first: f64, v_last: f64) -> Result<()> {
        Ok(self.load_with_bounds(s, u_first, u_last, v_first, v_last)?)
    }
    fn u_resolution(&self, r3d: f64) -> f64 {
        self.transformed().u_resolution(r3d)
    }
    fn v_resolution(&self, r3d: f64) -> f64 {
        self.transformed().v_resolution(r3d)
    }
    fn is_u_periodic(&self) -> bool {
        self.transformed().is_u_periodic()
    }
    fn is_v_periodic(&self) -> bool {
        self.transformed().is_v_periodic()
    }
}

/// `ChFi3d_BoundSrfImpl`, ChFi3d_Builder_0.cxx line 159.
fn bound_srf_impl<S: BoundedAdaptor>(
    the_surface: &mut S,
    a_umin: f64,
    a_umax: f64,
    a_vmin: f64,
    a_vmax: f64,
    the_check_natural_bounds: bool,
) -> Result<()> {
    let mut a_surface = there(the_surface.base_surface(), "ChFi3d_BoundSrf: an adaptor without a surface")?;
    if let Surface::RectangularTrimmed(t) = &*a_surface {
        a_surface = t.basis_surface().clone();
    }

    let (a_u1, a_u2, a_v1, a_v2) = a_surface.bounds();

    let mut a_period_u = 0.0;
    let mut a_period_v = 0.0;
    if a_surface.is_u_periodic() {
        a_period_u = a_surface.u_period()?;
    }
    if a_surface.is_v_periodic() {
        a_period_v = a_surface.v_period()?;
    }

    let mut a_step_u = a_umax - a_umin;
    let mut a_step_v = a_vmax - a_vmin;
    let a_scale_u = the_surface.u_resolution(1.0);
    let a_scale_v = the_surface.v_resolution(1.0);
    let a_step3d_u = a_step_u / a_scale_u;
    let a_step3d_v = a_step_v / a_scale_v;

    if a_step3d_u > a_step3d_v {
        a_step_v = a_step3d_u * a_scale_v;
    }
    if a_step3d_v > a_step3d_u {
        a_step_u = a_step3d_v * a_scale_u;
    }

    if a_period_u > 0.0 {
        a_step_u = 0.1 * (a_period_u - (a_umax - a_umin));
    }
    if a_period_v > 0.0 {
        a_step_v = 0.1 * (a_period_v - (a_vmax - a_vmin));
    }

    let mut a_uu1 = a_umin - a_step_u;
    let mut a_uu2 = a_umax + a_step_u;
    let mut a_vv1 = a_vmin - a_step_v;
    let mut a_vv2 = a_vmax + a_step_v;
    if the_check_natural_bounds {
        if !the_surface.is_u_periodic() {
            a_uu1 = a_uu1.max(a_u1);
            a_uu2 = a_uu2.min(a_u2);
        }
        if !the_surface.is_v_periodic() {
            a_vv1 = a_vv1.max(a_v1);
            a_vv2 = a_vv2.min(a_v2);
        }
    }

    the_surface.apply_bounds(&a_surface, a_uu1, a_uu2, a_vv1, a_vv2)
}

/// `ChFi3d_Boite`, ChFi3d_Builder_0.cxx line 244: the box of two points of the parameters.
pub fn boite(p1: &Pnt2d, p2: &Pnt2d, mu: &mut f64, mu_2: &mut f64, mv: &mut f64, mv_2: &mut f64) -> Result<()> {
    *mu = p1.x().min(p2.x());
    *mu_2 = p1.x().max(p2.x());
    *mv = p1.y().min(p2.y());
    *mv_2 = p1.y().max(p2.y());
    Ok(())
}

/// `ChFi3d_Boite`, ChFi3d_Builder_0.cxx line 261: the box of four points of the parameters, and its size.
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
    *mu = p1.x().min(p2.x()).min(p3.x().min(p4.x()));
    *mu_2 = p1.x().max(p2.x()).max(p3.x().max(p4.x()));
    *mv = p1.y().min(p2.y()).min(p3.y().min(p4.y()));
    *mv_2 = p1.y().max(p2.y()).max(p3.y().max(p4.y()));
    *du = *mu_2 - *mu;
    *dv = *mv_2 - *mv;
    Ok(())
}

/// `Geometry`, ChFi3d_Builder_0.cxx line 291: the face (`ind` > 0) or surface (`ind` < 0) with an index in the data
/// structure.
pub(crate) fn geometry(dstr: &DataStructure, ind: i32) -> Result<Option<SurfaceAdaptor>> {
    if ind == 0 {
        return Ok(None);
    }
    if ind > 0 {
        let f = topods::face(&dstr.shape(ind, true))?;
        if f.is_null() {
            return Ok(None);
        }
        Ok(Some(BRepAdaptorSurface::new(&f, false)?.to_surface()))
    } else {
        match dstr.surface(-ind).surface() {
            Some(s) => Ok(Some(GeomAdaptorSurface::new(s)?.into())),
            None => Ok(None),
        }
    }
}

/// `ChFi3d_SetPointTolerance`, ChFi3d_Builder_0.cxx line 321: a point gets the size of a box as its tolerance.
pub fn set_point_tolerance(dstr: &DataStructure, box_: &BndBox, ip: i32) -> Result<()> {
    let (a, b, c, mut d, mut e, mut f) = box_.get()?;
    d -= a;
    e -= b;
    f -= c;
    d *= d;
    e *= e;
    f *= f;
    let vtol = (d + e + f).sqrt() * 1.5;
    Ok(dstr.change_point(ip, |p| p.set_tolerance(vtol))?)
}

/// `ChFi3d_EnlargeBox`, ChFi3d_Builder_0.cxx line 337.
pub fn enlarge_box_by_curve(c: &HCurve, wd: f64, wf: f64, box1: &mut BndBox, box2: &mut BndBox) -> Result<()> {
    box1.add_pnt(&c.value(wd)?);
    box2.add_pnt(&c.value(wf)?);
    Ok(())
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
    let p = pc.value(wd)?;
    box1.add_pnt(&s.value(p.x(), p.y())?);
    let p = pc.value(wf)?;
    box2.add_pnt(&s.value(p.x(), p.y())?);
    Ok(())
}

/// `ChFi3d_EnlargeBox`, ChFi3d_Builder_0.cxx line 365: a point of an edge, from its curve and from its curves on the
/// faces `lf`.
pub fn enlarge_box_by_edge(e: &Edge, lf: &[Shape], w: f64, box_: &mut BndBox) -> Result<()> {
    let mut bc = BRepAdaptorCurve::new(e)?;
    box_.add_pnt(&bc.d0(w)?);
    for it in lf {
        let f = topods::face(it)?;
        if !f.is_null() {
            bc.initialize_on_face(e, &f)?;
            box_.add_pnt(&bc.d0(w)?);
        }
    }
    Ok(())
}

/// `ChFi3d_EnlargeBox`, ChFi3d_Builder_0.cxx line 387: the points of an end of a surface, from all curves that lead
/// there. `st` is an `Option` in the C++ sense: a stripe without a curve at that end adds nothing.
pub fn enlarge_box_by_surf_data(
    dstr: &DataStructure,
    st: Option<&HStripe>,
    sd: &HSurfData,
    b1: &mut BndBox,
    b2: &mut BndBox,
    isfirst: bool,
) -> Result<()> {
    let sd = sd.get();
    b1.add_pnt(sd.vertex(isfirst, 1).point());
    b2.add_pnt(sd.vertex(isfirst, 2).point());
    let fi1 = sd.interference_on_s1();
    let fi2 = sd.interference_on_s2();
    let s = dstr.surface(sd.surf()).surface().cloned();
    let s = || there(s.as_ref(), "ChFi3d_EnlargeBox: no surface");
    let (c1, c2) = (dstr.curve(fi1.line_index()), dstr.curve(fi2.line_index()));
    let f1 = geometry(dstr, sd.index_of_s1())?;
    let f2 = geometry(dstr, sd.index_of_s2())?;
    let p1 = fi1.parameter(isfirst);
    if let Some(c3d1) = c1.curve() {
        b1.add_pnt(&c3d1.value(p1)?);
    }
    if let Some(pcs1) = fi1.p_curve_on_surf() {
        let uv = pcs1.value(p1)?;
        b1.add_pnt(&s()?.value(uv.x(), uv.y())?);
    }
    if let (Some(f1), Some(pcf1)) = (&f1, fi1.p_curve_on_face()) {
        let uv = pcf1.value(p1)?;
        b1.add_pnt(&f1.value(uv.x(), uv.y())?);
    }
    let p2 = fi2.parameter(isfirst);
    if let Some(c3d2) = c2.curve() {
        b2.add_pnt(&c3d2.value(p2)?);
    }
    if let Some(pcs2) = fi2.p_curve_on_surf() {
        let uv = pcs2.value(p2)?;
        b2.add_pnt(&s()?.value(uv.x(), uv.y())?);
    }
    if let (Some(f2), Some(pcf2)) = (&f2, fi2.p_curve_on_face()) {
        let uv = pcf2.value(p2)?;
        b2.add_pnt(&f2.value(uv.x(), uv.y())?);
    }
    if let Some(st) = st {
        let st = st.get();
        let c = dstr.curve(st.curve(isfirst));
        let (mut p1, mut p2) = st.parameters(isfirst);
        if st.orientation_curve(isfirst) != Orientation::Forward {
            std::mem::swap(&mut p1, &mut p2);
        }
        if let Some(c3d) = c.curve() {
            b1.add_pnt(&c3d.value(p1)?);
            b2.add_pnt(&c3d.value(p2)?);
        }
        if let Some(c2d) = st.p_curve(isfirst) {
            let uv = c2d.value(p1)?;
            b1.add_pnt(&s()?.value(uv.x(), uv.y())?);
            let uv = c2d.value(p2)?;
            b2.add_pnt(&s()?.value(uv.x(), uv.y())?);
        }
    }
    Ok(())
}

/// `ChFi3d_conexfaces`, ChFi3d_Builder_0.cxx line 475: the two faces at an edge, twice the same one at a seam.
pub fn conexfaces(e: &Edge, f1: &mut Face, f2: &mut Face, ef_map: &ChFiDSMap) -> Result<()> {
    f1.nullify();
    f2.nullify();
    for it in ef_map.find_from_key(e)? {
        if f1.is_null() {
            *f1 = topods::face(it)?;
        } else {
            *f2 = topods::face(it)?;
            if !f2.is_same(f1) || brep_tool::is_closed_on_face(e, f1) {
                break;
            }
            f2.nullify();
        }
    }
    Ok(())
}

/// `ChFi3d_EdgeState`, ChFi3d_Builder_0.cxx line 508: how the three edges at a vertex curve.
pub fn edge_state(e: &[Edge], ef_map: &ChFiDSMap) -> Result<ChFiDSState> {
    let [e0, e1, e2, ..] = e else {
        return Err(Error::OutOfRange("ChFi3d_EdgeState"));
    };
    let faces = |e: &Edge| -> Result<(Face, Face)> {
        let (mut f1, mut f2) = (Face::default(), Face::default());
        conexfaces(e, &mut f1, &mut f2, ef_map)?;
        Ok((f1, f2))
    };
    let (f1, f2) = faces(e0)?;
    let (f3, f4) = faces(e1)?;
    let (f5, f6) = faces(e2)?;

    if f2.is_null() || f4.is_null() || f6.is_null() {
        return Ok(ChFiDSState::FreeBoundary);
    }
    let side = |f1: &Face, f2: &Face, e: &Edge| -> Result<(i32, Orientation, Orientation)> {
        let (mut o1, mut o2) = (Orientation::Forward, Orientation::Forward);
        let s1 = BRepAdaptorSurface::new(f1, true)?;
        let s2 = BRepAdaptorSurface::new(f2, true)?;
        let i = ch_fi3d::concave_side(&s1, &s2, e, &mut o1, &mut o2)?;
        Ok((i, o1, o2))
    };
    let (_, o01, o02) = side(&f1, &f2, e0)?;
    let (i, o11, o12) = side(&f3, &f4, e1)?;
    let (j, o21, o22) = side(&f5, &f6, e2)?;

    Ok(if o01 == o11 && o02 == o21 && o12 == o22 {
        ChFiDSState::AllSame
    } else if o12 == o22 || i == 10 || j == 10 {
        ChFiDSState::OnDiff
    } else {
        ChFiDSState::OnSame
    })
}

/// `ChFi3d_evalconti`, ChFi3d_Builder_0.cxx line 583: a seam of a cone, a sphere or a torus is smooth without end, every
/// other smooth edge G1.
pub fn evalconti(_e: &Edge, f1: &Face, f2: &Face) -> Result<GeomAbsShape> {
    let cont = GeomAbsShape::G1;
    if !f1.is_same(f2) {
        return Ok(cont);
    }
    let f = f1.oriented(Orientation::Forward);
    let typ = BRepAdaptorSurface::new(&f, false)?.get_type();
    if typ != SurfaceType::Cone && typ != SurfaceType::Sphere && typ != SurfaceType::Torus {
        return Ok(cont);
    }
    Ok(GeomAbsShape::CN)
}

/// `ChFi3d_KParticular`, ChFi3d_Builder_0.cxx line 606: may `ChFiKPart` make the surface along an edge? One face is a
/// plane, the other one a plane, a cylinder or a cone that lies well to it.
pub fn kparticular(spine: &HSpine, ie: i32, s1: &BRepAdaptorSurface, s2: &BRepAdaptorSurface) -> Result<bool> {
    let spine = spine.get();
    if let Some(fs) = spine.as_fil() {
        if !fs.is_constant_on_index(ie)? {
            return Ok(false);
        }
    }

    let b_is_plane1 = s1.get_type() == SurfaceType::Plane;
    let b_is_plane2 = s2.get_type() == SurfaceType::Plane;
    if !(b_is_plane1 || b_is_plane2) {
        return Ok(false);
    }

    let (a_s1, a_s2) = if b_is_plane1 { (s1, s2) } else { (s2, s1) };
    let a_st2 = a_s2.get_type();
    if a_st2 != SurfaceType::Plane && a_st2 != SurfaceType::Cylinder && a_st2 != SurfaceType::Cone {
        return Ok(false);
    }

    let a_ct = spine.current_elementary_spine(ie)?.get_type();
    if a_ct != CurveType::Line && a_ct != CurveType::Circle {
        return Ok(false);
    }

    let a_pa = precision::angular();
    Ok(match a_st2 {
        SurfaceType::Plane => a_ct == CurveType::Line,
        SurfaceType::Cylinder => {
            let a_d1 = *a_s1.plane()?.axis().direction();
            let a_d2 = *a_s2.cylinder()?.axis().direction();
            (a_ct == CurveType::Line && a_d1.is_normal(&a_d2, a_pa))
                || (a_ct == CurveType::Circle && a_d1.is_parallel(&a_d2, a_pa))
        }
        _ => {
            let a_d1 = *a_s1.plane()?.axis().direction();
            let a_d2 = *a_s2.cone()?.axis().direction();
            a_ct == CurveType::Circle && a_d1.is_parallel(&a_d2, a_pa)
        }
    })
}

/// `ChFi3d_BoundFac`, ChFi3d_Builder_0.cxx line 693: the surface of a face with bounds a little wider than a box.
/// C++ defaults: `checknaturalbounds = true`.
pub fn bound_fac(
    s: &mut BRepAdaptorSurface,
    uumin: f64,
    uumax: f64,
    vvmin: f64,
    vvmax: f64,
    checknaturalbounds: bool,
) -> Result<()> {
    bound_srf_impl(s, uumin, uumax, vvmin, vvmax, checknaturalbounds)
}

/// `ChFi3d_BoundSrf`, ChFi3d_Builder_0.cxx line 708: the same for a surface.
/// C++ defaults: `checknaturalbounds = true`.
pub fn bound_srf(
    s: &mut GeomAdaptorSurface,
    uumin: f64,
    uumax: f64,
    vvmin: f64,
    vvmax: f64,
    checknaturalbounds: bool,
) -> Result<()> {
    bound_srf_impl(s, uumin, uumax, vvmin, vvmax, checknaturalbounds)
}

/// `ChFi3d_InterPlaneEdge`, ChFi3d_Builder_0.cxx line 720: where a curve meets a plane: the first (`sens`) or last
/// parameter in its range. `w` stays as it is when there is none.
pub fn inter_plane_edge(plan: &SurfaceAdaptor, c: &CurveAdaptor, w: &mut f64, sens: bool, tolc: f64) -> Result<bool> {
    let mut isol = false;
    let uf = c.first_parameter();
    let ul = c.last_parameter();

    let intersection = HInter::perform(&AdCurve::new(c.clone())?, plan)?;

    if intersection.is_done() {
        for p in &intersection.points {
            let mut cw = p.w;
            if c.is_periodic()? {
                cw = elclib::in_period(cw, uf - tolc, uf - tolc + c.period()?);
            }
            if uf - tolc <= cw && ul + tolc >= cw {
                if !isol {
                    isol = true;
                    *w = cw;
                } else if sens && cw < *w {
                    *w = cw;
                } else if !sens && cw > *w {
                    *w = cw;
                }
            }
        }
    }
    Ok(isol)
}

/// `ChFi3d_ExtrSpineCarac`, ChFi3d_Builder_0.cxx line 775: the point, the direction and the radius of a fillet at a
/// parameter of its line on the face `jf`.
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
    // Attention for approximated surfaces it is assumed that e
    // the parameters of the pcurve are the same as of
    // elspine used for its construction.
    let fd = surf_data(cd, i)?.get();
    let fffil = ds_surface(dstr, fd.surf())?;
    let pp = on_surf(fd.interference(jf))?.value(p)?;
    let gs = GeomAdaptorSurface::new(&fffil)?;
    *p_2 = fffil.value(pp.x(), pp.y())?;
    match gs.get_type() {
        SurfaceType::Cylinder => {
            let cyl = gs.cylinder()?;
            *r = cyl.radius();
            *v = elslib::d1_cylinder(pp.x(), pp.y(), &cyl).2;
        }
        SurfaceType::Torus => {
            let tor = gs.torus()?;
            *r = tor.minor_radius();
            *v = elslib::d1_torus(pp.x(), pp.y(), &tor).1;
        }
        _ => {
            let cd = cd.get();
            let sp = there(cd.spine(), "ChFi3d_ExtrSpineCarac: no spine")?.get();
            let fsp = there(sp.as_fil(), "ChFi3d_ExtrSpineCarac: not the spine of a fillet")?;
            let hels = if sp.nb_edges() == 1 { sp.el_spine_by_index(1)? } else { sp.el_spine_by_param(p) };
            let hels = there(hels, "ChFi3d_ExtrSpineCarac: no elementary spine")?;
            if fsp.is_constant() {
                *r = fsp.radius()?;
            } else {
                *r = there(fsp.law(&hels).cloned(), "ChFi3d_ExtrSpineCarac: no law")?.value(p)?;
            }
            *v = hels.get().d1(p)?.d1;
        }
    }
    normalize(v);
    if sens == 1 {
        v.reverse();
    }
    Ok(())
}

/// `ChFi3d_CircularSpine`, ChFi3d_Builder_0.cxx line 848: a circle as the guideline of a corner, from the ends of the
/// guidelines of the fillets there. `None` where there is none.
pub fn circular_spine(
    w_first: &mut f64,
    w_last: &mut f64,
    pdeb: &Pnt,
    vdeb: &Vec3,
    pfin: &Pnt,
    vfin: &Vec3,
    rad: f64,
) -> Result<Option<HCurve>> {
    let pl1 = Pln::from_pnt_dir(*pdeb, unchecked::dir(vdeb));
    let pl2 = Pln::from_pnt_dir(*pfin, unchecked::dir(vfin));
    let l_int = QuadQuadGeo::pln_pln(&pl1, &pl2, precision::angular(), precision::confusion());
    if l_int.is_done() {
        let li = l_int.line(1)?;
        let cendeb = elclib::value_lin(elclib::parameter_lin(&li, pdeb), &li);
        let cenfin = elclib::value_lin(elclib::parameter_lin(&li, pfin), &li);
        let vvdeb = Vec3::from_points(&cendeb, pdeb);
        let vvfin = Vec3::from_points(&cenfin, pfin);
        let dddeb = unchecked::dir(&vvdeb);
        let ddfin = unchecked::dir(&vvfin);
        if vdeb.crossed(&vvdeb).dot(&vfin.crossed(&vvfin)) > 0.0 {
            return Ok(None);
        }
        let circax2 = Ax2::new(cendeb, dddeb.crossed(&ddfin)?, dddeb)?;
        let ccc = Circ::new(circax2, rad)?;
        *w_first = 0.0;
        *w_last = dddeb.angle(&ddfin);
        return Ok(Some(Arc::new(Circle::from_circ(&ccc).into())));
    }

    Ok(None)
}

/// `ChFi3d_Spine`, ChFi3d_Builder_0.cxx line 890: a Bezier curve as the guideline of a corner, from the ends of the
/// guidelines of the fillets there. The vectors become those between its poles.
pub fn spine_curve(pd: &Pnt, vd: &mut Vec3, pf: &Pnt, vf: &mut Vec3, r: f64) -> Result<HCurve> {
    let fac = 0.5 * ((PI - unchecked::angle(vd, vf)) * 0.5).tan();
    vd.multiply(fac * r);
    let p2 = Pnt::new(pd.x() + vd.x(), pd.y() + vd.y(), pd.z() + vd.z());
    vf.multiply(fac * r);
    let p3 = Pnt::new(pf.x() + vf.x(), pf.y() + vf.y(), pf.z() + vf.z());
    Ok(Arc::new(BezierCurve::new(vec![*pd, p2, p3, *pf])?.into()))
}

/// `ChFi3d_IsInFront`, ChFi3d_Builder_0.cxx line 911: do two surfaces of two fillets face each other, that is, do their
/// lines on a common face cross? `visavis` says whether they have a common face.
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
    let isf1 = sens1 == 1;
    let isf2 = sens2 == 1;
    let (hfd1, hfd2) = (surf_data(cd1, i1)?, surf_data(cd2, i2)?);
    let (fd1, fd2) = (hfd1.get(), hfd2.get());
    let (cd1, cd2) = (cd1.get(), cd2.get());

    *visavis = false;
    let (mut u1, mut u2) = (0.0, 0.0);
    let (mut ss, mut ok) = (false, false);
    let (mut j1, mut j2) = (0, 0);
    let mut ff = Face::default();
    // The four pairs of sides that can lie on one face. The first one has a block of its own in the C++, which does
    // what the others do as long as nothing is found.
    for (kf1, kf2) in [(1, 1), (2, 1), (1, 2), (2, 2)] {
        if fd1.index(kf1) != fd2.index(kf2) {
            continue;
        }
        *jf1 = kf1;
        *jf2 = kf2;
        *face = topods::face(&dstr.shape(fd1.index(kf1), true))?;
        if face.is_null() {
            return Err(Error::NoSuchObject("ChFi3d_IsInFront : Trying to check orientation of NULL face"));
        }
        let or_save1 = cd1.orientation_on_s(kf1);
        let or_face1 = face.orientation();
        let or = or_face1;
        let or_save2 = cd2.orientation_on_s(kf2);
        let shape2 = dstr.shape(fd2.index(kf2), true);
        if shape2.is_null() {
            return Err(Error::NoSuchObject("ChFi3d_IsInFront : Trying to check orientation of NULL shape"));
        }
        let or_face2 = shape2.orientation();
        *visavis = true;
        *sameside = ch_fi3d::same_side(or, or_save1, or_save2, or_face1, or_face2)?;
        // The parameters of the other side are not used for orientation. This would raise problems
        let pref1 = fd1.interference(kf1).parameter(isf1);
        let pref2 = fd2.interference(kf2).parameter(isf2);
        let mut p2d = Pnt2d::default();
        if check2d_distance {
            p2d = brep_tool::parameters(vtx, face)?;
        }
        if int_traces(&hfd1, pref1, p1, kf1, sens1, &hfd2, pref2, p2, kf2, sens2, &p2d, check2d_distance, enlarge)? {
            let restore = ok
                && ((j1 == *jf1 && f64::from(sens1) * (*p1 - u1) > 0.0)
                    || (j2 == *jf2 && f64::from(sens2) * (*p2 - u2) > 0.0));
            ok = true;
            if restore {
                *p1 = u1;
                *p2 = u2;
                *sameside = ss;
                *jf1 = j1;
                *jf2 = j2;
                *face = ff.clone();
            } else {
                u1 = *p1;
                u2 = *p2;
                ss = *sameside;
                j1 = *jf1;
                j2 = *jf2;
                ff = face.clone();
            }
        }
        // the re-initialization is added in case p1,... take wrong values
        else if ok {
            *p1 = u1;
            *p2 = u2;
            *sameside = ss;
            *jf1 = j1;
            *jf2 = j2;
            *face = ff.clone();
        }
    }
    Ok(ok)
}

/// `recadre`, ChFi3d_Builder_0.cxx line 1224: a parameter of a periodic curve, or the one a period further, whichever is
/// nearer to `ref_`.
pub(crate) fn recadre(p: f64, ref_: f64, sens: i32, first: f64, last: f64) -> Result<f64> {
    let pp = p + if sens > 0 { first - last } else { last - first };
    Ok(if (pp - ref_).abs() < (p - ref_).abs() { pp } else { p })
}

/// `ChFi3d_IntTraces`, ChFi3d_Builder_0.cxx line 1236: where the lines of two fillets on a face cross. Of several
/// points the one is taken that lies nearest to `pref1` and `pref2`, or to `ref_p2d` when `check2d_distance` is set.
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
    // pcurves are enlarged to be sure that there is intersection
    // additionally all periodic curves are taken and points on
    // them are filtered using a specific criterion.
    struct Trace {
        c: Geom2dAdaptorCurve,
        isper: bool,
        first: f64,
        last: f64,
    }
    let trace = |fd: &HSurfData, jf: i32, delta: &mut f64| -> Result<Option<Trace>> {
        let fd = fd.get();
        let fi = fd.interference(jf);
        let first = fi.first_parameter();
        let last = fi.last_parameter();
        if (last - first) < precision::p_confusion() {
            return Ok(None);
        }
        if enlarge {
            *delta = f64::min(0.1, 0.05 * (last - first));
        }
        let Some(mut pcf) = fi.p_curve_on_face().cloned() else {
            return Ok(None);
        };
        let isper = pcf.is_periodic();
        let c = if isper {
            if let Curve2d::Trimmed(tr) = &*pcf {
                pcf = tr.basis_curve().clone();
            }
            Geom2dAdaptorCurve::new(&pcf)?
        } else {
            Geom2dAdaptorCurve::with_bounds(&pcf, first - *delta, last + *delta)?
        };
        Ok(Some(Trace { c, isper, first: pcf.first_parameter(), last: pcf.last_parameter() }))
    };
    let mut delta = 0.0;
    let Some(t1) = trace(fd1, jf1, &mut delta)? else { return Ok(false) };
    let Some(t2) = trace(fd2, jf2, &mut delta)? else { return Ok(false) };
    let recadre1 = |p: f64| recadre(p, pref1, sens1, t1.first, t1.last);
    let recadre2 = |p: f64| recadre(p, pref2, sens2, t2.first, t2.last);

    let mut intersection = GInter::new();
    let same = {
        let (fd1, fd2) = (fd1.get(), fd2.get());
        match (fd1.interference(jf1).p_curve_on_face(), fd2.interference(jf2).p_curve_on_face()) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            _ => false,
        }
    };
    let tol = precision::p_intersection();
    if same {
        let d = GInter::compute_domain(&t1.c, tol)?;
        intersection.perform_self_domain(&CurveTool(&t1.c), &d, tol, tol)?;
    } else {
        intersection.perform(&t1.c, &t2.c, tol, tol)?;
    }
    if !intersection.is_done() || intersection.is_empty()? {
        return Ok(false);
    }
    let nbpt = intersection.nb_points()?;
    if nbpt < 1 {
        return Ok(false);
    }
    // The criteria sets to filter the found points in a strict way
    // are missing. Two different criterions chosen somewhat randomly
    // are used :
    // - periodic curves : closest to the border.
    // - non-periodic curves : the closest to the left of 2 curves
    //                             modulo sens1 and sens2
    let int2d = intersection.point(1)?;
    let mut p2d = *int2d.value();
    *p1 = int2d.param_on_first();
    *p2 = int2d.param_on_second();
    if t1.isper {
        *p1 = recadre1(*p1)?;
    }
    if t2.isper {
        *p2 = recadre2(*p2)?;
    }
    for i in 2..=nbpt {
        let int2d = intersection.point(i)?;
        let (on1, on2, at) = (int2d.param_on_first(), int2d.param_on_second(), *int2d.value());
        let nearer = check2d_distance && ref_p2d.distance(&at) < ref_p2d.distance(&p2d);
        if t1.isper {
            let pp1 = recadre1(on1)?;
            if (pp1 - pref1).abs() < (*p1 - pref1).abs() {
                *p1 = pp1;
                *p2 = on2;
                p2d = at;
            } else if nearer {
                let mut pp2 = on2;
                if t2.isper {
                    pp2 = recadre2(pp2)?;
                }
                *p1 = pp1;
                *p2 = pp2;
                p2d = at;
            }
        } else if t2.isper {
            let pp2 = recadre2(on2)?;
            if (pp2 - pref2).abs() < (*p2 - pref2).abs() {
                *p2 = pp2;
                *p1 = on1;
                p2d = at;
            } else if nearer {
                *p1 = on1;
                *p2 = pp2;
                p2d = at;
            }
        } else if ((on1 - *p1) * f64::from(sens1) < 0.0 && (on2 - *p2) * f64::from(sens2) < 0.0)
            || ((on1 - pref1).abs() < (*p1 - pref1).abs() && (on2 - pref2).abs() < (*p2 - pref2).abs())
            || nearer
        {
            *p1 = on1;
            *p2 = on2;
            p2d = at;
        }
    }
    Ok(true)
}

/// `ChFi3d_Coefficient`, ChFi3d_Builder_0.cxx line 1453: the coordinates of a vector in the plane of two derivatives.
pub fn coefficient(v3d: &Vec3, d1u: &Vec3, d1v: &Vec3, du: &mut f64, dv: &mut f64) -> Result<()> {
    let aa = d1u.square_magnitude();
    let bb = d1u.dot(d1v);
    let cc = d1v.square_magnitude();
    let dd = d1u.dot(v3d);
    let ee = d1v.dot(v3d);
    let delta = aa * cc - bb * bb;
    *du = (dd * cc - ee * bb) / delta;
    *dv = (aa * ee - bb * dd) / delta;
    Ok(())
}

/// `ChFi3d_ReparamPcurv`, ChFi3d_Builder_0.cxx line 1474: gives a B-spline the range `uf`, `ul`. It loses its weights
/// with that, as in the C++.
pub fn reparam_pcurv(uf: f64, ul: f64, pcurv: &mut Option<HCurve2d>) -> Result<()> {
    let Some(the_pcurv) = pcurv.as_ref() else {
        return Ok(());
    };
    let upcf = the_pcurv.first_parameter();
    let upcl = the_pcurv.last_parameter();
    let mut basis = the_pcurv.clone();
    if let Curve2d::Trimmed(trpc) = &*basis {
        basis = trpc.basis_curve().clone();
    }
    let Curve2d::BSpline(pc) = &*basis else {
        return Ok(());
    };
    let mut pc = pc.clone();
    let differs = |a: f64, b: f64| (a - b).abs() > precision::p_confusion();
    if differs(upcf, pc.first_parameter()) || differs(upcl, pc.last_parameter()) {
        pc.segment(upcf, upcl, precision::p_confusion())?;
    }
    if differs(uf, pc.first_parameter()) || differs(ul, pc.last_parameter()) {
        let mut kn = pc.knots().to_vec();
        bsplclib::reparametrize(uf, ul, &mut kn);
        pc = BSplineCurve2d::new(pc.poles(), kn, pc.multiplicities().to_vec(), pc.degree(), false)?;
    }
    *pcurv = Some(Arc::new(pc.into()));
    Ok(())
}

/// `ChFi3d_ProjectPCurv`, ChFi3d_Builder_0.cxx line 1516: the curve of the parameters under a curve on a surface that is
/// no spline.
pub fn project_pcurv(
    h_cg: &CurveAdaptor,
    h_sg: &SurfaceAdaptor,
    pcurv: &mut Option<HCurve2d>,
    tol: f64,
    tolreached: &mut f64,
) -> Result<()> {
    let typ = h_sg.get_type()?;
    if typ != SurfaceType::BezierSurface && typ != SurfaceType::BSplineSurface {
        *pcurv = projected(h_cg, h_sg, tol, tolreached)?;
    }
    Ok(())
}

/// The part of `ChFi3d_ProjectPCurv` that works on every surface.
pub(crate) fn projected(
    h_cg: &CurveAdaptor,
    h_sg: &SurfaceAdaptor,
    tol: f64,
    tolreached: &mut f64,
) -> Result<Option<HCurve2d>> {
    let projc = ProjectedCurve::new(h_sg, h_cg, tol)?;
    *tolreached = projc.get_tolerance();
    Ok(match projc.get_type() {
        CurveType::Line => Some(Arc::new(Line2d::from_lin2d(&projc.line()?).into())),
        CurveType::Circle => Some(Arc::new(Circle2d::from_circ2d(&projc.circle()?).into())),
        CurveType::Ellipse => Some(Arc::new(Ellipse2d::from_elips2d(&projc.ellipse()?).into())),
        CurveType::Hyperbola => Some(Arc::new(Hyperbola2d::from_hypr2d(&projc.hyperbola()?).into())),
        CurveType::Parabola => Some(Arc::new(Parabola2d::from_parab2d(&projc.parabola()?).into())),
        CurveType::BezierCurve => projc.bezier()?,
        CurveType::BSplineCurve => projc.bspline()?,
        // The C++ throws Standard_NotImplemented: it is a failure of the projection, not a gap of the port.
        _ => return Err(Error::Construction("echec approximation de la pcurve ")),
    })
}

/// `ChFi3d_CheckSameParameter`, ChFi3d_Builder_0.cxx line 1567: do the curves run together within `tol3d` at 45
/// parameters? `tolreached` is twice the largest distance.
pub fn check_same_parameter(
    c3d: &CurveAdaptor,
    pcurv: &mut Option<HCurve2d>,
    s: &SurfaceAdaptor,
    tol3d: f64,
    tolreached: &mut f64,
) -> Result<bool> {
    let pcurv = there(pcurv.as_ref(), "ChFi3d_CheckSameParameter: no pcurve")?;
    *tolreached = 0.0;
    let f = c3d.first_parameter();
    let l = c3d.last_parameter();
    const NBP: i32 = 45;
    let step = 1.0 / f64::from(NBP - 1);
    for i in 0..NBP {
        let mut t = step * f64::from(i);
        t = (1.0 - t) * f + t * l;
        let uv = pcurv.value(t)?;
        let p_s = s.value(uv.x(), uv.y())?;
        let p_c = c3d.value(t)?;
        let d2 = p_s.square_distance(&p_c);
        *tolreached = tolreached.max(d2);
    }
    *tolreached = tolreached.sqrt();
    if *tolreached > tol3d {
        *tolreached *= 2.0;
        return Ok(false);
    }
    *tolreached *= 2.0;
    *tolreached = tolreached.max(precision::confusion());
    Ok(true)
}

/// `ChFi3d_SameParameter`, ChFi3d_Builder_0.cxx line 1604: makes the curve of the parameters run with the curve in space.
pub fn same_parameter(
    c3d: &CurveAdaptor,
    pcurv: &mut Option<HCurve2d>,
    s: &SurfaceAdaptor,
    tol3d: f64,
    tolreached: &mut f64,
) -> Result<bool> {
    if check_same_parameter(c3d, pcurv, s, tol3d, tolreached)? {
        return Ok(true);
    }
    let c2d = Geom2dAdaptorCurve::new(there(pcurv.as_ref(), "ChFi3d_SameParameter: no pcurve")?)?;
    let sp = SameParameter::with_adaptors(c3d.clone(), Curve2dAdaptor::Geom(c2d), s.clone(), tol3d)?;
    if sp.is_done() && !sp.is_same_parameter() {
        *pcurv = sp.curve2d().cloned();
    } else if !sp.is_done() && !sp.is_same_parameter() {
        return Ok(false);
    }
    *tolreached = sp.tol_reached();
    Ok(true)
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
    let hs = GeomAdaptorSurface::new(s)?.into();
    let hc = GeomAdaptorCurve::with_bounds(c3d, pardeb, parfin)?.into();
    same_parameter(&hc, pcurv, &hs, tol3d, tolreached)
}

/// `ChFi3d_ComputePCurv`, ChFi3d_Builder_0.cxx line 1650: a straight line as a B-spline that runs with a curve in space.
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
    compute_pcurv_uv(uv1, uv2, pcurv, pardeb, parfin, reverse)?;
    same_parameter(c3d, pcurv, s, tol3d, tolreached)?;
    Ok(())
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
    let hs = GeomAdaptorSurface::new(s)?.into();
    let hc = GeomAdaptorCurve::with_bounds(c3d, pardeb, parfin)?.into();
    compute_pcurv(&hc, uv1, uv2, pcurv, &hs, pardeb, parfin, tol3d, tolreached, reverse)
}

/// `ChFi3d_ComputePCurv`, ChFi3d_Builder_0.cxx line 1692: a straight line from `uv1` to `uv2` with a range. It is a line
/// where the range is the length along an axis, otherwise a B-spline of degree 1.
/// C++ defaults: `reverse = false`.
pub fn compute_pcurv_uv(
    uv1: &Pnt2d,
    uv2: &Pnt2d,
    pcurv: &mut Option<HCurve2d>,
    pardeb: f64,
    parfin: f64,
    reverse: bool,
) -> Result<()> {
    let tol = precision::p_confusion();
    let (p1, p2) = if !reverse { (*uv1, *uv2) } else { (*uv2, *uv1) };

    let same_x = (p1.x() - p2.x()).abs() <= tol;
    let same_y = (p1.y() - p2.y()).abs() <= tol;
    let range = parfin - pardeb;
    let c: Curve2d = if same_x && ((p2.y() - p1.y()) - range).abs() <= tol {
        Line2d::from_pnt_dir(Pnt2d::new(p1.x(), p1.y() - pardeb), gp2d::DY2D).into()
    } else if same_x && ((p1.y() - p2.y()) - range).abs() <= tol {
        Line2d::from_pnt_dir(Pnt2d::new(p1.x(), p1.y() + pardeb), gp2d::DY2D.reversed()).into()
    } else if same_y && ((p2.x() - p1.x()) - range).abs() <= tol {
        Line2d::from_pnt_dir(Pnt2d::new(p1.x() - pardeb, p1.y()), gp2d::DX2D).into()
    } else if same_y && ((p1.x() - p2.x()) - range).abs() <= tol {
        Line2d::from_pnt_dir(Pnt2d::new(p1.x() + pardeb, p1.y()), gp2d::DX2D.reversed()).into()
    } else {
        BSplineCurve2d::new(vec![p1, p2], vec![pardeb, parfin], vec![2, 2], 1, false)?.into()
    };
    *pcurv = Some(Arc::new(TrimmedCurve2d::with_defaults(c, pardeb, parfin)?.into()));
    Ok(())
}

/// `ChFi3d_mkbound`, ChFi3d_Builder_0.cxx line 1752: a border of a filling on a surface, with directions of the
/// parameters at both ends.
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
    let mut v1 = unchecked::dir2d(vfac1);
    if sens1 == 1 {
        v1.reverse();
    }
    let mut v2 = unchecked::dir2d(vfac2);
    if sens2 == 1 {
        v2.reverse();
    }
    // The C++ makes vectors of the directions to call the version with a surface.
    let c = there(
        build_pcurve_vec2d(fac, pfac1, &Vec2d::from_dir(&v1), pfac2, &Vec2d::from_dir(&v2), false)?,
        "ChFi3d_mkbound",
    )?;
    *curv = Some(c.clone());
    mkbound_curve(fac, &c, t3d, ta, false)
}

/// `ChFi3d_mkbound`, ChFi3d_Builder_0.cxx line 1779: the same with directions in space, which are turned round when
/// `sens1` or `sens2` is 1.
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
    if sens1 == 1 {
        v1.reverse();
    }
    if sens2 == 1 {
        v2.reverse();
    }
    let c = there(build_pcurve_vec(surf, p1, v1, p2, v2, false)?, "ChFi3d_mkbound")?;
    *curv = Some(c.clone());
    mkbound_curve(surf, &c, t3d, ta, false)
}

/// `ChFi3d_mkbound`, ChFi3d_Builder_0.cxx line 1804: a border that is a straight line of the parameters.
/// C++ defaults: `isfreeboundary = false`.
pub fn mkbound_geom(
    s: &HSurface,
    p1: &Pnt2d,
    p2: &Pnt2d,
    t3d: f64,
    ta: f64,
    isfreeboundary: bool,
) -> Result<HBoundary> {
    mkbound_points(&GeomAdaptorSurface::new(s)?.into(), p1, p2, t3d, ta, isfreeboundary)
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
    mkbound_points_curve(hs, &mut None, p1, p2, t3d, ta, isfreeboundary)
}

/// `ChFi3d_mkbound`, ChFi3d_Builder_0.cxx line 1833: a border on a surface; a free one does not lead the tangent planes.
/// C++ defaults: `isfreeboundary = false`.
pub fn mkbound_curve(
    hs: &SurfaceAdaptor,
    curv: &HCurve2d,
    t3d: f64,
    ta: f64,
    isfreeboundary: bool,
) -> Result<HBoundary> {
    let hc = Geom2dAdaptorCurve::new(curv)?;
    let con_s = CurveOnSurface::new(hc.into(), hs.clone())?;
    if isfreeboundary {
        return Ok(Handle::new(Boundary::simple(con_s.into(), t3d, ta)));
    }
    Ok(Handle::new(Boundary::with_surf(con_s, t3d, ta)))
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
    let c = segment(p1, p2)?;
    *curv = Some(c.clone());
    mkbound_curve(fac, &c, t3d, ta, isfreeboundary)
}

/// A straight line as a Bezier curve.
fn segment(p1: &Pnt2d, p2: &Pnt2d) -> Result<HCurve2d> {
    Ok(Arc::new(BezierCurve2d::new(vec![*p1, *p2])?.into()))
}

/// The cubic of `ChFi3d_BuildPCurve`, ChFi3d_Builder_0.cxx line 1868.
fn cubic(p1: &Pnt2d, d1: &mut Dir2d, p2: &Pnt2d, d2: &mut Dir2d, redresse: bool) -> Result<BezierCurve2d> {
    let vref = Vec2d::from_points(p1, p2);
    let dref = unchecked::dir2d(&vref);
    let mref = vref.magnitude();
    if redresse {
        if d1.dot(&dref) < 0.0 {
            d1.reverse();
        }
        if d2.dot(&dref) > 0.0 {
            d2.reverse();
        }
    }
    let mut lambda1 = f64::max(d2.dot(d1).abs(), dref.dot(d1).abs());
    lambda1 = f64::max(0.5 * mref * lambda1, 1.0e-5);
    let pol2 = Pnt2d::from_xy(p1.xy().added(d1.xy().multiplied(lambda1)));
    let mut lambda2 = f64::max(d1.dot(d2).abs(), dref.dot(d2).abs());
    lambda2 = f64::max(0.5 * mref * lambda2, 1.0e-5);
    let pol3 = Pnt2d::from_xy(p2.xy().added(d2.xy().multiplied(lambda2)));
    Ok(BezierCurve2d::new(vec![*p1, pol2, pol3, *p2])?)
}

/// `ChFi3d_BuildPCurve`, ChFi3d_Builder_0.cxx line 1868: a cubic between two points with directions at them, which are
/// turned towards each other when `redresse` is set.
/// C++ defaults: `redresse = true`.
pub fn build_pcurve_dir(
    p1: &Pnt2d,
    d1: &mut Dir2d,
    p2: &Pnt2d,
    d2: &mut Dir2d,
    redresse: bool,
) -> Result<Option<HCurve2d>> {
    Ok(Some(Arc::new(cubic(p1, d1, p2, d2, redresse)?.into())))
}

/// `ChFi3d_BuildPCurve`, ChFi3d_Builder_0.cxx line 1903: the cubic in parameters that are lengths on the surface.
/// C++ defaults: `redresse = false`.
pub fn build_pcurve_vec2d(
    surf: &SurfaceAdaptor,
    p1: &Pnt2d,
    v1: &Vec2d,
    p2: &Pnt2d,
    v2: &Vec2d,
    redresse: bool,
) -> Result<Option<HCurve2d>> {
    let ures = surf.u_resolution(1.0)?;
    let vres = surf.v_resolution(1.0)?;
    let invures = 1.0 / ures;
    let invvres = 1.0 / vres;
    let pp1 = Pnt2d::new(invures * p1.x(), invvres * p1.y());
    let pp2 = Pnt2d::new(invures * p2.x(), invvres * p2.y());
    let vv1 = Vec2d::new(invures * v1.x(), invvres * v1.y());
    let vv2 = Vec2d::new(invures * v2.x(), invvres * v2.y());
    let (mut d1, mut d2) = (unchecked::dir2d(&vv1), unchecked::dir2d(&vv2));
    let mut pc = cubic(&pp1, &mut d1, &pp2, &mut d2, redresse)?;
    for ip in 1..=pc.nb_poles() {
        let mut pol = pc.pole(ip)?;
        pol.set_x(ures * pol.x());
        pol.set_y(vres * pol.y());
        pc.set_pole(ip, pol)?;
    }
    Ok(Some(Arc::new(pc.into())))
}

/// `ChFi3d_BuildPCurve`, ChFi3d_Builder_0.cxx line 1940: the cubic with directions in space.
/// C++ defaults: `redresse = false`.
pub fn build_pcurve_vec(
    surf: &SurfaceAdaptor,
    p1: &Pnt2d,
    v1: &Vec3,
    p2: &Pnt2d,
    v2: &Vec3,
    redresse: bool,
) -> Result<Option<HCurve2d>> {
    let (mut du, mut dv) = (0.0, 0.0);
    let s1 = surf.d1(p1.x(), p1.y())?;
    coefficient(v1, &s1.d1u, &s1.d1v, &mut du, &mut dv)?;
    let mut vv1 = Vec2d::new(du, dv);
    let s2 = surf.d1(p2.x(), p2.y())?;
    coefficient(v2, &s2.d1u, &s2.d1v, &mut du, &mut dv)?;
    let mut vv2 = Vec2d::new(du, dv);
    let vref = Vec3::from_points(&s1.p, &s2.p);
    if redresse {
        if vref.dot(v1) < 0.0 {
            vv1.reverse();
        }
        if vref.dot(v2) > 0.0 {
            vv2.reverse();
        }
    }
    build_pcurve_vec2d(surf, p1, &vv1, p2, &vv2, false)
}

/// `ChFi3d_ComputeArete`, ChFi3d_Builder_0.cxx line 1986: the edge across a fillet between its two lines, in space and
/// on its surface:
///
/// ```text
/// first point on S1 ------ line on S1 ------ last point on S1
///        |                                          |
///      edge                 fillet                edge
///        |                                          |
/// first point on S2 ------ line on S2 ------ last point on S2
/// ```
///
/// `i_flag` = 0 makes both curves, > 0 the curve of the parameters alone, 2 with the parameters given.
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
    const NO_CURVE: &str = "ChFi3d_ComputeArete: no curve";
    *tolreached = tol3d;

    let iso_u = (uv1.x() - uv2.x()).abs() <= tol2d;
    if iso_u || (uv1.y() - uv2.y()).abs() <= tol2d {
        if i_flag == 0 {
            let mut c = if iso_u {
                *pardeb = uv1.y();
                *parfin = uv2.y();
                surf.u_iso(uv1.x())?
            } else {
                *pardeb = uv1.x();
                *parfin = uv2.x();
                surf.v_iso(uv1.y())?
            };
            if *pardeb > *parfin {
                *pardeb = c.reversed_parameter(*pardeb);
                *parfin = c.reversed_parameter(*parfin);
                c.reverse();
            }
            let mut c = Arc::new(c);
            if let Curve::Trimmed(tc) = &*c {
                c = tc.basis_curve().clone();
                if c.is_periodic() {
                    (*pardeb, *parfin) =
                        elclib::adjust_periodic(c.first_parameter(), c.last_parameter(), tol2d, *pardeb, *parfin);
                }
            }
            *c3d = Some(c);
        }
        if i_flag != 1 {
            let hs = GeomAdaptorSurface::new(surf)?.into();
            let hc = GeomAdaptorCurve::with_bounds(there(c3d.as_ref(), NO_CURVE)?, *pardeb, *parfin)?.into();
            compute_pcurv(&hc, uv1, uv2, pcurv, &hs, *pardeb, *parfin, tol3d, tolreached, false)?;
        } else {
            let d = unchecked::dir2d(&Vec2d::from_points(uv1, uv2));
            *pcurv = Some(Arc::new(Line2d::from_pnt_dir(*uv1, d).into()));
        }
    } else if i_flag == 0 {
        let pc = if p1.is_vertex() || p2.is_vertex() || !p1.is_on_arc() || !p2.is_on_arc() {
            // A straight line is constructed to avoid
            // arc and tangent.
            segment(uv1, uv2)?
        } else {
            let mut c1 = BRepAdaptorCurve::new(p1.arc()?)?;
            let vv1 = c1.d1(p1.parameter_on_arc()?)?.d1;
            c1.initialize(p2.arc()?)?;
            let vv2 = c1.d1(p2.parameter_on_arc()?)?.d1;
            let hs = GeomAdaptorSurface::new(surf)?.into();
            let pc = there(build_pcurve_vec(&hs, uv1, &vv1, uv2, &vv2, true)?, NO_CURVE)?;
            // There are some cases when PCurve constructed in this way
            // leaves the surface, in particular if it results from an
            // extension. A posteriori checking is required and if
            // the curve leaves the surface it is replaced by straight line UV1 UV2
            // non regarding the tangency with neighboring arcs!
            let mut bs = BndBox2d::default();
            let (umin, umax, vmin, vmax) = surf.bounds();
            bs.update(umin, vmin, umax, vmax);
            bs.set_gap(precision::p_confusion());
            let leaves = match &*pc {
                Curve2d::Bezier(b) => b.poles().iter().any(|p| bs.is_out_pnt(p)),
                _ => false,
            };
            if leaves {
                segment(uv1, uv2)?
            } else {
                pc
            }
        };
        *pcurv = Some(pc.clone());
        let ahc = Geom2dAdaptorCurve::new(&pc)?;
        let ahs = GeomAdaptorSurface::new(surf)?;
        let cs = CurveOnSurface::new(ahc.into(), ahs.into())?;
        *pardeb = cs.first_parameter();
        *parfin = cs.last_parameter();
        // GeomLib::BuildCurve3d leaves the curve as it is when it finds none.
        let built = geomlib::build_curve3d(tol3d, &cs, *pardeb, *parfin, GeomAbsShape::C1, 14, 30)?;
        *tolreached = built.max_deviation;
        if built.curve.is_some() {
            *c3d = built.curve;
        }
    } else {
        let hs = GeomAdaptorSurface::new(surf)?.into();
        let hc = GeomAdaptorCurve::with_bounds(there(c3d.as_ref(), NO_CURVE)?, *pardeb, *parfin)?.into();
        project_pcurv(&hc, &hs, pcurv, tol3d, tolreached)?;
        let pc = there(pcurv.as_mut(), NO_CURVE)?;
        let p2d = pc.value(*pardeb)?;
        if !uv1.is_equal(&p2d, precision::p_confusion()) {
            let v2d = Vec2d::from_points(&p2d, uv1);
            Arc::make_mut(pc).translate(&v2d)?;
        }
    }
    Ok(())
}

/// `ChFi3d_FilCurveInDS`, ChFi3d_Builder_0.cxx line 2158.
pub fn fil_curve_in_ds(icurv: i32, isurf: i32, pcurv: Option<&HCurve2d>, et: Orientation) -> Result<HInterference> {
    Ok(SurfaceCurveInterference::new(
        Transition::from_orientation(et),
        Kind::Surface,
        isurf,
        Kind::Curve,
        icurv,
        pcurv.cloned(),
    ))
}

/// `ChFi3d_TrsfTrans`, ChFi3d_Builder_0.cxx line 2176.
pub fn trsf_trans(t1: TypeTrans) -> Result<Orientation> {
    Ok(match t1 {
        TypeTrans::In => Orientation::Forward,
        TypeTrans::Out => Orientation::Reversed,
        _ => Orientation::Internal,
    })
}

/// `ChFi3d_FilCommonPoint`, ChFi3d_Builder_0.cxx line 2195: fills an end of a fillet from the end of the walk, with the
/// vertex and the edge that lie there.
pub fn fil_common_point(
    sp: &Extremity,
    trans_line: TypeTrans,
    start: bool,
    cp: &mut ChFiDSCommonPoint,
    tol: f64,
) -> Result<()> {
    let mut maxtol = tol.max(cp.tolerance());

    cp.set_point(sp.value()); // One starts with the point and the vector
    if sp.has_tangent() {
        if start {
            cp.set_vector(sp.tangent()?.reversed()); // The tangent is oriented to the exit
        } else {
            cp.set_vector(sp.tangent()?);
        }
    }

    cp.set_parameter(sp.parameter_on_guide()); // and the parameter of the spine

    if sp.is_vertex() {
        // the Vertex is loaded if required
        // (inside of a face)
        let hv = sp.vertex()?;
        let v = there(hv.vertex(), "ChFi3d_FilCommonPoint: not the vertex of a shape")?;

        cp.set_vertex(v.clone());
        let p = vertex_pnt(v)?;
        let dist = sp.value().distance(&p);
        maxtol = dist.max(maxtol);
        cp.set_point(p);

        // the sequence of arcs the information is known by thee vertex (ancestor)
        // in this case the transitions are not computed, it is done by this program
    }

    if sp.nb_point_on_rst() != 0 {
        //  An arc, and/or a vertex is loaded
        let pr = sp.point_on_rst(1)?;
        if let Some(e) = pr.arc().edge() {
            let (v0, v1) = top_exp::vertices(e, false);
            let (pv0, pv1) = (vertex_pnt(&v0)?, vertex_pnt(&v1)?);

            let dist_f = sp.value().distance(&pv0);
            let dist_l = sp.value().distance(&pv1);
            let (v_min, p_min, dist) = if dist_f < dist_l { (v0, pv0, dist_f) } else { (v1, pv1, dist_l) };

            let le_param_amoi;
            let tol_min = brep_tool::tolerance_vertex(&v_min);
            if dist <= maxtol + tol_min {
                // a preexisting vertex has been met
                cp.set_vertex(v_min.clone()); // the old vertex is loaded
                cp.set_point(p_min);
                maxtol = tol_min.max(maxtol);
                maxtol = dist.max(maxtol);
                le_param_amoi = vertex_parameter(&v_min, e)?;
            } else {
                // Creation of an arc only
                maxtol = brep_tool::tolerance_edge(e).max(maxtol);
                maxtol = sp.tolerance().max(maxtol);
                le_param_amoi = pr.parameter_on_arc();
            }

            // Definition of the arc
            let mut tr = trsf_trans(trans_line)?.compose(e.orientation());
            if start {
                tr = tr.reverse();
            }
            cp.set_arc(maxtol, e.clone(), le_param_amoi, tr);
        }
    }
    cp.set_tolerance(maxtol); // Finally, the tolerance.
    Ok(())
}

/// `ChFi3d_SolidIndex`, ChFi3d_Builder_0.cxx line 2302: the index of the solid, or else of the shell, that a spine runs on.
pub fn solid_index(
    sp: &HSpine,
    dstr: &DataStructure,
    map_e_so: &mut ChFiDSMap,
    map_e_sh: &mut ChFiDSMap,
) -> Result<i32> {
    let sp = sp.get();
    if sp.nb_edges() == 0 {
        return Err(Error::Construction("SolidIndex : Spine incomplete"));
    }
    let edref = sp.edges(1)?;
    let shellousolid = match map_e_so.find_from_key(edref)?.first() {
        Some(s) => s,
        None => there(map_e_sh.find_from_key(edref)?.first(), "ChFi3d_SolidIndex: an edge without a shell")?,
    };
    Ok(dstr.add_shape(shellousolid))
}

/// `ChFi3d_IndexPointInDS`, ChFi3d_Builder_0.cxx line 2327: puts a point into the data structure, or its vertex, which
/// moves to the point.
pub fn index_point_in_ds(p1: &ChFiDSCommonPoint, dstr: &DataStructure) -> Result<i32> {
    if p1.is_vertex() {
        BRepBuilder.update_vertex(p1.vertex()?, p1.point(), p1.tolerance())?;
        return Ok(dstr.add_shape(p1.vertex()?));
    }
    Ok(dstr.add_point(&DSPoint::new(*p1.point(), p1.tolerance())))
}

/// `ChFi3d_FilPointInDS`, ChFi3d_Builder_0.cxx line 2343.
/// C++ defaults: `is_vertex = false`.
pub fn fil_point_in_ds(et: Orientation, ic: i32, ip: i32, par: f64, is_vertex: bool) -> Result<HInterference> {
    let kind = if is_vertex { Kind::Vertex } else { Kind::Point };
    Ok(CurvePointInterference::new(Transition::from_orientation(et), Kind::Curve, ic, kind, ip, par))
}

/// `ChFi3d_FilVertexInDS`, ChFi3d_Builder_0.cxx line 2373.
pub fn fil_vertex_in_ds(et: Orientation, ic: i32, ip: i32, par: f64) -> Result<HInterference> {
    fil_point_in_ds(et, ic, ip, par, true)
}

/// `ChFi3d_Orientation`, ChFi3d_Builder_0.cxx line 2395: the orientation of the first interference in a list between two
/// indices. A point and a vertex can have the same index: `aprendre` makes it look at which of them it is.
/// C++ defaults: `isvertex = false`, `aprendre = false`.
pub(crate) fn orientation_in_list(
    li: &[HInterference],
    igros: i32,
    ipetit: i32,
    or: &mut Orientation,
    isvertex: bool,
    aprendre: bool,
) -> Result<bool> {
    let typepetit = if isvertex { Kind::Vertex } else { Kind::Point };
    for cur in li {
        let cur = cur.get();
        let (gk, g, _, s) = cur.gkgsks();
        if s == igros && g == ipetit && (!aprendre || gk == typepetit) {
            *or = cur.transition().orientation(State::In);
            return Ok(true);
        }
    }
    Ok(false)
}

/// `ChFi3d_Contains`, ChFi3d_Builder_0.cxx line 2447: is there such an interference already?
/// C++ defaults: `isvertex = false`, `aprendre = false`.
pub(crate) fn contains_in_list(
    li: &[HInterference],
    igros: i32,
    ipetit: i32,
    isvertex: bool,
    aprendre: bool,
) -> Result<bool> {
    orientation_in_list(li, igros, ipetit, &mut Orientation::Forward, isvertex, aprendre)
}

/// `QueryAddVertexInEdge`, ChFi3d_Builder_0.cxx line 2459: adds the end of an edge, unless it is in the list.
pub(crate) fn query_add_vertex_in_edge(
    li: &mut Vec<HInterference>,
    ic: i32,
    iv: i32,
    par: f64,
    or: Orientation,
) -> Result<()> {
    for cur in li.iter() {
        let cur = cur.get();
        if let Some(cpi) = cur.as_curve_point() {
            if iv == cur.geometry()
                && cur.geometry_type() == Kind::Vertex
                && or == cur.transition().orientation(State::In)
                && (par - cpi.parameter()).abs() < 1.0e-10
            {
                return Ok(());
            }
        }
    }
    li.push(fil_vertex_in_ds(or, ic, iv, par)?);
    Ok(())
}

/// `CutEdge`, ChFi3d_Builder_0.cxx line 2490: cuts the edge that a fillet runs along on the side `ons`, at its vertex `v`.
/// The C++ has a flag that it does not use.
pub(crate) fn cut_edge(v: &Vertex, sd: &HSurfData, dstr: &DataStructure, ons: i32) -> Result<()> {
    let sd = sd.get();
    if !sd.is_on_curve(ons) {
        return Ok(());
    }
    let ic = sd.index_of_c(ons);
    let iv = dstr.add_shape(v);
    let mut li = dstr.change_shape_interferences(ic, |li| li.clone())?;
    let e = topods::edge(&dstr.shape(ic, true))?.oriented(Orientation::Forward);

    // process them checking that it has not been done already.
    let mut ex = Explorer::find(&e, ShapeEnum::Vertex);
    while ex.more() {
        occt_parallel::tick();
        let vv = topods::vertex(ex.current())?;
        if vv.is_same(v) {
            let or = vv.orientation().reverse();
            let par = vertex_parameter(&vv, &e)?;
            query_add_vertex_in_edge(&mut li, ic, iv, par, or)?;
        }
        ex.next();
    }
    Ok(dstr.change_shape_interferences(ic, |l| *l = li)?)
}

/// `findIndexPoint`, ChFi3d_Builder_0.cxx line 2525: the index of the point that ends a curve on the surface `fd` and
/// lies at its last point on the side `on_s`.
pub(crate) fn find_index_point(dstr: &DataStructure, fd: &HSurfData, on_s: i32, ipoin: &mut i32) -> Result<bool> {
    *ipoin = 0;
    let fd = fd.get();
    let p = *fd.vertex(false, on_s).point();

    for sci in dstr.surface_interferences(fd.surf()) {
        let sci = sci.get();
        if sci.as_surface_curve().is_none() {
            continue;
        }
        for cpi in dstr.curve_interferences(sci.geometry()) {
            let cpi = cpi.get();
            if cpi.as_curve_point().is_none() {
                continue;
            }
            let i_point = cpi.geometry();
            let tp = dstr.point(i_point)?;
            if p.is_equal(tp.point(), tp.tolerance()) {
                *ipoin = i_point;
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// How a vertex lies in an edge oriented forward: `Forward` when it is not in the edge.
pub(crate) fn orientation_in_edge(v: &Vertex, e: &Edge) -> Orientation {
    let mut ex = Explorer::find(&e.oriented(Orientation::Forward), ShapeEnum::Vertex);
    while ex.more() {
        occt_parallel::tick();
        if v.is_same(ex.current()) {
            return ex.current().orientation();
        }
        ex.next();
    }
    Orientation::Forward
}

/// `ChFi3d_FilDS`, ChFi3d_Builder_0.cxx line 2567: puts all surfaces of a stripe into the data structure, with their
/// curves, points, and what these cut. `reglist` gets the smooth joints.
pub fn fil_ds(
    solid_index: i32,
    cor_dat: &HStripe,
    dstr: &DataStructure,
    reglist: &mut Vec<ChFiDSRegul>,
    tol3d: f64,
    tol2d: f64,
) -> Result<()> {
    const NO_SPINE: &str = "ChFi3d_FilDS: no spine";
    let cor_dat = cor_dat.get();
    let spine = cor_dat.spine().map(|s| s.get());
    let closed = spine.as_ref().is_some_and(|s| s.is_periodic());
    let mut degene = false;
    let mut is_vertex1 = false;
    let mut is_vertex2 = false;
    let mut singulier_en_bout = false;
    let seq_fil = cor_dat.set_of_surf_data();
    let len = seq_fil.len();
    let (Some(first_fd), Some(last_fd)) = (seq_fil.first(), seq_fil.last()) else {
        return Ok(());
    };
    let mut ipoin1 = cor_dat.index_point(true, 1);
    let mut ipoin2 = cor_dat.index_point(true, 2);
    let mut num_edge = 1;
    let mut boutde_vtx = Vertex::default();
    let mut icurv = 0;
    let (mut iarc1, mut iarc2) = (0, 0);
    let mut trafil1 = Orientation::Forward;
    let mut trafil2 = Orientation::Forward;
    let (mut pardeb, mut parfin) = (0.0, 0.0);
    let mut p_curv: Option<HCurve2d> = None;

    let mut regcout = ChFiDSRegul::new(); // for closed and tangent CD
    let mut regfilfil = ChFiDSRegul::new(); // for connections Surf/Surf

    let mut v3 = ChFiDSCommonPoint::new();
    let mut v4 = ChFiDSCommonPoint::new();

    // Nullify degenerated ChFi/Faces interferences, eap occ293
    if len > 1 {
        for (j, h_fd) in seq_fil.iter().enumerate() {
            for on_s in 1..=2 {
                let fd = h_fd.get();
                let fi = fd.interference(on_s);
                let ic_fil = fi.line_index();
                if ic_fil == 0 {
                    continue;
                }
                let fi_len = (fi.first_parameter() - fi.last_parameter()).abs();
                if fi_len > precision::p_confusion() {
                    continue;
                }
                dstr.change_curve(ic_fil, |cc| *cc.change_curve() = None);

                // care of CommonPoint, eap occ354
                if j != 0 && j + 1 != len {
                    continue;
                }
                let isfirst = j == 0;
                let neighbour = &seq_fil[if isfirst { 1 } else { j - 1 }];
                if fd.vertex(isfirst, on_s).is_on_arc() && neighbour.get().vertex(isfirst, on_s).is_on_arc() {
                    let p = *fd.vertex(!isfirst, on_s).point();
                    neighbour.change(|n| {
                        let cp1 = n.change_vertex(isfirst, on_s);
                        cp1.reset();
                        cp1.set_point(p);
                    });
                    h_fd.change(|f| f.change_vertex(!isfirst, on_s).reset());
                }
            }
        }
    }

    // Cuts an edge of the spine at a vertex where the fillet ends in a point.
    let cut_spine = |arcspine: &Edge, i_arcspine: i32, i_vtx: i32, v: &Vertex, o_vtx: Orientation| -> Result<()> {
        let par_vtx = vertex_parameter(v, arcspine)?;
        let interfv = fil_vertex_in_ds(o_vtx.reverse(), i_arcspine, i_vtx, par_vtx)?;
        Ok(dstr.change_shape_interferences(i_arcspine, |l| l.push(interfv))?)
    };

    for (j0, h_fd) in seq_fil.iter().enumerate() {
        let j = j0 as i32 + 1;
        let nb = len as i32;
        let fd = h_fd.get();
        let isurf = fd.surf();
        let mut ishape1 = fd.index_of_s1();
        let mut ishape2 = fd.index_of_s2();

        // eap, Apr 29 2002, occ 293
        // now IsInDS() returns nb of surfaces at end being in DS;
        // vars showing which end is in DS
        let mut is_in_ds1 = false;
        let mut is_in_ds2 = false;
        if j <= cor_dat.is_in_ds(true) {
            is_in_ds1 = true;
            is_in_ds2 = j < cor_dat.is_in_ds(true);
        }
        if nb - j < cor_dat.is_in_ds(false) {
            is_in_ds2 = true;
            is_in_ds1 = is_in_ds1 || nb - j + 1 < cor_dat.is_in_ds(false);
        }

        // creation of SolidSurfaceInterference
        let ssi = SolidSurfaceInterference::new(
            Transition::from_orientation(fd.orientation()),
            Kind::Solid,
            solid_index,
            Kind::Surface,
            isurf,
        );
        dstr.change_shape_interferences(solid_index, |l| l.push(ssi))?;

        let fi1 = fd.interference_on_s1();
        let fi2 = fd.interference_on_s2();
        let v1 = fd.vertex_first_on_s1();
        let v2 = fd.vertex_first_on_s2();

        // Processing to manage double interferences
        if j > 1 {
            let again = |v: &ChFiDSCommonPoint, before: &ChFiDSCommonPoint, iarc: i32, ipoin: i32| -> Result<()> {
                if v.is_on_arc()
                    && before.is_on_arc()
                    && v.arc()?.is_same(before.arc()?)
                    && contains_in_list(&dstr.shape_interferences(iarc, true)?, iarc, ipoin, false, false)?
                    && v.transition_on_arc()? != before.transition_on_arc()?
                {
                    let interfp = fil_point_in_ds(v.transition_on_arc()?, iarc, ipoin, v.parameter_on_arc()?, false)?;
                    dstr.change_shape_interferences_of(v.arc()?, |l| l.push(interfp));
                }
                Ok(())
            };
            again(v1, &v3, iarc1, ipoin1)?;
            again(v2, &v4, iarc2, ipoin2)?;
        }

        v3 = fd.vertex_last_on_s1().clone();
        v4 = fd.vertex_last_on_s2().clone();

        // The orientation of a face or of a surface that is new; without one it stays that of the surface before.
        let orientation_of = |ishape: i32, trafil: &mut Orientation| -> Result<()> {
            if ishape > 0 {
                *trafil = dstr.shape(ishape, true).orientation();
            } else {
                let li = dstr.change_shape_interferences(solid_index, |l| l.clone())?;
                orientation_in_list(&li, solid_index, -ishape, trafil, false, false)?;
            }
            Ok(())
        };
        if ishape1 != 0 {
            orientation_of(ishape1, &mut trafil1)?;
            trafil1 = trafil1.compose(fd.orientation());
            trafil1 = fi1.transition().reverse().compose(trafil1);
            trafil2 = trafil1.reverse();
        } else {
            orientation_of(ishape2, &mut trafil2)?;
            trafil2 = trafil2.compose(fd.orientation());
            trafil2 = fi2.transition().reverse().compose(trafil2);
            trafil1 = trafil2.reverse();
        }

        let mut et1 = trafil1.reverse();

        // A small paragraph to process contacts of edges, which touch
        // a vertex of the obstacle.
        for (v, on_curve, ons) in [
            (v1, fd.is_on_curve1(), 1),
            (v2, fd.is_on_curve2(), 2),
            (&v3, fd.is_on_curve1(), 1),
            (&v4, fd.is_on_curve2(), 2),
        ] {
            if v.is_vertex() && on_curve {
                cut_edge(v.vertex()?, h_fd, dstr, ons)?;
            }
        }

        // The curve across the fillet at one of its ends, from the stripe: its ends, and its interference with the
        // surface.
        let end_of_stripe = |first: bool,
                             icurv: i32,
                             p_curv: Option<&HCurve2d>,
                             (pardeb, parfin): (f64, f64),
                             (ipoin1, is_vertex1): (i32, bool),
                             (ipoin2, is_vertex2): (i32, bool),
                             et1: Orientation|
         -> Result<()> {
            if dstr.curve_interferences(icurv).is_empty() {
                let (a, b) = if cor_dat.orientation_curve(first) == Orientation::Reversed {
                    (
                        fil_point_in_ds(Orientation::Reversed, icurv, ipoin1, parfin, is_vertex1)?,
                        fil_point_in_ds(Orientation::Forward, icurv, ipoin2, pardeb, is_vertex2)?,
                    )
                } else {
                    (
                        fil_point_in_ds(Orientation::Forward, icurv, ipoin1, pardeb, is_vertex1)?,
                        fil_point_in_ds(Orientation::Reversed, icurv, ipoin2, parfin, is_vertex2)?,
                    )
                };
                dstr.change_curve_interferences(icurv, |l| l.extend([a, b]));
            }
            let interfc1 = fil_curve_in_ds(icurv, isurf, p_curv, et1)?;
            dstr.change_surface_interferences(isurf, |l| l.push(interfc1.clone()));
            if ipoin1 == ipoin2 {
                dstr.change_curve(icurv, |t| {
                    *t.change_curve() = None;
                    t.set_sci(Some(interfc1), None);
                });
            }
            Ok(())
        };

        if j == 1 {
            is_vertex1 = v1.is_vertex();
            is_vertex2 = v2.is_vertex();
            singulier_en_bout = v1.point().is_equal(v2.point(), 0.0);

            if singulier_en_bout {
                // Queue de Billard
                if v1.is_vertex() && v2.is_vertex() {
                    is_vertex1 = true;
                    is_vertex2 = true; // caution...
                    // The edge is removed from spine starting on this vertex.
                    let arcspine = there(spine.as_ref(), NO_SPINE)?.edges(1)?.clone();
                    boutde_vtx = v1.vertex()?.clone();
                    let i_arcspine = dstr.add_shape(&arcspine);
                    let i_vtx = cor_dat.index_point(true, 1);
                    let o_vtx = orientation_in_edge(&boutde_vtx, &arcspine);
                    cut_spine(&arcspine, i_arcspine, i_vtx, &boutde_vtx, o_vtx)?;
                }
            } else {
                let start = |v: &ChFiDSCommonPoint, iarc: &mut i32, ipoin: i32, is_vertex: bool| -> Result<()> {
                    if v.is_on_arc() {
                        *iarc = dstr.add_shape(v.arc()?);
                        if !contains_in_list(&dstr.shape_interferences(*iarc, true)?, *iarc, ipoin, false, false)? {
                            let interfp =
                                fil_point_in_ds(v.transition_on_arc()?, *iarc, ipoin, v.parameter_on_arc()?, is_vertex)?;
                            dstr.change_shape_interferences_of(v.arc()?, |l| l.push(interfp));
                        }
                    }
                    Ok(())
                };
                start(v1, &mut iarc1, ipoin1, is_vertex1)?;
                start(v2, &mut iarc2, ipoin2, is_vertex2)?;
            }

            if !is_in_ds1 {
                et1 = et1.compose(cor_dat.orientation_curve(true));
                icurv = cor_dat.curve(true);
                if closed && !singulier_en_bout {
                    regcout.set_curve(icurv);
                    regcout.set_s1(isurf, false);
                }
                p_curv = cor_dat.p_curve(true).cloned();
                (pardeb, parfin) = cor_dat.parameters(true);
                end_of_stripe(
                    true,
                    icurv,
                    p_curv.as_ref(),
                    (pardeb, parfin),
                    (ipoin1, is_vertex1),
                    (ipoin2, is_vertex2),
                    et1,
                )?;
            }
        }
        // End of the Initial Processing (j==1)
        else {
            // ---- Interference between Fillets ------
            if !is_in_ds1 {
                // eap, Apr 29 2002, occ 293
                if degene && is_vertex1 {
                    // The edge is removed from the spine starting on this vertex.
                    num_edge += 1; // The previous edge of the vertex has already been found.
                    // Past the end of the spine the C++ gets the last edge.
                    let spine = there(spine.as_ref(), NO_SPINE)?;
                    let arcspine = spine.edges(num_edge.min(spine.nb_edges()))?.clone();
                    let i_arcspine = dstr.add_shape(&arcspine);
                    let i_vtx = dstr.add_shape(&boutde_vtx);
                    let o_vtx = orientation_in_edge(&boutde_vtx, &arcspine);
                    cut_spine(&arcspine, i_arcspine, i_vtx, &boutde_vtx, o_vtx)?;
                } // End of the removal

                let uv1 = on_surf(fi1)?.value(fi1.first_parameter())?;
                let uv2 = on_surf(fi2)?.value(fi2.first_parameter())?;
                if degene {
                    // pcurve is associated via SCI to TopOpeBRepDSCurve.
                    compute_pcurv_uv(&uv1, &uv2, &mut p_curv, pardeb, parfin, false)?;
                    let interfc1 = fil_curve_in_ds(icurv, isurf, p_curv.as_ref(), et1)?;
                    dstr.change_surface_interferences(isurf, |l| l.push(interfc1.clone()));
                    dstr.change_curve(icurv, |t| {
                        *t.change_curve() = None;
                        t.set_sci(Some(interfc1), None);
                    });
                } else {
                    regfilfil.set_s2(isurf, false);
                    reglist.push(regfilfil);
                    let mut tolreached = 0.0;
                    let t_curv = dstr.curve(icurv);
                    compute_pcurv_geom(
                        there(t_curv.curve(), "ChFi3d_FilDS: no curve between two surfaces")?,
                        &uv1,
                        &uv2,
                        &mut p_curv,
                        &ds_surface(dstr, isurf)?,
                        pardeb,
                        parfin,
                        tol3d,
                        &mut tolreached,
                        false,
                    )?;
                    dstr.change_curve(icurv, |t| t.set_tolerance(t.tolerance().max(tolreached)));
                    let interfc1 = fil_curve_in_ds(icurv, isurf, p_curv.as_ref(), et1)?;
                    dstr.change_surface_interferences(isurf, |l| l.push(interfc1));
                }
            }
        } // End of Interference between fillets

        // ---- Interference Fillets / Faces
        for on_s in 1..=2 {
            // For the second side, the last point on the first one.
            let pinch = (ipoin1, is_vertex1);
            let (fi, trafil) = if on_s == 1 { (fi1, trafil1) } else { (fi2, trafil2) };
            let (ishape, ipoin_s, is_vertex_s) = if on_s == 1 {
                (&mut ishape1, &mut ipoin1, &mut is_vertex1)
            } else {
                (&mut ishape2, &mut ipoin2, &mut is_vertex2)
            };
            let ic_fil = fi.line_index();
            if ic_fil == 0 {
                continue;
            }
            let interfc = fil_curve_in_ds(ic_fil, isurf, fi.p_curve_on_surf(), trafil)?;
            dstr.change_surface_interferences(isurf, |l| l.push(interfc.clone()));
            // Case of degenerated edge : pcurve is associated via SCI
            // to TopOpeBRepDSCurve.
            if dstr.curve(ic_fil).curve().is_none() {
                dstr.change_curve(ic_fil, |cc| cc.set_sci(Some(interfc), None));
            } else {
                let mut regon = ChFiDSRegul::new();
                regon.set_curve(ic_fil);
                regon.set_s1(isurf, false);
                if *ishape < 0 {
                    *ishape = -*ishape;
                    regon.set_s2(*ishape, false);
                    let interfc = fil_curve_in_ds(ic_fil, *ishape, fi.p_curve_on_face(), fi.transition())?;
                    dstr.change_surface_interferences(*ishape, |l| l.push(interfc));
                } else if *ishape > 0 {
                    regon.set_s2(*ishape, true);
                    let interfc = fil_curve_in_ds(ic_fil, *ishape, fi.p_curve_on_face(), fi.transition())?;
                    dstr.change_shape_interferences(*ishape, |l| l.push(interfc))?;
                }
                reglist.push(regon);
            }
            // Indice and type of the point at End
            let mut ipoin = 0;
            let last_vertex = fd.vertex(false, on_s);
            let first_of_all = first_fd.get();
            let last_of_all = last_fd.get();
            let mut is_vertex = last_vertex.is_vertex();
            if j == nb {
                ipoin = cor_dat.index_point(false, on_s);
            } else if j == nb - 1 && dstr.curve(last_of_all.interference(on_s).line_index()).curve().is_none() {
                if closed {
                    ipoin = cor_dat.index_point(true, on_s);
                    is_vertex = first_of_all.vertex(true, on_s).is_vertex();
                } else {
                    ipoin = cor_dat.index_point(false, on_s);
                    is_vertex = last_of_all.vertex(false, on_s).is_vertex();
                }
            } else if dstr.curve(ic_fil).curve().is_none() {
                // Rotation !!
                ipoin = *ipoin_s;
                is_vertex = *is_vertex_s;
            } else if on_s == 2 && last_vertex.point().is_equal(fd.vertex_last_on_s1().point(), 0.0) {
                // Pinch !!
                (ipoin, is_vertex) = pinch;
            } else if (j == 1 || j == nb - 1)
                && (last_vertex.point().is_equal(first_of_all.vertex(true, on_s).point(), 1.0e-7)
                    || last_vertex.point().is_equal(last_of_all.vertex(false, on_s).point(), 1.0e-7))
            {
                // Case of SurfData cut in "Triangular" way.
                ipoin = cor_dat.index_point(false, on_s);

                // eap, Apr 29 2002, occ 293
            } else if is_in_ds2 && find_index_point(dstr, h_fd, on_s, &mut ipoin)? {
            } else {
                ipoin = index_point_in_ds(last_vertex, dstr)?;
            }

            if !contains_in_list(&dstr.curve_interferences(ic_fil), ic_fil, *ipoin_s, false, false)? {
                let interfp =
                    fil_point_in_ds(Orientation::Forward, ic_fil, *ipoin_s, fi.first_parameter(), *is_vertex_s)?;
                dstr.change_curve_interferences(ic_fil, |l| l.push(interfp));
            }
            if ipoin == *ipoin_s || !contains_in_list(&dstr.curve_interferences(ic_fil), ic_fil, ipoin, false, false)? {
                let interfp = fil_point_in_ds(Orientation::Reversed, ic_fil, ipoin, fi.last_parameter(), is_vertex)?;
                dstr.change_curve_interferences(ic_fil, |l| l.push(interfp));
            }
            *ipoin_s = ipoin;
            *is_vertex_s = is_vertex;
        }

        et1 = trafil1;
        if j == nb {
            if !is_in_ds2 {
                icurv = cor_dat.curve(false);
                if closed && !singulier_en_bout && ipoin1 != ipoin2 {
                    regcout.set_s2(isurf, false);
                    reglist.push(regcout);
                }
                p_curv = cor_dat.p_curve(false).cloned();
                et1 = et1.compose(cor_dat.orientation_curve(false));
                (pardeb, parfin) = cor_dat.parameters(false);
                end_of_stripe(
                    false,
                    icurv,
                    p_curv.as_ref(),
                    (pardeb, parfin),
                    (ipoin1, is_vertex1),
                    (ipoin2, is_vertex2),
                    et1,
                )?;
            }
        } else {
            // eap, Apr 29 2002, occ 293
            if !is_in_ds2 {
                let mut c3d = None;
                let mut tolreached = 0.0;
                compute_arete(
                    fd.vertex_last_on_s1(),
                    &on_surf(fi1)?.value(fi1.last_parameter())?,
                    fd.vertex_last_on_s2(),
                    &on_surf(fi2)?.value(fi2.last_parameter())?,
                    &ds_surface(dstr, isurf)?,
                    &mut c3d,
                    &mut p_curv,
                    &mut pardeb,
                    &mut parfin,
                    tol3d,
                    tol2d,
                    &mut tolreached,
                    0,
                )?;
                icurv = dstr.add_curve(&mut DSCurve::new(c3d, tolreached, false));
                regfilfil.set_curve(icurv);
                regfilfil.set_s1(isurf, false);
                let interfp5 = fil_point_in_ds(Orientation::Forward, icurv, ipoin1, pardeb, is_vertex1)?;
                let interfp6 = fil_point_in_ds(Orientation::Reversed, icurv, ipoin2, parfin, is_vertex2)?;
                dstr.change_curve_interferences(icurv, |l| l.extend([interfp5, interfp6]));
                let interfc1 = fil_curve_in_ds(icurv, isurf, p_curv.as_ref(), et1)?;
                dstr.change_surface_interferences(isurf, |l| l.push(interfc1));
            }
        }

        degene = v3.point().is_equal(v4.point(), 0.0);

        // Processing of degenerated case
        if degene {
            // Queue de Billard
            if v3.is_vertex() && v4.is_vertex() {
                // The edge of the spine starting on this vertex is removed.
                let spine = there(spine.as_ref(), NO_SPINE)?;
                let mut trouve = false;
                let mut arcspine = Edge::default();
                let mut o_vtx = Orientation::Forward;
                boutde_vtx = v3.vertex()?.clone();

                while num_edge <= spine.nb_edges() && !trouve {
                    occt_parallel::tick();
                    arcspine = spine.edges(num_edge)?.clone();
                    let mut ex = Explorer::find(&arcspine.oriented(Orientation::Forward), ShapeEnum::Vertex);
                    while ex.more() && !trouve {
                        occt_parallel::tick();
                        if boutde_vtx.is_same(ex.current()) {
                            o_vtx = ex.current().orientation();
                            trouve = !(closed && num_edge == 1) || spine.nb_edges() == 1;
                        }
                        ex.next();
                    }
                    if !trouve {
                        num_edge += 1; // Go to the next edge
                    }
                }
                let i_arcspine = dstr.add_shape(&arcspine);
                let i_vtx = if j == nb { cor_dat.index_point(false, 1) } else { dstr.add_shape(&boutde_vtx) };
                cut_spine(&arcspine, i_arcspine, i_vtx, &boutde_vtx, o_vtx)?;
            }
        }
        // end of degenerated case
        else if !closed || j != nb {
            // Processing of interference Point / Edges
            let end = |v: &ChFiDSCommonPoint, on_curve: bool, iarc: &mut i32, ipoin: i32| -> Result<()> {
                if v.is_on_arc() && !(v.is_vertex() && on_curve) {
                    *iarc = dstr.add_shape(v.arc()?);
                    if !contains_in_list(&dstr.shape_interferences(*iarc, true)?, *iarc, ipoin, v.is_vertex(), true)? {
                        let interfpp =
                            fil_point_in_ds(v.transition_on_arc()?, *iarc, ipoin, v.parameter_on_arc()?, v.is_vertex())?;
                        dstr.change_shape_interferences_of(v.arc()?, |l| l.push(interfpp));
                    }
                }
                Ok(())
            };
            end(&v3, fd.is_on_curve1(), &mut iarc1, ipoin1)?;
            end(&v4, fd.is_on_curve2(), &mut iarc2, ipoin2)?;
        }
    }
    Ok(())
}

/// `IsEqual(Value1, Value2)` of `Standard_Real.hxx`.
pub(crate) fn is_equal(a: f64, b: f64) -> bool {
    (a - b).abs() < precision::REAL_SMALL
}

/// `ChFi3d_StripeEdgeInter`, ChFi3d_Builder_0.cxx line 3354: an error when the lines of two stripes cross on a face. The
/// result would be bad, so it is better to quit.
pub fn stripe_edge_inter(the_stripe1: &HStripe, the_stripe2: &HStripe, _dstr: &DataStructure, tol2d: f64) -> Result<()> {
    let (st1, st2) = (the_stripe1.get(), the_stripe2.get());
    // Do not check the stripeshaving common corner points
    for i_sur1 in 1..=2 {
        for i_sur2 in 1..=2 {
            for (first1, first2) in [(false, false), (false, true), (true, false), (true, true)] {
                if st1.index_point(first1, i_sur1) == st2.index_point(first2, i_sur2) {
                    return Ok(());
                }
            }
        }
    }

    let mut an_intersector = GInter::new();
    // Loop on parts of the first stripe
    for a_dat1 in st1.set_of_surf_data() {
        let a_dat1 = a_dat1.get();
        let ishape11 = a_dat1.index_of_s1();
        let ishape12 = a_dat1.index_of_s2();
        // Loop on parts of the second stripe
        for a_dat2 in st2.set_of_surf_data() {
            let a_dat2 = a_dat2.get();
            let ishape21 = a_dat2.index_of_s1();
            let ishape22 = a_dat2.index_of_s2();

            // Find those FaceInterferences able to intersect
            let (a_fi1, a_fi2) = if ishape11 == ishape21 {
                (a_dat1.interference_on_s1(), a_dat2.interference_on_s1())
            } else if ishape11 == ishape22 {
                (a_dat1.interference_on_s1(), a_dat2.interference_on_s2())
            } else if ishape12 == ishape21 {
                (a_dat1.interference_on_s2(), a_dat2.interference_on_s1())
            } else if ishape12 == ishape22 {
                (a_dat1.interference_on_s2(), a_dat2.interference_on_s2())
            } else {
                // No common faces
                continue;
            };

            let (Some(pc1), Some(pc2)) = (a_fi1.p_curve_on_face(), a_fi2.p_curve_on_face()) else {
                continue;
            };
            if is_equal(a_fi1.first_parameter(), a_fi1.last_parameter())
                || is_equal(a_fi2.first_parameter(), a_fi2.last_parameter())
            {
                // Do not waste time on degenerates
                continue;
            }
            // Examine for intersections
            let a_p_curve1 = Geom2dAdaptorCurve::with_bounds(pc1, a_fi1.first_parameter(), a_fi1.last_parameter())?;
            let a_p_curve2 = Geom2dAdaptorCurve::with_bounds(pc2, a_fi2.first_parameter(), a_fi2.last_parameter())?;
            an_intersector.perform(&a_p_curve1, &a_p_curve2, tol2d, precision::p_confusion())?;
            if an_intersector.nb_segments()? > 0 || an_intersector.nb_points()? > 0 {
                return Err(Error::NotDone("StripeEdgeInter : fillets have too big radiuses"));
            }
        }
    }
    Ok(())
}

/// The vertex where an edge of a spine starts (`first`) or ends.
fn end_of_edge(e: &Edge, first: bool) -> Vertex {
    if (e.orientation() == Orientation::Reversed) == first {
        top_exp::last_vertex(e, false)
    } else {
        top_exp::first_vertex(e, false)
    }
}

/// `ChFi3d_IndexOfSurfData`, ChFi3d_Builder_0.cxx line 3448: the index of the surface of a stripe that lies at a vertex.
/// `sens` is 1 when the stripe starts there, -1 when it ends there.
pub fn index_of_surf_data(v1: &Vertex, cd: &HStripe, sens: &mut i32) -> Result<i32> {
    let cd = cd.get();
    let spine = there(cd.spine(), "ChFi3d_IndexOfSurfData: no spine")?.get();
    *sens = 1;
    if end_of_edge(spine.edges(1)?, true).is_same(v1) {
        return Ok(1);
    }
    let vref = end_of_edge(spine.edges(spine.nb_edges())?, false);
    *sens = -1;
    if !cd.has_set_of_surf_data() {
        Ok(0)
    } else if vref.is_same(v1) {
        Ok(cd.set_of_surf_data().len() as i32)
    } else {
        Err(Error::Construction("ChFi3d_IndexOfSurfData() - wrong construction parameters"))
    }
}

/// `ChFi3d_EdgeFromV1`, ChFi3d_Builder_0.cxx line 3497: the edge of a stripe that lies at a vertex, `sens` as above.
pub fn edge_from_v1(v1: &Vertex, cd: &HStripe, sens: &mut i32) -> Result<Edge> {
    let cd = cd.get();
    let spine = there(cd.spine(), "ChFi3d_EdgeFromV1: no spine")?.get();
    *sens = 1;
    let e = spine.edges(1)?;
    if end_of_edge(e, true).is_same(v1) {
        return Ok(e.clone());
    }
    let e1 = spine.edges(spine.nb_edges())?;
    *sens = -1;
    if end_of_edge(e1, false).is_same(v1) {
        return Ok(e1.clone());
    }
    Err(Error::Construction("ChFi3d_IndexOfSurfData() - wrong construction parameters"))
}

/// `ChFi3d_ConvTol2dToTol3d`, ChFi3d_Builder_0.cxx line 3542: a tolerance of the parameters as a length on a surface.
pub fn conv_tol2d_to_tol3d(s: &SurfaceAdaptor, tol2d: f64) -> Result<f64> {
    let ures = s.u_resolution(1.0e-7)?;
    let vres = s.v_resolution(1.0e-7)?;
    let uresto3d = 1.0e-7 * tol2d / ures;
    let vresto3d = 1.0e-7 * tol2d / vres;
    Ok(uresto3d.max(vresto3d))
}

/// `ChFi3d_EvalTolReached`, ChFi3d_Builder_0.cxx line 3557: how far a curve and its two curves on surfaces are apart, with
/// half of it added.
pub fn eval_tol_reached(
    s1: &SurfaceAdaptor,
    pc1: &HCurve2d,
    s2: &SurfaceAdaptor,
    pc2: &HCurve2d,
    c: &HCurve,
) -> Result<f64> {
    let mut distmax = 0.0f64;

    let f = c.first_parameter();
    let l = c.last_parameter();
    const NBP: i32 = 45;
    let step = 1.0 / f64::from(NBP - 1);
    for i in 0..NBP {
        let mut t = step * f64::from(i);
        t = (1.0 - t) * f + t * l;
        let uv = pc1.value(t)?;
        let p_s1 = s1.value(uv.x(), uv.y())?;
        let uv = pc2.value(t)?;
        let p_s2 = s2.value(uv.x(), uv.y())?;
        let p_c = c.value(t)?;
        for d in [p_s1.square_distance(&p_c), p_s2.square_distance(&p_c), p_s1.square_distance(&p_s2)] {
            if d > distmax {
                distmax = d;
            }
        }
    }
    distmax = 1.5 * distmax.sqrt();
    Ok(distmax.max(precision::confusion()))
}

/// `trsfsurf`, ChFi3d_Builder_0.cxx line 3602: the surface of an adaptor, cut at its bounds. `None` when it is neither
/// the surface of a face nor a surface alone.
pub fn trsfsurf(hs: &SurfaceAdaptor) -> Result<Option<HSurface>> {
    let mut res = if let Some(hbs) = BRepAdaptorSurface::from_surface(hs) {
        hbs.geom_surface_transformed()?.cloned()
    } else if let SurfaceAdaptor::Geom(hgs) = hs {
        hgs.surface().cloned()
    } else {
        None
    };
    let tr = match res.as_deref() {
        Some(Surface::RectangularTrimmed(tr)) => Some(tr.basis_surface().clone()),
        _ => None,
    };
    if tr.is_some() {
        res = tr;
    }

    let Some(res) = res else {
        return Ok(None);
    };
    let (mut uu1, mut uu2) = (hs.first_u_parameter(), hs.last_u_parameter());
    let (mut vv1, mut vv2) = (hs.first_v_parameter(), hs.last_v_parameter());
    // Protection against Construction Errors
    let (u1, u2, v1, v2) = res.bounds();
    if !res.is_u_periodic() {
        if uu1 < u1 {
            uu1 = u1;
        }
        if uu2 > u2 {
            uu2 = u2;
        }
    }
    if !res.is_v_periodic() {
        if vv1 < v1 {
            vv1 = v1;
        }
        if vv2 > v2 {
            vv2 = v2;
        }
    }
    Ok(Some(Arc::new(RectangularTrimmedSurface::with_bounds(res, uu1, uu2, vv1, vv2)?.into())))
}

/// `CurveCleaner`, ChFi3d_Builder_0.cxx line 3665: takes knots out of a B-spline, down to the multiplicity `mult_min`, as
/// far as it moves by less than a tolerance.
pub(crate) fn curve_cleaner(bs: &mut BSplineCurve, tol: f64, mult_min: i32) -> Result<()> {
    let mut tol = tol;
    let nb_k = bs.nb_knots();

    let mut mult = bs.degree();
    while mult > mult_min {
        occt_parallel::tick();
        tol *= 0.5; // Progressive reduction
        for ii in (2..=nb_k).rev() {
            if bs.multiplicity(ii)? == mult {
                bs.remove_knot(ii, mult - 1, tol)?;
            }
        }
        mult -= 1;
    }
    Ok(())
}

/// How near the curve of an elementary spine stays to the edges of a chamfer, whose distances are measured from it.
#[derive(Clone, Copy)]
pub struct NearEdges {
    /// The distance from the edges that is allowed anywhere.
    pub within: f64,
    /// The largest distance of the chamfer. Where two edges meet at an angle, the curve goes round it so wide that the
    /// chamfer does not fold there.
    pub reach: f64,
}

/// Takes a knot out until its multiplicity is `mult`, so that the curve is smooth there. The curve may move by `far`. With
/// `near` it keeps to that instead: a piece of a polynomial takes its place on both sides of the knot.
fn smooth_knot(bs: &mut BSplineCurve, ii: i32, mult: i32, far: f64, near: Option<NearEdges>) -> Result<()> {
    let Some(near) = near else {
        bs.remove_knot(ii, mult, far)?;
        return Ok(());
    };
    // Where only the last derivative jumps, a pole that moves bends the curve no more than the jump does.
    let within = if bs.multiplicity(ii)? <= mult + 1 { near.within } else { precision::confusion() };
    if bs.remove_knot(ii, mult, within)? {
        return Ok(());
    }
    let u = bs.knot(ii)?;
    // Before the first knot of a closed curve lies its last piece.
    let nb = bs.nb_knots();
    let before = if ii == 1 { bs.knot(nb)? - bs.knot(nb - 1)? } else { u - bs.knot(ii - 1)? };
    let mut half = 0.5 * before.min(bs.knot(ii + 1)? - u);
    while half > 1.0e3 * precision::p_confusion() {
        occt_parallel::tick();
        if let Some(c) = bridge_knot(bs, ii, mult, half, near)? {
            *bs = c;
            break;
        }
        half *= 0.7;
    }
    Ok(())
}

/// The curve with one polynomial from `half` before a knot to `half` behind it: that of the least degree which goes on from
/// both sides with as many derivatives as `mult` allows. So it bends hardly more than the pieces at the knot, wherever
/// the curvature jumps. The curve gets a knot at both ends of it. `None` when it leaves the curve too far.
fn bridge_knot(bs: &BSplineCurve, ii: i32, mult: i32, half: f64, near: NearEdges) -> Result<Option<BSplineCurve>> {
    let p = bs.degree();
    let mut c = bs.clone();
    let closing = ii == 1;
    let u = c.knot(ii)?;
    let ends = if closing { [u + half, c.knot(c.nb_knots())? - half] } else { [u - half, u + half] };
    c.insert_knots(&ends, &[p; 2], 0.0, false)?;
    // The knot before the piece, that in its middle and that behind it.
    let [ka, ku, kb] = if closing { [c.nb_knots() - 1, 1, 2] } else { [ii, ii + 1, ii + 2] };
    c.increase_multiplicity(ku, p)?;
    // The poles of the pieces before and behind the knot, with their weights.
    let of_piece = |k: i32| -> Vec<i32> {
        let first = bsplclib::pole_index(p, k, c.is_periodic(), c.multiplicities());
        (first..=first + p).map(|i| i % c.nb_poles() + 1).collect()
    };
    let at = [of_piece(ka), of_piece(ku)];
    let mut old = [vec![], vec![]];
    for (side, at) in at.iter().enumerate() {
        for &i in at {
            let (q, w) = (c.pole(i)?, c.weight(i)?);
            old[side].push([q.x() * w, q.y() * w, q.z() * w, w]);
        }
    }

    // The derivatives at the ends of the piece give the first and the last poles of it.
    let order = p - mult;
    let least = 2 * order + 1;
    let from_end = |poles: &mut dyn Iterator<Item = &[f64; 4]>| -> Vec<[f64; 4]> {
        let given: Vec<&[f64; 4]> = poles.take(order as usize + 1).collect();
        let mut made: Vec<[f64; 4]> = vec![];
        for j in 0..=order {
            // The piece is twice as long as the one that the difference comes from.
            let scale: f64 = (0..j).map(|i| 2.0 * f64::from(p - i) / f64::from(least - i)).product();
            made.push(std::array::from_fn(|x| {
                let sum = |of: &dyn Fn(usize) -> f64, upto: i32| -> f64 {
                    (0..upto).map(|i| binomial(j, i) * if (j - i) % 2 == 0 { 1.0 } else { -1.0 } * of(i as usize)).sum()
                };
                scale * sum(&|i| given[i][x], j + 1) - sum(&|i| made[i][x], j)
            }));
        }
        made
    };
    let mut poles = from_end(&mut old[0].iter());
    poles.extend(from_end(&mut old[1].iter().rev()).into_iter().rev());
    for q in least..p {
        let raised = (0..=q + 1).map(|i| {
            let t = f64::from(i) / f64::from(q + 1);
            let of = |i: i32| if (0..=q).contains(&i) { poles[i as usize] } else { [0.0; 4] };
            let (a, b) = (of(i - 1), of(i));
            std::array::from_fn(|x| t * a[x] + (1.0 - t) * b[x])
        });
        poles = raised.collect();
    }
    let new = split_bezier(&poles, 0.5);

    // A polynomial of the length `l` round an angle `a` bends with up to `1.5 a / l` and lies up to `0.094 a l` beside it.
    // So it bends with a radius of twice the reach when it may lie so far away.
    let (before, behind) = (bezier_d1(&old[0], 1.0).1, bezier_d1(&old[1], 0.0).1);
    let size = before.magnitude() * behind.magnitude();
    let angle = if size > gp::resolution() { before.crossed(&behind).magnitude() / size } else { 0.0 };
    let within = near.within.max(0.4 * angle * angle * near.reach);
    // How far the piece lies beside the curve. A shift along it does not count.
    const TESTS: i32 = 12;
    for (old, new) in old.iter().zip([&new.0, &new.1]) {
        for i in 0..=TESTS {
            let t = f64::from(i) / f64::from(TESTS);
            let ((q, along), (at, _)) = (bezier_d1(old, t), bezier_d1(new, t));
            let off = Vec3::from_points(&q, &at);
            let v = along.magnitude();
            let beside = if v > gp::resolution() { off.crossed(&along).magnitude() / v } else { off.magnitude() };
            if beside > within {
                return Ok(None);
            }
        }
    }

    for (at, new) in at.iter().zip([&new.0, &new.1]) {
        for (&i, h) in at.iter().zip(new) {
            let q = Pnt::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]);
            if c.is_rational() {
                c.set_pole_weight(i, q, h[3])?;
            } else {
                c.set_pole(i, q)?;
            }
        }
    }
    for (k, mult) in [(ka, mult), (ku, 1), (kb, mult)] {
        if !c.remove_knot(k, mult, precision::confusion())? {
            return Ok(None);
        }
    }
    Ok(Some(c))
}

fn binomial(n: i32, k: i32) -> f64 {
    (0..k).map(|i| f64::from(n - i) / f64::from(k - i)).product()
}

/// The poles of a polynomial, given with weights, on both sides of the parameter `t` between 0 and 1.
fn split_bezier(poles: &[[f64; 4]], t: f64) -> (Vec<[f64; 4]>, Vec<[f64; 4]>) {
    let mut row = poles.to_vec();
    let (mut before, mut behind) = (vec![], vec![]);
    while let (Some(&first), Some(&last)) = (row.first(), row.last()) {
        occt_parallel::tick();
        before.push(first);
        behind.push(last);
        row = row.windows(2).map(|q| std::array::from_fn(|x| (1.0 - t) * q[0][x] + t * q[1][x])).collect();
    }
    behind.reverse();
    (before, behind)
}

/// The point and the derivative of a polynomial, given with weights, at the parameter `t` between 0 and 1.
fn bezier_d1(poles: &[[f64; 4]], t: f64) -> (Pnt, Vec3) {
    let (before, behind) = split_bezier(poles, t);
    let q = behind[0];
    // The tangent at the parameter comes from the piece that is the longer one.
    let d: [f64; 4] = std::array::from_fn(|x| {
        let n = poles.len() - 1;
        n as f64 * if t < 0.5 { (behind[1][x] - q[x]) / (1.0 - t) } else { (q[x] - before[n - 1][x]) / t }
    });
    let at = [q[0] / q[3], q[1] / q[3], q[2] / q[3]];
    let v: [f64; 3] = std::array::from_fn(|x| (d[x] - d[3] * at[x]) / q[3]);
    (Pnt::new(at[0], at[1], at[2]), Vec3::new(v[0], v[1], v[2]))
}

/// Moves a curve of the parameters when it starts further than a tolerance from its place, by `apart`.
fn move_to(pc: &mut Option<HCurve2d>, at: f64, x0: f64, y0: f64, apart: impl Fn(f64) -> bool) -> Result<()> {
    let pc = there(pc.as_mut(), "ChFi3d_ComputeCurves: no pcurve")?;
    let p = pc.value(at)?;
    let x = x0 - p.x();
    let y = y0 - p.y();
    if apart(x) || apart(y) {
        Arc::make_mut(pc).translate(&Vec2d::new(x, y))?;
    }
    Ok(())
}

/// `ChFi3d_ComputeCurves`, ChFi3d_Builder_0.cxx line 3696: the piece of the intersection of two surfaces between two
/// ends that are known, `pardeb` and `parfin` = (u1, v1, u2, v2). The surfaces should end not too near to these and not
/// too far from them. With `whole_curv` the piece ends at the bounds of the surfaces.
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
    let (&[d1, d2, d3, d4], &[f1, f2, f3, f4]) = (pardeb, parfin) else {
        return Err(Error::OutOfRange("ChFi3d_ComputeCurves: four parameters at each end"));
    };
    const NO_PCURVE: &str = "ChFi3d_ComputeCurves: no pcurve";
    let pdeb1 = s1.value(d1, d2)?;
    let pfin1 = s1.value(f1, f2)?;
    let pdeb2 = s2.value(d3, d4)?;
    let pfin2 = s2.value(f3, f4)?;

    let mut distrefdeb = pdeb1.distance(&pdeb2); // checks the worthiness
    let mut distreffin = pfin1.distance(&pfin2); // of input data
    if distrefdeb < tol3d {
        distrefdeb = tol3d;
    }
    if distreffin < tol3d {
        distreffin = tol3d;
    }

    let middle = |a: &Pnt, b: &Pnt| Pnt::from_xyz(a.xyz().added(b.xyz()).multiplied(0.5));
    let pdeb = middle(&pdeb1, &pdeb2);
    let pfin = middle(&pfin1, &pfin2);

    let mut distref = 0.005 * pdeb.distance(&pfin);
    if distref < distrefdeb {
        distref = distrefdeb;
    }
    if distref < distreffin {
        distref = distreffin;
    }

    // Some analytic cases are processed separately.
    // To reorientate the result of the analythic intersection,
    // it is stated that the beginning of the tangent should be
    // in the direction of the start/end line.
    let mut vint = Vec3::default();
    let vref = Vec3::from_points(&pdeb, &pfin);
    let (mut udeb, mut ufin) = (0.0, 0.0);
    let (mut tolr1, mut tolr2) = (tol3d, tol3d);
    *tolreached = tol3d;
    let (typ1, typ2) = (s1.get_type()?, s2.get_type()?);
    if (typ1 == SurfaceType::Cylinder && typ2 == SurfaceType::Plane)
        || (typ1 == SurfaceType::Plane && typ2 == SurfaceType::Cylinder)
    {
        let (pl, cyl) =
            if typ1 == SurfaceType::Plane { (s1.plane()?, s2.cylinder()?) } else { (s2.plane()?, s1.cylinder()?) };
        let imp_kk = QuadQuadGeo::pln_cylinder(&pl, &cyl, precision::angular(), tol3d, 0.0);
        let mut is_int_done = imp_kk.is_done();

        if imp_kk.type_inter()? == ResultType::Ellipse {
            let an_el = imp_kk.ellipse(1)?;
            let a_major_r = an_el.major_radius();
            let a_minor_r = an_el.minor_radius();
            is_int_done = a_major_r < 100000.0 * a_minor_r;
        }

        if is_int_done {
            let mut c1line = false;
            let mut c: Curve = match imp_kk.type_inter()? {
                ResultType::Line => {
                    c1line = true;
                    let mut c1 = imp_kk.line(1)?;
                    for ilin in 1..=imp_kk.nb_solutions()? {
                        c1 = imp_kk.line(ilin)?;
                        udeb = elclib::parameter_lin(&c1, &pdeb);
                        let ptest = elclib::value_lin(udeb, &c1);
                        if ptest.distance(&pdeb) < tol3d {
                            break;
                        }
                    }
                    ufin = elclib::parameter_lin(&c1, &pfin);
                    vint = elclib::d1_lin(udeb, &c1).1;
                    Line::from_lin(&c1).into()
                }
                ResultType::Circle => {
                    let c1 = imp_kk.circle(1)?;
                    udeb = elclib::parameter_circ(&c1, &pdeb);
                    ufin = elclib::parameter_circ(&c1, &pfin);
                    vint = elclib::d1_circ(udeb, &c1).1;
                    Circle::from_circ(&c1).into()
                }
                ResultType::Ellipse => {
                    let c1 = imp_kk.ellipse(1)?;
                    udeb = elclib::parameter_elips(&c1, &pdeb);
                    ufin = elclib::parameter_elips(&c1, &pfin);
                    vint = elclib::d1_elips(udeb, &c1).1;
                    Ellipse::from_elips(&c1).into()
                }
                // The C++ goes on with the curve that it was given.
                _ => (**there(c3d.as_ref(), "ChFi3d_ComputeCurves: the plane does not cross the cylinder")?).clone(),
            };
            if vint.dot(&vref) < 0.0 {
                c.reverse();
                if c1line {
                    udeb = -udeb;
                    ufin = -ufin;
                } else {
                    udeb = 2.0 * PI - udeb;
                    ufin = 2.0 * PI - ufin;
                }
            }
            if !c1line {
                (udeb, ufin) = elclib::adjust_periodic(0.0, 2.0 * PI, precision::angular(), udeb, ufin);
            }
            let c = Arc::new(c);
            let hc = GeomAdaptorCurve::with_bounds(&c, udeb, ufin)?.into();
            project_pcurv(&hc, s1, pc1, tol3d, &mut tolr1)?;
            if typ1 == SurfaceType::Cylinder {
                move_to(pc1, udeb, d1, d2, |d| d.abs() >= tol2d)?;
            }
            project_pcurv(&hc, s2, pc2, tol3d, &mut tolr2)?;
            if typ2 == SurfaceType::Cylinder {
                move_to(pc2, udeb, d3, d4, |d| d.abs() >= tol2d)?;
            }
            let c: HCurve = Arc::new(TrimmedCurve::with_defaults(c, udeb, ufin)?.into());
            *tolreached = 1.5 * tolr1.max(tolr2);
            let reached =
                eval_tol_reached(s1, there(pc1.as_ref(), NO_PCURVE)?, s2, there(pc2.as_ref(), NO_PCURVE)?, &c)?;
            *tolreached = tolreached.min(reached);
            *c3d = Some(c);
            return Ok(true);
        }
    } else if typ1 == SurfaceType::Plane && typ2 == SurfaceType::Plane {
        let l_int = QuadQuadGeo::pln_pln(&s1.plane()?, &s2.plane()?, precision::angular(), tol3d);
        if l_int.is_done() {
            let l = l_int.line(1)?;
            let mut c: Curve = Line::from_lin(&l).into();
            udeb = elclib::parameter_lin(&l, &pdeb);
            ufin = elclib::parameter_lin(&l, &pfin);
            vint = elclib::d1_lin(udeb, &l).1;
            if vint.dot(&vref) < 0.0 {
                c.reverse();
                udeb = -udeb;
                ufin = -ufin;
            }
            let c = Arc::new(c);
            let hc = GeomAdaptorCurve::with_bounds(&c, udeb, ufin)?.into();
            project_pcurv(&hc, s1, pc1, tol3d, &mut tolr1)?;
            project_pcurv(&hc, s2, pc2, tol3d, &mut tolr2)?;
            *c3d = Some(Arc::new(TrimmedCurve::with_defaults(c, udeb, ufin)?.into()));
            return Ok(true);
        }
    } else {
        // here GeomInt is approached.
        if let (Some(gs1), Some(gs2)) = (trsfsurf(s1)?, trsfsurf(s2)?) {
            let mut inter = IntSS::new();
            // Set the lowest tolerance which is used in new boolean operations.
            let tolap = 2.0e-7;
            inter.perform(&gs1, &gs2, tolap, true, true, true)?;
            if inter.is_done() {
                for ilin in 1..=inter.nb_lines() {
                    if !(inter.has_line_on_s1(ilin)? && inter.has_line_on_s2(ilin)?) {
                        continue;
                    }
                    let c = inter.line(ilin)?.clone();
                    let l1 = there(inter.line_on_s1(ilin)?.cloned(), NO_PCURVE)?;
                    let l2 = there(inter.line_on_s2(ilin)?.cloned(), NO_PCURVE)?;
                    *c3d = Some(c.clone());
                    *pc1 = Some(l1.clone());
                    *pc2 = Some(l2.clone());
                    let (mut uf, mut ul) = (0.0, 0.0);
                    let (mut ptestdeb, mut ptestfin);
                    if whole_curv {
                        uf = c.first_parameter();
                        ul = c.last_parameter();
                        ptestdeb = c.value(uf)?;
                        ptestfin = c.value(ul)?;
                    } else {
                        // find end parameters
                        let nearest = |p1: &Pnt, p2: &Pnt, distref: f64, u: &mut f64| -> Result<bool> {
                            let mut proj = ProjectPointOnCurve::new(p1, &c)?;
                            if proj.nb_points() == 0 && distref > precision::confusion() {
                                proj = ProjectPointOnCurve::new(p2, &c)?;
                            }
                            if proj.nb_points() == 0 {
                                return Ok(true);
                            }
                            *u = proj.lower_distance_parameter()?;
                            Ok(false)
                        };
                        let failed_f = nearest(&pdeb1, &pdeb2, distrefdeb, &mut uf)?;
                        let failed_l = nearest(&pfin1, &pfin2, distreffin, &mut ul)?;

                        if failed_f && failed_l {
                            uf = c.first_parameter();
                            ul = c.last_parameter();
                        } else if failed_f || failed_l {
                            // select right end parameter
                            let mut uok = if failed_f { ul } else { uf };
                            let (u1, u2) = (c.first_parameter(), c.last_parameter());
                            uok = if (uok - u1).abs() > (uok - u2).abs() { u1 } else { u2 };
                            if failed_f {
                                uf = uok;
                            } else {
                                ul = uok;
                            }
                        } else {
                            // both projected, but where?
                            if (uf - ul).abs() < precision::p_confusion() {
                                continue;
                            }
                        }
                        ptestdeb = c.value(uf)?;
                        ptestfin = c.value(ul)?;
                        if c.is_periodic() && !(failed_f && failed_l) {
                            // assure the same order of ends, otherwise TrimmedCurve will take
                            // the other part of C3d
                            let dir_new = Vec3::from_points(&ptestdeb, &ptestfin);
                            let dir_old = c.d1(uf)?.d1;
                            if dir_old.dot(&dir_new) < 0.0 {
                                std::mem::swap(&mut uf, &mut ul);
                                std::mem::swap(&mut ptestdeb, &mut ptestfin);
                            }
                        }
                    }
                    let mut c: Curve = TrimmedCurve::with_defaults(c, uf, ul)?.into();
                    let mut l1: Curve2d = TrimmedCurve2d::with_defaults(l1, uf, ul)?.into();
                    let mut l2: Curve2d = TrimmedCurve2d::with_defaults(l2, uf, ul)?.into();
                    // is it necessary to invert ?
                    let mut dist_deb_to_deb = ptestdeb.distance(&pdeb);
                    let dist_deb_to_fin = ptestdeb.distance(&pfin);
                    let mut dist_fin_to_fin = ptestfin.distance(&pfin);
                    let dist_fin_to_deb = ptestfin.distance(&pdeb);

                    if dist_deb_to_deb > dist_deb_to_fin && dist_fin_to_fin > dist_fin_to_deb {
                        c.reverse();
                        l1.reverse();
                        l2.reverse();
                        ptestdeb = c.value(c.first_parameter())?;
                        ptestfin = c.value(c.last_parameter())?;
                        dist_deb_to_deb = ptestdeb.distance(&pdeb);
                        dist_fin_to_fin = ptestfin.distance(&pfin);
                    }
                    let c: HCurve = Arc::new(c);
                    *c3d = Some(c.clone());
                    *pc1 = Some(Arc::new(l1));
                    *pc2 = Some(Arc::new(l2));
                    if dist_deb_to_deb < distref && dist_fin_to_fin < distref {
                        uf = c.first_parameter();
                        ul = c.last_parameter();
                        reparam_pcurv(uf, ul, pc1)?;
                        reparam_pcurv(uf, ul, pc2)?;
                        move_to(pc1, uf, d1, d2, |d| d.abs() > tol2d)?;
                        move_to(pc2, uf, d3, d4, |d| d.abs() > tol2d)?;
                        *tolreached = eval_tol_reached(
                            s1,
                            there(pc1.as_ref(), NO_PCURVE)?,
                            s2,
                            there(pc2.as_ref(), NO_PCURVE)?,
                            &c,
                        )?;
                        return Ok(true);
                    }
                }
            }
        }
    }

    // At this stage :
    // classic intersections have failed, the path is approached in vain.

    let mut step = 0.1;
    loop {
        occt_parallel::tick();
        // Attention the parameters of arrow for the path and
        // the tolerance for the approximation can't be taken as those of the
        // Builder, so they are reestimated as much as possible.
        let fleche = 1.0e-3 * pdeb.distance(&pfin);
        let tolap = 1.0e-7;
        let mut int_kk = PWalking::new(s1, s2, tol3d, tol3d, fleche, step)?;

        // The extremities of the intersection (Pardeb,Parfin) are known,
        // one tries to find the start point at the
        // middle to avoid obstacles on the path.
        let mut pintdep = None;
        for ipdep in 2..=7 {
            let alpha = 0.1 * f64::from(ipdep);
            let unmoinsalpha = 1.0 - alpha;
            let depart = [
                alpha * d1 + unmoinsalpha * f1,
                alpha * d2 + unmoinsalpha * f2,
                alpha * d3 + unmoinsalpha * f3,
                alpha * d4 + unmoinsalpha * f4,
            ];
            pintdep = int_kk.perform_first_point(&depart)?;
            if pintdep.is_some() {
                break;
            }
        }
        let Some(pintdep) = pintdep else {
            return Ok(false);
        };
        let depart: [f64; 4] = pintdep.parameters().into();
        int_kk.perform(&depart)?;
        if !int_kk.is_done() {
            return Ok(false);
        }
        if int_kk.nb_points()? <= 30 {
            step *= 0.5;
            if step <= 0.0001 {
                return Ok(false);
            }
        } else {
            // At this stage there is a presentable LineOn2S, it is truncated
            // between the points closest to known  extremites
            // in fact there is a WLine and the approximation is launched.
            // Then the result is corrected to get proper start and end points.
            let mut l2s = int_kk.line()?.clone();

            let codeb1 = s1.value(d1, d2)?;
            let codeb2 = s2.value(d3, d4)?;
            let tol1 = codeb1.distance(&codeb2).max(tol3d);
            let bondeb = tol1 == tol3d;
            let pntd = middle(&codeb1, &codeb2);

            let cofin1 = s1.value(f1, f2)?;
            let cofin2 = s2.value(f3, f4)?;
            let tol2 = cofin1.distance(&cofin2).max(tol3d);
            let bonfin = tol2 == tol3d;
            let pntf = middle(&cofin1, &cofin2);

            let mut nbp = l2s.nb_points();
            let mut ddeb = precision::infinite();
            let mut dfin = precision::infinite();
            let (mut indd, mut indf) = (0, 0);
            for i in 1..=nbp {
                let mut dd = l2s.value(i).value().distance(&pntd);
                if dd <= ddeb {
                    ddeb = dd;
                    indd = i;
                }
                dd = l2s.value(i).value().distance(&pntf);
                if dd < dfin {
                    dfin = dd;
                    indf = i;
                }
            }
            if indd > indf {
                l2s.reverse();
                indd = nbp - indd + 1;
                indf = nbp - indf + 1;
            }
            // The C++ takes the points before and after out one by one. There can be hundreds of thousands of them.
            let mut kept = LineOn2S::new();
            for i in indd.max(1)..=indf {
                kept.add(l2s.value(i));
            }
            l2s = kept;
            nbp = l2s.nb_points();
            if nbp <= 1 {
                return Ok(false);
            }
            // The extremities are inserted in the line if the extremity points on it
            // are too far and if pardeb and parfin are good.
            if ddeb >= tol3d && bondeb {
                let mut p1 = *l2s.value(1);
                let p2 = *l2s.value(2);

                let v1 = Vec3::from_points(&pntd, p1.value());
                let v2 = Vec3::from_points(p1.value(), p2.value());
                let v3 = Vec3::from_points(&pntd, p2.value());
                p1.set_value(&pntd, d1, d2, d3, d4);
                if v1.dot(&v3) < 0.0 {
                    if v3.magnitude() < 0.2 * v2.magnitude() {
                        l2s.remove_point(1);
                        nbp -= 1;
                    }
                    l2s.set_value(1, &p1);
                } else if v1.magnitude() > 0.2 * v2.magnitude() {
                    l2s.insert_before(1, &p1);
                    nbp += 1;
                } else {
                    l2s.set_value(1, &p1);
                }
                ddeb = 0.0;
            }
            if dfin >= tol3d && bonfin {
                if nbp < 2 {
                    // The C++ reads the point before the first one.
                    return Ok(false);
                }
                let mut p1 = *l2s.value(nbp);
                let p2 = *l2s.value(nbp - 1);
                let v1 = Vec3::from_points(&pntf, p1.value());
                let v2 = Vec3::from_points(p1.value(), p2.value());
                let v3 = Vec3::from_points(&pntf, p2.value());
                p1.set_value(&pntf, f1, f2, f3, f4);
                if v1.dot(&v3) < 0.0 {
                    if v3.magnitude() < 0.2 * v2.magnitude() {
                        l2s.remove_point(nbp);
                        nbp -= 1;
                    }
                    l2s.set_value(nbp, &p1);
                } else if v1.magnitude() > 0.2 * v2.magnitude() {
                    l2s.add(&p1);
                    nbp += 1;
                } else {
                    l2s.set_value(nbp, &p1);
                }
                dfin = 0.0;
            }

            let wl = WLine::new(l2s, false, LineTrans::Undecided);

            let mut approx = WLApprox::new();
            approx.set_parameters(tolap, tol2d, 4, 8, 0, 30, true, ParametrizationType::ChordLength);
            // manage here the approximations that are not useful on planes!
            approx.perform(s1, s2, &wl, true, true, true, 1, nbp)?;
            if !approx.is_done() {
                return Ok(false);
            }
            let mbs = approx.value(1);
            let mut pol3d: Vec<Pnt> = mbs.curve.curve3(1).iter().map(|p| Pnt::new(p[0], p[1], p[2])).collect();
            let poles2d = |i: i32| -> Vec<Pnt2d> { mbs.curve.curve2(i).iter().map(|p| Pnt2d::new(p[0], p[1])).collect() };
            let mut pol2d1 = poles2d(2);
            let mut pol2d2 = poles2d(3);
            // The extremities of the intersection are reset on known points.
            if ddeb >= tol1 {
                if let (Some(a), Some(b), Some(c)) = (pol3d.first_mut(), pol2d1.first_mut(), pol2d2.first_mut()) {
                    *a = pntd;
                    *b = Pnt2d::new(d1, d2);
                    *c = Pnt2d::new(d3, d4);
                }
            }

            if dfin >= tol2 {
                if let (Some(a), Some(b), Some(c)) = (pol3d.last_mut(), pol2d1.last_mut(), pol2d2.last_mut()) {
                    *a = pntf;
                    *b = Pnt2d::new(f1, f2);
                    *c = Pnt2d::new(f3, f4);
                }
            }
            let knots = mbs.knots();
            let mults = mbs.multiplicities();
            let deg = mbs.degree();
            let c: HCurve = Arc::new(BSplineCurve::new(pol3d, knots.to_vec(), mults.to_vec(), deg, false)?.into());
            let l1: HCurve2d = Arc::new(BSplineCurve2d::new(pol2d1, knots.to_vec(), mults.to_vec(), deg, false)?.into());
            let l2: HCurve2d = Arc::new(BSplineCurve2d::new(pol2d2, knots.to_vec(), mults.to_vec(), deg, false)?.into());
            *tolreached = eval_tol_reached(s1, &l1, s2, &l2, &c)?;
            *tolreached = tolreached.max(ddeb);
            *tolreached = tolreached.max(dfin);
            *c3d = Some(c);
            *pc1 = Some(l1);
            *pc2 = Some(l2);
            return Ok(true);
        }
    }
}

/// `ChFi3d_IntCS`, ChFi3d_Builder_0.cxx line 4304: where a curve meets a surface: the point nearest to the parameter
/// `wc`, the first one when `wc` < -1e100, the last one when it is > 1e100.
pub fn int_cs(s: &SurfaceAdaptor, c: &CurveAdaptor, p2d_s: &mut Pnt2d, wc: &mut f64) -> Result<bool> {
    let uf = c.first_parameter();
    let ul = c.last_parameter();
    let (u1, u2) = (s.first_u_parameter(), s.last_u_parameter());
    let (v1, v2) = (s.first_v_parameter(), s.last_v_parameter());
    let intersection = HInter::perform(&AdCurve::new(c.clone())?, s)?;
    let keepfirst = *wc < -1.0e100;
    let keeplast = *wc > 1.0e100;
    let mut temp = 0.0;
    if keepfirst {
        temp = 1.0e100;
    }
    if keeplast {
        temp = -1.0e100;
    }
    let mut dist = 2.0e100;
    if !intersection.is_done() {
        return Ok(false);
    }
    let mut isol = None;
    for pint in &intersection.points {
        let mut up = pint.u;
        let mut vp = pint.v;
        if s.is_u_periodic()? {
            up = in_period(up, u1, u1 + s.u_period()?, 1.0e-8)?;
        }
        if s.is_v_periodic()? {
            vp = in_period(vp, v1, v1 + s.v_period()?, 1.0e-8)?;
        }
        if uf <= pint.w && ul >= pint.w && u1 <= up && u2 >= up && v1 <= vp && v2 >= vp {
            if keepfirst && pint.w < temp {
                temp = pint.w;
                isol = Some((up, vp, pint.w));
            } else if keeplast && pint.w > temp {
                temp = pint.w;
                isol = Some((up, vp, pint.w));
            } else if (pint.w - *wc).abs() < dist {
                dist = (pint.w - *wc).abs();
                isol = Some((up, vp, pint.w));
            }
        }
    }
    let Some((up, vp, w)) = isol else {
        return Ok(false);
    };
    p2d_s.set_coord(up, vp);
    *wc = w;
    Ok(true)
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
    computes_int_pc_point(fi1, fi2, hs1, hs2, u_int1, u_int2, &mut Pnt::default())
}

/// `ChFi3d_ComputesIntPC`, ChFi3d_Builder_0.cxx line 4404: where the lines of two fillets come nearest, from a pair of
/// parameters near by. `p` is the point in the middle.
pub fn computes_int_pc_point(
    fi1: &ChFiDSFaceInterference,
    fi2: &ChFiDSFaceInterference,
    hs1: &GeomAdaptorSurface,
    hs2: &GeomAdaptorSurface,
    u_int1: &mut f64,
    u_int2: &mut f64,
    p: &mut Pnt,
) -> Result<()> {
    // Only one intersection to be carried out, however, the effort
    // is taken to check the extremities by an extrema c3d/c3d
    // created on pcurveonsurf of fillets.
    let middle = |a: &Pnt, b: &Pnt| a.xyz().added(b.xyz()).multiplied(0.5);
    let (pcs1, pcs2) = (on_surf(fi1)?, on_surf(fi2)?);
    let uv = pcs1.value(*u_int1)?;
    let p3d1 = hs1.value(uv.x(), uv.y())?;
    let uv = pcs2.value(*u_int2)?;
    let p3d2 = hs2.value(uv.x(), uv.y())?;
    let distref2 = p3d1.square_distance(&p3d2);
    p.set_xyz(middle(&p3d1, &p3d2));
    // recalculation of the extremums
    let around = |fi: &ChFiDSFaceInterference, pc: &HCurve2d, u: f64, hs: &GeomAdaptorSurface| -> Result<AdCurve> {
        let delt = f64::min(0.1, 0.05 * (fi.last_parameter() - fi.first_parameter()));
        let hc2d = Geom2dAdaptorCurve::with_bounds(pc, u - delt, u + delt)?;
        Ok(AdCurve::new(CurveOnSurface::new(hc2d.into(), hs.clone().into())?.into())?)
    };
    let cons1 = around(fi1, pcs1, *u_int1, hs1)?;
    let cons2 = around(fi2, pcs2, *u_int2, hs2)?;
    let ext = LocateExtCC::new(&cons1, &cons2, *u_int1, *u_int2)?;
    if ext.is_done() && ext.square_distance()? < distref2 {
        let (ponc1, ponc2) = ext.point()?;
        *u_int1 = ponc1.parameter();
        *u_int2 = ponc2.parameter();
        p.set_xyz(middle(&ponc1.value(), &ponc2.value()));
    }
    Ok(())
}

/// `ChFi3d_BoundSurf`, ChFi3d_Builder_0.cxx line 4455: the surface of a fillet, cut around its two lines so that it can
/// be crossed with others.
pub fn bound_surf(dstr: &DataStructure, fd1: &HSurfData, i_fa_co1: i32, i_fa_arc1: i32) -> Result<GeomAdaptorSurface> {
    // rmq : as in fact 2 interferences of Fd1 serve only to set limits
    //       indexes IFaCo1 and IFaArc1 are not useful.
    //       They are preserver here as an option in case it will be necessary to set
    //       more restrictive limits (with intersection points as additional argument).
    let fd1 = fd1.get();
    let surf = ds_surface(dstr, fd1.surf())?;
    let mut s1 = GeomAdaptorSurface::new(&surf)?;

    if i_fa_co1 == 0 || i_fa_arc1 == 0 {
        return Ok(s1);
    }

    let fi_co1 = fd1.interference(i_fa_co1);
    let fi_arc1 = fd1.interference(i_fa_arc1);

    let (mut du, mut dv, mut mu, mut mu_2, mut mv, mut mv_2) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    let u_vf1 = on_surf(fi_co1)?.value(fi_co1.first_parameter())?;
    let u_vl1 = on_surf(fi_co1)?.value(fi_co1.last_parameter())?;
    let u_vf2 = on_surf(fi_arc1)?.value(fi_arc1.first_parameter())?;
    let u_vl2 = on_surf(fi_arc1)?.value(fi_arc1.last_parameter())?;
    boite_of_four(
        &u_vf1, &u_vf2, &u_vl1, &u_vl2, &mut du, &mut dv, &mut mu, &mut mu_2, &mut mv, &mut mv_2,
    )?;
    let styp = s1.get_type();
    if styp == SurfaceType::Cylinder {
        dv = f64::max(0.5 * dv, 4.0 * s1.cylinder()?.radius());
        s1.load_with_bounds(&surf, mu, mu_2, mv - dv, mv_2 + dv, 0.0, 0.0)?;
    }
    // In the case of a torus or cone, it is not necessary that the bounds create a surface with
    // period more than 2PI.
    else if styp == SurfaceType::Torus || styp == SurfaceType::Cone {
        du = f64::min(PI - 0.5 * du, 0.1 * du);
        s1.load_with_bounds(&surf, mu - du, mu_2 + du, mv, mv_2, 0.0, 0.0)?;
    } else if styp == SurfaceType::Plane {
        du = f64::max(0.5 * du, 4.0 * dv);
        s1.load_with_bounds(&surf, mu - du, mu_2 + du, mv, mv_2, 0.0, 0.0)?;
    }
    Ok(s1)
}

/// `ChFi3d_SearchPivot`, ChFi3d_Builder_0.cxx line 4511: which of three fillets at a corner can turn there: the two
/// others do not cross on the face opposite of it. -1 when there is none. The first one that fits is not always the best.
pub fn search_pivot(s: &mut [i32], u: &[[f64; 3]; 3], t: f64) -> Result<i32> {
    let &mut [s0, s1, s2, ..] = s else {
        return Err(Error::OutOfRange("ChFi3d_SearchPivot"));
    };
    let s = [s0, s1, s2];
    for i in 0..=2 {
        let (n1, n2) = ((i + 1) % 3, (i + 2) % 3);
        let bondeb = if s[n1] == 1 { u[n1][i] - u[n1][n2] >= -t } else { u[n1][i] - u[n1][n2] <= t };
        let bonfin = if s[n2] == 1 { u[n2][i] - u[n2][n1] >= -t } else { u[n2][i] - u[n2][n1] <= t };
        if bondeb && bonfin {
            return Ok(i as i32);
        }
    }
    Ok(-1)
}

/// `ChFi3d_SearchFD`, ChFi3d_Builder_0.cxx line 4551: looks along two stripes, from the surfaces `ind1` and `ind2` on,
/// for two surfaces that face each other. When there are none, `i1` and `i2` are the first two on a common face.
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
    if sens1 == 0 || sens2 == 0 {
        // The C++ never ends here.
        return Err(Error::Domain("ChFi3d_SearchFD: no direction"));
    }
    let mut found = false;
    let (id1, id2) = (ind1, ind2);
    let (mut if1, mut if2) = (ind1, ind2);
    let l1 = cd1.get().set_of_surf_data().len() as i32;
    let l2 = cd2.get().set_of_surf_data().len() as i32;
    let (mut fini1, mut fini2) = (false, false);
    let mut visavisok = false;
    let vtx = Vertex::default();
    let mut try_pair = |a: i32, b: i32, i1: &mut i32, i2: &mut i32| -> Result<bool> {
        let mut visavis = false;
        let front = is_in_front(
            dstr, cd1, cd2, a, b, sens1, sens2, p1, p2, face, sameside, jf1, jf2, &mut visavis, &vtx, false, false,
        )?;
        if front {
            *i1 = a;
            *i2 = b;
        } else if visavis && !visavisok {
            visavisok = true;
            *i1 = a;
            *i2 = b;
        }
        Ok(front)
    };
    while !found {
        occt_parallel::tick();
        let mut i = id1;
        while i * sens1 <= if1 * sens1 && !found && !fini2 {
            occt_parallel::tick();
            found = try_pair(i, if2, i1, i2)?;
            i += sens1;
        }
        if !fini1 {
            if1 += sens1;
            if if1 < 1 || if1 > l1 {
                if1 -= sens1;
                fini1 = true;
            }
        }

        let mut i = id2;
        while i * sens2 <= if2 * sens2 && !found && !fini1 {
            occt_parallel::tick();
            found = try_pair(if1, i, i1, i2)?;
            i += sens2;
        }
        if !fini2 {
            if2 += sens2;
            if if2 < 1 || if2 > l2 {
                if2 -= sens2;
                fini2 = true;
            }
        }
        if fini1 && fini2 {
            break;
        }
    }
    Ok(found)
}

/// `ChFi3d_Parameters`, ChFi3d_Builder_0.cxx line 4673: the parameters of a point on a surface.
pub fn parameters(s: &HSurface, p3d: &Pnt, u: &mut f64, v: &mut f64) -> Result<()> {
    let gas = GeomAdaptorSurface::new(s)?;
    (*u, *v) = match gas.get_type() {
        SurfaceType::Plane => elslib::parameters_pln(&gas.plane()?, p3d),
        SurfaceType::Cylinder => elslib::parameters_cylinder(&gas.cylinder()?, p3d),
        SurfaceType::Cone => elslib::parameters_cone(&gas.cone()?, p3d),
        SurfaceType::Sphere => elslib::parameters_sphere(&gas.sphere()?, p3d),
        SurfaceType::Torus => elslib::parameters_torus(&gas.torus()?, p3d),
        _ => {
            let tool = ProjectPointOnSurf::new(p3d, s, ExtAlgo::Grad)?;
            if tool.nb_points() != 1 {
                return Err(Error::NotDone("ChFi3d_Parameters() - no projection results"));
            }
            tool.parameters(1)?
        }
    };
    Ok(())
}

/// `ChFi3d_TrimCurve`, ChFi3d_Builder_0.cxx line 4715: the piece of a curve between two points.
pub fn trim_curve(gc: &HCurve, first_p: &Pnt, last_p: &Pnt, gtc: &mut Option<HCurve>) -> Result<()> {
    let gac = GeomAdaptorCurve::new(gc)?;
    let (uf, ul) = match gac.get_type() {
        CurveType::Line => {
            let l = gac.line()?;
            (elclib::parameter_lin(&l, first_p), elclib::parameter_lin(&l, last_p))
        }
        CurveType::Circle => {
            let c = gac.circle()?;
            (elclib::parameter_circ(&c, first_p), elclib::parameter_circ(&c, last_p))
        }
        CurveType::Ellipse => {
            let e = gac.ellipse()?;
            (elclib::parameter_elips(&e, first_p), elclib::parameter_elips(&e, last_p))
        }
        CurveType::Hyperbola => {
            let h = gac.hyperbola()?;
            (elclib::parameter_hypr(&h, first_p), elclib::parameter_hypr(&h, last_p))
        }
        CurveType::Parabola => {
            let p = gac.parabola()?;
            (elclib::parameter_parab(&p, first_p), elclib::parameter_parab(&p, last_p))
        }
        _ => {
            let on_curve = |p: &Pnt, what: &'static str| -> Result<f64> {
                let tool = ProjectPointOnCurve::new(p, gc)?;
                if tool.nb_points() != 1 {
                    return Err(Error::NotDone(what));
                }
                Ok(tool.parameter(1)?)
            };
            (
                on_curve(first_p, "ChFi3d_TrimCurve() - no projection results for the first point")?,
                on_curve(last_p, "ChFi3d_TrimCurve() - no projection results for the second point")?,
            )
        }
    };
    *gtc = Some(Arc::new(TrimmedCurve::with_defaults(gc.clone(), uf, ul)?.into()));
    Ok(())
}

/// `GoodExt`, ChFi3d_Builder_0.cxx line 4775: does the extension of a curve from `f` to `l` stay along a direction? The
/// angle may grow to `a` on the way.
pub(crate) fn good_ext(c: &HCurve, v: &Vec3, f: f64, l: f64, a: f64) -> Result<bool> {
    for i in 0..6 {
        let t = f64::from(i) * 0.2;
        let d1 = c.d1((1.0 - t) * f + t * l)?.d1;
        let ang = unchecked::angle(&d1, v);
        let angref = a * t + 0.002;
        if ang > angref {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `ChFi3d_IsG2Closed`, ChFi3d_Builder_0.cxx line 4799: does the end of a curve go on in its start with the same
/// curvature?
pub(crate) fn is_g2_closed(the_curve: &HCurve, the_tolerance: f64) -> Result<bool> {
    let limits =
        CurveLimits { eps_c0: the_tolerance.max(precision::confusion()), ..CurveLimits::new(gp::resolution()) };
    let a_continuity = CurveContinuity::new(
        the_curve,
        the_curve.first_parameter(),
        the_curve,
        the_curve.last_parameter(),
        GeomAbsShape::G2,
        limits,
    )?;
    Ok(a_continuity.is_done() && a_continuity.is_g2()?)
}

/// The number of a `GeomAbs_Shape`: a larger one is smoother.
fn smoothness(s: GeomAbsShape) -> i32 {
    s as i32
}

/// Where an edge lies in the guideline that `ChFi3d_PerformElSpine` makes: a point at its start, with its direction.
fn vertex_with_tangent(cv: &HCurve, e: &Edge, first: f64, last: f64) -> Result<Ax1> {
    let par = if e.orientation() == Orientation::Forward { first } else { last };
    let d = cv.d1(par)?;
    Ok(Ax1::new(d.p, unchecked::dir(&d.d1)))
}

/// Do all poles of a curve lie on the line from its start to its end?
fn is_straight(c: &BSplineCurve) -> Result<bool> {
    let (a, b) = (c.pole(1)?, c.pole(c.nb_poles())?);
    let along = Vec3::from_points(&a, &b);
    let length = along.magnitude();
    let mut straight = length > precision::confusion();
    for i in 2..c.nb_poles() {
        straight &= Vec3::from_points(&a, &c.pole(i)?).crossed(&along).magnitude() <= precision::confusion() * length;
    }
    Ok(straight)
}

/// `ChFi3d_PerformElSpine`, ChFi3d_Builder_0.cxx line 4813: makes the curve of an elementary spine: the edges of the
/// spine in its range as one B-spline, longer at the ends where the range goes past the edges, and smooth.
/// C++ defaults: `is_offset = false`. `near` is how near the curve stays to the edges when it is made smooth;
/// without it, it may move by a tenth of its length, as in OCCT.
pub fn perform_el_spine(
    hes: &mut HElSpine,
    spine: &mut HSpine,
    continuity: GeomAbsShape,
    tol: f64,
    is_offset: bool,
    near: Option<NearEdges>,
) -> Result<()> {
    let sp = spine.get();
    let es = hes.get();
    let mut wf = es.first_parameter();
    let mut wl = es.last_parameter();
    let mut wrefdeb = wf;
    let mut wreffin = wl;
    let mut nwf = wf;
    let mut nwl = wl;
    let nbed = sp.nb_edges();
    let periodic = sp.is_periodic();
    let i_f;
    let mut i_l;
    if periodic {
        let period = sp.period()?;
        nwf = elclib::in_period(wf, -tol, period - tol);
        i_f = sp.index(nwf, true)?;
        nwl = elclib::in_period(wl, tol, period + tol);
        i_l = sp.index(nwl, false)?;
        if nwl < nwf + tol {
            i_l += nbed;
        }
    } else {
        i_f = sp.index(wf, true)?;
        i_l = sp.index(wl, false)?;
        wrefdeb = sp.first_parameter_of(i_f)?.max(wf);
        wreffin = sp.last_parameter_of(i_l)?.min(wl);
    }

    let (mut p_deb, mut vref_deb) = sp.d1(wf)?;
    let (mut p_fin, mut vref_fin) = sp.d1(wl)?;
    normalize(&mut vref_deb);
    normalize(&mut vref_fin);

    // Attention on segmente eventuellement la premiere et la
    // derniere arete.
    // Traitment de la premiere arete
    let edge = |i: i32| -> Result<Edge> {
        let e = if is_offset { sp.offset_edges(i)? } else { sp.edges(i)? };
        // The C++ goes on with the offset of an edge that could not be made, and crashes.
        if e.is_null() { Err(Error::NoSuchObject("ChFi3d_PerformElSpine: no offset edge")) } else { Ok(e.clone()) }
    };
    // `BRepLib::BuildCurve3d(E)` with its defaults, and `BRep_Tool::Curve(E, First, Last)`.
    let build = |e: &Edge| -> Result<bool> { Ok(brep_lib::curves::build_curve3d(e, 1.0e-5, GeomAbsShape::C1, 14, 0)?) };
    let curve_of = |e: &Edge| -> Result<(HCurve, f64, f64)> {
        let (c, first, last) = brep_tool::curve_transformed(e)?;
        Ok((there(c, "ChFi3d_PerformElSpine: an edge without a curve")?, first, last))
    };
    let mut e = edge(i_f)?;
    build(&e)?;
    let tolpared = sp.current_elementary_spine(i_f)?.resolution(tol)?;
    let (mut cv, mut first, mut last) = curve_of(&e)?;
    // Add vertex with tangent
    if es.is_periodic() {
        let ax = vertex_with_tangent(&cv, &e, first, last)?;
        hes.change(|es| es.add_vertex_with_tangent(ax));
    }

    let urefdeb = sp.first_parameter_of(i_f)?;
    let checkdeb = nwf > urefdeb;
    let mut pared = 0.0;
    if checkdeb {
        pared = sp.parameter_on(i_f, nwf, false)?;
    }

    // The parameter on the last edge where the range ends, when it does not end with the edge.
    let end_of_range = |iloc: i32| -> Result<Option<f64>> {
        if nwl < sp.last_parameter_of(iloc)? {
            Ok(Some(sp.parameter_on(iloc, nwl, false)?))
        } else {
            Ok(None)
        }
    };
    if e.orientation() == Orientation::Reversed {
        let sov = first;
        first = cv.reversed_parameter(last);
        last = cv.reversed_parameter(sov);
        if checkdeb {
            pared = cv.reversed_parameter(pared);
        } else {
            pared = first;
        }
        if first < pared {
            first = pared;
        }
        if i_l == i_f {
            pared = match end_of_range(i_l)? {
                Some(p) => cv.reversed_parameter(p),
                None => last,
            };
            if pared < last {
                last = pared;
            }
        }
        cv = Arc::new(cv.reversed());
    } else {
        if !checkdeb {
            pared = first;
        }
        if first < pared {
            first = pared;
        }
        if i_l == i_f {
            pared = end_of_range(i_l)?.unwrap_or(last);
            if pared < last {
                last = pared;
            }
        }
    }

    // Petite veru pour les cas ou un KPart a bouffe l arete
    // sans parvenir a terminer. On tire une droite.
    if (last - first).abs() < tolpared {
        let line = |v: &Vec3, w: f64, p: &Pnt| -> HCurve {
            let d = unchecked::dir(v);
            let olin = Pnt::from_xyz(d.xyz().multiplied(-w).added(p.xyz()));
            Arc::new(Line::from_pnt_dir(olin, d).into())
        };
        if wl < sp.first_parameter_of(1)? + tol {
            let l = line(&es.last_point_and_tgt().1, wl, &p_fin);
            hes.change(|es| es.set_curve(&l))?;
        } else if wf > sp.last_parameter_of(nbed)? - tol {
            let l = line(&es.first_point_and_tgt().1, wf, &p_deb);
            hes.change(|es| es.set_curve(&l))?;
        }
        return Ok(());
    }

    // The piece of an edge. The C++ also makes a B-spline of it and cleans that, and then only looks at the piece.
    // Smoothing of the curve
    let mut i_to_approx_by_c2 = 0;
    let mut piece = |cv: HCurve, first: f64, last: f64| -> Result<HCurve> {
        let tc: HCurve = Arc::new(TrimmedCurve::with_defaults(cv, first, last)?.into());
        let b_is_smooth = is_smooth(&tc)?;
        if near.is_none() && smoothness(tc.continuity()) < smoothness(GeomAbsShape::C2) && !b_is_smooth {
            i_to_approx_by_c2 += 1;
            return Ok(Arc::new(approx_by_c2(&tc)?.into()));
        }
        Ok(tc)
    };
    let mut tc = piece(cv, first, last)?;

    //  Concatenation des aretes suivantes
    let mut concat = CompCurveToBSplineCurve::with_curve(&tc, ParameterisationType::QuasiAngular)?;

    let mut eold = e.clone();
    for i_edge in i_f + 1..=i_l {
        let mut iloc = i_edge;
        if periodic {
            iloc = (i_edge - 1) % nbed + 1;
        }

        e = edge(iloc)?;
        if brep_tool::degenerated(&e) {
            continue;
        }

        let mut eps_v = tol;
        if let Some(v) = top_exp::common_vertex(&eold, &e) {
            eps_v = brep_tool::tolerance_vertex(&v);
        }

        if !build(&e)? {
            return Err(Error::Construction("PerformElSpine : BuildCurve3d error"));
        }

        (cv, first, last) = curve_of(&e)?;
        // Add vertex with tangent
        let ax = vertex_with_tangent(&cv, &e, first, last)?;
        hes.change(|es| es.add_vertex_with_tangent(ax));

        if i_edge == i_l {
            let checkfin = end_of_range(iloc)?;
            pared = checkfin.unwrap_or(last);
            if e.orientation() == Orientation::Reversed {
                let sov = first;
                first = cv.reversed_parameter(last);
                last = cv.reversed_parameter(sov);
                if checkfin.is_some() {
                    pared = cv.reversed_parameter(pared);
                } else {
                    pared = last;
                }
                cv = Arc::new(cv.reversed());
            }
            if pared < last {
                last = pared;
            }
        }

        tc = piece(cv.clone(), first, last)?;

        let tolrac = tol.min(eps_v);
        let mut bof = concat.add(&tc, 2.0 * tolrac, true, true, 0)?;
        // si l'ajout ne s'est pas bien passe on essai d'augmenter la tolerance
        if !bof {
            bof = concat.add(&tc, 2.0 * eps_v, true, true, 0)?;
        }
        if !bof {
            bof = concat.add(&tc, 200.0 * eps_v, true, true, 0)?;
            if !bof {
                return Err(Error::Construction("PerformElSpine: spine merged error"));
            }
        }
        eold = e.clone();
    }

    // On a la portion d elspine calculee sans prolongements sur la partie
    // valide des aretes du chemin.
    let mut bspline = there(concat.bspline_curve().cloned(), "ChFi3d_PerformElSpine: no curve")?;
    // There is a reparametrisation to maximally connect the abscissas of edges.
    let mut bs_noeuds = bspline.knots().to_vec();
    bsplclib::reparametrize(wrefdeb, wreffin, &mut bs_noeuds);
    bspline.set_knots(&bs_noeuds)?;

    // Traitement des Extremites
    let mut caredeb = 0;
    let mut carefin = 0;
    let angle = PI * 0.75;
    let mut local_wl = wl;
    let mut local_wf = wf;
    // The curve longer by `rabdist` at an end, as smooth there as it can be without a turn. `w` moves to the end of it.
    let extended = |bspline: &BSplineCurve, bout: &Pnt, after: bool, dist: f64, wref: f64, v: &Vec3, w: &mut f64| {
        let mut newc = None;
        let mut goodext = false;
        for icont in [3, 2, 1] {
            let mut an_ext_curve: HCurve = Arc::new(bspline.clone().into());
            geomlib::extend_curve_to_point(&mut an_ext_curve, bout, icont, after)?;
            let gacurve = GeomAdaptorCurve::new(&an_ext_curve)?;
            let gcp = AbscissaPoint::with_guess(&gacurve, dist, wref, *w)?;
            if gcp.is_done() {
                *w = gcp.parameter()?;
                goodext = good_ext(&an_ext_curve, v, wref, *w, angle)?;
            }
            newc = Some(an_ext_curve);
            if goodext {
                break;
            }
        }
        match newc.as_deref() {
            Some(Curve::BSpline(b)) => Ok(b.clone()),
            _ => Err(Error::NoSuchObject("ChFi3d_PerformElSpine: the extension is no B-spline")),
        }
    };
    let longer = if es.is_periodic() {
        [false; 2]
    } else {
        [!p_deb.is_equal(&bspline.pole(1)?, tol), !p_fin.is_equal(&bspline.pole(bspline.nb_poles())?, tol)]
    };
    // `PerformSetOfSurfOnElSpine` walks a hundredth of the range beyond both ends, where OCCT has only the polynomials of the
    // last pieces. The piece of an extension is short and the smoothing moves its poles: that far beside it, it is
    // anything. For a chamfer that ends at both ends the extensions go as far as the walk, unless the edges are straight.
    let beyond = if near.is_some() && longer == [true; 2] && !is_straight(&bspline)? { 0.01 * (wl - wf) } else { 0.0 };
    if longer[0] {
        // Prolongement C3 au debut
        // afin d'eviter des pts d'inflexions dans la partie utile de la
        // spine le prolongement se fait jusqu'a un point eloigne.
        let care = bspline.is_rational();
        let rabdist = wrefdeb - wf;
        let bout = p_deb.translated(&vref_deb.multiplied(-(20.0 * rabdist).max(2.0 * beyond)));
        let newc = extended(&bspline, &bout, false, -rabdist, wrefdeb, &vref_deb, &mut wf)?;
        if care {
            caredeb = newc.nb_knots() - bspline.nb_knots();
        }
        bspline = newc;
        local_wf = bspline.first_parameter();
    }

    if longer[1] {
        // Prolongement C3 en fin
        let care = bspline.is_rational();
        let rabdist = wl - wreffin;
        let bout = p_fin.translated(&vref_fin.multiplied((20.0 * rabdist).max(2.0 * beyond)));
        let newc = extended(&bspline, &bout, true, rabdist, wreffin, &vref_fin, &mut wl)?;
        if care {
            carefin = newc.nb_knots() - bspline.nb_knots();
        }
        bspline = newc;
        local_wl = bspline.last_parameter();
    }

    // Reparametrisation et segmentation sur le domaine de la Spine.
    if (bspline.first_parameter() - wf).abs() < tol {
        wf = bspline.first_parameter();
    }
    if (bspline.last_parameter() - wl).abs() < tol {
        wl = bspline.last_parameter();
    }

    if local_wf < wf || local_wl > wl {
        // pour eviter des pb avec segment!
        let (from, to) = if beyond > 0.0 { ((wf - beyond).max(local_wf), (wl + beyond).min(local_wl)) } else { (wf, wl) };
        bspline.segment(from, to, precision::p_confusion())?;
        hes.change(|es| {
            es.set_first_parameter(wf);
            es.set_last_parameter(wl);
        });
    }

    if bspline.is_rational() {
        let c1 = c0_bspline_to_c1_angular(&bspline, tol, 0.1)?;
        // Il faut s'assurer que l'origine n'a pas bouge (cts21158)
        if c1.first_parameter() == bspline.first_parameter() {
            bspline = c1;
        }
    }

    // Deformation eventuelle pour rendre la spine C2.
    // ou C3 pour des approx C2
    if (caredeb != 0 || carefin != 0) && bspline.degree() < 8 {
        bspline.increase_degree(8)?;
    }

    let mut fk = 2;
    let mut lk = bspline.nb_knots() - 1;
    if bspline.is_periodic() {
        fk = 1;
    }
    if caredeb != 0 {
        fk += caredeb;
    }
    if carefin != 0 {
        lk -= carefin;
    }

    let mult_max;
    if continuity == GeomAbsShape::C3 {
        if bspline.degree() < 7 {
            bspline.increase_degree(7)?;
        }
        mult_max = bspline.degree() - 3;
    } else {
        if bspline.degree() < 5 {
            bspline.increase_degree(5)?;
        }
        mult_max = bspline.degree() - 2;
    }
    let far = |of_length: f64| near.map_or(of_length, |n| of_length.min(n.within));
    // correction C2 or C3 (if possible)
    curve_cleaner(&mut bspline, far((wl - wf).abs() * 1.0e-4), 1)?;
    curve_cleaner(&mut bspline, far((wl - wf).abs() * 1.0e-2), mult_max)?;
    let mult_min = (bspline.degree() - 4).max(1);
    let mut ii = fk;
    while ii <= lk {
        occt_parallel::tick();
        let mut added = 0;
        if bspline.multiplicity(ii)? > mult_max {
            let before = bspline.nb_knots();
            smooth_knot(&mut bspline, ii, mult_max, (wl - wf).abs() / 10.0, near)?;
            added = (bspline.nb_knots() - before) / 2;
        }
        ii += added;
        lk += 2 * added;
        // See C4
        if bspline.multiplicity(ii)? > mult_min {
            bspline.remove_knot(ii, mult_min, far((wl - wf).abs() * 1.0e-4))?;
        }
        ii += 1 + added;
    }
    // elspine periodic => BSpline Periodic
    if es.is_periodic() {
        if !bspline.is_periodic() {
            let a_first_multiplicity = bspline.multiplicity(bspline.first_u_knot_index())?;
            let a_last_multiplicity = bspline.multiplicity(bspline.last_u_knot_index())?;
            let should_smooth_closure = a_first_multiplicity.max(a_last_multiplicity) > mult_max
                && (i_to_approx_by_c2 != 0 || !is_g2_closed(&Arc::new(bspline.clone().into()), tol)?);
            bspline.set_periodic();
            if should_smooth_closure {
                smooth_knot(&mut bspline, 1, mult_max, (wl - wf).abs() / 10.0, near)?;
            }
        }
    } else {
        // Otherwise is it necessary to move the poles to adapt
        // them to new tangents ?
        let mut adjust = false;
        let d1 = bspline.d1(wf)?;
        let mut v1 = d1.d1;
        normalize(&mut v1);
        (p_deb, vref_deb) = es.first_point_and_tgt();
        let scaldeb = vref_deb.dot(&v1);
        let disdeb = p_deb.distance(&d1.p);
        if (wf - local_wf).abs() < 1.0e-12 && (scaldeb <= 0.9999999 || disdeb >= tol) {
            // Yes if there was no extension and the tangent is not the good one.
            adjust = true;
        }
        let d2 = bspline.d1(wl)?;
        let mut v2 = d2.d1;
        normalize(&mut v2);
        (p_fin, vref_fin) = es.last_point_and_tgt();
        let scalfin = vref_fin.dot(&v2);
        let disfin = p_fin.distance(&d2.p);
        if (wl - local_wl).abs() < 1.0e-12 && (scalfin <= 0.9999999 || disfin >= tol) {
            // the same at the end
            adjust = true;
        }
        if adjust {
            let mut an_ext_curve: HCurve = Arc::new(bspline.into());
            geomlib::adjust_extremity(&mut an_ext_curve, &p_deb, &p_fin, &vref_deb, &vref_fin)?;
            return Ok(hes.change(|es| es.set_curve(&an_ext_curve))?);
        }
    }

    // Le Resultat
    Ok(hes.change(|es| es.set_curve(&Arc::new(bspline.into())))?)
}

/// `ChFi3d_cherche_face1`, ChFi3d_Builder_0.cxx line 5351: the first face in a list that is not `f1`. When there is none,
/// `f` stays, and an error follows only when it is null.
pub fn cherche_face1(map: &[Shape], f1: &Face, f: &mut Face) -> Result<()> {
    for it in map {
        let fcur = topods::face(it)?;
        if !fcur.is_same(f1) {
            *f = fcur;
            break;
        }
    }
    if f.is_null() {
        return Err(Error::Construction("Failed to find face"));
    }
    Ok(())
}

/// The first edge of a face at a vertex that `leave_out` does not name, with its other vertex.
fn edge_at_vertex(
    v: &Vertex,
    f1: &Face,
    e: &mut Edge,
    vtx: &mut Vertex,
    leave_out: impl Fn(&Edge) -> bool,
) -> Result<()> {
    let mut map_e = IndexedMapOfShape::new();
    top_exp::map_shapes(f1, ShapeEnum::Edge, &mut map_e);
    for ecur in map_e.iter() {
        let ecur = topods::edge(ecur)?;
        if leave_out(&ecur) {
            continue;
        }
        let mut map_v = IndexedMapOfShape::new();
        top_exp::map_shapes(&ecur, ShapeEnum::Vertex, &mut map_v);
        if let [v1, v2] = map_v.keys() {
            let other = if v1.is_same(v) {
                v2
            } else if v2.is_same(v) {
                v1
            } else {
                continue;
            };
            *vtx = topods::vertex(other)?;
            *e = ecur;
            break;
        }
    }
    Ok(())
}

/// `ChFi3d_cherche_element`, ChFi3d_Builder_0.cxx line 5378: the other edge of a face at a vertex, beside `e1`, and its
/// other end.
pub fn cherche_element(v: &Vertex, e1: &Edge, f1: &Face, e: &mut Edge, vtx: &mut Vertex) -> Result<()> {
    edge_at_vertex(v, f1, e, vtx, |ecur| ecur.is_same(e1))?;
    if e.is_null() {
        return Err(Error::Construction("Failed to find element"));
    }
    Ok(())
}

/// `ChFi3d_cherche_edge`, ChFi3d_Builder_0.cxx line 5427: an edge of a face at a vertex that is none of `e1`, and its
/// other end.
pub fn cherche_edge(v: &Vertex, e1: &[Shape], f1: &Face, e: &mut Edge, vtx: &mut Vertex) -> Result<()> {
    edge_at_vertex(v, f1, e, vtx, |ecur| e1.iter().any(|s| ecur.is_same(s)))?;
    if e.is_null() {
        return Err(Error::Construction("Failed to find edge"));
    }
    Ok(())
}

/// `ChFi3d_nbface`, ChFi3d_Builder_0.cxx line 5485: the number of different faces in a list.
pub fn nbface(map_vf: &[Shape]) -> Result<i32> {
    let is_new = |(i, cur): (usize, &Shape)| !map_vf[..i].iter().any(|s| cur.is_same(s));
    Ok(map_vf.iter().enumerate().filter(|&x| is_new(x)).count() as i32)
}

/// `ChFi3d_edge_common_faces`, ChFi3d_Builder_0.cxx line 5515: the two faces at an edge, twice the same one at a seam.
pub fn edge_common_faces(map_ef: &[Shape], f1: &mut Face, f2: &mut Face) -> Result<()> {
    *f1 = topods::face(there(map_ef.first(), "ChFi3d_edge_common_faces: an edge without a face")?)?;
    for it in map_ef {
        let f = topods::face(it)?;
        if !f.is_same(f1) {
            *f2 = f;
            return Ok(());
        }
    }
    *f2 = f1.clone();
    Ok(())
}

/// `ChFi3d_AngleEdge`, ChFi3d_Builder_0.cxx line 5544: the angle between two edges at their common vertex.
pub fn angle_edge(vtx: &Vertex, e1: &Edge, e2: &Edge) -> Result<f64> {
    let away = |e: &Edge| -> Result<Vec3> {
        let b_curv = BRepAdaptorCurve::new(e)?;
        let par_e = vertex_parameter(vtx, e)?;
        let mut dir = b_curv.d1(par_e)?.d1;
        if !vtx.is_same(&top_exp::first_vertex(e, false)) {
            dir.reverse();
        }
        Ok(dir)
    };
    Ok(unchecked::angle(&away(e1)?, &away(e2)?).abs())
}

/// `ChFi3d_ChercheBordsLibres`, ChFi3d_Builder_0.cxx line 5574: the edges at a vertex that only one face has. There are
/// two of them or none.
pub fn cherche_bords_libres(
    my_ve_map: &ChFiDSMap,
    v1: &Vertex,
    bordlibre: &mut bool,
    edgelibre1: &mut Edge,
    edgelibre2: &mut Edge,
) -> Result<()> {
    *bordlibre = false;
    let edges = my_ve_map.find_from_key(v1)?;
    // The first edge that is there once, beside `but`.
    let free = |but: Option<&Edge>| -> Result<Option<Edge>> {
        for it in edges {
            let cur = topods::edge(it)?;
            if brep_tool::degenerated(&cur) || but.is_some_and(|b| cur.is_same(b)) {
                continue;
            }
            if edges.iter().filter(|s| s.is_same(&cur)).count() == 1 {
                return Ok(Some(cur));
            }
        }
        Ok(None)
    };
    if let Some(e) = free(None)? {
        *edgelibre1 = e;
        if let Some(e) = free(Some(edgelibre1))? {
            *edgelibre2 = e;
            *bordlibre = true;
        }
    }
    Ok(())
}

/// `ChFi3d_NbNotDegeneratedEdges`, ChFi3d_Builder_0.cxx line 5636: the number of edges at a vertex with a length. An
/// edge between two faces counts twice.
pub fn nb_not_degenerated_edges(vtx: &Vertex, ve_map: &ChFiDSMap) -> Result<i32> {
    let mut nba = 0;
    for it in ve_map.find_from_key(vtx)? {
        if !brep_tool::degenerated(&topods::edge(it)?) {
            nba += 1;
        }
    }
    Ok(nba)
}

/// `ChFi3d_NbSharpEdges`, ChFi3d_Builder_0.cxx line 5656: the number of edges at a vertex over which the faces do not go
/// on smoothly. An edge between two faces counts twice.
pub fn nb_sharp_edges(vtx: &Vertex, ve_map: &ChFiDSMap, ef_map: &ChFiDSMap) -> Result<i32> {
    let mut nba = 0;
    for it in ve_map.find_from_key(vtx)? {
        let cur = topods::edge(it)?;
        if brep_tool::degenerated(&cur) {
            continue;
        }
        let (mut f1, mut f2) = (Face::default(), Face::default());
        conexfaces(&cur, &mut f1, &mut f2, ef_map)?;
        if f2.is_null() || !ch_fi3d::is_tangent_faces(&cur, &f1, &f2, GeomAbsShape::G2)? {
            nba += 1;
        }
    }
    Ok(nba)
}

/// The number of edges at a vertex from the number of times that the faces have them.
fn edges_from_uses(vtx: &Vertex, ve_map: &ChFiDSMap, nba: i32) -> Result<i32> {
    let mut bordlibre = false;
    cherche_bords_libres(ve_map, vtx, &mut bordlibre, &mut Edge::default(), &mut Edge::default())?;
    Ok(if bordlibre { (nba - 2) / 2 + 2 } else { nba / 2 })
}

/// `ChFi3d_NumberOfEdges`, ChFi3d_Builder_0.cxx line 5685: the number of edges with a length at a vertex.
pub fn number_of_edges(vtx: &Vertex, ve_map: &ChFiDSMap) -> Result<i32> {
    edges_from_uses(vtx, ve_map, nb_not_degenerated_edges(vtx, ve_map)?)
}

/// `ChFi3d_NumberOfSharpEdges`, ChFi3d_Builder_0.cxx line 5708: the number of sharp edges at a vertex.
pub fn number_of_sharp_edges(vtx: &Vertex, ve_map: &ChFiDSMap, e_fmap: &ChFiDSMap) -> Result<i32> {
    edges_from_uses(vtx, ve_map, nb_sharp_edges(vtx, ve_map, e_fmap)?)
}

/// `ChFi3d_cherche_vertex`, ChFi3d_Builder_0.cxx line 5733: the common vertex of two edges, as it lies in the first one.
pub fn cherche_vertex(e1: &Edge, e2: &Edge, vertex: &mut Vertex, trouve: &mut bool) -> Result<()> {
    *trouve = false;
    let (mut map_v1, mut map_v2) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    top_exp::map_shapes(e1, ShapeEnum::Vertex, &mut map_v1);
    top_exp::map_shapes(e2, ShapeEnum::Vertex, &mut map_v2);
    if let Some(v) = map_v1.iter().find(|v| map_v2.contains(v)) {
        *vertex = topods::vertex(v)?;
        *trouve = true;
    }
    Ok(())
}

/// The first seam of a face that `fits`.
fn seam(f: &Face, fits: impl Fn(&Edge) -> bool) -> Result<Option<Edge>> {
    let mut map_e1 = IndexedMapOfShape::new();
    top_exp::map_shapes(f, ShapeEnum::Edge, &mut map_e1);
    let (surf, loc) = brep_tool::surface(f);
    for ecur in map_e1.iter() {
        let ecur = topods::edge(ecur)?;
        if brep_tool::is_closed_on_surface(&ecur, surf.as_ref(), &loc) && fits(&ecur) {
            return Ok(Some(ecur));
        }
    }
    Ok(None)
}

/// `ChFi3d_Couture`, ChFi3d_Builder_0.cxx line 5767: does a face have a seam?
pub fn couture(f: &Face, couture: &mut bool, edgecouture: &mut Edge) -> Result<()> {
    *couture = false;
    if let Some(e) = seam(f, |_| true)? {
        *couture = true;
        *edgecouture = e;
    }
    Ok(())
}

/// `ChFi3d_CoutureOnVertex`, ChFi3d_Builder_0.cxx line 5790: does a face have a seam that ends in a vertex?
pub fn couture_on_vertex(f: &Face, v: &Vertex, couture: &mut bool, edgecouture: &mut Edge) -> Result<()> {
    *couture = false;
    let ends_there = |e: &Edge| {
        let (vf, vl) = top_exp::vertices(e, false);
        vf.is_same(v) || vl.is_same(v)
    };
    if let Some(e) = seam(f, ends_there)? {
        *couture = true;
        *edgecouture = e;
    }
    Ok(())
}

/// `ChFi3d_IsPseudoSeam`, ChFi3d_Builder_0.cxx line 5822: an edge with two curves on a face, beside a real seam of it.
pub fn is_pseudo_seam(e: &Edge, f: &Face) -> Result<bool> {
    if !brep_tool::is_closed_on_face(e, f) {
        return Ok(false);
    }

    let (vf, vl) = top_exp::vertices(e, false);
    let mut explo = Explorer::find(f, ShapeEnum::Edge);
    while explo.more() {
        occt_parallel::tick();
        let ecur = topods::edge(explo.current())?;
        if !ecur.is_same(e) {
            let (v1, v2) = top_exp::vertices(&ecur, false);
            if (v1.is_same(&vf) || v1.is_same(&vl) || v2.is_same(&vf) || v2.is_same(&vl))
                && brep_tools::is_really_closed(&ecur, f)
            {
                return Ok(true);
            }
        }
        explo.next();
    }
    Ok(false)
}

/// `ChFi3d_ApproxByC2`, ChFi3d_Builder_0.cxx line 5852: a B-spline of class C2 through about 101 points of a curve.
pub fn approx_by_c2(c: &HCurve) -> Result<BSplineCurve> {
    let first = c.first_parameter();
    let last = c.last_parameter();
    const NB_POINTS: i32 = 101;

    let mut points = Vec::with_capacity(NB_POINTS as usize);
    let delta = (last - first) / f64::from(NB_POINTS - 1);
    for i in 1..=NB_POINTS - 1 {
        points.push(c.value(first + f64::from(i - 1) * delta)?.xyz().to_array());
    }
    points.push(c.value(last)?.xyz().to_array());

    let approx = points_to_bspline::approximate(
        &points,
        ParametrizationType::ChordLength,
        3,
        8,
        points_to_bspline::Shape::C2,
        1.000001e-3,
    )?;
    if approx.knots.is_empty() {
        return Err(Error::NotDone("ChFi3d_ApproxByC2"));
    }
    Ok(points_to_bspline::curve3d(&approx)?)
}

/// `ChFi3d_IsSmooth`, ChFi3d_Builder_0.cxx line 5872: does the curvature of a curve change without jumps, seen at 30 points
/// between two knots?
pub fn is_smooth(c: &HCurve) -> Result<bool> {
    let gac = GeomAdaptorCurve::new(c)?;

    let ti = gac.intervals(GeomAbsShape::CN)?;
    let nbintv = ti.len().saturating_sub(1);
    let resolution = gp::resolution();
    let mut l_prop = CLProps::new(c, 2, resolution);
    const DISCRETISATION: i32 = 30;

    // The first point where the curve is not straight.
    let mut prev = None;
    'search: for (intrv, w) in ti.windows(2).enumerate() {
        let mut t = w[0];
        let step = (w[1] - t) / f64::from(DISCRETISATION);
        for _ in 1..=DISCRETISATION {
            l_prop.set_parameter(t)?;
            if !l_prop.is_tangent_defined()? {
                return Ok(false);
            }
            if l_prop.curvature()?.abs() > resolution {
                let p1 = c.d0(t)?;
                let p2 = l_prop.centre_of_curvature()?;
                prev = Some((Vec3::from_points(&p1, &p2), intrv));
                break 'search;
            }
            t += step;
        }
    }

    let Some((mut prev_vec, intrv_found)) = prev else {
        return Ok(true);
    };

    for (intrv, w) in ti.windows(2).enumerate().skip(intrv_found) {
        let mut t = w[0];
        let step = (w[1] - t) / f64::from(DISCRETISATION);
        for ii in 1..=DISCRETISATION {
            l_prop.set_parameter(t)?;
            if !l_prop.is_tangent_defined()? {
                return Ok(false);
            }
            if l_prop.curvature()?.abs() > resolution {
                let p1 = c.d0(t)?;
                let p2 = l_prop.centre_of_curvature()?;
                let vec = Vec3::from_points(&p1, &p2);
                if unchecked::angle(&prev_vec, &vec) > PI / 3.0 {
                    return Ok(false);
                }
                let mut ratio = vec.magnitude() / prev_vec.magnitude();
                if ratio < 1.0 {
                    ratio = 1.0 / ratio;
                }
                if ratio > 2.0 && (intrv + 1 != nbintv || ii != DISCRETISATION) {
                    return Ok(false);
                }
                prev_vec = vec;
            }
            t += step;
        }
    }

    Ok(true)
}
