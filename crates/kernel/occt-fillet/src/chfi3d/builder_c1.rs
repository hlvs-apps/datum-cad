// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_C1.cxx`: the end of one stripe at a vertex.
//!
//! `PerformOneCorner` and `IntersectMoreCorner` hold the same steps twice in the C++. Here these are the functions of
//! [`End`]. Of the two variants of `PerformOneCorner` this is `VARIANT1`, the one that OCCT compiles.
//!
//! In the C++ the common points and lines of a surface are references into it. Here [`ChFiDSSurfData`] is asked anew
//! after each change.

use std::rc::Rc;
use std::sync::Arc;

use occt_approx2::geomlib;
use occt_blend::chfids::{
    AnySpine, ChFiDSCommonPoint, ChFiDSFaceInterference, ChFiDSSurfData, HStripe, HSurfData, State as ChFiDSState,
};
use occt_bnd::BndBox;
use occt_brepadaptor::{
    BRepAdaptorCurve2d, BRepAdaptorSurface, Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor,
};
use occt_brepalgo::NormalProjection;
use occt_brepbuilder::make_edge::MakeEdge;

use occt_extrema::ExtPC;
use occt_brepextrema as brep_extrema;
use occt_extrema2::curve::AdCurve;
use occt_extrema2::ext_cc::ExtCC;
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_extrema2::int_cs::{HInter, IntersectionPoint as CSPoint};
use occt_extrema2::locate_ext_cc::LocateExtCC;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{
    Curve, CurveType, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface,
    Shape as GeomAbsShape, Surface, TrimmedCurve,
};
use occt_geomint::IntSS;
use occt_gp::{elclib, precision, Pnt, Pnt2d};
use occt_int2d::intres2d::IntersectionPoint;
use occt_int2d::GInter;
use occt_math::function_all_roots::FunctionSample;
use occt_projapprox::brep_tool::curve_on_surface;
use occt_projapprox::geom_proj_lib;
use occt_topo::brep::{tool as brep_tool, Continuity};
use occt_topo::{
    top_exp, topods, Builder as BRepBuilder, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum,
    Vertex,
};
use occt_topopebrep::ds::{Curve as DSCurve, DataStructure, Kind, Point as DSPoint, SolidSurfaceInterference, Transition};
use occt_topopebrep::ds::{HInterference, Surface as DSSurface};

use super::builder::{end_on_surf, spine_of, surf_data_at, surface_in_ds};
use super::builder_0::{
    angle_edge, boite, bound_fac, bound_surf, cherche_bords_libres, cherche_edge, cherche_element, cherche_face1,
    cherche_vertex, compute_arete, compute_curves, compute_pcurv_geom, couture, couture_on_vertex, edge_common_faces,
    edge_state, enlarge_box_by_edge, enlarge_box_by_pcurve, enlarge_box_by_surf_data, eval_tol_reached, fil_curve_in_ds,
    fil_point_in_ds, fil_vertex_in_ds, index_of_surf_data, index_point_in_ds, is_equal, is_pseudo_seam, nb_not_degenerated_edges,
    nbface, orientation_in_edge, set_point_tolerance, there, vertex_pnt,
};
use super::builder_2::{edge_in_face, get_curve_on_surface, has_vertex};
use super::ch_fi3d::is_tangent_faces;
use super::Builder;
use crate::error::{Error, Result};

/// The pcurve of an edge on a face, which must be there.
pub(crate) fn pcurve(e: &Edge, f: &Face) -> Result<HCurve2d> {
    get_curve_on_surface(e, f).ok_or(Error::Construction("Failed to get p-curve of edge"))
}

/// The curve of a data structure, which must be there.
pub(crate) fn curve_in_ds(dstr: &DataStructure, i: i32) -> Result<HCurve> {
    there(dstr.curve(i).curve().cloned(), "TopOpeBRepDS_Curve without a curve")
}

/// `TopoDS::Face(DStr.Shape(I))`.
pub(crate) fn face_in_ds(dstr: &DataStructure, i: i32) -> Result<Face> {
    Ok(topods::face(&dstr.shape(i, true))?)
}

/// `new Geom_TrimmedCurve(C, U1, U2)`.
pub(crate) fn trimmed(c: &HCurve, u1: f64, u2: f64) -> Result<HCurve> {
    Ok(Arc::new(TrimmedCurve::new(c.clone(), u1, u2, true, true)?.into()))
}

/// `new Geom2d_TrimmedCurve(C, U1, U2)`.
pub(crate) fn trimmed2d(c: &HCurve2d, u1: f64, u2: f64) -> Result<HCurve2d> {
    Ok(Arc::new(TrimmedCurve2d::new(c.clone(), u1, u2, true, true)?.into()))
}

/// The curve without the cut that a trimmed curve is.
fn basis2d(c: HCurve2d) -> HCurve2d {
    match &*c {
        Curve2d::Trimmed(t) => t.basis_curve().clone(),
        _ => c,
    }
}

/// `C->D0(C->FirstParameter())` and `C->D0(C->LastParameter())`.
fn end_points(c: &HCurve) -> Result<(Pnt, Pnt)> {
    Ok((c.d0(c.first_parameter())?, c.d0(c.last_parameter())?))
}

/// One end of the intersection of two surfaces, as `ChFi3d_ComputeCurves` takes it.
pub(crate) fn on_both(p1: &Pnt2d, p2: &Pnt2d) -> [f64; 4] {
    [p1.x(), p1.y(), p2.x(), p2.y()]
}

/// Puts an interference on a curve.
pub(crate) fn add_to_curve(dstr: &DataStructure, i: i32, interf: HInterference) {
    dstr.change_curve_interferences(i, |l| l.push(interf));
}

/// Puts an interference on a surface.
pub(crate) fn add_to_surface(dstr: &DataStructure, i: i32, interf: HInterference) {
    dstr.change_surface_interferences(i, |l| l.push(interf));
}

/// Puts an interference on a shape.
pub(crate) fn add_to_shape(dstr: &DataStructure, i: i32, interf: HInterference) -> Result<()> {
    Ok(dstr.change_shape_interferences(i, |l| l.push(interf))?)
}

/// An end of a curve in the data structure: a point or a vertex, and its parameter.
#[derive(Clone, Copy)]
pub(crate) struct CurveEnd {
    pub index: i32,
    pub par: f64,
    pub is_vertex: bool,
}

impl CurveEnd {
    pub(crate) fn point(index: i32, par: f64) -> Self {
        Self { index, par, is_vertex: false }
    }
}

/// Puts both ends on a curve.
pub(crate) fn add_ends(dstr: &DataStructure, icurv: i32, first: CurveEnd, last: CurveEnd) -> Result<()> {
    add_to_curve(dstr, icurv, fil_point_in_ds(Orientation::Forward, icurv, first.index, first.par, first.is_vertex)?);
    add_to_curve(dstr, icurv, fil_point_in_ds(Orientation::Reversed, icurv, last.index, last.par, last.is_vertex)?);
    Ok(())
}

/// Raises the tolerance of a point.
pub(crate) fn raise_point_tolerance(dstr: &DataStructure, i: i32, tol: f64) -> Result<()> {
    Ok(dstr.change_point(i, |p| p.set_tolerance(f64::max(p.tolerance(), tol)))?)
}

/// `Seq.Remove(From, To)` on the surfaces of a stripe.
pub(crate) fn remove_surf_data(stripe: &HStripe, from: i32, to: i32) -> Result<()> {
    let nb = stripe.get().set_of_surf_data().len() as i32;
    if from < 1 || from > to || to > nb {
        return Err(Error::OutOfRange("ChFiDS_Stripe::SetOfSurfData()->Remove"));
    }
    stripe.change(|s| {
        s.change_set_of_surf_data().drain(from as usize - 1..to as usize);
    });
    Ok(())
}

/// `recadre`, ChFi3d_Builder_C1.cxx line 118: the parameter or the one a period further, whichever is nearer to `ref_`.
pub(crate) fn recadre(p: f64, ref_: f64, isfirst: bool, first: f64, last: f64) -> f64 {
    let pp = if isfirst { p - (last - first) } else { p + (last - first) };
    if (pp - ref_).abs() < (p - ref_).abs() {
        pp
    } else {
        p
    }
}

/// `Update`, ChFi3d_Builder_C1.cxx line 147: where a line of a fillet comes nearest to a curve on the end face. The line
/// ends there when it is nearer than `tol`.
pub(crate) fn update_curves(
    fb: &SurfaceAdaptor,
    pcfb: &Curve2dAdaptor,
    surf: &SurfaceAdaptor,
    fi: &mut ChFiDSFaceInterference,
    cp: &mut ChFiDSCommonPoint,
    p2dbout: &mut Pnt2d,
    isfirst: bool,
    pared: &mut f64,
    wop: &mut f64,
    tol: f64,
) -> Result<bool> {
    let c1 = AdCurve::new(CurveOnSurface::new(pcfb.clone(), fb.clone())?.into())?;
    let pc = there(fi.p_curve_on_surf(), "ChFiDS_FaceInterference::PCurveOnSurf")?;
    let hpc = Geom2dAdaptorCurve::new(pc)?;
    let c2 = AdCurve::new(CurveOnSurface::new(hpc.into(), surf.clone())?.into())?;
    let ext = LocateExtCC::new(&c1, &c2, *pared, *wop)?;
    if ext.is_done() && ext.square_distance()? < tol * tol {
        let (ponc1, ponc2) = ext.point()?;
        *p2dbout = pcfb.value(ponc1.parameter())?;
        *pared = ponc1.parameter();
        *wop = ponc2.parameter();
        fi.set_parameter(*wop, isfirst);
        cp.reset();
        cp.set_point(ponc1.value());
        return Ok(true);
    }
    Ok(false)
}

/// `Update`, ChFi3d_Builder_C1.cxx line 191: where a curve in space, the line of a fillet, cuts the end face. The line
/// ends at the point that is nearest to the parameter `wop`.
pub(crate) fn update_surface_curve(
    fb: &SurfaceAdaptor,
    ct: &CurveAdaptor,
    fi: &mut ChFiDSFaceInterference,
    cp: &mut ChFiDSCommonPoint,
    p2dbout: &mut Pnt2d,
    isfirst: bool,
    wop: &mut f64,
) -> Result<bool> {
    // check if in KPart the limits of the tangency line
    // are already in place at this stage.
    // Modif lvt : the periodic cases are reframed, espercially if nothing was found.
    let (uf, ul) = (ct.first_parameter(), ct.last_parameter());
    let isperiodic = ct.is_periodic()?;
    let intersection = HInter::perform(&AdCurve::new(ct.clone())?, fb)?;
    if !intersection.is_done() {
        return Ok(false);
    }

    let mut sol = None;
    let mut dist = precision::infinite();
    for pint in &intersection.points {
        let w = if isperiodic { recadre(pint.w, *wop, isfirst, uf, ul) } else { pint.w };
        if uf <= w && ul >= w && (w - *wop).abs() < dist {
            sol = Some(pint);
            dist = (w - *wop).abs();
        }
    }
    let mut solbis = None;
    let mut distbis = precision::infinite();
    if isperiodic {
        for pint in &intersection.points {
            let w = pint.w;
            if uf <= w
                && ul >= w
                && (w - *wop).abs() < distbis
                && ((w - ul).abs() <= 0.01 || (w - uf).abs() <= 0.01)
            {
                let wbis = recadre(w, *wop, isfirst, uf, ul);
                solbis = Some((pint, wbis));
                distbis = (wbis - *wop).abs();
            }
        }
    }

    let (pint, w) = match (sol, solbis) {
        (sol, Some((pint, wbis))) if sol.is_none() || dist > distbis => (pint, wbis),
        (Some(pint), _) if isperiodic => (pint, elclib::in_period(pint.w, uf, ul)),
        (Some(pint), _) => (pint, pint.w),
        (None, _) => return Ok(false),
    };
    p2dbout.set_coord(pint.u, pint.v);
    fi.set_parameter(w, isfirst);
    cp.reset();
    cp.set_point(ct.value(w)?);
    *wop = w;
    Ok(true)
}

/// `IntersUpdateOnSame`, ChFi3d_Builder_C1.cxx line 292: ends the line `c3d_fi` of a fillet at the face `fprol`, whose
/// adaptor `h_bs` goes on behind the edge `eprol`.
///
/// `h_gs` is the surface of the fillet, `fop` the face at the line, `vtx` the vertex of the corner. The parameters on
/// `fprol` and on the line come back in `fprol_uv` and `c3d_u`.
pub(crate) fn inters_update_on_same(
    h_gs: &SurfaceAdaptor,
    h_bs: &SurfaceAdaptor,
    c3d_fi: &HCurve,
    fop: &Face,
    fprol: &Face,
    eprol: &Edge,
    vtx: &Vertex,
    is_first: bool,
    tol: f64,
    f_iop: &mut ChFiDSFaceInterference,
    c_pop: &mut ChFiDSCommonPoint,
    fprol_uv: &mut Pnt2d,
    c3d_u: &mut f64,
) -> Result<bool> {
    // add more or less restrictive criterions to
    // decide if the intersection is done with the face at
    // extended end or if the end is sharp.
    let hc3df = if c3d_fi.is_periodic() {
        GeomAdaptorCurve::new(c3d_fi)?
    } else {
        GeomAdaptorCurve::with_bounds(c3d_fi, f_iop.first_parameter(), f_iop.last_parameter())?
    };
    if update_surface_curve(h_bs, &hc3df.into(), f_iop, c_pop, fprol_uv, is_first, c3d_u)? {
        return Ok(true);
    }

    if !is_tangent_faces(eprol, fprol, fop, GeomAbsShape::G1)? {
        return Ok(false);
    }

    let pcprol = Geom2dAdaptorCurve::new(&pcurve(eprol, fprol)?)?;
    let mut partemp = brep_tool::parameter(vtx, eprol)?;
    update_curves(h_bs, &pcprol.into(), h_gs, f_iop, c_pop, fprol_uv, is_first, &mut partemp, c3d_u, tol)
}

/// `Update`, ChFi3d_Builder_C1.cxx line 349: moves the end of a line of a fillet and its point on an edge to where the
/// curves of both on their surfaces are nearest to each other.
pub(crate) fn update_edge(
    face: &SurfaceAdaptor,
    edonface: &Curve2dAdaptor,
    surf: &SurfaceAdaptor,
    fi: &mut ChFiDSFaceInterference,
    cp: &mut ChFiDSCommonPoint,
    isfirst: bool,
) -> Result<bool> {
    if !cp.is_on_arc() {
        return Ok(false);
    }
    let c1 = AdCurve::new(CurveOnSurface::new(edonface.clone(), face.clone())?.into())?;
    let pc = there(fi.p_curve_on_surf(), "ChFiDS_FaceInterference::PCurveOnSurf")?;
    let (f, l) = (fi.first_parameter(), fi.last_parameter());
    let delta = 0.1 * (l - f);
    let f = f64::max(f - delta, pc.first_parameter());
    let l = f64::min(l + delta, pc.last_parameter());
    let hpc = Geom2dAdaptorCurve::with_bounds(pc, f, l)?;
    let c2 = AdCurve::new(CurveOnSurface::new(hpc.into(), surf.clone())?.into())?;

    let ext = LocateExtCC::new(&c1, &c2, cp.parameter_on_arc()?, fi.parameter(isfirst))?;
    if !ext.is_done() {
        return Ok(false);
    }
    let (ponc1, ponc2) = ext.point()?;
    let mut parltg = ponc2.parameter();
    if !(parltg > f && parltg < l) {
        return Ok(false);
    }
    if let Some(p_con_f) = fi.p_curve_on_face().cloned().map(basis2d) {
        if !p_con_f.is_periodic() {
            if isfirst {
                let fpar = p_con_f.first_parameter();
                if parltg < fpar {
                    parltg = fpar;
                }
            } else {
                let lpar = p_con_f.last_parameter();
                if parltg > lpar {
                    parltg = lpar;
                }
            }
        }
    }
    fi.set_parameter(parltg, isfirst);
    cp.set_arc(cp.tolerance(), cp.arc()?.clone(), ponc1.parameter(), cp.transition_on_arc()?);
    Ok(true)
}

/// `ChFi3d_ExtendSurface`, ChFi3d_Builder_C1.cxx line 421: makes a spline surface longer on all sides, by its diagonal.
/// `prol` tells whether that is done.
pub(crate) fn extend_surface(s: &mut HSurface, prol: &mut bool) -> Result<()> {
    if *prol || !matches!(**s, Surface::BSpline(_) | Surface::Bezier(_)) {
        return Ok(());
    }
    *prol = true;

    let (umin, umax, vmin, vmax) = s.bounds();
    let length = s.d0(umin, vmin)?.distance(&s.d0(umax, vmax)?);
    for (in_u, after) in [(false, true), (true, true), (false, false), (true, false)] {
        geomlib::extend_surf_by_length(s, length, 1, in_u, after)?;
    }
    Ok(())
}

/// `ComputeCurve2d`, ChFi3d_Builder_C1.cxx line 456: the projection of a curve onto a face. `c2d` stays when there is
/// none.
pub(crate) fn compute_curve2d(ct: &HCurve, face: &Face, c2d: &mut Option<HCurve2d>) -> Result<()> {
    let bedge = MakeEdge::curve(ct)?;
    let mut ort_proj = NormalProjection::new();
    ort_proj.init(face);
    ort_proj.add(bedge.edge()?)?;
    ort_proj.set_params(1.0e-6, 1.0e-6, Continuity::C1, 14, 16);
    ort_proj.set_limit(false);
    ort_proj.compute3d(false);
    ort_proj.build()?;
    if ort_proj.is_done() {
        let mut map_e1 = IndexedMapOfShape::new();
        top_exp::map_shapes(ort_proj.projection(), ShapeEnum::Edge, &mut map_e1);
        if let Some(e1) = map_e1.keys().first() {
            *c2d = get_curve_on_surface(&topods::edge(e1)?, face);
        }
    }
    Ok(())
}

/// Brings two parameters of a period into the same one. The second one moves when `refon1`.
fn recale_parameter(u1: &mut f64, u2: &mut f64, period: f64, refon1: bool) {
    if (*u2 - *u1).abs() > 0.5 * period {
        // The one that moves goes up when it is the smaller one.
        let shift = if (*u2 < *u1) == refon1 { period } else { -period };
        if refon1 {
            *u2 += shift;
        } else {
            *u1 += shift;
        }
    }
}

/// `ChFi3d_Recale`, ChFi3d_Builder_C1.cxx line 487: brings two points of a face with a period into the same one. The
/// second one moves when `refon1`.
pub(crate) fn recale(bs: &BRepAdaptorSurface, p1: &mut Pnt2d, p2: &mut Pnt2d, refon1: bool) -> Result<()> {
    let mut surf = there(bs.geom_surface(), "ChFi3d_Recale: no surface")?;
    if let Surface::RectangularTrimmed(ts) = &**surf {
        surf = ts.basis_surface();
    }
    let ((mut u1, mut v1), (mut u2, mut v2)) = (p1.coord(), p2.coord());
    if surf.is_u_periodic() {
        recale_parameter(&mut u1, &mut u2, surf.u_period()?, refon1);
    }
    if surf.is_v_periodic() {
        recale_parameter(&mut v1, &mut v2, surf.v_period()?, refon1);
    }
    p1.set_coord(u1, v1);
    p2.set_coord(u2, v2);
    Ok(())
}

/// `ChFi3d_SelectStripe`, ChFi3d_Builder_C1.cxx line 558: goes on from `it` to the stripe that ends at the vertex on the
/// same side as the edge beside it, when the corner is only being prepared.
pub fn select_stripe(stripes: &[HStripe], it: &mut usize, vtx: &Vertex, the_prepare_on_same: bool) -> Result<bool> {
    if !the_prepare_on_same {
        return Ok(true);
    }
    while let Some(stripe) = stripes.get(*it) {
        occt_parallel::tick();
        let mut sens = 0;
        index_of_surf_data(vtx, stripe, &mut sens)?;
        if spine_of(stripe)?.get().status(sens == 1) == ChFiDSState::OnSame {
            return Ok(true);
        }
        *it += 1;
    }
    Ok(false)
}

/// `cherche_face`, ChFi3d_Builder_C1.cxx line 1660: the first face of a list that has the edge `e` and is none of the
/// three given ones. When there is none `f` stays, and an error follows only when it is null.
fn cherche_face(map: &[Shape], e: &Edge, f1: &Face, f2: &Face, f3: &Face, f: &mut Face) -> Result<()> {
    for it in map {
        let fcur = topods::face(it)?;
        if !fcur.is_same(f1) && !fcur.is_same(f2) && !fcur.is_same(f3) && contain_e(&fcur, e) {
            *f = fcur;
            break;
        }
    }
    if f.is_null() {
        return Err(Error::Construction("Failed to find face."));
    }
    Ok(())
}

/// `cherche_edge1`, ChFi3d_Builder_C1.cxx line 1701: the first edge of `f1` that `f2` has too. When there is none `edge`
/// stays, and an error follows only when it is null.
pub(crate) fn cherche_edge1(f1: &Face, f2: &Face, edge: &mut Edge) -> Result<()> {
    let (mut map_e1, mut map_e2) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    top_exp::map_shapes(f1, ShapeEnum::Edge, &mut map_e1);
    top_exp::map_shapes(f2, ShapeEnum::Edge, &mut map_e2);
    if let Some(e) = map_e1.iter().find(|e| map_e2.contains(e)) {
        *edge = topods::edge(e)?;
    }
    if edge.is_null() {
        return Err(Error::Construction("Failed to find edge."));
    }
    Ok(())
}

/// `containV`, ChFi3d_Builder_C1.cxx line 1737.
fn contain_v(f1: &Face, v: &Vertex) -> bool {
    has_vertex(f1, v)
}

/// `containE`, ChFi3d_Builder_C1.cxx line 1764.
fn contain_e(f1: &Face, e: &Edge) -> bool {
    let mut ex = Explorer::find(f1, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        if ex.current().is_same(e) {
            return true;
        }
        ex.next();
    }
    false
}

/// `IsShrink`, ChFi3d_Builder_C1.cxx line 1792: does a curve stay at one U (`is_u`) or V between two parameters?
pub(crate) fn is_shrink(pc: &Geom2dAdaptorCurve, pf: f64, pl: f64, param: f64, is_u: bool, tol: f64) -> Result<bool> {
    let away = |u: f64| -> Result<f64> {
        let p = pc.value(u)?;
        Ok((if is_u { p.x() } else { p.y() } - param).abs())
    };
    match pc.get_type() {
        CurveType::Line => Ok(away(pf)? <= tol && away(pl)? <= tol),
        CurveType::BezierCurve | CurveType::BSplineCurve => {
            let a_sample = FunctionSample::new(pf, pl, 10);
            for i in 1..=a_sample.nb_points() {
                if away(a_sample.get_parameter(i))? > tol {
                    return Ok(false);
                }
            }
            Ok(true)
        }
        _ => Ok(false),
    }
}

/// Where the seam of a face cuts a curve.
struct SeamCut {
    /// The point in the data structure.
    point: i32,
    /// Its parameter on the seam.
    par1: f64,
    /// Its parameter on the curve.
    par2: f64,
    /// The two pieces of the curve in the data structure.
    icurv: [i32; 2],
    curv: [HCurve; 2],
}

impl SeamCut {
    fn new(dstr: &DataStructure, p: Pnt, par1: f64, par2: f64, cc: &HCurve, range: [f64; 2], tol: f64) -> Result<Self> {
        let point = dstr.add_point(&DSPoint::new(p, 1.0e-4));
        let curv = [trimmed(cc, range[0], par2)?, trimmed(cc, par2, range[1])?];
        let [c1, c2] = &curv;
        let icurv = [c1, c2].map(|c| dstr.add_curve(&mut DSCurve::new(Some(c.clone()), tol, false)));
        Ok(Self { point, par1, par2, icurv, curv })
    }

    /// Ends the seam at the point, `near` being its orientation when the point is nearer to the start of the seam.
    fn limit_seam(&self, dstr: &DataStructure, edgecouture: &Edge, near: Orientation) -> Result<()> {
        let iarc = dstr.add_shape(edgecouture);
        let pard = brep_tool::parameter(&top_exp::first_vertex(edgecouture, false), edgecouture)?;
        let parf = brep_tool::parameter(&top_exp::last_vertex(edgecouture, false), edgecouture)?;
        let ori = if (self.par1 - pard).abs() < (parf - self.par1).abs() { near } else { near.reverse() };
        add_to_shape(dstr, iarc, fil_point_in_ds(ori, iarc, self.point, self.par1, false)?)
    }

    /// Puts the ends on the two pieces: `first` and `last` are those of the whole curve.
    fn add_ends(&self, dstr: &DataStructure, first: CurveEnd, last: CurveEnd) -> Result<()> {
        let cut = CurveEnd::point(self.point, self.par2);
        add_ends(dstr, self.icurv[0], first, cut)?;
        add_ends(dstr, self.icurv[1], cut, last)
    }

    /// Puts the two pieces on a face, with their projections onto the face `onto`.
    fn add_to_face(
        &self,
        dstr: &DataStructure,
        iface: i32,
        onto: &Face,
        c2d: &mut [Option<HCurve2d>; 2],
        et: Orientation,
    ) -> Result<()> {
        for i in 0..2 {
            compute_curve2d(&self.curv[i], onto, &mut c2d[i])?;
            add_to_shape(dstr, iface, fil_curve_in_ds(self.icurv[i], iface, c2d[i].as_ref(), et)?)?;
        }
        Ok(())
    }
}

/// The curve where a fillet meets the face at its end.
struct EndCurve {
    /// In space (`Cc`), on the fillet (`Ps`) and on the face (`Pc`).
    cc: HCurve,
    ps: HCurve2d,
    pc: HCurve2d,
    tolreached: f64,
    /// Where the seam of the face cuts it.
    cut: Option<SeamCut>,
    edgecouture: Edge,
}

impl EndCurve {
    fn range(&self) -> [f64; 2] {
        [self.cc.first_parameter(), self.cc.last_parameter()]
    }
}

/// The side of a fillet that ends at an edge (`Ad`) and the other one, whose face (`Op`) goes on to the corner.
struct Sides {
    /// `IFadArc`: 1 or 2.
    ad: i32,
    /// The edge of the first side, `Arcpiv`.
    arcpiv: Edge,
    fad: Face,
    fop: Face,
}

impl Sides {
    /// `IFopArc`.
    fn op(&self) -> i32 {
        3 - self.ad
    }
}

/// One end of a stripe at a vertex: what the functions of this file work on.
struct End<'a> {
    b: &'a Builder,
    dstr: &'a DataStructure,
    vtx: Vertex,
    stripe: HStripe,
    spine: Rc<AnySpine>,
    /// The surface of the stripe that lies at the vertex.
    fd: HSurfData,
    isfirst: bool,
}

impl<'a> End<'a> {
    /// The end of a stripe at the vertex. Surfaces behind it that lie on no face are taken away.
    fn new(b: &'a Builder, dstr: &'a DataStructure, vtx: Vertex, stripe: HStripe) -> Result<Self> {
        let spine = spine_of(&stripe)?.get();
        let mut sens = 0;
        // Choose proper SurfData
        let mut num = index_of_surf_data(&vtx, &stripe, &mut sens)?;
        let isfirst = sens == 1;
        loop {
            occt_parallel::tick();
            let st = stripe.get();
            let seq = st.set_of_surf_data();
            let more = if isfirst { num < seq.len() as i32 } else { num > 1 };
            let sd = surf_data_at(seq, num)?;
            if !more || (sd.get().index_of_s1() != 0 && sd.get().index_of_s2() != 0) {
                return Ok(Self { b, dstr, vtx, stripe, spine, fd: sd, isfirst });
            }
            remove_surf_data(&stripe, num, num)?; // The surplus is removed
            if !isfirst {
                num -= 1;
            }
        }
    }

    /// The common point `CV1` or `CV2`.
    fn cv(&self, on_s: i32) -> ChFiDSCommonPoint {
        self.fd.get().vertex(self.isfirst, on_s).clone()
    }

    /// `Arcspine`, the edge of the spine at the vertex.
    fn arcspine(&self) -> Result<Edge> {
        Ok(self.spine.edges(if self.isfirst { 1 } else { self.spine.nb_edges() })?.clone())
    }

    /// Changes the line and the common point of one side together.
    fn change_side<R>(
        &self,
        on_s: i32,
        f: impl FnOnce(&mut ChFiDSFaceInterference, &mut ChFiDSCommonPoint) -> Result<R>,
    ) -> Result<R> {
        change_side(&self.fd, self.isfirst, on_s, f)
    }

    /// The surface of the fillet.
    fn surface(&self) -> Result<HSurface> {
        surface_in_ds(self.dstr, self.fd.get().surf())
    }

    /// The faces at both sides, and the face behind the edge of the side `ad`, which is returned without check of its
    /// unicity. When there is none `fv` stays.
    fn sides(&self, ad: i32, fv: &mut Face) -> Result<Sides> {
        let fd = self.fd.get();
        let arcpiv = fd.vertex(self.isfirst, ad).arc()?.clone();
        let fad = face_in_ds(self.dstr, fd.index(ad))?;
        let fop = face_in_ds(self.dstr, fd.index(3 - ad))?;
        if let Some(f) = self.b.my_ef_map.find_from_key(&arcpiv)?.iter().find(|f| !fad.is_same(f)) {
            *fv = topods::face(f)?;
        }
        Ok(Sides { ad, arcpiv, fad, fop })
    }

    /// `Arcprol`, the other edge of the end face at the vertex, that is to be extended, and how it lies in the face.
    fn edge_to_extend(&self, arcpiv: &Edge, fv: &Face) -> Result<Option<(Edge, Orientation)>> {
        for it in self.b.my_ve_map.find_from_key(&self.vtx)? {
            if arcpiv.is_same(it) {
                continue;
            }
            if let Some(e) = edge_in_face(it, fv)? {
                return Ok(Some((topods::edge(it)?, e.orientation())));
            }
        }
        Ok(None)
    }

    /// The end face with its whole surface, made longer when that is a spline: the face then gets a new surface in the
    /// data structure.
    fn extended_face(&self, fv: &Face) -> Result<BRepAdaptorSurface> {
        let mut sface = there(brep_tool::surface_transformed(fv)?, "BRep_Tool::Surface")?;
        let mut prol = false;
        extend_surface(&mut sface, &mut prol)?;
        if prol {
            let ffv = BRepBuilder.make_face(Some(sface.clone()), brep_tool::tolerance_face(fv));
            self.dstr.set_new_surface(fv, sface);
            Ok(BRepAdaptorSurface::new(&ffv, false)?)
        } else {
            Ok(BRepAdaptorSurface::new(fv, false)?)
        }
    }

    /// The edge that the common point of a side lies on, in the end face.
    fn edge_on_face(&self, on_s: i32, fv: &Face) -> Result<Curve2dAdaptor> {
        Ok(BRepAdaptorCurve2d::new(self.cv(on_s).arc()?, fv)?.into())
    }

    /// Ends the line of a side where that edge comes nearest.
    fn end_on_edge(&self, on_s: i32, pced: &Curve2dAdaptor, hbs: &SurfaceAdaptor, hgs: &SurfaceAdaptor) -> Result<bool> {
        self.change_side(on_s, |fi, cp| update_edge(hbs, pced, hgs, fi, cp, self.isfirst))
    }

    /// The point where the line of a side ends, on the surface of the fillet.
    fn point_on_fillet(&self, on_s: i32) -> Result<Pnt2d> {
        line_end(self.fd.get().interference(on_s), self.isfirst)
    }

    /// The point of a side on the end face, from the edge that it lies on.
    fn point_on_face(&self, on_s: i32, fv: &Face) -> Result<Pnt2d> {
        let cv = self.cv(on_s);
        Ok(pcurve(cv.arc()?, fv)?.value(cv.parameter_on_arc()?)?)
    }

    /// The intersection of the fillet with the end face, whose adaptor is cut around it. `open` is the side that ends in
    /// the air, with its point on the extended face.
    fn meet_end_face(&self, fv: &Face, bs: &mut BRepAdaptorSurface, open: Option<(i32, Pnt2d)>) -> Result<EndCurve> {
        let hgs = bound_surf(self.dstr, &self.fd, 1, 2)?;
        let mut pfac = [Pnt2d::default(); 2];
        for (on_s, p) in (1..).zip(&mut pfac) {
            *p = match open {
                Some((op, p2dbout)) if op == on_s => p2dbout,
                _ => self.point_on_face(on_s, fv)?,
            };
        }
        let [mut pfac1, mut pfac2] = pfac;
        let (pfil1, pfil2) = (self.point_on_fillet(1)?, self.point_on_fillet(2)?);
        if let Some((op, _)) = open {
            recale(bs, &mut pfac1, &mut pfac2, op == 2)?;
        }

        let pardeb = on_both(&pfil1, &pfac1);
        let parfin = on_both(&pfil2, &pfac2);
        bound_around(bs, &pfac1, &pfac2)?;

        let (mut cc, mut ps, mut pc) = (None, None, None);
        let mut tolreached = self.b.tolapp3d;
        if !compute_curves(
            &hgs.into(), &bs.to_surface(), &pardeb, &parfin, &mut cc, &mut ps, &mut pc, self.b.tolapp3d, self.b.tol2d,
            &mut tolreached, true,
        )? {
            return Err(Error::NotDone("OneCorner : echec calcul intersection"));
        }
        const NO_CURVE: &str = "ChFi3d_ComputeCurves";
        let (cc, ps, pc) = (there(cc, NO_CURVE)?, there(ps, NO_CURVE)?, there(pc, NO_CURVE)?);
        let mut curve = EndCurve { cc, ps, pc, tolreached, cut: None, edgecouture: Edge::default() };
        self.cut_at_seam(fv, &mut curve)?;
        Ok(curve)
    }

    /// determine if the curve has an intersection with edge of sewing
    fn cut_at_seam(&self, fv: &Face, curve: &mut EndCurve) -> Result<()> {
        let mut is_seam = false;
        couture(fv, &mut is_seam, &mut curve.edgecouture)?;
        if !is_seam || brep_tool::degenerated(&curve.edgecouture) {
            return Ok(());
        }
        let c = there(brep_tool::curve_transformed(&curve.edgecouture)?.0, "BRep_Tool::Curve")?;
        let basis = match &*c {
            Curve::Trimmed(t) => t.basis_curve().clone(),
            _ => c,
        };
        let (cur1, cur2) = (GeomAdaptorCurve::new(&basis)?, GeomAdaptorCurve::new(&curve.cc)?);
        let ext_cc = ExtCC::new(&cur1, &cur2, 1.0e-10, 1.0e-10)?;
        if !ext_cc.is_done() {
            return Ok(());
        }
        let mut nearest = None;
        let mut distmin2 = f64::MAX;
        for i in 1..=ext_cc.nb_ext()? {
            if ext_cc.square_distance(i)? < distmin2 {
                distmin2 = ext_cc.square_distance(i)?;
                nearest = Some(i);
            }
        }
        let Some(imin) = nearest.filter(|_| distmin2 <= precision::square_confusion()) else {
            return Ok(());
        };
        let (ponc1, ponc2) = ext_cc.points(imin)?;
        let (par1, par2) = (ponc1.parameter(), ponc2.parameter());
        let range = curve.range();
        let tol = 1.0e-4;
        if (par2 - range[0]).abs() > tol && (range[1] - par2).abs() > tol {
            curve.cut = Some(SeamCut::new(self.dstr, ponc1.value(), par1, par2, &curve.cc, range, curve.tolreached)?);
        }
        Ok(())
    }

    /// How the end curve lies in the end face, from the edge of the side `ad`.
    fn orientation_in_end_face(&self, ad: i32, fv: &Face) -> Result<Orientation> {
        let mut exp = Explorer::find(&fv.oriented(Orientation::Forward), ShapeEnum::Edge);
        let cv = self.cv(ad);
        while exp.more() {
            occt_parallel::tick();
            if exp.current().is_same(cv.arc()?) {
                let et = exp.current().orientation().compose(cv.transition_on_arc()?);
                return Ok(if ad == 1 { et.reverse() } else { et });
            }
            exp.next();
        }
        Ok(Orientation::Forward)
    }

    /// Puts both common points into the data structure.
    fn store_points(&self) -> Result<()> {
        for on_s in [1, 2] {
            let ip = index_point_in_ds(&self.cv(on_s), self.dstr)?;
            self.stripe.change(|s| s.set_index_point(ip, self.isfirst, on_s));
        }
        Ok(())
    }

    /// there is no intersection with the sewing edge
    /// the curve Cc is stored in the stripe
    /// the storage in the DS is not done by FILDS.
    fn store_end_curve(&self, curve: &EndCurve, icurve: i32) {
        let [udeb, ufin] = curve.range();
        self.stripe.change(|s| {
            *s.change_p_curve(self.isfirst) = Some(curve.ps.clone());
            s.set_curve(icurve, self.isfirst);
            s.set_parameters(self.isfirst, udeb, ufin);
        });
    }

    /// Stores the two pieces of an end curve that a seam cuts in the data structure. These curves will not be
    /// reconstructed by FILDS as one places stripe->InDS(isfirst). `c2d` gets their curves on the fillet.
    fn store_cut_curve(
        &self,
        curve: &EndCurve,
        cut: &SeamCut,
        fv: &Face,
        ishape: i32,
        mut et: Orientation,
        c2d: &mut [Option<HCurve2d>; 2],
    ) -> Result<()> {
        let dstr = self.dstr;
        // interferences of curv1 and curv2 on Fv
        cut.add_to_face(dstr, ishape, fv, c2d, et)?;
        // interferences of curv1 and curv2 on Isurf
        let isurf = self.fd.get().surf();
        if self.fd.get().orientation() == fv.orientation() {
            et = et.reverse();
        }
        let [udeb, ufin] = curve.range();
        for (i, (u1, u2)) in [(udeb, cut.par2), (cut.par2, ufin)].into_iter().enumerate() {
            c2d[i] = Some(trimmed2d(&curve.ps, u1, u2)?);
            add_to_surface(dstr, isurf, fil_curve_in_ds(cut.icurv[i], isurf, c2d[i].as_ref(), et)?);
        }

        // limitation of the sewing edge
        cut.limit_seam(dstr, &curve.edgecouture, Orientation::Forward)?;

        // creation of CurveInterferences from Icurv1 and Icurv2
        self.stripe.change(|s| s.in_ds(self.isfirst, 1));
        let st = self.stripe.get();
        let (ind1, ind2) = (st.index_point(self.isfirst, 1), st.index_point(self.isfirst, 2));
        cut.add_ends(dstr, CurveEnd::point(ind1, udeb), CurveEnd::point(ind2, ufin))
    }

    /// Ends the edge of the spine at its vertex. The index of the vertex comes back.
    fn limit_spine_edge(&self) -> Result<(i32, Orientation)> {
        let arcspine = self.arcspine()?;
        let i_arcspine = self.dstr.add_shape(&arcspine);
        let i_vtx = self.dstr.add_shape(&self.vtx);
        let o_vtx = orientation_in_edge(&self.vtx, &arcspine).reverse();
        let par_vtx = brep_tool::parameter(&self.vtx, &arcspine)?;
        add_to_shape(self.dstr, i_arcspine, fil_vertex_in_ds(o_vtx, i_arcspine, i_vtx, par_vtx)?)?;
        Ok((i_vtx, o_vtx))
    }

    /// The small piece of curve that is missing between the vertex and the point where the fillet ends in the air: the
    /// intersection of the opposing face with the extended end face. `pop` and `pv` are its ends on both.
    fn missing_piece(
        &self,
        bop: &mut BRepAdaptorSurface,
        bs: &mut BRepAdaptorSurface,
        pop: [Pnt2d; 2],
        pv: [Pnt2d; 2],
        tolreached: &mut f64,
    ) -> Result<MissingPiece> {
        let ([pop1, pop2], [mut pv1, mut pv2]) = (pop, pv);
        recale(bs, &mut pv1, &mut pv2, true)?;
        let pardeb = on_both(&pop1, &pv1);
        let parfin = on_both(&pop2, &pv2);
        bound_around(bs, &pv1, &pv2)?;
        bound_around(bop, &pop1, &pop2)?;

        let (mut zob3d, mut zob2dop, mut zob2dv) = (None, None, None);
        if !compute_curves(
            &bop.to_surface(), &bs.to_surface(), &pardeb, &parfin, &mut zob3d, &mut zob2dop, &mut zob2dv,
            self.b.tolapp3d, self.b.tol2d, tolreached, true,
        )? {
            return Err(Error::NotDone("OneCorner : echec calcul intersection"));
        }
        let c3d = there(zob3d, "ChFi3d_ComputeCurves")?;
        let index = self.dstr.add_curve(&mut DSCurve::new(Some(c3d.clone()), *tolreached, false));
        Ok(MissingPiece { index, range: [c3d.first_parameter(), c3d.last_parameter()], c3d, on_op: zob2dop, on_v: zob2dv })
    }

    /// Where the line of the side `op` ends on its face.
    fn line_end_on_face(&self, op: i32) -> Result<Pnt2d> {
        let fd = self.fd.get();
        let fi = fd.interference(op);
        let pc = there(fi.p_curve_on_face(), "ChFiDS_FaceInterference::PCurveOnFace")?;
        Ok(pc.value(fi.parameter(self.isfirst))?)
    }

    /// Gives the points at the end the size of the box that all that meets there needs.
    fn set_tolerances(&self, box1: &mut BndBox, box2: &mut BndBox) -> Result<()> {
        let dstr = self.dstr;
        enlarge_box_by_surf_data(dstr, Some(&self.stripe), &self.fd, box1, box2, self.isfirst)?;
        for (on_s, bnd) in [(1, &mut *box1), (2, &mut *box2)] {
            let cv = self.cv(on_s);
            if cv.is_on_arc() {
                let arc = cv.arc()?;
                enlarge_box_by_edge(arc, self.b.my_ef_map.find_from_key(arc)?, cv.parameter_on_arc()?, bnd)?;
            }
        }
        for (on_s, bnd) in [(1, box1), (2, box2)] {
            if !self.cv(on_s).is_vertex() {
                set_point_tolerance(dstr, bnd, self.stripe.get().index_point(self.isfirst, on_s))?;
            }
        }
        Ok(())
    }
}

/// The curve that [`End::missing_piece`] finds.
struct MissingPiece {
    index: i32,
    range: [f64; 2],
    c3d: HCurve,
    /// On the opposing face and on the end face.
    on_op: Option<HCurve2d>,
    on_v: Option<HCurve2d>,
}

/// `ChFi3d_Boite` and `ChFi3d_BoundFac`: cuts an adaptor around two points.
pub(crate) fn bound_around(bs: &mut BRepAdaptorSurface, p1: &Pnt2d, p2: &Pnt2d) -> Result<()> {
    let (mut uu1, mut uu2, mut vv1, mut vv2) = (0.0, 0.0, 0.0, 0.0);
    boite(p1, p2, &mut uu1, &mut uu2, &mut vv1, &mut vv2)?;
    bound_fac(bs, uu1, uu2, vv1, vv2, true)
}

/// Where a line of a fillet ends on its surface: a line that is not in the data structure, at its other end.
fn line_end(fi: &ChFiDSFaceInterference, isfirst: bool) -> Result<Pnt2d> {
    end_on_surf(fi, isfirst == (fi.line_index() != 0))
}

/// Changes the line of a side of a fillet and its common point at one end together.
fn change_side<R>(
    fd: &HSurfData,
    isfirst: bool,
    on_s: i32,
    f: impl FnOnce(&mut ChFiDSFaceInterference, &mut ChFiDSCommonPoint) -> Result<R>,
) -> Result<R> {
    let mut fi = fd.get().interference(on_s).clone();
    let mut cp = fd.get().vertex(isfirst, on_s).clone();
    let r = f(&mut fi, &mut cp)?;
    fd.change(|d| {
        *d.change_interference(on_s) = fi;
        *d.change_vertex(isfirst, on_s) = cp;
    });
    Ok(r)
}

/// The error of a fillet whose end runs into another one.
const TOO_BIG: Error = Error::NotDone("OneCorner : fillets have too big radiuses");

impl Builder {
    /// `ChFi3d_Builder::PerformOneCorner`, ChFi3d_Builder_C1.cxx line 611: a corner with three edges and a fillet.
    ///
    /// 3 separate case: (22/07/94 only 1st is implemented)
    /// - same concavity on three edges, intersection with the face at end,
    /// - concavity of 2 outgoing edges is opposite to the one of the fillet, if the face at end is ready for that, the
    ///   same in case 1 on extended face, otherwise a small cap is done with GeomFill,
    /// - only one outgoing edge has concavity opposed to the edge of the fillet and the third edge, the top of the corner
    ///   is reread in the empty of the fillet and closed, either by extending the face at end if it is plane and
    ///   orthogonal to the guiding edge, or by a cap of type GeomFill.
    ///
    /// `the_prepare_on_same` means that only needed thing is redefinition of intersection pameter of OnSame-Stripe with
    /// `Arcprol`.
    /// C++ defaults: `the_prepare_on_same = false`.
    pub fn perform_one_corner(&mut self, index: i32, the_prepare_on_same: bool) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        // the top,
        let vtx = self.my_v_data_map.find_key(index)?;
        // The fillet is returned,
        let stripes = self.my_v_data_map.find_from_index(index)?;
        let mut it = 0;
        if !select_stripe(stripes, &mut it, &vtx, the_prepare_on_same)? {
            return Ok(());
        }
        let stripe = there(stripes.get(it).cloned(), "PerformOneCorner: no stripe")?;
        let end = End::new(self, dstr, vtx, stripe)?;
        let isfirst = end.isfirst;
        let onsame = end.spine.status(isfirst) == ChFiDSState::OnSame;
        let hgs: SurfaceAdaptor = GeomAdaptorSurface::new(&end.surface()?)?.into();

        // The cases of cap and intersection are processed separately.
        // ----------------------------------------------------------
        let mut fv = Face::default();
        let mut bs;
        // The side that ends in the air.
        let mut open: Option<OpenSide> = None;
        let inters;
        if onsame {
            let Some(mut side) = self.open_side(&end, &mut fv)? else {
                return self.perform_intersection_at_end(index);
            };
            bs = end.extended_face(&fv)?;
            let hbs = bs.to_surface();
            let (ad, op) = (side.sides.ad, side.sides.op());

            // in case of OnSame it is necessary to modify the CommonPoint
            // in the empty and its parameter in the FaceInterference.
            // the parameter of the vertex in the air is initialiced with the value of
            // its opposite (point on arc).
            let mut wop = end.fd.get().interference(ad).parameter(isfirst);
            let mut save_c_pop_arc = end.cv(op);
            let c3df = curve_in_ds(dstr, end.fd.get().interference(op).line_index())?;
            inters = end.change_side(op, |fi, cp| {
                inters_update_on_same(
                    &hgs, &hbs, &c3df, &side.sides.fop, &fv, &side.arcprol, &end.vtx, isfirst, 10.0 * self.tolapp3d, fi,
                    cp, &mut side.p2dbout, &mut wop,
                )
            })?;

            let pced = end.edge_on_face(ad, &fv)?;
            // in the case of degenerated Fi, parameter difference can be even negative
            let length = |fi: &ChFiDSFaceInterference| fi.last_parameter() - fi.first_parameter();
            if length(end.fd.get().interference(ad)) > 10.0 * self.tolesp {
                end.end_on_edge(ad, &pced, &hbs, &hgs)?;
            }

            if the_prepare_on_same {
                save_c_pop_arc.set_point(*end.cv(op).point());
                end.fd.change(|d| *d.change_vertex(isfirst, op) = save_c_pop_arc);
                return Ok(());
            }
            open = Some(side);
        } else {
            let fop = face_in_ds(dstr, end.fd.get().index(2))?;
            inters = self.find_face_avoiding(&end.vtx, &end.cv(1), &end.cv(2), &mut fv, &fop)?;
            if !inters {
                return self.perform_intersection_at_end(index);
            }
            bs = BRepAdaptorSurface::new(&fv, true)?;
            let hbs = bs.to_surface();
            for on_s in [1, 2] {
                end.end_on_edge(on_s, &end.edge_on_face(on_s, &fv)?, &hbs, &hgs)?;
            }
        }

        if !inters {
            // The C++ throws Standard_NotImplemented: the cap is not written there either.
            return Err(Error::NotDone("OneCorner : bouchon non ecrit"));
        }
        let ad = open.as_ref().map_or(1, |o| o.sides.ad);
        let curve = end.meet_end_face(&fv, &mut bs, open.as_ref().map(|o| (o.sides.op(), o.p2dbout)))?;
        let [udeb, ufin] = curve.range();

        let ishape = dstr.add_shape(&fv);
        let et = end.orientation_in_end_face(ad, &fv)?;
        end.store_points()?;

        let mut c2d = [None, None];
        if let Some(cut) = &curve.cut {
            end.store_cut_curve(&curve, cut, &fv, ishape, et, &mut c2d)?;
        } else {
            let icurve = dstr.add_curve(&mut DSCurve::new(Some(curve.cc.clone()), curve.tolreached, false));
            let interfc = fil_curve_in_ds(icurve, ishape, Some(&curve.pc), et)?;
            self.check_end_face(dstr, ishape, &curve)?;
            add_to_shape(dstr, ishape, interfc)?;
            for cv in [end.cv(1), end.cv(2)] {
                if cv.is_on_arc() && is_pseudo_seam(cv.arc()?, &fv)? {
                    end.keep_rest_of_seam(&fv, &cv, &curve)?;
                }
            }
            end.store_end_curve(&curve, icurve);
        }

        // To evaluate the new points.
        let (mut box1, mut box2) = (BndBox::default(), BndBox::default());
        enlarge_box_by_pcurve(&bs.to_surface(), &curve.pc, udeb, ufin, &mut box1, &mut box2)?;

        if let Some(open) = &open {
            let p = self.close_open_side(&end, open, &fv, ishape, &mut bs, curve, &mut c2d)?;
            if let Some(p) = p {
                if open.sides.op() == 1 { &mut box1 } else { &mut box2 }.add_pnt(&p);
            }
        }
        end.set_tolerances(&mut box1, &mut box2)
    }

    /// The part of `PerformOneCorner` that finds the end face `fv` and the edge that goes on behind the side in the air.
    /// `None` when there is no such edge.
    fn open_side(&self, end: &End<'_>, fv: &mut Face) -> Result<Option<OpenSide>> {
        let (cv1, cv2) = (end.cv(1), end.cv(2));
        let mut ad = 1;
        match (cv1.is_on_arc(), cv2.is_on_arc()) {
            (false, false) => return Err(Error::Construction("Corner OnSame : no point on arc")),
            (true, true) => {
                let sur1 = has_vertex(cv1.arc()?, &end.vtx);
                let sur2 = has_vertex(cv2.arc()?, &end.vtx);
                if sur1 && sur2 {
                    let e = [cv1.arc()?.clone(), cv2.arc()?.clone(), end.arcspine()?];
                    if edge_state(&e, &self.my_ef_map)? != ChFiDSState::OnDiff {
                        ad = 2;
                    }
                } else if sur2 {
                    ad = 2;
                }
            }
            (false, true) => ad = 2,
            (true, false) => {}
        }
        let mut sides = end.sides(ad, fv)?;

        // Does the face at bout contain the Vertex ?
        if !has_vertex(fv, &end.vtx) && end.cv(sides.op()).is_on_arc() {
            sides = end.sides(sides.op(), fv)?;
        }

        if fv.is_null() {
            return Err(Error::NotDone("OneCorner : face at end not found"));
        }
        fv.set_orientation(Orientation::Forward);
        sides.fad.set_orientation(Orientation::Forward);
        sides.fop.set_orientation(Orientation::Forward);

        // The edge that will be extended is returned.
        let Some((arcprol, o_arcprolv)) = end.edge_to_extend(&sides.arcpiv, fv)? else {
            return Ok(None);
        };
        let o_arcprolop = edge_in_face(&arcprol, &sides.fop)?.map_or(Orientation::Forward, |e| e.orientation());
        Ok(Some(OpenSide { sides, arcprol, o_arcprolv, o_arcprolop, p2dbout: Pnt2d::default() }))
    }

    /// The part of `PerformOneCorner` that prevents the builder from creating intersecting fillets: takes all the
    /// interferences with faces from all the stripes and looks if their pcurves intersect the curve at the end.
    fn check_end_face(&self, dstr: &DataStructure, ishape: i32, curve: &EndCurve) -> Result<()> {
        let [udeb, ufin] = curve.range();
        let a_cork_p_curve = Geom2dAdaptorCurve::with_bounds(&curve.pc, udeb, ufin)?;
        let mut an_intersector = GInter::new();
        let mut meets = |an_other_p_curve: &Geom2dAdaptorCurve| -> Result<bool> {
            an_intersector.perform(&a_cork_p_curve, an_other_p_curve, self.tol2d, precision::p_confusion())?;
            Ok(an_intersector.nb_segments()? > 0 || an_intersector.nb_points()? > 0)
        };
        // Unfortunately, by this moment they do not exist in DStr.
        for a_check_stripe in &self.my_list_stripe {
            // Loop on parts of the stripe
            for a_data in a_check_stripe.get().set_of_surf_data() {
                let a_data = a_data.get();
                let fi = if ishape == a_data.index_of_s1() {
                    a_data.interference_on_s1()
                } else if ishape == a_data.index_of_s2() {
                    a_data.interference_on_s2()
                } else {
                    // Normal case - no common surface
                    continue;
                };
                let Some(a_p_curve) = fi.p_curve_on_face() else {
                    continue;
                };
                let other = Geom2dAdaptorCurve::with_bounds(a_p_curve, fi.first_parameter(), fi.last_parameter())?;
                if is_equal(other.last_parameter(), other.first_parameter()) {
                    // Degenerates
                    continue;
                }
                if meets(&other)? {
                    return Err(TOO_BIG);
                }
            }
        }
        for an_other_intrf in dstr.shape_interferences(ishape, true)? {
            let an_other_intrf = an_other_intrf.get();
            // We need only interferences between cork face and curves
            // of intersection with another fillet surfaces
            let Some(sci) = an_other_intrf.as_surface_curve() else {
                continue;
            };
            // Look if there is an intersection between pcurves
            let an_other_cur = dstr.curve(an_other_intrf.geometry()).curve().cloned();
            let Some(an_other_cur) = an_other_cur.filter(|c| matches!(**c, Curve::Trimmed(_))) else {
                continue;
            };
            let pc = there(sci.pcurve(), "TopOpeBRepDS_SurfaceCurveInterference::PCurve")?;
            let (f, l) = (an_other_cur.first_parameter(), an_other_cur.last_parameter());
            if meets(&Geom2dAdaptorCurve::with_bounds(pc, f, l)?)? {
                return Err(TOO_BIG);
            }
        }
        Ok(())
    }

    /// The part of `PerformOneCorner` that adds the small missing end of curve, for the extension of the face at end and
    /// the limitation of the opposing face. The end of that curve comes back when it lies in one piece.
    fn close_open_side(
        &self,
        end: &End<'_>,
        open: &OpenSide,
        fv: &Face,
        ishape: i32,
        bs: &mut BRepAdaptorSurface,
        curve: EndCurve,
        c2d: &mut [Option<HCurve2d>; 2],
    ) -> Result<Option<Pnt>> {
        let dstr = end.dstr;
        let (vtx, arcprol, fop, op) = (&end.vtx, &open.arcprol, &open.sides.fop, open.sides.op());

        // First of all the points are cut with the edge of the spine.
        let (i_vtx, mut o_vtx) = end.limit_spine_edge()?;

        // Now the missing curves are constructed.
        let mut ex = Explorer::find(&arcprol.oriented(Orientation::Forward), ShapeEnum::Vertex);
        while ex.more() {
            occt_parallel::tick();
            if vtx.is_same(ex.current()) {
                o_vtx = ex.current().orientation();
            }
            ex.next();
        }
        let par_vtx = brep_tool::parameter(vtx, arcprol)?;
        let pop = [pcurve(arcprol, fop)?.value(par_vtx)?, end.line_end_on_face(op)?];
        let pv = [pcurve(arcprol, fv)?.value(par_vtx)?, open.p2dbout];
        let mut bop = BRepAdaptorSurface::new(fop, true)?;
        let EndCurve { mut tolreached, mut cut, mut edgecouture, .. } = curve;
        let zob = end.missing_piece(&mut bop, bs, pop, pv, &mut tolreached)?;
        let [udeb, ufin] = zob.range;

        // it is determined if Fop has an edge of sewing
        // it is determined if the curve has an intersection with the edge of sewing
        let mut is_seam = false;
        couture(fop, &mut is_seam, &mut edgecouture)?;
        if cut.is_none() && is_seam && !brep_tool::degenerated(&edgecouture) {
            let bedge = MakeEdge::curve(&zob.c3d)?;
            let ext_cc = brep_extrema::ExtCC::new(&edgecouture, bedge.edge()?)?;
            if ext_cc.is_done() {
                for i in 1..=ext_cc.nb_ext()? {
                    if ext_cc.square_distance(i)? <= 1.0e-8 {
                        let (par1, par2) = (ext_cc.parameter_on_e1(i)?, ext_cc.parameter_on_e2(i)?);
                        let p1 = ext_cc.point_on_e1(i)?;
                        cut = Some(SeamCut::new(dstr, p1, par1, par2, &zob.c3d, zob.range, tolreached)?);
                        break;
                    }
                }
            }
        }

        let on_v = o_vtx.compose(open.o_arcprolv).reverse();
        let on_op = o_vtx.compose(open.o_arcprolop).reverse();
        let first = CurveEnd { index: i_vtx, par: udeb, is_vertex: true };
        let last = CurveEnd::point(end.stripe.get().index_point(end.isfirst, op), ufin);
        if let Some(cut) = &cut {
            // interference of curv1 and curv2 on Ishape: the C++ takes their projections onto Fop here too
            cut.add_to_face(dstr, ishape, fop, c2d, on_v)?;
            // limitation of the sewing edge
            cut.limit_seam(dstr, &edgecouture, Orientation::Reversed)?;
            //  interference of curv1 and curv2 on Iop
            let iop = dstr.add_shape(fop);
            cut.add_to_face(dstr, iop, fop, c2d, on_op)?;
            cut.add_ends(dstr, first, last)?;
            Ok(None)
        } else {
            add_to_shape(dstr, ishape, fil_curve_in_ds(zob.index, ishape, zob.on_v.as_ref(), on_v)?)?;
            let iop = dstr.add_shape(fop);
            add_to_shape(dstr, iop, fil_curve_in_ds(zob.index, iop, zob.on_op.as_ref(), on_op)?)?;
            add_ends(dstr, zob.index, first, last)?;
            Ok(Some(zob.c3d.value(ufin)?))
        }
    }
}

/// What `PerformOneCorner` and `IntersectMoreCorner` find out about a side of a fillet that ends in the air.
struct OpenSide {
    sides: Sides,
    /// The edge of the end face that goes on there, and how it lies in the end face and in the opposing one.
    arcprol: Edge,
    o_arcprolv: Orientation,
    o_arcprolop: Orientation,
    /// The point where the fillet ends, on the end face.
    p2dbout: Pnt2d,
}

impl End<'_> {
    /// The part of `PerformOneCorner` for a common point on an edge that lies twice in the end face, beside a real seam
    /// of it: the rest of the edge, between the point and the vertex, becomes a new curve of the face.
    fn keep_rest_of_seam(&self, fv: &Face, cv: &ChFiDSCommonPoint, curve: &EndCurve) -> Result<()> {
        let dstr = self.dstr;
        let arc = cv.arc()?;
        let par_on_arc = cv.parameter_on_arc()?;
        let hc = pcurve(arc, fv)?;
        let pfac1 = hc.value(par_on_arc)?;
        let [udeb, ufin] = curve.range();
        let (pc_f, pc_l) = (curve.pc.value(udeb)?, curve.pc.value(ufin)?);
        let der_pc = if pfac1.distance(&pc_f) < pfac1.distance(&pc_l) {
            curve.pc.d1(udeb)?.d1
        } else {
            curve.pc.d1(ufin)?.d1.reversed()
        };
        let der_hc = hc.d1(par_on_arc)?.d1;
        // Does the rest go from the start of the edge to the point?
        let first_to_par = !(der_hc.dot(&der_pc) > 0.0);
        let (_, first, last) = curve_on_surface(arc, fv)?;
        let (prm1, prm2) = if first_to_par { (first, par_on_arc) } else { (par_on_arc, last) };
        let ct = trimmed(&there(brep_tool::curve_transformed(arc)?.0, "BRep_Tool::Curve")?, prm1, prm2)?;
        let indcurv = dstr.add_curve(&mut DSCurve::new(Some(ct), brep_tool::tolerance_edge(arc), false));
        let indpoint = self.stripe.get().index_point(self.isfirst, 1);
        let indvertex = dstr.add_shape(&self.vtx);
        let at_vertex = |par: f64| CurveEnd { index: indvertex, par, is_vertex: true };
        if first_to_par {
            add_ends(dstr, indcurv, at_vertex(prm1), CurveEnd::point(indpoint, prm2))?;
        } else {
            add_ends(dstr, indcurv, CurveEnd::point(indpoint, prm1), at_vertex(prm2))?;
        }
        let indface = dstr.add_shape(fv);
        add_to_shape(dstr, indface, fil_curve_in_ds(indcurv, indface, Some(&hc), arc.orientation())?)?;
        let a_local_edge = arc.reversed();
        let (hc_r, first, last) = curve_on_surface(&a_local_edge, fv)?;
        let hc_r = hc_r.ok_or(Error::Construction("Failed to get p-curve of edge"))?;
        add_to_shape(dstr, indface, fil_curve_in_ds(indcurv, indface, Some(&hc_r), a_local_edge.orientation())?)?;

        // modify degenerated edge
        let mut explo = Explorer::find(fv, ShapeEnum::Edge);
        while explo.more() {
            occt_parallel::tick();
            let ecur = topods::edge(explo.current())?;
            explo.next();
            if !brep_tool::degenerated(&ecur) {
                continue;
            }
            let (vf, vl) = top_exp::vertices(&ecur, false);
            if vf.is_same(&self.vtx) || vl.is_same(&self.vtx) {
                let (cd, fd, _) = curve_on_surface(&ecur, fv)?;
                let cd = basis2d(cd.ok_or(Error::Construction("Failed to get p-curve of edge"))?);
                let p2d = hc.value(if first_to_par { first } else { last })?;
                let par = ProjectPointOnCurve2d::new(&p2d, &cd)?.lower_distance_parameter()?;
                let ideg = dstr.add_shape(&ecur);
                // if par<fd => par>ld
                let ori = if par < fd { Orientation::Forward } else { Orientation::Reversed };
                add_to_shape(dstr, ideg, fil_point_in_ds(ori, ideg, indvertex, par, true)?)?;
                break;
            }
        }
        Ok(())
    }
}

/// The size of the tables of `PerformIntersectionAtEnd`, `nn`: a fillet that runs into more faces is an error.
const NN: usize = 15;

const TOO_MANY_FACES: Error = Error::NotDone("IntersectionAtEnd : the max number of faces reached");

/// An edge at the corner that is left out, because the faces at both sides of it go on smoothly into each other.
struct SkippedEdge {
    /// `edgesau` and `facesau`, the face beside it that is not cut.
    edge: Edge,
    face: Face,
    /// Is it at the first line of the fillet (`oneintersection1`), or at the second?
    at_first: bool,
}

/// The faces that the end of a fillet runs into.
struct FaceRow {
    /// `Face[i]` contains the faces to intersect (i = 0 .. nbface-1).
    face: Vec<Face>,
    /// `Edge[i]` contains edges limiting the intersections (i = 0 .. nbface).
    edge: Vec<Edge>,
    nbface: usize,
    /// The number of faces at the vertex, with one more at a seam or a free border.
    nface: i32,
    skipped: Option<SkippedEdge>,
    /// `isOnSame1`, `isOnSame2`: the side whose line does not end at an edge.
    on_same: Option<i32>,
    bordlibre: bool,
}

/// What `ChFi3d_cherche_element` found last. It leaves both as they are when it finds nothing.
#[derive(Default)]
struct LastFound {
    e: Edge,
    v2: Vertex,
}

/// How `PerformIntersectionAtEnd` goes on.
enum Next {
    Done,
    /// `PerformMoreThreeCorner(Index, 1)`
    MoreThreeCorner,
}

/// The free edges and the seam at a vertex.
struct Borders {
    bordlibre: bool,
    edgelibre1: Edge,
    edgelibre2: Edge,
    is_seam: bool,
    /// The number of edges at the vertex.
    nbarete: i32,
}

impl End<'_> {
    /// processing of a fillet arriving on a vertex
    /// edge contained in CV.Arc is not inevitably good
    /// the edge concerned by the intersection is found
    ///
    /// `f` is the face of the side `on_s`. Its other edge at the vertex is taken when that ends nearer to the corner.
    fn nearer_edge(&self, on_s: i32, f: &Face, edge: &mut Edge, last: &mut LastFound) -> Result<()> {
        let mut cv = self.cv(on_s);
        if !cv.is_vertex() {
            return Ok(());
        }
        let v = cv.vertex()?.clone();
        for it in self.b.my_ve_map.find_from_key(&v)? {
            last.e = topods::edge(it)?;
            if !last.e.is_same(edge) && contain_e(f, &last.e) {
                break;
            }
        }
        let corner = vertex_pnt(&self.vtx)?;
        // How far the other end of an edge is away.
        let far_end = |first: &Vertex, end: &Vertex| -> Result<f64> {
            Ok(vertex_pnt(if v.is_same(first) { end } else { first })?.distance(&corner))
        };
        let (v1, v2) = (top_exp::first_vertex(edge, false), top_exp::last_vertex(edge, false));
        let (v3, v4) = (top_exp::first_vertex(&last.e, false), top_exp::last_vertex(&last.e, false));
        let (dist1, dist2) = (far_end(&v1, &v2)?, far_end(&v3, &v4)?);
        if dist2 < dist1 {
            *edge = last.e.clone();
            let ori = if v2.is_same(&v3) || v1.is_same(&v4) {
                cv.transition_on_arc()?
            } else {
                cv.transition_on_arc()?.reverse()
            };
            let par = brep_tool::parameter(&v, edge)?;
            cv.set_arc(cv.tolerance(), edge.clone(), par, ori);
            self.fd.change(|d| *d.change_vertex(self.isfirst, on_s) = cv);
        }
        last.v2 = v2;
        Ok(())
    }

    /// Finds the faces that the fillet runs into and the edges between them. `face` is the only one, when there is only
    /// one. `None` when `IntersectMoreCorner` has to do it.
    fn faces_at_end(
        &self,
        borders: &Borders,
        mut nface: i32,
        only: Option<Face>,
        edge_spine: &Edge,
        state: ChFiDSState,
    ) -> Result<Option<FaceRow>> {
        let fd = self.fd.get();
        let f1 = face_in_ds(self.dstr, fd.index_of_s1())?;
        let f2 = face_in_ds(self.dstr, fd.index_of_s2())?;
        if borders.is_seam || borders.bordlibre {
            nface += 1;
        }
        let nbface = usize::try_from(if nface == 3 { 2 } else { nface - 2 }).unwrap_or(NN);
        if nbface >= NN {
            return Err(TOO_MANY_FACES);
        }
        let mut row = FaceRow {
            face: vec![Face::default(); NN],
            edge: vec![Edge::default(); NN],
            nbface,
            nface,
            skipped: None,
            on_same: None,
            bordlibre: borders.bordlibre,
        };
        row.edge[0] = self.cv(1).arc()?.clone();
        row.edge[nbface] = self.cv(2).arc()?.clone();
        let mut tabedg = vec![Shape::default(); NN + 1];
        tabedg[0] = row.edge[0].as_shape().clone();
        tabedg[nbface] = row.edge[nbface].as_shape().clone();
        let mut last = LastFound::default();
        self.nearer_edge(1, &f1, &mut row.edge[0], &mut last)?;
        self.nearer_edge(2, &f2, &mut row.edge[2], &mut last)?;

        if let Some(face) = only {
            row.nbface = 1;
            row.face[0] = face;
            row.edge[1] = row.edge[2].clone();
        } else if nface == 3 {
            // if nface =3 there is a top with 3 edges and a fillet
            // and their common points are on different faces
            self.faces_at_three_edges(&f1, &f2, edge_spine, state, &mut row, &mut last)?;
        } else if !self.faces_at_more_edges(&f1, &f2, borders, &mut tabedg, &mut row)? {
            return Ok(None);
        }
        Ok(Some(row))
    }

    /// The part of `PerformIntersectionAtEnd` for a corner with three edges.
    fn faces_at_three_edges(
        &self,
        f1: &Face,
        f2: &Face,
        edge_spine: &Edge,
        state: ChFiDSState,
        row: &mut FaceRow,
        last: &mut LastFound,
    ) -> Result<()> {
        let (vtx, ef_map) = (&self.vtx, &self.b.my_ef_map);
        let (cv1, cv2) = (self.cv(1), self.cv(2));
        // findonf1 findonf2 show if F1 and/or F2 are adjacent
        // to many faces at end
        let ends_elsewhere = |edge: &Edge| {
            let mut map_v = IndexedMapOfShape::new();
            top_exp::map_shapes(edge, ShapeEnum::Vertex, &mut map_v);
            matches!(map_v.keys(), [a, b] if !a.is_same(vtx) && !b.is_same(vtx))
        };
        let mut findonf1 = cv1.is_vertex() || ends_elsewhere(&row.edge[0]);
        let findonf2 = cv2.is_vertex() || ends_elsewhere(&row.edge[2]);
        let mut nb = 1;

        // detect and process OnSame situatuation
        if state == ChFiDSState::OnSame {
            let (mut e0, mut e1) = (Edge::default(), Edge::default());
            cherche_element(vtx, edge_spine, f1, &mut e0, &mut last.v2)?;
            cherche_element(vtx, edge_spine, f2, &mut e1, &mut last.v2)?;
            let three_e = [e0, e1, edge_spine.clone()];
            if edge_state(&three_e, ef_map)? == ChFiDSState::OnSame {
                row.on_same = Some(1);
                let [e0, ..] = three_e;
                row.edge[0] = e0;
                cherche_face1(ef_map.find_from_key(&row.edge[0])?, f1, &mut row.face[0])?;
                if findonf2 {
                    findonf1 = true; // not to look for Face[0] again
                } else {
                    row.edge[1] = cv2.arc()?.clone();
                }
            } else {
                row.on_same = Some(2);
            }
        }

        // the faces at end and intersected edges are found
        let end_of_arc = |cv: &ChFiDSCommonPoint, first: Orientation| -> Result<Vertex> {
            let arc = cv.arc()?;
            Ok(if cv.transition_on_arc()? == first {
                top_exp::first_vertex(arc, false)
            } else {
                top_exp::last_vertex(arc, false)
            })
        };
        // The face behind the edge that was found, and its border to the face before.
        let next_face = |row: &mut FaceRow, nb: &mut usize, e: &Edge, f: &Face| -> Result<()> {
            cherche_face1(ef_map.find_from_key(e)?, f, &mut row.face[*nb])?;
            cherche_edge1(&row.face[*nb - 1], &row.face[*nb], &mut row.edge[*nb])?;
            *nb += 1;
            if *nb >= NN {
                return Err(TOO_MANY_FACES);
            }
            Ok(())
        };
        if findonf1 && row.on_same != Some(1) {
            let mut v1 = end_of_arc(&cv1, Orientation::Forward)?;
            cherche_face1(ef_map.find_from_key(cv1.arc()?)?, f1, &mut row.face[0])?;
            nb = 1;
            let mut ei = row.edge[0].clone();
            while !v1.is_same(vtx) {
                occt_parallel::tick();
                cherche_element(&v1, &ei, f1, &mut last.e, &mut last.v2)?;
                v1 = last.v2.clone();
                ei = last.e.clone();
                next_face(row, &mut nb, &ei, f1)?;
            }
            if !findonf2 {
                row.edge[nb] = cv2.arc()?.clone();
            }
        }
        if findonf2 && row.on_same != Some(2) {
            let vfin = end_of_arc(&cv2, Orientation::Reversed)?;
            if !findonf1 {
                nb = 1;
                cherche_face1(ef_map.find_from_key(cv1.arc()?)?, f1, &mut row.face[0])?;
            }
            cherche_element(vtx, edge_spine, f2, &mut last.e, &mut last.v2)?;
            let mut ei = last.e.clone();
            let mut v1 = last.v2.clone();
            while !v1.is_same(&vfin) {
                occt_parallel::tick();
                cherche_element(&v1, &ei, f2, &mut last.e, &mut last.v2)?;
                ei = last.e.clone();
                v1 = last.v2.clone();
                next_face(row, &mut nb, &ei, f2)?;
            }
            row.edge[nb] = cv2.arc()?.clone();
        }
        if row.on_same == Some(2) {
            cherche_edge1(&row.face[nb - 1], f2, &mut row.edge[nb])?;
            row.face[nb] = f2.clone();
        }
        row.nbface = nb;
        Ok(())
    }

    /// this is the case when a top has more than three edges
    /// the faces and edges concerned are found
    ///
    /// `tabedg` holds the edges that are taken already. `false` when `IntersectMoreCorner` has to do it.
    fn faces_at_more_edges(
        &self,
        f1: &Face,
        f2: &Face,
        borders: &Borders,
        tabedg: &mut [Shape],
        row: &mut FaceRow,
    ) -> Result<bool> {
        let (vtx, vf_map) = (&self.vtx, &self.b.my_vf_map);
        let (cv1, cv2) = (self.cv(1), self.cv(2));
        let possible1 = has_vertex(cv1.arc()?, vtx);
        let possible2 = has_vertex(cv2.arc()?, vtx);
        if possible1 != possible2 && borders.nbarete <= 4 {
            return Ok(false);
        }
        let mut f3 = f1.clone();
        let mut nb = 0;
        loop {
            occt_parallel::tick();
            nb += 1;
            if nb >= NN {
                return Err(TOO_MANY_FACES);
            }
            if nb != 1 {
                f3 = row.face[nb - 2].clone();
            }
            row.face[nb - 1] = f3.clone();
            let from = if cv1.arc()?.is_same(&borders.edgelibre1) {
                &borders.edgelibre2
            } else if cv1.arc()?.is_same(&borders.edgelibre2) {
                &borders.edgelibre1
            } else {
                &row.edge[nb - 1]
            };
            cherche_face(vf_map.find_from_key(vtx)?, from, f1, f2, &f3, &mut row.face[nb - 1])?;
            cherche_edge(vtx, tabedg, &row.face[nb - 1], &mut row.edge[nb], &mut Vertex::default())?;
            tabedg[nb] = row.edge[nb].as_shape().clone();
            if row.edge[nb].is_same(cv2.arc()?) {
                break;
            }
        }
        row.nbface = nb;

        if borders.nbarete == 4 {
            // if two consecutive edges are G1 there is only one face of intersection
            let mut ang1 = 0.0;
            let mut vcom = Vertex::default();
            let mut goes_on = |e: [&Edge; 2]| -> Result<bool> {
                cherche_vertex(e[0], e[1], &mut vcom, &mut false)?;
                if vcom.is_same(vtx) {
                    ang1 = angle_edge(vtx, e[0], e[1])?;
                }
                Ok((ang1 - std::f64::consts::PI).abs() < 0.01)
            };
            let at_first = goes_on([&row.edge[0], &row.edge[1]])?;
            if at_first || goes_on([&row.edge[1], &row.edge[2]])? {
                let face = row.face[usize::from(!at_first)].clone();
                row.skipped = Some(SkippedEdge { edge: row.edge[1].clone(), face, at_first });
                if at_first {
                    row.face[0] = row.face[1].clone();
                }
                row.edge[1] = row.edge[2].clone();
                row.nbface = 1;
            }
        } else if borders.nbarete == 5 {
            let is_tangent0 = is_tangent_faces(&row.edge[0], f1, &row.face[0], GeomAbsShape::G1)?;
            let is_tangent1 = is_tangent_faces(&row.edge[1], &row.face[0], &row.face[1], GeomAbsShape::G1)?;
            let is_tangent2 = is_tangent_faces(&row.edge[2], &row.face[1], &row.face[2], GeomAbsShape::G1)?;
            if (is_tangent0 || is_tangent2) && is_tangent1 {
                let (edge, face) = (row.edge[0].clone(), row.face[0].clone());
                row.skipped = Some(SkippedEdge { edge, face, at_first: true });
                row.nbface = 1;
                row.edge[1] = row.edge[3].clone();
                row.face[0] = row.face[2].clone();
            }
        }
        Ok(true)
    }

    /// Calculates the intersection of the fillet and each face, and stores it in the data structure. `sd_prev` is the
    /// surface before the one at the vertex. `moved` gets the index of a surface of the fillet that takes the place of
    /// another one.
    fn cross_faces(
        &self,
        row: &FaceRow,
        sd_prev: Option<&HSurfData>,
        moved: &mut Option<(i32, i32)>,
    ) -> Result<Next> {
        let (dstr, fd, isfirst) = (self.dstr, &self.fd, self.isfirst);
        let (tolapp3d, tol2d) = (self.b.tolapp3d, self.b.tol2d);
        let nbface = row.nbface;
        let mut hgs = bound_surf(dstr, fd, 1, 2)?;
        let mut fi1 = fd.get().interference_on_s1().clone();
        let mut fi2 = fd.get().interference_on_s2().clone();
        let orsurfdata = fd.get().orientation();
        let mut isurf = fd.get().surf();
        let f1 = face_in_ds(dstr, fd.get().index_of_s1())?;
        let f2 = face_in_ds(dstr, fd.get().index_of_s2())?;
        let corner = vertex_pnt(&self.vtx)?;

        // calculate the orientation of curves at end
        let orcourbe = {
            let ishape1 = fd.get().index_of_s1();
            let mut trafil1 = Orientation::Forward;
            if ishape1 != 0 {
                if ishape1 > 0 {
                    trafil1 = dstr.shape(ishape1, true).orientation();
                }
                trafil1 = trafil1.compose(orsurfdata);
                trafil1 = fi1.transition().reverse().compose(trafil1);
            }
            if isfirst { trafil1.reverse() } else { trafil1 }
        };

        // find Fi1,Fi2 lengths used to extend ChFi surface
        // and by the way define necessity to check shrink
        let ends = |fi: &ChFiDSFaceInterference| -> Result<(Pnt2d, f64)> {
            let (p1, p2) = (end_on_surf(fi, isfirst)?, end_on_surf(fi, !isfirst)?);
            Ok((p2, hgs.d0(p1.x(), p1.y())?.distance(&hgs.d0(p2.x(), p2.y())?)))
        };
        let (p2d2, fi1_length) = ends(&fi1)?;
        let (p2d4, fi2_length) = ends(&fi2)?;

        // In OnSame situation, the case of degenerated FaceInterference curve
        // is probable when a corner cuts the ChFi3d earlier built on OnSame edge.
        // In such a case, chamfer face can partially shrink to a line and we need
        // to cut off that shrinked part
        // The coordinate that stays along that line, and its value.
        let mut check_shrink = None;
        if row.on_same.is_some() && (fi1_length <= precision::confusion() || fi2_length <= precision::confusion()) {
            if (p2d2.y() - p2d4.y()).abs() <= precision::p_confusion() {
                check_shrink = Some((false, p2d2.y()));
            } else if (p2d2.x() - p2d4.x()).abs() <= precision::p_confusion() {
                check_shrink = Some((true, p2d2.x()));
            }
        }
        let mut shrunk: Option<Shrunk> = None;

        let (mut pfac1, mut pfil2, mut pfac2, mut pint) =
            (Pnt2d::default(), Pnt2d::default(), Pnt2d::default(), Pnt2d::default());
        let mut proledge = [false; NN];
        let mut prolface = [false; NN];
        let mut prolfd = false; // for Fd
        let mut shrink = [false; NN];
        let mut faceprol: Vec<Face> = vec![Face::default(); NN];
        let mut indcurve = [0; NN];
        let mut indpoint1 = 0;
        let mut interfedge: Vec<Option<HInterference>> = vec![None; NN];
        let (mut interf_pc, mut interf_ps): (Vec<HInterference>, Vec<HInterference>) = (Vec::new(), Vec::new());
        let mut paredge2 = 0.0;
        let mut tolex = 1.0e-4;
        let mut sface: Option<HSurface> = None;
        let (mut cc, mut ps, mut pc) = (None, None, None);
        let mut tolreached = 0.0;
        let mut inters_on_same_failed = false;
        if let Some(skipped) = &row.skipped {
            faceprol[1] = skipped.face.clone();
        }

        // in OnSame situation we need intersect Fd with Edge[0] or Edge[nbface] as well
        for nb in usize::from(row.on_same != Some(1))..=nbface {
            let mut extend = false;
            let e2 = &row.edge[nb];
            let f = if nb == 0 {
                &f1
            } else {
                let f = &row.face[nb - 1];
                if !prolface[nb - 1] {
                    faceprol[nb - 1] = f.clone();
                }
                f
            };
            if f.is_null() {
                return Err(Error::NoSuchObject("IntersectionAtEnd : Trying to intersect with NULL face"));
            }
            if e2.is_null() {
                // The C++ reads the null edge.
                return Err(Error::NoSuchObject("IntersectionAtEnd : no edge at the end of a face"));
            }
            let mut sfacemoins1 = there(brep_tool::surface_transformed(f)?, "BRep_Tool::Surface")?;
            let mut cint = None;
            let (mut c2dint1, mut c2dint2) = (None, None);

            ///////////////////////////////////////////////////////
            // determine intersections of edges and the fillet
            // to find limitations of intersections face - fillet
            ///////////////////////////////////////////////////////

            let (pfil1, paredge1);
            if nb == 1 {
                let hc1 = get_curve_on_surface(&row.edge[0], &row.face[0]);
                if row.on_same == Some(1) {
                    // update interference param on Fi1 and point of CV1
                    let hbs = BRepAdaptorSurface::new(if prolface[0] { &faceprol[0] } else { &row.face[0] }, false)?;
                    let c3df = curve_in_ds(dstr, fi1.line_index())?;
                    let ufi = fi2.parameter(isfirst);
                    let on = (&f1, &row.face[0], &row.edge[0]);
                    pfac1 = self.end_line_in_air(1, &hgs, &hbs, &c3df, on, ufi)?;
                    fi1 = fd.get().interference_on_s1().clone();
                    if inters_on_same_failed {
                        // probable at fillet building
                        // look for paredge2
                        let hc1 = there(hc1, "BRep_Tool::CurveOnSurface")?;
                        paredge2 = ProjectPointOnCurve2d::new(&pfac1, &hc1)?.lower_distance_parameter()?;
                    }
                    indpoint1 = self.point_in_air(1, &row.edge[0], paredge2)?;
                } else if let Some(hc1) = hc1 {
                    pfac1 = hc1.value(self.cv(1).parameter_on_arc()?)?;
                } else {
                    // curve 2d not found. Sfacemoins1 is extended and projection is done there
                    // CV1.Point ()
                    extend_surface(&mut sfacemoins1, &mut prolface[0])?;
                    if prolface[0] {
                        extend = true;
                        faceprol[0] = face_on(&sfacemoins1, f, f);
                        project_onto(&sfacemoins1, self.cv(1).point(), brep_tool::tolerance_face(f), &mut pfac1)?;
                    }
                }
                paredge1 = self.cv(1).parameter_on_arc()?;
                pfil1 = line_end(&fi1, isfirst)?;
            } else {
                pfil1 = pfil2;
                paredge1 = paredge2;
                pfac1 = pint;
            }

            if nb != nbface || row.on_same == Some(2) {
                let (c, first, last) = brep_tool::curve_transformed(e2)?;
                let c = there(c, "BRep_Tool::Curve")?;
                let mut hc = beyond_edge(&c, first, last)?;
                let mut inters = HInter::perform(&hc, &hgs.clone().into())?;
                let none = |i: &HInter| !i.is_done() || i.points.is_empty();
                if !prolfd && none(&inters) {
                    // extend surface of conge
                    let mut s1 = surface_in_ds(dstr, fd.get().surf())?;
                    if is_bounded(&s1) {
                        let length = 0.5 * f64::max(fi1_length, fi2_length);
                        geomlib::extend_surf_by_length(&mut s1, length, 1, false, !isfirst)?;
                        prolfd = true;
                        if self.stripe.get().is_in_ds(!isfirst) == 0 {
                            hgs = GeomAdaptorSurface::new(&s1)?;
                            inters = HInter::perform(&hc, &hgs.clone().into())?;
                            if !none(&inters) {
                                let tol = dstr.surface(isurf).tolerance();
                                let new_surf = dstr.add_surface(&DSSurface::new(Some(s1), tol));
                                fd.change(|d| d.change_surf(new_surf));
                                *moved = Some((isurf, new_surf));
                                isurf = new_surf;
                            }
                        }
                    }
                }
                if none(&inters) && matches!(*c, Curve::BSpline(_) | Curve::Bezier(_)) {
                    let mut s = there(brep_tool::surface_transformed(&row.face[nb])?, "BRep_Tool::Surface")?;
                    extend_surface(&mut s, &mut prolface[nb])?;
                    faceprol[nb] = face_on(&s, &row.face[nb], f);
                    if nb > 0 && !prolface[nb - 1] {
                        extend_surface(&mut sfacemoins1, &mut prolface[nb - 1])?;
                        if prolface[nb - 1] {
                            faceprol[nb - 1] = face_on(&sfacemoins1, f, f);
                        }
                    } else {
                        extend_surface(&mut sfacemoins1, &mut false)?;
                    }
                    let mut inter_ss = IntSS::new();
                    inter_ss.perform(&sfacemoins1, &s, 1.0e-7, true, true, true)?;
                    sface = Some(s);
                    if inter_ss.is_done() {
                        for i in 1..=inter_ss.nb_lines() {
                            extend = true;
                            let line = inter_ss.line(i)?.clone();
                            c2dint1 = inter_ss.line_on_s1(i)?.cloned();
                            c2dint2 = inter_ss.line_on_s2(i)?.cloned();
                            hc = GeomAdaptorCurve::new(&line)?;
                            cint = Some(line);
                            inters = HInter::perform(&hc, &hgs.clone().into())?;
                            tolex = inter_ss.tol_reached_3d();
                            if !none(&inters) {
                                break;
                            }
                        }
                    }
                }
                if !inters.is_done() {
                    return Err(Error::NotDone("IntersectionAtEnd: pb intersection Face cb"));
                }
                if let Some(pint_cs) = nearest_point(&inters, &corner) {
                    pfil2 = Pnt2d::new(pint_cs.u, pint_cs.v);
                    paredge2 = pint_cs.w;
                    if !extend {
                        pfac2 = pcurve(e2, f)?.d0(paredge2)?;
                        pint = pcurve(e2, &row.face[nb])?.d0(paredge2)?;
                    } else if let (Some(c1), Some(c2)) = (&c2dint1, &c2dint2) {
                        pfac2 = c1.d0(paredge2)?;
                        pint = c2.d0(paredge2)?;
                    } else {
                        return Err(Error::Construction("Failed to get p-curve of edge"));
                    }
                } else if nb == 0 || nb == nbface {
                    inters_on_same_failed = true;
                } else {
                    return Ok(Next::MoreThreeCorner);
                }
            } else {
                if let Some(hc2) = get_curve_on_surface(e2, &row.face[nbface - 1]) {
                    pfac2 = hc2.value(self.cv(2).parameter_on_arc()?)?;
                } else {
                    // curve 2d is not found,  Sfacemoins1 is extended CV2.Point() is projected there
                    extend_surface(&mut sfacemoins1, &mut prolface[0])?;
                    if prolface[0] {
                        extend = true;
                        faceprol[nb - 1] = face_on(&sfacemoins1, f, f);
                        project_onto(&sfacemoins1, self.cv(2).point(), brep_tool::tolerance_face(f), &mut pfac2)?;
                    }
                }
                paredge2 = self.cv(2).parameter_on_arc()?;
                pfil2 = line_end(&fi2, isfirst)?;
            }
            if nb == 0 {
                continue; // found paredge1 on Edge[0] in OnSame situation on F1
            }

            let end_face = if prolface[nb - 1] { &faceprol[nb - 1] } else { &row.face[nb - 1] };
            let mut bs = BRepAdaptorSurface::new(end_face, true)?;
            if nb == nbface && row.on_same == Some(2) {
                // update interference param on Fi2 and point of CV2
                let c3df = curve_in_ds(dstr, fi2.line_index())?;
                let ufi = fi1.parameter(isfirst);
                pfac2 = self.end_line_in_air(2, &hgs, &bs, &c3df, (&f2, f, e2), ufi)?;
                fi2 = fd.get().interference_on_s2().clone();
                if inters_on_same_failed {
                    // probable at fillet building
                    // look for paredge2
                    let on = if extend { c2dint2.clone() } else { get_curve_on_surface(e2, &row.face[nbface - 1]) };
                    let on = there(on, "BRep_Tool::CurveOnSurface")?;
                    paredge2 = ProjectPointOnCurve2d::new(&pfac2, &on)?.lower_distance_parameter()?;
                }
                self.point_in_air(2, e2, paredge2)?;
            }

            let pardeb = on_both(&pfil1, &pfac1);
            let parfin = on_both(&pfil2, &pfac2);
            bound_around(&mut bs, &pfac1, &pfac2)?;

            //////////////////////////////////////////////////////////////////////
            // calculate intersections face - fillet
            //////////////////////////////////////////////////////////////////////

            let (on_fillet, on_face): (SurfaceAdaptor, _) = (hgs.clone().into(), bs.to_surface());
            if !compute_curves(
                &on_fillet, &on_face, &pardeb, &parfin, &mut cc, &mut ps, &mut pc, tolapp3d, tol2d, &mut tolreached,
                nbface == 1,
            )? {
                return Ok(Next::MoreThreeCorner);
            }
            const NO_CURVE: &str = "ChFi3d_ComputeCurves";
            let c3d = there(cc.clone(), NO_CURVE)?;
            let (on_s, on_f) = (there(ps.clone(), NO_CURVE)?, there(pc.clone(), NO_CURVE)?);

            // storage of information in the data structure

            // evaluate tolerances
            let (p1, p2) = (c3d.first_parameter(), c3d.last_parameter());
            let (p2d1, p2d2) = (on_s.d0(p1)?, on_s.d0(p2)?);
            // How far an end of the curve is from where it should be, on both surfaces.
            let gap = |want: &[f64; 4], u: f64, on_s: &Pnt2d| -> Result<f64> {
                let on_f = on_f.d0(u)?;
                let g1 = on_fillet.d0(want[0], want[1])?.distance(&on_fillet.d0(on_s.x(), on_s.y())?);
                let g2 = on_face.d0(want[2], want[3])?.distance(&on_face.d0(on_f.x(), on_f.y())?);
                Ok(f64::max(g1 + g2, tolreached))
            };
            let to1 = gap(&pardeb, p1, &p2d1)?;
            let to2 = gap(&parfin, p2, &p2d2)?;

            //////////////////////////////////////////////////////////////////////
            // storage in the DS of the intersection curve
            //////////////////////////////////////////////////////////////////////

            let (mut isvtx1, mut isvtx2) = (false, false);
            let indpoint2;
            if nb == 1 {
                indpoint1 = self.stripe.get().index_point(isfirst, 1);
                isvtx1 = self.cv(1).is_vertex();
                if !isvtx1 {
                    raise_point_tolerance(dstr, indpoint1, to1)?;
                }
            }
            if nb == nbface {
                indpoint2 = self.stripe.get().index_point(isfirst, 2);
                isvtx2 = self.cv(2).is_vertex();
                if !isvtx2 {
                    raise_point_tolerance(dstr, indpoint2, to2)?;
                }
            } else {
                indpoint2 = dstr.add_point(&DSPoint::new(c3d.value(p2)?, to2));
            }
            if nb != 1 {
                raise_point_tolerance(dstr, indpoint1, to1)?;
            }
            let icurve = dstr.add_curve(&mut DSCurve::new(Some(c3d.clone()), tolreached, false));
            indcurve[nb - 1] = icurve;
            add_ends(
                dstr,
                icurve,
                CurveEnd { index: indpoint1, par: p1, is_vertex: isvtx1 },
                CurveEnd { index: indpoint2, par: p2, is_vertex: isvtx2 },
            )?;

            //////////////////////////////////////////////////////////////////////
            // storage for the face
            //////////////////////////////////////////////////////////////////////

            let orien =
                if row.face[nb - 1].orientation() == orsurfdata { orcourbe.reverse() } else { orcourbe };
            // limitation of edges of faces
            if nb == 1 {
                let iarc1 = dstr.add_shape(&row.edge[0]);
                let tr = self.cv(1).transition_on_arc()?;
                interfedge[0] = Some(fil_point_in_ds(tr, iarc1, indpoint1, paredge1, isvtx1)?);
            }
            if nb == nbface {
                let iarc2 = dstr.add_shape(&row.edge[nb]);
                let tr = self.cv(2).transition_on_arc()?;
                interfedge[nb] = Some(fil_point_in_ds(tr, iarc2, indpoint2, paredge2, isvtx2)?);
            }

            if nb != nbface || row.skipped.is_some() {
                let ori = self.orientation_at_corner(row, &row.edge[nb], &f1, &f2, &corner)?;
                if !extend && row.skipped.is_none() {
                    let iarc2 = dstr.add_shape(&row.edge[nb]);
                    interfedge[nb] = Some(fil_point_in_ds(ori, iarc2, indpoint2, paredge2, false)?);
                } else {
                    if row.skipped.is_none() {
                        proledge[nb] = true;
                    }
                    let edge = EdgeBetween {
                        nb,
                        extend,
                        orien,
                        ends: end_points(&c3d)?,
                        indpoint: [indpoint1, indpoint2],
                        paredge2,
                        cint: cint.as_ref(),
                        sfacemoins1: &sfacemoins1,
                        sface: sface.as_ref(),
                        faceprol: &faceprol,
                    };
                    self.store_edge_between(row, &edge, [&mut c2dint1, &mut c2dint2], &corner, &mut tolex)?;
                }
            }

            let shrinks = match check_shrink {
                Some((is_u, at)) => {
                    let tol = precision::parametric(tolreached);
                    is_shrink(&Geom2dAdaptorCurve::new(&on_s)?, p1, p2, at, is_u, tol)?.then_some(is_u)
                }
                None => None,
            };
            if let Some(is_u) = shrinks {
                shrink[nb - 1] = true;
                // store section face-chamf curve for previous SurfData
                // Suppose Fd and SDprev are parametrized similarly
                let prev = there(sd_prev, "IntersectionAtEnd : no previous SurfData")?.get();
                let isurf_prev = prev.surf();
                let uv = end_on_surf(prev.interference_on_s1(), isfirst)?;
                let first_time = shrunk.is_none();
                let sh = shrunk.get_or_insert(Shrunk {
                    is_u,
                    prev_sd_param: if is_u { uv.x() } else { uv.y() },
                    mid_p2d: Pnt2d::default(),
                    mid_ipoint: 0,
                });
                let (uv1, uv2) = (sh.on_previous(&p2d1), sh.on_previous(&p2d2));
                let mut a_tolreached = 0.0;
                let sprev = surface_in_ds(dstr, isurf_prev)?;
                compute_pcurv_geom(
                    &c3d, &uv1, &uv2, &mut ps, &sprev, p1, p2, tolapp3d, &mut a_tolreached, false,
                )?;
                dstr.change_curve(icurve, |c| c.set_tolerance(f64::max(c.tolerance(), a_tolreached)));

                let interf = fil_curve_in_ds(icurve, isurf_prev, ps.as_ref(), orcourbe)?;
                add_to_surface(dstr, isurf_prev, interf.clone());
                interf_ps.push(interf);

                if row.on_same == Some(2) {
                    (sh.mid_p2d, sh.mid_ipoint) = (p2d2, indpoint2);
                } else if first_time {
                    (sh.mid_p2d, sh.mid_ipoint) = (p2d1, indpoint1);
                }
            } else {
                interf_ps.push(fil_curve_in_ds(icurve, isurf, ps.as_ref(), orcourbe)?);
            }
            let indice = dstr.add_shape(&row.face[nb - 1]);
            interf_pc.push(fil_curve_in_ds(icurve, indice, Some(&on_f), orien)?);
            indpoint1 = indpoint2;
        } // end loop on faces being intersected with ChFi

        if let Some(on_s) = row.on_same {
            fd.change(|d| d.change_vertex(isfirst, on_s).reset());
        }

        let edge_end = |nb: usize| -> Result<()> {
            let interf = there(interfedge[nb].clone(), "IntersectionAtEnd : an edge without an end")?;
            dstr.change_shape_interferences_of(&row.edge[nb], |l| l.push(interf));
            Ok(())
        };
        for (nb, (pc, ps)) in interf_pc.iter().zip(&interf_ps).enumerate() {
            let indice = dstr.add_shape(&row.face[nb]);
            add_to_shape(dstr, indice, pc.clone())?;
            if !shrink[nb] {
                add_to_surface(dstr, isurf, ps.clone());
            }
            if !proledge[nb] {
                edge_end(nb)?;
            }
        }
        edge_end(nbface)?;

        let Some(sh) = shrunk else {
            self.stripe.change(|s| s.in_ds(isfirst, 1));
            return Ok(Next::Done);
        };
        // Find end curves closest to shrinked part
        let on_same1 = row.on_same == Some(1);
        let beside = (0..nbface).find(|&nb| if on_same1 { shrink.get(nb + 1) == Some(&true) } else { !shrink[nb] });
        let beside = beside.map(|nb| (indcurve[nb], interf_ps[nb].clone()));
        let prev = there(sd_prev, "IntersectionAtEnd : no previous SurfData")?;
        self.cut_off_shrunk_part(&sh, on_same1, [&fi1, &fi2], isurf, orcourbe, prev, beside)?;
        Ok(Next::Done)
    }
}

/// The part of a fillet at a corner that shrinks to a line.
struct Shrunk {
    /// Does U stay along the line, or V?
    is_u: bool,
    /// Its value where the surface before ends.
    prev_sd_param: f64,
    /// Where the part starts that is not shrunk, on the fillet and as a point of the data structure.
    mid_p2d: Pnt2d,
    mid_ipoint: i32,
}

impl Shrunk {
    /// A point of the line on the surface before.
    fn on_previous(&self, p: &Pnt2d) -> Pnt2d {
        if self.is_u {
            Pnt2d::new(self.prev_sd_param, p.y())
        } else {
            Pnt2d::new(p.x(), self.prev_sd_param)
        }
    }
}

/// What `PerformIntersectionAtEnd` knows of an edge that it makes anew.
struct EdgeBetween<'a> {
    nb: usize,
    extend: bool,
    /// How the curve that ends at the edge lies in the face before it, and both ends of that curve.
    orien: Orientation,
    ends: (Pnt, Pnt),
    indpoint: [i32; 2],
    paredge2: f64,
    /// The intersection of the two surfaces beside the edge.
    cint: Option<&'a HCurve>,
    sfacemoins1: &'a HSurface,
    sface: Option<&'a HSurface>,
    faceprol: &'a [Face],
}

/// `down_cast<Geom_BoundedSurface>`: does it work?
fn is_bounded(s: &HSurface) -> bool {
    matches!(**s, Surface::BSpline(_) | Surface::Bezier(_) | Surface::RectangularTrimmed(_))
}

/// A face on a surface, at the place of the face `place`, with the tolerance of the face `like`.
fn face_on(s: &HSurface, place: &Face, like: &Face) -> Face {
    BRepBuilder.make_face_loc(Some(s.clone()), place.location(), brep_tool::tolerance_face(like))
}

/// The parameters of the point of a surface that is nearest to `p`. They stay when the search fails.
fn project_onto(s: &HSurface, p: &Pnt, tol: f64, uv: &mut Pnt2d) -> Result<()> {
    let asurf = GeomAdaptorSurface::new(s)?.into();
    let ext = ExtPS::new(p, &asurf, tol, tol, ExtFlag::Min, ExtAlgo::Grad)?;
    if ext.is_done() {
        let (u, v) = ext.point(1)?.parameter();
        *uv = Pnt2d::new(u, v);
    }
    Ok(())
}

/// The curve of an edge, which is cut at `first` and `last`, over its whole length. One with a period only over the half
/// that the edge starts in.
fn beyond_edge(c: &HCurve, first: f64, last: f64) -> Result<GeomAdaptorCurve> {
    let ctrim = TrimmedCurve::new(c.clone(), first, last, true, true)?;
    let basis = ctrim.basis_curve();
    let (utrim, vtrim) = (basis.first_parameter(), basis.last_parameter());
    let (u, v) = if !ctrim.is_periodic() {
        (utrim, vtrim)
    } else if first > ctrim.period()? {
        ((utrim + vtrim) / 2.0, vtrim)
    } else {
        (utrim, (utrim + vtrim) / 2.0)
    };
    Ok(GeomAdaptorCurve::with_bounds(c, u, v)?)
}

/// The intersection point that is nearest to the corner.
fn nearest_point<'a>(inters: &'a HInter, corner: &Pnt) -> Option<&'a CSPoint> {
    let mut nearest: Option<(&CSPoint, f64)> = None;
    for p in &inters.points {
        let dist = corner.distance(&p.p);
        if nearest.is_none_or(|(_, distmin)| dist < distmin) {
            nearest = Some((p, dist));
        }
    }
    nearest.map(|(p, _)| p)
}

impl End<'_> {
    /// Ends the line `c3df` of a side that lies on the face `fop` at the face `fprol`, behind its edge `eprol`. `ufi` is
    /// where the other line ends. The end on `fprol` comes back.
    fn end_line_in_air(
        &self,
        on_s: i32,
        hgs: &GeomAdaptorSurface,
        bs: &BRepAdaptorSurface,
        c3df: &HCurve,
        (fop, fprol, eprol): (&Face, &Face, &Edge),
        mut ufi: f64,
    ) -> Result<Pnt2d> {
        let mut uv = Pnt2d::default();
        let (hgs, hbs) = (hgs.clone().into(), bs.to_surface());
        let tol = 10.0 * self.b.tolapp3d;
        let found = self.change_side(on_s, |fi, cp| {
            inters_update_on_same(
                &hgs, &hbs, c3df, fop, fprol, eprol, &self.vtx, self.isfirst, tol, fi, cp, &mut uv, &mut ufi,
            )
        })?;
        if found {
            Ok(uv)
        } else {
            Err(Error::NotDone("IntersectionAtEnd: pb intersection Face - Fi"))
        }
    }

    /// Puts the common point of a side that ends in the air into the data structure, and onto the edge at the corner.
    fn point_in_air(&self, on_s: i32, edge: &Edge, par: f64) -> Result<i32> {
        let tolapp3d = self.b.tolapp3d;
        let mut cv = self.cv(on_s);
        // update stripe point
        let ip = self.dstr.add_point(&DSPoint::new(*cv.point(), tolapp3d));
        self.stripe.change(|s| s.set_index_point(ip, self.isfirst, on_s));
        // reset arc of CV
        let (vert1, _) = top_exp::vertices(edge, false);
        let arc_ori = if self.vtx.is_same(&vert1) { Orientation::Forward } else { Orientation::Reversed };
        cv.set_arc(tolapp3d, edge.clone(), par, arc_ori);
        self.fd.change(|d| *d.change_vertex(self.isfirst, on_s) = cv);
        Ok(ip)
    }

    /// The orientation of the point where the fillet cuts an edge at the corner: the part of the edge at the corner goes.
    fn orientation_at_corner(&self, row: &FaceRow, edge: &Edge, f1: &Face, f2: &Face, corner: &Pnt) -> Result<Orientation> {
        let (v1, v2) = (top_exp::first_vertex(edge, false), top_exp::last_vertex(edge, false));
        let forward = |yes: bool| if yes { Orientation::Forward } else { Orientation::Reversed };
        if row.nface != 3 {
            return Ok(forward(v1.is_same(&self.vtx)));
        }
        let on1 = [&v1, &v2].map(|v| contain_v(f1, v));
        let on2 = [&v1, &v2].map(|v| contain_v(f2, v));
        if on1 == [true; 2] || on2 == [true; 2] {
            return Ok(forward(vertex_pnt(&v1)?.distance(corner) < vertex_pnt(&v2)?.distance(corner)));
        }
        if on1[0] || on2[0] {
            Ok(Orientation::Forward)
        } else if on1[1] || on2[1] {
            Ok(Orientation::Reversed)
        } else {
            Err(Error::NotDone("IntersectionAtEnd : pb orientation"))
        }
    }

    /// Makes the edge between two faces that the fillet runs into anew, from the corner to the fillet, as a curve of the
    /// data structure: the faces are longer than they were, or the edge was left out. `c2dint` are its curves on both.
    fn store_edge_between(
        &self,
        row: &FaceRow,
        at: &EdgeBetween<'_>,
        c2dint: [&mut Option<HCurve2d>; 2],
        corner: &Pnt,
        tolex: &mut f64,
    ) -> Result<()> {
        let dstr = self.dstr;
        let tolpt = 1.0e-4;
        let nb = at.nb;
        let [c2dint1, c2dint2] = c2dint;
        let skipped = row.skipped.as_ref();
        // The point where the fillet cuts the edge, when that is one that was left out.
        let cut = skipped.map(|s| if s.at_first { (1, at.indpoint[0]) } else { (2, at.indpoint[1]) });

        let csau = if let (Some(s), Some((on_s, _))) = (skipped, cut) {
            let mut csau = there(brep_tool::curve_transformed(&s.edge)?.0, "BRep_Tool::Curve")?;
            if at.extend && matches!(*csau, Curve::BSpline(_) | Curve::Bezier(_) | Curve::Trimmed(_)) {
                let pl = csau.value(csau.last_parameter())?;
                let after = pl.distance(corner) < tolpt;
                geomlib::extend_curve_to_point(&mut csau, self.cv(on_s).point(), 1, after)?;
            }
            csau
        } else {
            there(at.cint, "IntersectionAtEnd : no curve between two faces")?.clone()
        };
        let cad = GeomAdaptorCurve::new(&csau)?;
        let project = |p: &Pnt| -> Result<f64> { Ok(ExtPC::new(p, &cad, tolpt)?.point(1)?.parameter()) };
        let par_vtx = project(corner)?;
        let (par2, ind) = match cut {
            Some((on_s, ind)) => (project(self.cv(on_s).point())?, ind),
            None => (at.paredge2, at.indpoint[1]),
        };
        let at_corner = CurveEnd { index: dstr.add_shape(&self.vtx), par: par_vtx, is_vertex: true };
        let at_fillet = CurveEnd::point(ind, par2);
        let (mut first, mut last) = if par_vtx > par2 { (at_fillet, at_corner) } else { (at_corner, at_fillet) };

        let ct = trimmed(&csau, first.par, last.par)?;
        let (p3, p4) = end_points(&ct)?;
        let (p1, p2) = &at.ends;
        let mut orient =
            if p2.distance(&p3) < tolpt || p1.distance(&p4) < tolpt { at.orien } else { at.orien.reverse() };
        // The curve of the edge that was left out, as it is used in a face with the wanted orientation.
        let as_used = |s: &SkippedEdge, orient: Orientation, f: &Face| {
            let e = if s.edge.orientation() == orient { s.edge.clone() } else { s.edge.reversed() };
            get_curve_on_surface(&e, f)
        };
        let before = if skipped.is_some() { &row.face[0] } else { &row.face[nb - 1] };
        let mut indice = dstr.add_shape(before);
        if at.extend || skipped.is_none() {
            dstr.set_new_surface(before, at.sfacemoins1.clone());
        }
        if let Some(s) = skipped {
            if at.extend {
                compute_curve2d(&ct, &at.faceprol[0], c2dint1)?;
            } else {
                *c2dint1 = as_used(s, orient, before);
            }
        }
        // for periodic 3d curves
        if let (true, Some(c1)) = (cad.is_periodic()?, c2dint1.as_ref()) {
            let p2d = brep_tool::parameters(&self.vtx, &row.face[0])?;
            let shift = ProjectPointOnCurve2d::new(&p2d, c1)?.lower_distance_parameter()? - par_vtx;
            if shift.abs() > precision::confusion() {
                first.par += shift;
                last.par += shift;
            }
        }

        let ct = trimmed(&csau, first.par, last.par)?;
        if let Some(s) = skipped {
            *tolex = 10.0 * brep_tool::tolerance_edge(&s.edge);
        }
        const NO_PCURVE: &str = "IntersectionAtEnd : an edge without a curve on a face";
        if at.extend {
            let h1 = GeomAdaptorSurface::new(at.sfacemoins1)?.into();
            let c1 = there(c2dint1.as_ref(), NO_PCURVE)?;
            let reached = match at.sface {
                None => eval_tol_reached(&h1, c1, &h1, c1, &ct)?,
                Some(s) => {
                    let h2 = GeomAdaptorSurface::new(s)?.into();
                    eval_tol_reached(&h1, c1, &h2, there(c2dint2.as_ref(), NO_PCURVE)?, &ct)?
                }
            };
            *tolex = f64::max(*tolex, reached);
        }
        let indcurv = dstr.add_curve(&mut DSCurve::new(Some(ct.clone()), *tolex, false));
        add_ends(dstr, indcurv, first, last)?;
        add_to_shape(dstr, indice, fil_curve_in_ds(indcurv, indice, c2dint1.as_ref(), orient)?)?;

        if let Some(s) = skipped {
            indice = dstr.add_shape(&s.face);
            if s.face.orientation() == row.face[0].orientation() {
                orient = orient.reverse();
            }
            if at.extend {
                compute_curve2d(&ct, &at.faceprol[1], c2dint2)?;
            } else {
                // Reverse for case of edgesau on closed surface (Face[0] is equal to facesau)
                *c2dint2 = as_used(s, orient, &s.face);
            }
        } else {
            indice = dstr.add_shape(&row.face[nb]);
            dstr.set_new_surface(&row.face[nb], there(at.sface, "IntersectionAtEnd : no surface behind an edge")?.clone());
            if row.face[nb].orientation() == row.face[nb - 1].orientation() {
                orient = orient.reverse();
            }
        }
        if !row.bordlibre {
            add_to_shape(dstr, indice, fil_curve_in_ds(indcurv, indice, c2dint2.as_ref(), orient)?)?;
        }
        Ok(())
    }

    /// compute curves for !isfirst end of Fd and isfirst end of previous SurfData, where the fillet shrinks to a line
    /// at a corner. `beside` is the end curve of the part that is left, next to that line, in space and on the fillet.
    fn cut_off_shrunk_part(
        &self,
        sh: &Shrunk,
        on_same1: bool,
        fi: [&ChFiDSFaceInterference; 2],
        isurf: i32,
        orcourbe: Orientation,
        sd_prev: &HSurfData,
        beside: Option<(i32, HInterference)>,
    ) -> Result<()> {
        let (dstr, fd, isfirst) = (self.dstr, &self.fd, self.isfirst);
        let (tolapp3d, tol2d) = (self.b.tolapp3d, self.b.tol2d);
        // for Fd
        let (mut uv1, mut uv2) = (sh.mid_p2d, sh.mid_p2d);
        if on_same1 {
            uv2 = end_on_surf(fi[0], !isfirst)?;
        } else {
            uv1 = end_on_surf(fi[1], !isfirst)?;
        }
        let (mut c3d, mut ps, mut p1, mut p2, mut a_tolreached) = (None, None, 0.0, 0.0, 0.0);
        let a_surf = surface_in_ds(dstr, fd.get().surf())?;
        compute_arete(
            &self.cv(1), &uv1, &self.cv(2), &uv2, &a_surf, &mut c3d, &mut ps, &mut p1, &mut p2, tolapp3d, tol2d,
            &mut a_tolreached, 0,
        )?;
        let c3d = there(c3d, "ChFi3d_ComputeArete")?;

        let new_point = |u: f64| -> Result<i32> { Ok(dstr.add_point(&DSPoint::new(c3d.value(u)?, a_tolreached))) };
        let (indpoint1, indpoint2) =
            if on_same1 { (sh.mid_ipoint, new_point(p2)?) } else { (new_point(p1)?, sh.mid_ipoint) };
        let icurv = dstr.add_curve(&mut DSCurve::new(Some(c3d.clone()), a_tolreached, false));
        let interfc = fil_curve_in_ds(icurv, isurf, ps.as_ref(), orcourbe)?;
        add_ends(dstr, icurv, CurveEnd::point(indpoint1, p1), CurveEnd::point(indpoint2, p2))?;
        add_to_surface(dstr, isurf, interfc);

        // for SDprev
        let isurf_prev = sd_prev.get().surf();
        let a_surf = surface_in_ds(dstr, isurf_prev)?;
        let mut pc = None;
        compute_pcurv_geom(
            &c3d, &sh.on_previous(&uv1), &sh.on_previous(&uv2), &mut pc, &a_surf, p1, p2, tolapp3d, &mut a_tolreached,
            false,
        )?;
        // The C++ raises the tolerance of a copy of the curve here, which the data structure does not see.
        add_to_surface(dstr, isurf_prev, fil_curve_in_ds(icurv, isurf_prev, pc.as_ref(), orcourbe.reverse())?);

        // to process properly this case in ChFi3d_FilDS()
        self.stripe.change(|s| s.in_ds(isfirst, 2));
        let on_s = if on_same1 { 2 } else { 1 };
        fd.change(|d| d.change_interference(on_s).set_line_index(0));
        let cp_prev = sd_prev.get().vertex(isfirst, on_s).clone();
        if cp_prev.is_on_arc() {
            let p = *cp_prev.point();
            let in_the_air = |cp: &mut ChFiDSCommonPoint| {
                cp.reset();
                cp.set_point(p);
            };
            fd.change(|d| {
                *d.change_vertex(isfirst, on_s) = cp_prev;
                in_the_air(d.change_vertex(!isfirst, on_s));
            });
            sd_prev.change(|d| in_the_air(d.change_vertex(isfirst, on_s)));
        }

        // in shrink case, self intersection is possible at <midIpoint>,
        // eval its tolerance intersecting Ps and Pcurve at end.
        let Some((iend, on_fillet)) = beside else {
            // The C++ reads numbers that were never written when nothing but the line is left.
            return Ok(());
        };
        let cend = curve_in_ds(dstr, iend)?;
        let on_fillet = on_fillet.get();
        let pcend = there(on_fillet.as_surface_curve().and_then(|i| i.pcurve()), "ChFi3d_FilCurveInDS")?;
        let pc1 = Geom2dAdaptorCurve::new(&there(ps, "ChFi3d_ComputeArete")?)?;
        let pc2 = Geom2dAdaptorCurve::new(pcend)?;
        let mut intersector = GInter::new();
        intersector.perform(&pc1, &pc2, precision::p_confusion(), precision::p_confusion())?;
        if !intersector.is_done() {
            return Ok(());
        }
        // point near which self intersection may occur
        let pds = dstr.point(sh.mid_ipoint)?;
        let mut tol = pds.tolerance();
        let mut reach = |ip: &IntersectionPoint| -> Result<()> {
            for p in [c3d.value(ip.param_on_first())?, cend.value(ip.param_on_second())?] {
                tol = f64::max(tol, pds.point().distance(&p));
            }
            Ok(())
        };
        for ip in intersector.points() {
            reach(ip)?;
        }
        for is in intersector.segments() {
            if is.has_first_point() {
                reach(is.first_point()?)?;
            }
            if is.has_last_point() {
                reach(is.last_point()?)?;
            }
        }
        Ok(dstr.change_point(sh.mid_ipoint, |p| p.set_tolerance(tol))?)
    }
}

impl Builder {
    /// `ChFi3d_Builder::PerformIntersectionAtEnd`, ChFi3d_Builder_C1.cxx line 1828: intersection at end of fillet with
    /// at least two faces.
    ///
    /// process the following cases:
    /// - top has n (n>3) adjacent edges
    /// - top has 3 edges and fillet on one of edges touches more than one face
    pub fn perform_intersection_at_end(&mut self, index: i32) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        let vtx = self.my_v_data_map.find_key(index)?;
        let stripe = self.stripe_at(index)?;
        let spine = spine_of(&stripe)?.get();

        // determine the number of faces and edges
        let nface = nbface(self.my_vf_map.find_from_key(&vtx)?)?;
        let nbarete = nb_not_degenerated_edges(&vtx, &self.my_ve_map)?;
        let mut borders = Borders {
            bordlibre: false,
            edgelibre1: Edge::default(),
            edgelibre2: Edge::default(),
            is_seam: false,
            nbarete,
        };
        cherche_bords_libres(
            &self.my_ve_map, &vtx, &mut borders.bordlibre, &mut borders.edgelibre1, &mut borders.edgelibre2,
        )?;
        borders.nbarete = if borders.bordlibre { (nbarete - 2) / 2 + 2 } else { nbarete / 2 };
        // it is determined if there is an edge of sewing and it face
        let (mut facecouture, mut edgecouture) = (Face::default(), Edge::default());
        for it in self.my_vf_map.find_from_key(&vtx)? {
            let fcur = topods::face(it)?;
            couture_on_vertex(&fcur, &vtx, &mut borders.is_seam, &mut edgecouture)?;
            if borders.is_seam {
                facecouture = fcur;
                break;
            }
        }

        // it is determined if one of edges adjacent to the fillet is regular
        let nbsurf = stripe.get().set_of_surf_data().len() as i32;
        let nbedge = spine.nb_edges();
        let mut sens = 0;
        let mut num = index_of_surf_data(&vtx, &stripe, &mut sens)?;
        let isfirst = sens == 1;
        let edge_spine = spine.edges(if isfirst { 1 } else { nbedge })?.clone();
        let state = spine.status(isfirst);
        let before = |num: i32| if isfirst { num + 1 } else { num - 1 };
        let mut regular = false;
        if nbsurf != nbedge && nbsurf != 1 {
            let (mut f1, mut f2) = (Face::default(), Face::default());
            edge_common_faces(self.my_ef_map.find_from_key(&edge_spine)?, &mut f1, &mut f2)?;
            let mut eadj = [Edge::default(), Edge::default()];
            for (f, e) in [&f1, &f2].into_iter().zip(&mut eadj) {
                if f.is_same(&facecouture) {
                    *e = edgecouture.clone();
                } else {
                    cherche_element(&vtx, &edge_spine, f, e, &mut Vertex::default())?;
                }
                let (mut fga, mut fdr) = (Face::default(), Face::default());
                edge_common_faces(self.my_ef_map.find_from_key(e)?, &mut fga, &mut fdr)?;
                regular |= is_tangent_faces(e, &fga, &fdr, GeomAbsShape::G1)?;
            }

            // two faces common to the edge are found
            if regular {
                let prev = surf_data_at(stripe.get().set_of_surf_data(), before(num))?.get();
                let on_them = |cp: &ChFiDSCommonPoint| -> Result<bool> {
                    Ok(cp.is_on_arc() && (cp.arc()?.is_same(&eadj[0]) || cp.arc()?.is_same(&eadj[1])))
                };
                if on_them(prev.vertex(isfirst, 1))? && on_them(prev.vertex(isfirst, 2))? {
                    remove_surf_data(&stripe, num, num)?;
                    num = index_of_surf_data(&vtx, &stripe, &mut sens)?;
                    regular = false;
                }
            }
        }

        // there is only one face at end if FindFace is true and if the face
        // is not the face with sewing edge
        let fd = surf_data_at(stripe.get().set_of_surf_data(), num)?;
        let end = End { b: self, dstr, vtx, stripe, spine, fd, isfirst };
        let mut face = Face::default();
        let onecorner = self.find_face(&end.vtx, &end.cv(1), &end.cv(2), &mut face)?
            && (!borders.is_seam || !face.is_same(&facecouture));
        if onecorner && self.more_surfdata(index)? {
            return self.perform_more_surfdata(index);
        }
        if !onecorner && regular && !borders.is_seam && state != ChFiDSState::OnSame {
            return self.perform_more_three_corner(index, 1);
        }
        let sd_prev = surf_data_at(end.stripe.get().set_of_surf_data(), before(num)).ok();
        end.store_points()?;
        if !end.cv(1).is_on_arc() || !end.cv(2).is_on_arc() {
            return self.perform_more_three_corner(index, 1);
        }

        //  find faces intersecting with the fillet and edges limiting intersections
        let only = onecorner.then_some(face);
        let Some(row) = end.faces_at_end(&borders, nface, only, &edge_spine, state)? else {
            return self.intersect_more_corner(index);
        };

        // calculate intersection of the fillet and each face
        // and storage in the DS
        let mut moved = None;
        let next = end.cross_faces(&row, sd_prev.as_ref(), &mut moved);
        if let Some((old, new)) = moved {
            self.replace_in_history(&edge_spine, old, new);
        }
        match next? {
            Next::Done => Ok(()),
            Next::MoreThreeCorner => self.perform_more_three_corner(index, 1),
        }
    }

    /// The first stripe at a vertex.
    fn stripe_at(&self, index: i32) -> Result<HStripe> {
        there(self.my_v_data_map.find_from_index(index)?.first().cloned(), "ChFi3d_Builder: a vertex without a stripe")
    }

    /// Puts the index of a surface in the place of another one among those made for an edge.
    fn replace_in_history(&mut self, edge: &Edge, old: i32, new: i32) {
        match self.my_evi_map.change_seek(edge) {
            Some(l) => {
                if let Some(i) = l.iter().position(|&i| i == old) {
                    l.remove(i);
                }
                l.push(new);
            }
            None => {
                self.my_evi_map.add(edge, vec![new]);
            }
        }
    }

    /// `ChFi3d_Builder::FindFace`, ChFi3d_Builder_C1.cxx line 4533: attention it works only if there is only one common
    /// face between P1, P2, V.
    pub fn find_face(&self, v: &Vertex, p1: &ChFiDSCommonPoint, p2: &ChFiDSCommonPoint, fv: &mut Face) -> Result<bool> {
        self.find_face_avoiding(v, p1, p2, fv, &Face::default())
    }

    /// `ChFi3d_Builder::FindFace`, ChFi3d_Builder_C1.cxx line 4542: the common face of the edges that two points lie on,
    /// but not `favoid`. When there is none, `fv` is the last face at the first of these edges.
    pub fn find_face_avoiding(
        &self,
        _v: &Vertex,
        p1: &ChFiDSCommonPoint,
        p2: &ChFiDSCommonPoint,
        fv: &mut Face,
        favoid: &Face,
    ) -> Result<bool> {
        if !(p1.is_on_arc() && p2.is_on_arc()) {
            return Ok(false);
        }
        for it in self.my_ef_map.find_from_key(p1.arc()?)? {
            *fv = topods::face(it)?;
            if !fv.is_same(favoid) && self.my_ef_map.find_from_key(p2.arc()?)?.iter().any(|f| f.is_same(fv)) {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// The two edges that a face has at a vertex. When it has fewer, the last edges of the vertex take their place.
    fn two_edges_at(&self, vtx: &Vertex, face: &Face) -> Result<[Edge; 2]> {
        let edges = self.my_ve_map.find_from_key(vtx)?;
        let first = |fits: &dyn Fn(&Edge) -> bool| -> Result<Edge> {
            let mut arc = Edge::default();
            for it in edges {
                arc = topods::edge(it)?;
                if contain_e(face, &arc) && fits(&arc) {
                    break;
                }
            }
            Ok(arc)
        };
        let arc1 = first(&|_| true)?;
        let arc2 = first(&|e| !e.is_same(&arc1))?;
        Ok([arc1, arc2])
    }

    /// `ChFi3d_Builder::MoreSurfdata`, ChFi3d_Builder_C1.cxx line 4601: detects if the intersection at end concerns
    /// several Surfdata.
    ///
    /// intersection at end is created on several surfdata if :
    /// - the number of surfdata concerning the vertex is more than 1.
    /// - and if the last but one surfdata has one of commonpoints on one of two arcs, which constitute the intersections
    ///   of the face at end and of the fillet
    pub fn more_surfdata(&self, index: i32) -> Result<bool> {
        let stripe = self.stripe_at(index)?;
        let st = stripe.get();
        let seq_fil = st.set_of_surf_data();
        let vtx = self.my_v_data_map.find_key(index)?;
        let mut sens = 0;
        let num = index_of_surf_data(&vtx, &stripe, &mut sens)?;
        let isfirst = sens == 1;
        let fd = surf_data_at(seq_fil, num)?.get();
        let (cv1, cv2) = (fd.vertex(isfirst, 1), fd.vertex(isfirst, 2));

        let nbsurf = seq_fil.len() as i32;
        // Fv is the face at end
        let mut fv = Face::default();
        let inters = self.find_face(&vtx, cv1, cv2, &mut fv)?;
        if nbsurf == 1 || !inters {
            return Ok(false);
        }
        // determination of arc1 and arc2 intersection of the fillet and the face at end
        let [arc1, arc2] = self.two_edges_at(&vtx, &fv)?;

        let fd1 = surf_data_at(seq_fil, if sens == 1 { 2 } else { nbsurf - 1 })?.get();
        let (cv3, cv4) = (fd1.vertex(isfirst, 1), fd1.vertex(isfirst, 2));
        let near = |a: &ChFiDSCommonPoint, b: &ChFiDSCommonPoint| a.point().distance(b.point()) < 1.0e-4;
        let mut oksurf = false;
        if cv3.is_on_arc() {
            if cv3.arc()?.is_same(&arc1) {
                oksurf |= near(cv1, cv3);
            } else if cv3.arc()?.is_same(&arc2) {
                oksurf |= near(cv2, cv3);
            }
        }
        if cv4.is_on_arc() {
            if near(cv1, cv4) {
                oksurf = true;
            } else if cv4.arc()?.is_same(&arc2) {
                oksurf |= near(cv2, cv4);
            }
        }
        Ok(oksurf)
    }
}

/// The first line of an intersection that ends at a point, with its curves on both surfaces and its tolerance.
struct Section {
    c3d: HCurve,
    pc1: HCurve2d,
    pc2: HCurve2d,
    tol: f64,
}

/// Half a tenth of a micrometre is one point for `PerformMoreSurfdata`.
const A_TOL3D: f64 = 1.0e-4;

fn far(a: &Pnt, b: &Pnt) -> bool {
    a.distance(b) > A_TOL3D
}

/// The intersection line of two surfaces that ends at `p`. `None` when there is none.
fn section_at(s1: &HSurface, s2: &HSurface, p: &Pnt) -> Result<Option<Section>> {
    let mut inter = IntSS::new();
    inter.perform(s1, s2, 1.0e-7, true, true, true)?;
    if !inter.is_done() {
        return Ok(None);
    }
    let (h1, h2) = (GeomAdaptorSurface::new(s1)?.into(), GeomAdaptorSurface::new(s2)?.into());
    for i in 1..=inter.nb_lines() {
        let c3d = inter.line(i)?;
        let pc1 = there(inter.line_on_s1(i)?, "GeomInt_IntSS::LineOnS1")?;
        let pc2 = there(inter.line_on_s2(i)?, "GeomInt_IntSS::LineOnS2")?;
        let tol = eval_tol_reached(&h1, pc1, &h2, pc2, c3d)?;
        let (p1, p2) = end_points(c3d)?;
        if !far(&p1, p) || !far(&p2, p) {
            return Ok(Some(Section { c3d: c3d.clone(), pc1: pc1.clone(), pc2: pc2.clone(), tol }));
        }
    }
    Ok(None)
}

/// Puts a curve into the data structure whose first or last end lies at `ends[0]`.
fn store_between(dstr: &DataStructure, c: &HCurve, tol: f64, at_first: bool, ends: [i32; 2]) -> Result<i32> {
    let [p1, p2] = if at_first { ends } else { [ends[1], ends[0]] };
    let icurv = dstr.add_curve(&mut DSCurve::new(Some(c.clone()), tol, false));
    add_ends(dstr, icurv, CurveEnd::point(p1, c.first_parameter()), CurveEnd::point(p2, c.last_parameter()))?;
    Ok(icurv)
}

/// Do two curves that follow each other run against each other: does neither start where the other one ends?
fn run_against(a: &(Pnt, Pnt), b: &(Pnt, Pnt)) -> bool {
    far(&a.0, &b.1) && far(&a.1, &b.0)
}

impl Builder {
    /// `ChFi3d_Builder::PerformMoreSurfdata`, ChFi3d_Builder_C1.cxx line 3771: determine intersections at end on several
    /// surfdata.
    ///
    /// The end face cuts the last surface of the fillet (`anInd`) and the one before it (`anIndPrev`), or it ends just
    /// where these two meet. The last one goes into the data structure here, and out of the stripe.
    pub fn perform_more_surfdata(&mut self, index: i32) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        let a_vtx = self.my_v_data_map.find_key(index)?;
        let Some(a_stripe) = self.my_v_data_map.find_from_index(index)?.first().cloned() else {
            return Ok(());
        };
        let mut a_sens = 0;
        let an_ind = index_of_surf_data(&a_vtx, &a_stripe, &mut a_sens)?;
        let is_first = a_sens == 1;
        let an_ind_prev = if is_first { an_ind + 1 } else { an_ind - 1 };
        let surf_data = |i: i32| -> Result<Rc<ChFiDSSurfData>> {
            Ok(surf_data_at(a_stripe.get().set_of_surf_data(), i)?.get())
        };
        let sd = surf_data(an_ind)?;
        let (a_cp1, a_cp2) = (sd.vertex(is_first, 1), sd.vertex(is_first, 2));

        let mut a_face = Face::default();
        self.find_face(&a_vtx, a_cp1, a_cp2, &mut a_face)?;
        let a_face_surf = there(brep_tool::surface_transformed(&a_face)?, "BRep_Tool::Surface")?;
        let [an_arc1, an_arc2] = self.two_edges_at(&a_vtx, &a_face)?;

        // determination of common points aCP1onArc, aCP2onArc and aCP2NotonArc
        // aCP1onArc    is the point on arc of index anInd
        // aCP2onArc    is the point on arc of index anIndPrev
        // aCP2NotonArc is the point of index anIndPrev which is not on arc.
        let prev = surf_data(an_ind_prev)?;
        let on_arcs = |cp: &ChFiDSCommonPoint| -> Result<bool> {
            Ok(cp.is_on_arc() && (cp.arc()?.is_same(&an_arc1) || cp.arc()?.is_same(&an_arc2)))
        };
        // The side of the surface before whose point is on an arc.
        let side2 = if on_arcs(prev.vertex(is_first, 1))? {
            1
        } else if on_arcs(prev.vertex(is_first, 2))? {
            2
        } else {
            return Ok(());
        };
        let a_cp2on_arc = prev.vertex(is_first, side2).clone();
        let a_cp2_noton_arc = prev.vertex(is_first, 3 - side2).clone();
        let side1 = if far(a_cp1.point(), a_cp2on_arc.point()) { 1 } else { 2 };
        let a_cp1on_arc = sd.vertex(is_first, side1).clone();
        if !a_cp1on_arc.is_on_arc() {
            return Ok(());
        }
        let (at1, at2) = (*a_cp1on_arc.point(), *a_cp2on_arc.point());

        // determination of neighbor surface
        // The C++ takes it from the first stripe of all, not from this one. When that one is shorter, it gets its last
        // surface, for `NCollection_Sequence::Value` does not look at the length.
        let first_stripe = there(self.my_list_stripe.first(), "ChFi3d_Builder: no stripe")?.get();
        let first_set = first_stripe.set_of_surf_data();
        let ind_surface = surf_data_at(first_set, an_ind.min(first_set.len() as i32))?.get().index(side1);
        let a_neighbor_face = topods::face(&hds.shape(ind_surface, true))?;

        // calculation of intersections
        let (mut a_cracc, mut a_p_curv1, mut a_parf, mut a_parl, mut a_tol_reached) = (None, None, 0.0, 0.0, 0.0);
        let sd_surf = surface_in_ds(dstr, sd.surf())?;
        compute_arete(
            sd.vertex(!is_first, 1), &end_on_surf(sd.interference_on_s1(), !is_first)?, sd.vertex(!is_first, 2),
            &end_on_surf(sd.interference_on_s2(), !is_first)?, &sd_surf, &mut a_cracc, &mut a_p_curv1, &mut a_parf,
            &mut a_parl, A_TOL3D, self.tol2d, &mut a_tol_reached, 0,
        )?;
        let a_cracc = there(a_cracc, "ChFi3d_ComputeArete")?;

        // calculation of the index of the line on anInd.
        // aPClineOnSurf is the pcurve on anInd.
        // aPClineOnFace is the pcurve on face.
        let line = sd.interference(side1);
        let ind_line = line.line_index();
        let a_cline = curve_in_ds(dstr, ind_line)?;

        // intersection between the SurfData number anInd and the Face aFace.
        let Some(section1) = section_at(&a_face_surf, &sd_surf, &at1)? else {
            return Ok(());
        };
        let ends1 = end_points(&section1.c3d)?;
        // An end that is none of the common points lies between both surfaces of the fillet.
        let elsewhere = |p: &Pnt| far(p, &at2) && far(p, &at1);
        let a_pext = [ends1.0, ends1.1].into_iter().find(elsewhere);

        let mut on_cracc = None;
        if let Some(a_pext) = &a_pext {
            let a_cad = GeomAdaptorCurve::new(&a_cracc)?;
            let an_ext = ExtPC::new(a_pext, &a_cad, A_TOL3D)?;
            if !an_ext.is_done() {
                return Ok(());
            }
            for i in 1..=an_ext.nb_ext()? {
                if an_ext.is_min(i)? && !far(a_pext, &an_ext.point(i)?.value()) {
                    on_cracc = Some((*a_pext, an_ext.point(i)?.parameter()));
                }
            }
        }

        let an_or_sd1 = sd.orientation();
        let an_or_sd2 = prev.orientation();
        let prev_surf = surface_in_ds(dstr, prev.surf())?;
        let (first, last) = (a_cracc.first_parameter(), a_cracc.last_parameter());
        let a_tr_cracc;
        // The second section, with the point where both meet. It is there if isDoSecondSection is true
        let mut section2 = None;
        if let Some((a_pext, a_par)) = on_cracc {
            let a_par1 = if !far(&a_cracc.d0(first)?, a_cp2_noton_arc.point()) { first } else { last };
            a_tr_cracc =
                if a_par1 < a_par { trimmed(&a_cracc, a_par1, a_par)? } else { trimmed(&a_cracc, a_par, a_par1)? };
            let Some(section) = section_at(&a_face_surf, &prev_surf, &at2)? else {
                return Ok(());
            };
            section2 = Some((section, a_pext));
        } else {
            a_tr_cracc = trimmed(&a_cracc, first, last)?;
        }

        // Storage of the data structure

        // calculation of the orientation of line of surfdata number
        // anIndPrev which contains aCP2onArc
        let a_p_cracc_s = geom_proj_lib::curve2d(&a_tr_cracc, &prev_surf)?;
        let ind_shape = prev.index(side2);
        if ind_shape <= 0 {
            return Ok(());
        }
        let mut an_or_surf = dstr.shape(ind_shape, true).orientation();
        an_or_surf = an_or_surf.compose(prev.orientation());
        an_or_surf = prev.interference(side2).transition().reverse().compose(an_or_surf);

        // Filling the data structure
        let ind_cp1on_arc = dstr.add_point(&DSPoint::new(at1, a_cp1on_arc.tolerance()));
        let ind_surf1 = sd.surf();
        let arc1 = a_cp1on_arc.arc()?;
        let ind_arc1 = dstr.add_shape(arc1);
        let ind_sol = a_stripe.get().solid_index();
        let an_interfp1 = fil_point_in_ds(
            a_cp1on_arc.transition_on_arc()?, ind_arc1, ind_cp1on_arc, a_cp1on_arc.parameter_on_arc()?, false,
        )?;
        dstr.change_shape_interferences_of(arc1, |l| l.push(an_interfp1));
        let ssi = SolidSurfaceInterference::new(
            Transition::from_orientation(an_or_sd1), Kind::Solid, ind_sol, Kind::Surface, ind_surf1,
        );
        add_to_shape(dstr, ind_sol, ssi)?;

        // deletion of Surface Data.
        remove_surf_data(&a_stripe, an_ind, an_ind)?;
        let kept_surf = prev.surf();

        // definition of indices of common points in Data Structure
        let ind_cp2on_arc = index_point_in_ds(&a_cp2on_arc, dstr)?;
        a_stripe.change(|s| s.set_index_point(ind_cp2on_arc, is_first, side2));
        let ind_cp2_noton_arc = index_point_in_ds(&a_cp2_noton_arc, dstr)?;
        a_stripe.change(|s| s.set_index_point(ind_cp2_noton_arc, is_first, 3 - side2));

        let ind_face = dstr.add_shape(&a_face);
        // The ends of the line of the fillet on its face, in space.
        let line_ends = {
            let fi = prev.interference(side2);
            let pc = there(fi.p_curve_on_face(), "ChFiDS_FaceInterference::PCurveOnFace")?;
            let face_surf = brep_tool::surface_transformed(&face_in_ds(dstr, ind_shape)?)?;
            let face_surf = there(face_surf, "BRep_Tool::Surface")?;
            let at = |u: f64| -> Result<Pnt> {
                let uv = pc.d0(u)?;
                Ok(face_surf.d0(uv.x(), uv.y())?)
            };
            (at(fi.first_parameter())?, at(fi.last_parameter())?)
        };
        // How a curve lies in a face that is oriented `or`, beside a surface of the fillet that is oriented `sd`.
        let in_face = |or: Orientation, sd: Orientation, on_surf: Orientation| {
            if or == sd { on_surf.reverse() } else { on_surf }
        };

        let mut ind_point = ind_cp2on_arc;
        if let Some((s2, a_pext)) = &section2 {
            // storage of aCint2
            ind_point = dstr.add_point(&DSPoint::new(*a_pext, s2.tol));
            let ends2 = end_points(&s2.c3d)?;
            let at_first = !far(&ends2.0, a_pext);
            let ind_curve = store_between(dstr, &s2.c3d, s2.tol, at_first, [ind_point, ind_cp2on_arc])?;
            // define the orientation of aCint2
            if run_against(&ends2, &line_ends) {
                an_or_surf = an_or_surf.reverse();
            }
            // interference of aCint2 on the SurfData number anIndPrev
            add_to_surface(dstr, kept_surf, fil_curve_in_ds(ind_curve, kept_surf, Some(&s2.pc2), an_or_surf)?);
            // interference of aCint2 on aFace
            let an_or_face = in_face(a_face.orientation(), an_or_sd2, an_or_surf);
            add_to_shape(dstr, ind_face, fil_curve_in_ds(ind_curve, ind_face, Some(&s2.pc1), an_or_face)?)?;
        }

        // Define the orientation of aTrCracc
        let ends_cracc = end_points(&a_tr_cracc)?;
        let before = match &section2 {
            Some((s2, _)) => end_points(&s2.c3d)?,
            None => line_ends,
        };
        if run_against(&ends_cracc, &before) {
            an_or_surf = an_or_surf.reverse();
        }

        // storage of aTrCracc
        let at_first = !far(&ends_cracc.0, a_cp2_noton_arc.point());
        let ind_curve =
            store_between(dstr, &a_tr_cracc, a_tol_reached, at_first, [ind_cp2_noton_arc, ind_point])?;
        // interference of aTrCracc on the SurfData number anIndPrev
        add_to_surface(dstr, kept_surf, fil_curve_in_ds(ind_curve, kept_surf, a_p_cracc_s.as_ref(), an_or_surf)?);
        a_stripe.change(|s| s.in_ds(is_first, 1));
        // interference of aTrCracc on the SurfData number anInd
        if an_or_sd1 == an_or_sd2 {
            an_or_surf = an_or_surf.reverse();
        }
        add_to_surface(dstr, ind_surf1, fil_curve_in_ds(ind_curve, ind_surf1, a_p_curv1.as_ref(), an_or_surf)?);

        // storage of aCint1
        let at_first = !far(&ends1.0, &at1);
        //  definition of the orientation of aCint1
        if run_against(&ends1, &ends_cracc) {
            an_or_surf = an_or_surf.reverse();
        }
        let ind_curve = store_between(dstr, &section1.c3d, section1.tol, at_first, [ind_cp1on_arc, ind_point])?;
        // interference of aCint1 on the SurfData number anInd
        add_to_surface(dstr, ind_surf1, fil_curve_in_ds(ind_curve, ind_surf1, Some(&section1.pc2), an_or_surf)?);
        // interference of aCint1 on aFace
        let an_or_face = in_face(a_face.orientation(), an_or_sd1, an_or_surf);
        add_to_shape(dstr, ind_face, fil_curve_in_ds(ind_curve, ind_face, Some(&section1.pc1), an_or_face)?)?;

        // storage of aCline passing through aCP1onArc and aCP2NotonArc
        let a_tr_cline = trimmed(&a_cline, a_cline.first_parameter(), a_cline.last_parameter())?;
        let ends_cline = end_points(&a_tr_cline)?;
        let at_first = ends_cline.0.distance(&at1) < A_TOL3D;
        let a_tolerance = dstr.curve(ind_line).tolerance();
        let ind_curve = store_between(dstr, &a_tr_cline, a_tolerance, at_first, [ind_cp1on_arc, ind_cp2_noton_arc])?;
        //  definition of the orientation of aTrCline
        if run_against(&ends_cline, &ends1) {
            an_or_surf = an_or_surf.reverse();
        }
        // interference of aTrCline on the SurfData number anInd
        add_to_surface(dstr, ind_surf1, fil_curve_in_ds(ind_curve, ind_surf1, line.p_curve_on_surf(), an_or_surf)?);
        // interference de ctlin par rapport a Fvoisin
        let ind_shape = dstr.add_shape(&a_neighbor_face);
        let an_or_face = in_face(a_neighbor_face.orientation(), an_or_sd1, an_or_surf);
        add_to_shape(dstr, ind_shape, fil_curve_in_ds(ind_curve, ind_shape, line.p_curve_on_face(), an_or_face)?)
    }

    /// `ChFi3d_Builder::IntersectMoreCorner`, ChFi3d_Builder_C1.cxx line 4708: Case of fillets on top with 4 edges, one
    /// of them is on the same geometry as the edge of the fillet.
    pub fn intersect_more_corner(&mut self, index: i32) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        // The fillet is returned, the top,
        let vtx = self.my_v_data_map.find_key(index)?;
        let end = End::new(self, dstr, vtx, self.stripe_at(index)?)?;
        let isfirst = end.isfirst;
        let vtx = &end.vtx;

        // The cases of cap are processed separately from intersection.
        // ----------------------------------------------------------
        let (cv1, cv2) = (end.cv(1), end.cv(2));
        let ad = match (cv1.is_on_arc(), cv2.is_on_arc()) {
            (false, false) => return Err(Error::NotDone("Corner intersmore : no point on arc")),
            (true, true) if has_vertex(cv2.arc()?, vtx) => 2,
            (false, true) => 2,
            (true, _) => 1,
        };
        let mut fv = Face::default();
        let mut sides = end.sides(ad, &mut fv)?;
        // does the face at end contain the Vertex ?
        if !has_vertex(&fv, vtx) {
            sides = end.sides(sides.op(), &mut fv)?;
        }
        if fv.is_null() {
            return Err(Error::NotDone("OneCorner : face at end is not found"));
        }
        fv.set_orientation(Orientation::Forward);
        sides.fad.set_orientation(Orientation::Forward);

        // In the same way the edge to be extended is returned.
        let (arcprol, o_arcprolv) = end
            .edge_to_extend(&sides.arcpiv, &fv)?
            .ok_or(Error::NotDone("IntersectMoreCorner: edge to be extended is not found"))?;

        // Fopbis is the face containing the trace of fillet CP.Arc() which of does not contain Vtx.
        // Normally Fobis is either the same as Fop (cylinder), or Fobis is G1 with Fop.
        // Fop calls the 4th face non-used for the vertex
        let mut fopbis = Face::default();
        cherche_face(self.my_vf_map.find_from_key(vtx)?, &arcprol, &sides.fad, &fv, &fv, &mut fopbis)?;
        sides.fop.set_orientation(Orientation::Forward);
        let o_arcprolop = edge_in_face(&arcprol, &fopbis)?.map_or(Orientation::Forward, |e| e.orientation());
        // `prol`, whether the face is made longer already, is never written in the C++. The compiled OCCT finds 0 there.
        let mut bs = end.extended_face(&fv)?;
        let hbs = bs.to_surface();
        let hgs: SurfaceAdaptor = GeomAdaptorSurface::new(&end.surface()?)?.into();
        let (ad, op) = (sides.ad, sides.op());

        // it is necessary to modify the CommonPoint
        // in the space and its parameter in FaceInterference.
        // the parameter of the vertex is initialized with the value
        // of its opposing vertex (point on arc).
        let mut wop = end.fd.get().interference(ad).parameter(isfirst);
        let c3df = curve_in_ds(dstr, end.fd.get().interference(op).line_index())?;
        let mut p2dbout = Pnt2d::default();
        let inters = end.change_side(op, |fi, cp| {
            inters_update_on_same(
                &hgs, &hbs, &c3df, &sides.fop, &fv, &arcprol, vtx, isfirst, 10.0 * self.tolapp3d, fi, cp, &mut p2dbout,
                &mut wop,
            )
        })?;
        end.end_on_edge(ad, &end.edge_on_face(ad, &fv)?, &hbs, &hgs)?;
        if !inters {
            // The C++ throws Standard_NotImplemented: the cap is not written there either.
            return Err(Error::NotDone("OneCorner : cap not written"));
        }
        let curve = end.meet_end_face(&fv, &mut bs, Some((op, p2dbout)))?;
        let [udeb, ufin] = curve.range();

        let ishape = dstr.add_shape(&fv);
        let et = end.orientation_in_end_face(ad, &fv)?;
        end.store_points()?;
        if let Some(cut) = &curve.cut {
            end.store_cut_curve(&curve, cut, &fv, ishape, et, &mut [None, None])?;
        } else {
            let icurve = dstr.add_curve(&mut DSCurve::new(Some(curve.cc.clone()), curve.tolreached, false));
            add_to_shape(dstr, ishape, fil_curve_in_ds(icurve, ishape, Some(&curve.pc), et)?)?;
            end.store_end_curve(&curve, icurve);
        }
        // To evaluate the cloud of new points.
        let (mut box1, mut box2) = (BndBox::default(), BndBox::default());
        enlarge_box_by_pcurve(&bs.to_surface(), &curve.pc, udeb, ufin, &mut box1, &mut box2)?;

        // The small end of curve missing for the extension
        // of the face at end and the limitation of the opposing face is added.

        // Above all the points cut the points with the edge of the spine.
        let (i_vtx, _) = end.limit_spine_edge()?;

        // the suite of Arcprol in the other face
        let arcspine = end.arcspine()?;
        let used = [&arcprol, &arcspine, &sides.arcpiv];
        let arcprolbis = self.my_ve_map.find_from_key(vtx)?.iter().find(|e| !used.iter().any(|u| u.is_same(e)));
        let arcprolbis = topods::edge(arcprolbis.ok_or(Error::Construction(
            "IntersectMoreCorner: continuation edge (Arcprolbis) is not found",
        ))?)?;

        // Now the missing curves are constructed.
        let o_arcprolbis = if sides.fop.is_same(&fopbis) {
            o_arcprolop
        } else {
            edge_in_face(&arcprolbis, &sides.fop)?.map_or(Orientation::Forward, |e| e.orientation())
        };
        let at_corner = |e: &Edge, f: &Face| -> Result<Pnt2d> {
            Ok(pcurve(e, f)?.value(brep_tool::parameter(vtx, e)?)?)
        };
        let pop = [at_corner(&arcprolbis, &sides.fop)?, end.line_end_on_face(op)?];
        let pv = [at_corner(&arcprol, &fv)?, p2dbout];
        let mut bop = BRepAdaptorSurface::new(&sides.fop, true)?;
        let mut tolreached = curve.tolreached;
        let zob = end.missing_piece(&mut bop, &mut bs, pop, pv, &mut tolreached)?;

        // it is not determined if the curve has an intersection with the sewing edge
        let iop = dstr.add_shape(&sides.fop);
        let on_v = orientation_in_edge(vtx, &arcprol).compose(o_arcprolv).reverse();
        add_to_shape(dstr, ishape, fil_curve_in_ds(zob.index, ishape, zob.on_v.as_ref(), on_v)?)?;
        let on_op = orientation_in_edge(vtx, &arcprolbis).compose(o_arcprolbis).reverse();
        add_to_shape(dstr, iop, fil_curve_in_ds(zob.index, iop, zob.on_op.as_ref(), on_op)?)?;
        add_ends(
            dstr,
            zob.index,
            CurveEnd { index: i_vtx, par: zob.range[0], is_vertex: true },
            CurveEnd::point(end.stripe.get().index_point(isfirst, op), zob.range[1]),
        )?;
        end.set_tolerances(&mut box1, &mut box2)
    }
}
