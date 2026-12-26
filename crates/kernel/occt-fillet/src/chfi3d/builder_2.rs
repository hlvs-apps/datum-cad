// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_2.cxx`: `PerformSetOfSurf` and what it calls: the walk along the guideline.
//!
//! What `PerformSetOfSurfOnElSpine` holds twice, for the two sides of the fillet, is a [`Support`]. `StartSol` and
//! `CallPerformSurf` take that instead of its parts. They make the domains of the faces (`It1`, `It2`) themselves: the C++
//! hands on empty ones that it fills before each use.

use std::f64::consts::PI;
use std::rc::Rc;
use std::sync::Arc;

use occt_blend::chfids::{
    AnySpine, ChFiDSCommonPoint, ChFiDSElSpine, ChFiDSMap, ChFiDSSurfData, ChamfMode, ErrorStatus, HElSpine, HSpine,
    HStripe, HSurfData, State as ChFiDSState,
};
use occt_blend::chfikpart;
use occt_blend::linear::{std_max, std_min};
use occt_bnd::BndBox;
use occt_brepadaptor::wire_explorer::WireExplorer;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, SurfaceAdaptor};
use occt_brepbuilder::tools::is_really_closed;
use occt_brepbuilder::MakeFace;
use occt_extrema::curve_tool::CurveTool;
use occt_extrema::ExtPC;
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_extrema2::locate_ext_pc::LocateExtPC;
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, Plane, Shape as GeomAbsShape, Surface};
use occt_gp::elclib;
use occt_gp::{precision, Ax3, Dir, Pnt, Pnt2d, Trsf, Vec3};
use occt_math::Vector;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{top_exp, topods, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, State, Vertex};
use occt_topopebrep::ds::{Curve, DataStructure, HDataStructure};
use occt_topopebrep::Handle;

use super::builder::{bind, degenerated_end, end_on_surf, is_degenerated, spine_of, surf_data_of_vertex, surface_in_ds};
use super::builder_0::{
    bound_surf, compute_arete, compute_curves, compute_pcurv_geom, conexfaces, enlarge_box_by_edge,
    enlarge_box_by_surf_data, in_period, index_point_in_ds, int_traces, inter_plane_edge, kparticular, mkbound_curve,
    mkbound_geom, mkbound_vec, mkbound_vec2d, perform_el_spine, reparam_pcurv, set_point_tolerance, solid_index, NearEdges,
};
use super::builder_1::surface_normal;
use super::ch_fi3d::{concave_side, is_tangent_faces, next_side};
use super::unchecked::normalize;
use super::Builder;
use crate::brep_blend::{Domain, DomainArc, HArc, HDomain};
use crate::error::{Error, Result};
use crate::geom_fill::{ConstrainedFilling, HBoundary};

/// `getCurveOnSurface`, ChFi3d_Builder_2.cxx line 79: the pcurve without its range. `None` also when the projection onto a
/// plane fails.
pub(crate) fn get_curve_on_surface(the_edge: &Edge, the_face: &Face) -> Option<HCurve2d> {
    if the_edge.is_null() || the_face.is_null() {
        return None;
    }
    occt_projapprox::brep_tool::curve_on_surface(the_edge, the_face).ok().and_then(|c| c.0)
}

/// A null handle that the C++ reads.
const fn null(what: &'static str) -> Error {
    Error::NoSuchObject(what)
}

/// The value of the pcurve of an edge on a face.
fn value_on_face(edge: &Edge, face: &Face, w: f64) -> Result<Pnt2d> {
    Ok(get_curve_on_surface(edge, face).ok_or(null("BRep_Tool::CurveOnSurface"))?.value(w)?)
}

/// The edge as it is used in a face, `None` when it is not one of its edges.
pub(crate) fn edge_in_face(edge: &Shape, face: &Face) -> Result<Option<Edge>> {
    let mut ex = Explorer::find(face, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        if ex.current().is_same(edge) {
            return Ok(Some(topods::edge(ex.current())?));
        }
        ex.next();
    }
    Ok(None)
}

/// Is the vertex one of the edge?
pub(crate) fn has_vertex(edge: &Shape, vertex: &Vertex) -> bool {
    let mut ex = Explorer::find(edge, ShapeEnum::Vertex);
    while ex.more() {
        occt_parallel::tick();
        if ex.current().is_same(vertex) {
            return true;
        }
        ex.next();
    }
    false
}

/// `ChFi3d_CoupeParPlan`, ChFi3d_Builder_2.cxx line 104: the section of a fillet by a plane, when there is one that holds
/// the line between the two points and the tangents of the two edges there.
///
/// It is considered that P1 and P2 are points associated to `compoint1` and `compoint2`, while E1 and E2 are edges
/// containing P1 and P2. The fillet `h_conge` is cut by the plane to find the 3D curve and the pcurve; `plane` tells
/// whether that has worked.
pub(crate) fn coupe_par_plan(
    compoint1: &ChFiDSCommonPoint,
    compoint2: &ChFiDSCommonPoint,
    h_conge: &GeomAdaptorSurface,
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
    *plane = false;
    if !compoint1.is_on_arc() || !compoint2.is_on_arc() {
        return Ok(());
    }
    let at1 = BRepAdaptorCurve::new(compoint1.arc()?)?.d1(compoint1.parameter_on_arc()?)?;
    let at2 = BRepAdaptorCurve::new(compoint2.arc()?)?.d1(compoint2.parameter_on_arc()?)?;
    let v12 = Vec3::from_points(&at1.p, &at2.p);
    // Where there is no direction, the numbers of the C++ are none, and there is no plane.
    let (Ok(tgt1), Ok(tgt2), Ok(d12)) = (Dir::from_vec(at1.d1), Dir::from_vec(at2.d1), Dir::from_vec(v12)) else {
        return Ok(());
    };
    let Ok(nor) = tgt1.crossed(&d12) else {
        return Ok(());
    };
    if nor.dot(&tgt2).abs() < 0.01 {
        let plan = Arc::new(Surface::Plane(Plane::from_pnt_dir(at1.p, nor)));
        let h_plan = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&plan)?);
        let mut an_ext_ps = ExtPS::with_bounds(
            &at1.p,
            &h_plan,
            h_plan.first_u_parameter(),
            h_plan.last_u_parameter(),
            h_plan.first_v_parameter(),
            h_plan.last_v_parameter(),
            1.0e-3,
            1.0e-3,
            ExtFlag::Min,
            ExtAlgo::Grad,
        )?;
        let (u1, v1) = an_ext_ps.point(1)?.parameter();
        let pdeb = [uv1.x(), uv1.y(), u1, v1];
        an_ext_ps.perform(&at2.p)?;
        let (u1, v1) = an_ext_ps.point(1)?.parameter();
        let pfin = [uv2.x(), uv2.y(), u1, v1];
        let h_conge = SurfaceAdaptor::Geom(h_conge.clone());
        if compute_curves(&h_conge, &h_plan, &pdeb, &pfin, c3d, pcurve, &mut None, tol3d, tol2d, tolreached, true)? {
            let c = c3d.as_ref().ok_or(null("ChFi3d_ComputeCurves: C3d"))?;
            *pardeb = c.first_parameter();
            *parfin = c.last_parameter();
            *plane = true;
        }
    }
    Ok(())
}

/// `isTangentToArc`, ChFi3d_Builder_2.cxx line 197: does the line touch the arc without crossing it?
pub(crate) fn is_tangent_to_arc(a_common_point: &ChFiDSCommonPoint, an_angular_tolerance: f64) -> Result<bool> {
    if !a_common_point.has_vector() {
        return Ok(false);
    }
    let an_arc_curve = brep_tool::curve_transformed(a_common_point.arc()?)?.0.ok_or(null("BRep_Tool::Curve"))?;
    let an_arc_tangent = an_arc_curve.d1(a_common_point.parameter_on_arc()?)?.d1;
    Ok(is_parallel(a_common_point.vector()?, &an_arc_tangent, an_angular_tolerance))
}

/// `gp_Vec::IsParallel` without a test for a null vector, which is parallel to none.
fn is_parallel(v: &Vec3, other: &Vec3, tol: f64) -> bool {
    v.is_parallel(other, tol).unwrap_or(false)
}

/// `BonVoisin`, ChFi3d_Builder_2.cxx line 218: goes from the face `f` over its edge that the plane cuts nearest to the
/// point (`x_dep`, `y_dep`) to the face behind it, when that is tangent there. `hs` and the point then lie on that face.
pub(crate) fn bon_voisin(
    point: &Pnt,
    hs: &mut BRepAdaptorSurface,
    f: &Face,
    plane: &SurfaceAdaptor,
    cured: &Edge,
    x_dep: &mut f64,
    y_dep: &mut f64,
    ef_map: &ChFiDSMap,
    tol3d: f64,
) -> Result<bool> {
    let papp = hs.d0(*x_dep, *y_dep)?;
    let mut winter = 0.0;
    let mut dist = f64::MAX;
    let mut pc: Option<HCurve2d> = None;
    let mut found = false;
    let no_pcurve = null("BonVoisin: no pcurve");

    let mut ex = Explorer::find(f, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        let ecur = topods::edge(ex.current())?;
        ex.next();
        if ecur.is_same(cured) {
            continue;
        }
        let hc = BRepAdaptorCurve::new(&ecur)?;
        let tolc = hc.resolution(tol3d)?;
        if !inter_plane_edge(plane, &hc.clone().into(), &mut winter, true, tolc)? {
            continue;
        }
        let ndist = hc.d0(winter)?.square_distance(&papp);
        if !(ndist < dist) {
            continue;
        }
        let isclosed = brep_tool::is_closed_on_face(&ecur, f);
        let isreallyclosed = is_really_closed(&ecur, f);
        for ff in ef_map.find_from_key(&ecur)? {
            let ff = topods::face(ff)?;
            let issame = ff.is_same(f);
            let istg = is_tangent_faces(&ecur, &ff, f, GeomAbsShape::G1)?;
            if (issame && !isreallyclosed) || !istg {
                continue;
            }
            found = true;
            let mut newe = ecur.oriented(Orientation::Forward);
            dist = ndist;
            hs.initialize(&ff, true)?;
            let fff = ff.oriented(Orientation::Forward);
            if isclosed && !isreallyclosed {
                if let Some(e) = edge_in_face(&newe, &fff)? {
                    newe = e;
                    pc = get_curve_on_surface(&newe, &fff);
                }
            } else {
                pc = get_curve_on_surface(&newe, &ff);
            }
            (*x_dep, *y_dep) = pc.as_ref().ok_or(no_pcurve.clone())?.value(winter)?.coord();
            if issame {
                let s = hs.d1(*x_dep, *y_dep)?;
                let nors = s.d1u.crossed(&s.d1v);
                let c = hc.d1(winter)?;
                let vref = Vec3::from_points(point, &c.p);
                if vref.dot(&nors.crossed(&c.d1)) < 0.0 {
                    newe.set_orientation(Orientation::Reversed);
                }
                pc = get_curve_on_surface(&newe, &fff);
                (*x_dep, *y_dep) = pc.as_ref().ok_or(no_pcurve.clone())?.value(winter)?.coord();
            }
            break;
        }
    }
    Ok(found)
}

/// `Projection`, ChFi3d_Builder_2.cxx line 325: the parameter of the nearest point of the curve, first near `w`, then on
/// the range of `p_ext`.
pub(crate) fn projection<C: CurveTool>(
    p_ext: &mut ExtPC<'_, C>,
    p: &Pnt,
    c: &C,
    w: &mut f64,
    tol: f64,
) -> Result<bool> {
    let mut dist2 = c.value(*w)?.square_distance(p);

    // It is checked if it is not already a solution
    if dist2 < tol * tol {
        return Ok(true);
    }

    let mut ok = false;

    // On essai une resolution initialise
    let ext = LocateExtPC::new(p, c, *w, tol / 10.0)?;
    if ext.is_done() {
        let u = ext.point()?.parameter();
        let daux2 = c.value(u)?.square_distance(p);
        if daux2 < dist2 {
            *w = u;
            dist2 = daux2;
            ok = true;
            if dist2 < tol * tol {
                return Ok(true);
            }
        }
    }

    // Global resolution
    p_ext.perform(p)?;
    if p_ext.is_done() {
        for ii in 1..=p_ext.nb_ext()? {
            if p_ext.square_distance(ii)? < dist2 {
                dist2 = p_ext.square_distance(ii)?;
                *w = p_ext.point(ii)?.parameter();
                ok = true;
            }
        }
    }
    Ok(ok)
}

/// `TgtKP`, ChFi3d_Builder_2.cxx line 378: the point and tangent of the contour at one end of a surface that is known in
/// advance.
pub(crate) fn tgt_kp(cd: &ChFiDSSurfData, spine: &HSpine, iedge: i32, isfirst: bool) -> Result<(Pnt, Vec3)> {
    let wtg = cd.interference_on_s1().parameter(isfirst);
    let sp = spine.get();
    let bc = sp.current_elementary_spine(iedge)?;
    let mut at;
    if sp.edges(iedge)?.orientation() == Orientation::Forward {
        at = bc.d1(wtg + bc.first_parameter())?;
    } else {
        at = bc.d1(-wtg + bc.last_parameter())?;
        at.d1.reverse();
    }
    normalize(&mut at.d1);
    Ok((at.p, at.d1))
}

/// `IsInput`, ChFi3d_Builder_2.cxx line 404: does the vector point from the vertex into the face?
pub(crate) fn is_input(vec: &Vec3, ve: &Vertex, fa: &Face) -> Result<bool> {
    let mut trouve = 0;
    let mut vec3d = [Vec3::default(); 2];
    let mut point = Pnt::default();

    // Find edges and compute 3D vectors
    let mut face_exp = Explorer::find(fa, ShapeEnum::Wire);
    while face_exp.more() && trouve < 2 {
        occt_parallel::tick();
        trouve = 0;
        let mut wire_exp = WireExplorer::new(&topods::wire(face_exp.current())?)?;
        while wire_exp.more() && trouve < 2 {
            occt_parallel::tick();
            let e = wire_exp.current();
            let (vf, vl) = top_exp::vertices(e, false);
            let at_first = vf.is_same(ve);
            if at_first || vl.is_same(ve) {
                let at = BRepAdaptorCurve::new(e)?.d1(brep_tool::parameter(ve, e)?)?;
                point = at.p;
                vec3d[trouve] = if at_first { at.d1 } else { at.d1.reversed() };
                trouve += 1;
            }
            wire_exp.next()?;
        }
        face_exp.next();
    }
    if trouve < 2 {
        return Ok(false);
    }
    // Calculate the normal and the angles in the associated vector plane
    let normal = vec3d[0].crossed(&vec3d[1]);
    if normal.square_magnitude() < precision::confusion() {
        // Colinear case
        return Ok(is_parallel(vec, &vec3d[0], precision::confusion()));
    }

    let angle_to_first = |v: &Vec3| v.angle_with_ref(&vec3d[0], &normal).unwrap_or(f64::NAN);
    let mut amax = angle_to_first(&vec3d[1]);
    let mut amin = 0.0;
    if amax < 0.0 {
        amin = amax;
        amax = 0.0;
    }

    // Projection of the vector
    let axe = Ax3::new(point, Dir::from_vec(normal)?, Dir::from_vec(vec3d[0])?)?;
    let mut transf = Trsf::default();
    transf.set_transformation_to(&axe);
    let mut coord = vec.xyz();
    transf.transforms(&mut coord);
    coord.set_z(0.0);
    transf.invert()?;
    transf.transforms(&mut coord);

    // and finally...
    let angle = angle_to_first(&Vec3(coord));
    Ok(angle >= amin && angle <= amax)
}

/// `IsG1`, ChFi3d_Builder_2.cxx line 480: is there a face `f_voi` that goes on from `f_ref` over the edge without a kink?
pub(crate) fn is_g1(the_map: &ChFiDSMap, e: &Edge, f_ref: &Face, f_voi: &mut Face) -> Result<bool> {
    // Find a neighbor of E different from FRef (general case).
    for it in the_map.find_from_key(e)? {
        if !it.is_same(f_ref) {
            *f_voi = topods::face(it)?;
            if is_tangent_faces(e, f_ref, f_voi, GeomAbsShape::G1)? {
                return Ok(true);
            }
        }
    }
    // If is was not found it is checked if E is a cutting edge,
    // in which case FVoi = FRef is returned (less frequent case).
    let mut orient = None;
    let mut ex = Explorer::find(f_ref, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        let ed = ex.current();
        if ed.is_same(e) {
            match orient {
                None => orient = Some(ed.orientation()),
                Some(or) if ed.orientation() == or.reverse() => {
                    *f_voi = f_ref.clone();
                    return is_tangent_faces(e, f_ref, f_ref, GeomAbsShape::G1);
                }
                Some(_) => {}
            }
        }
        ex.next();
    }
    Ok(false)
}

/// `SearchFaceOnV`, ChFi3d_Builder_2.cxx line 537: finds the output face(s) of the path by a vertex. The following
/// criteria should be followed:
///  -1 : The face shares regular edges with FRef (too hard condition that should be reconsidered)
///  -2 : The vector starting in CommonPoint "belongs" to the face
pub(crate) fn search_face_on_v(
    pc: &ChFiDSCommonPoint,
    f_ref: &Face,
    ve_map: &ChFiDSMap,
    ef_map: &ChFiDSMap,
    f1: &mut Face,
    f2: &mut Face,
) -> Result<i32> {
    // it is checked that it leaves the current face.
    // If it does not leave, it is finished
    if is_input(pc.vector()?, pc.vertex()?, f_ref)? && is_input(&pc.vector()?.reversed(), pc.vertex()?, f_ref)? {
        *f1 = f_ref.clone();
        return Ok(1);
    }
    let mut num = 0;
    let mut f_voi = Face::default();
    for it in ve_map.find_from_key(pc.vertex()?)? {
        if num >= 2 {
            break;
        }
        let e = topods::edge(it)?;
        if ef_map.find_from_key(&e)?.iter().any(|f| f.is_same(f_ref))
            && is_g1(ef_map, &e, f_ref, &mut f_voi)?
            && is_input(pc.vector()?, pc.vertex()?, &f_voi)?
        {
            if num == 0 {
                *f1 = f_voi.clone();
            } else {
                *f2 = f_voi.clone();
            }
            num += 1;
        }
    }
    Ok(num)
}

/// `ChangeTransition`, ChFi3d_Builder_2.cxx line 603: changes the transition of the second common Point, when the surface
/// does not cross the arc. As it is supposed that the support Faces are the same, it is enough to examine the cas of
/// cutting edges.
pub(crate) fn change_transition(
    precedant: &ChFiDSCommonPoint,
    courant: &mut ChFiDSCommonPoint,
    face_index: i32,
    ds: &Rc<HDataStructure>,
) -> Result<()> {
    let mut tochange = true;
    let f = topods::face(&ds.shape(face_index, true))?;
    let arc = precedant.arc()?;
    // A pcurve that the edge does not hold itself is made for each call, in the C++ as another object each time.
    let p_curve = |e: &Edge| {
        let (pc, _, _, stored) = if f.is_null() { (None, 0.0, 0.0, false) } else { brep_tool::curve_on_surface(e, &f) };
        (pc, stored)
    };
    let same = match (p_curve(arc), p_curve(&arc.reversed())) {
        ((Some(a), true), (Some(b), true)) => Arc::ptr_eq(&a, &b),
        ((None, _), (None, _)) => true,
        _ => false,
    };
    if !same {
        // This is a cutting edge, it is necessary to make a small Geometric test
        let tgarc = BRepAdaptorCurve::new(arc)?.d1(precedant.parameter_on_arc()?)?.d1;
        tochange = is_parallel(&tgarc, precedant.vector()?, precision::confusion());
    }

    if tochange {
        let tra = precedant.transition_on_arc()?.reverse();
        courant.set_arc(precision::confusion(), arc.clone(), precedant.parameter_on_arc()?, tra);
    }
    Ok(())
}

/// One side of the fillet on its way along the guideline: what `PerformSetOfSurfOnElSpine` holds with a 1 and with a 2 in
/// the name.
#[derive(Clone, Default)]
pub(crate) struct Support {
    /// `HS`: the face that the fillet touches.
    pub(crate) hs: BRepAdaptorSurface,
    /// `pp`: where the next surface starts on it.
    pub(crate) pp: Pnt2d,
    /// `HC`: the edge that the fillet goes along when it cannot touch the face any more, as an edge of `hs`.
    pub(crate) hc: Option<HArc>,
    /// `w`: where it starts on `hc`.
    pub(crate) w: f64,
    /// `HSref` and `HCref`: the face before that edge, and the edge there. They stay from one step to the next.
    pub(crate) hs_ref: BRepAdaptorSurface,
    pub(crate) hc_ref: Option<HArc>,
    /// `RecP`, `RecS`, `RecRst`: the start is exactly on a vertex, on the border of the face, on the edge.
    pub(crate) rec_p: bool,
    pub(crate) rec_s: bool,
    pub(crate) rec_rst: bool,
    /// `obstacleon`: the fillet goes along `hc`.
    pub(crate) obstacle: bool,
    /// `HS3` or `HS4` and its point: a second face to try.
    pub(crate) hs_bis: Option<BRepAdaptorSurface>,
    pub(crate) pp_bis: Pnt2d,
    /// `decroch`: the fillet left the edge for the face before it.
    pub(crate) decroch: bool,
}

impl Support {
    /// The start on the face `f` at the point of its edge, as far as the edge has a pcurve there.
    fn start_on(&mut self, edge: &Edge, f: &Face, cp: &ChFiDSCommonPoint) -> Result<bool> {
        let Some(pc) = get_curve_on_surface(edge, f) else {
            return Ok(false);
        };
        self.hs.initialize(f, true)?;
        self.w = cp.parameter_on_arc()?;
        self.pp = pc.value(self.w)?;
        Ok(true)
    }

    /// The edge as a curve on `hs`, and as a curve on the face before it.
    fn obstacle_arcs(&self) -> Result<(HArc, HArc)> {
        match (&self.hc, &self.hc_ref) {
            (Some(hc), Some(hc_ref)) => Ok((hc.clone(), hc_ref.clone())),
            _ => Err(null("PerformSetOfSurfOnElSpine: no obstacle")),
        }
    }
}

/// `ChFi3d_BuildPlane`, ChFi3d_Builder_2.cxx line 1118: puts the tangent plane at the end of a surface in the place of its
/// face, so that the path can go on.
pub(crate) fn build_plane(
    dstr: &DataStructure,
    hs: &mut BRepAdaptorSurface,
    pons: &mut Pnt2d,
    sd: &HSurfData,
    isfirst: bool,
    ons: i32,
) -> Result<()> {
    let sd = sd.get();
    let f = topods::face(&dstr.shape(sd.index(ons), true))?;
    if f.is_null() {
        return Ok(());
    }

    let cp = sd.vertex(isfirst, ons);
    if cp.is_on_arc() {
        let hc = brep_tool::curve_on_surface(cp.arc()?, &f).0.ok_or(null("ChFi3d_BuildPlane: no pcurve"))?;
        let (u, v) = hc.value(cp.parameter_on_arc()?)?.coord();
        if let Some((value, normal)) = surface_normal(hs, u, v, 1.0e-12)? {
            let pln = Arc::new(Surface::Plane(Plane::from_pnt_dir(value, normal)));
            let mut new_f = MakeFace::surface(&pln, precision::confusion())?.face_result()?.clone();
            new_f.set_orientation(f.orientation());
            pons.set_coord(0.0, 0.0);
            hs.initialize(&new_f, true)?;
            return Ok(()); // everything is good !
        }
    }
    Err(Error::Construction("ChFi3d_BuildPlane : echec ."))
}

/// `ChFi3d_SingularExtremity`, ChFi3d_Builder_2.cxx line 1707: loads the vertex in the DS and calculates the pcurve for an
/// extremity in case of singular freeboundary or periodic and singular at the cut.
pub(crate) fn singular_extremity(
    stripe: &HStripe,
    dstr: &DataStructure,
    vtx: &Vertex,
    tol3d: f64,
    tol2d: f64,
) -> Result<()> {
    let periodic = spine_of(stripe)?.get().is_periodic();
    let st = stripe.get();
    let (Some(first), Some(last)) = (st.set_of_surf_data().first(), st.set_of_surf_data().last()) else {
        return Err(null("ChFi3d_SingularExtremity: no surface"));
    };
    // SurfData and its CommonPoints,
    let (fd, isfirst) = if periodic { (first.get(), true) } else { surf_data_of_vertex(vtx, stripe)? };
    // Is it always degenerated ?
    if is_degenerated(&fd, isfirst) {
        let cv = [fd.vertex(isfirst, 1), fd.vertex(isfirst, 2)];
        let ivtx = index_point_in_ds(cv[0], dstr)?;
        let (mut c3d, mut pcurv) = (None, None);
        degenerated_end(stripe, cv, &fd, isfirst, ivtx, dstr, &mut c3d, &mut pcurv, tol3d, tol2d)?;
        if periodic {
            // periodic case : The operation is renewed
            // the curve 3d is not shared.
            // 2 degenerated edges coinciding in 3d
            degenerated_end(stripe, cv, &last.get(), false, ivtx, dstr, &mut c3d, &mut pcurv, tol3d, tol2d)?;
        }
    }
    Ok(())
}

/// `IsFree`, ChFi3d_Builder_2.cxx line 1816: is the edge the border of one face only?
pub(crate) fn is_free(e: &Shape, ef_map: &ChFiDSMap) -> Result<bool> {
    if !ef_map.contains(e) {
        return Ok(false);
    }
    let faces = ef_map.find_from_key(e)?;
    Ok(faces.iter().all(|f| f.is_same(&faces[0])))
}

/// `ChFi3d_EnlargeBox` for the edge that a common point lies on.
fn enlarge_box_at(cp: &ChFiDSCommonPoint, ef_map: &ChFiDSMap, b: &mut BndBox) -> Result<()> {
    if cp.is_on_arc() {
        enlarge_box_by_edge(cp.arc()?, ef_map.find_from_key(cp.arc()?)?, cp.parameter_on_arc()?, b)?;
    }
    Ok(())
}

/// The curve of the edge at one end of a stripe, as `ChFi3d_MakeExtremities` finds it.
struct EndCurve {
    pardeb: f64,
    parfin: f64,
    tolreached: f64,
}

impl EndCurve {
    /// Puts the curve and the indices of its two points into the stripe.
    fn store(
        &self,
        stripe: &HStripe,
        dstr: &DataStructure,
        sd: &ChFiDSSurfData,
        c3d: &Option<HCurve>,
        isfirst: bool,
    ) -> Result<()> {
        let icurv = dstr.add_curve(&mut Curve::new(c3d.clone(), self.tolreached, false));
        let ip1 = index_point_in_ds(sd.vertex(isfirst, 1), dstr)?;
        let ip2 = index_point_in_ds(sd.vertex(isfirst, 2), dstr)?;
        stripe.change(|s| {
            s.set_curve(icurv, isfirst);
            s.set_parameters(isfirst, self.pardeb, self.parfin);
            s.set_index_point(ip1, isfirst, 1);
            s.set_index_point(ip2, isfirst, 2);
        });
        Ok(())
    }
}

/// Gives the points at one end of a stripe, as far as they are not vertices, the tolerances of the boxes.
fn set_point_tolerances(
    dstr: &DataStructure,
    stripe: &HStripe,
    [cp1, cp2]: [&ChFiDSCommonPoint; 2],
    [b1, b2]: [&BndBox; 2],
    isfirst: bool,
) -> Result<()> {
    if !cp1.is_vertex() {
        set_point_tolerance(dstr, b1, stripe.get().index_point(isfirst, 1))?;
    }
    if !cp2.is_vertex() {
        set_point_tolerance(dstr, b2, stripe.get().index_point(isfirst, 2))?;
    }
    Ok(())
}

/// `ChFi3d_MakeExtremities`, ChFi3d_Builder_2.cxx line 1838: calculates the 3D curves and pcurves of extremities in
/// periodic and freeboundary cases.
pub(crate) fn make_extremities(
    stripe: &HStripe,
    dstr: &DataStructure,
    ef_map: &ChFiDSMap,
    tol3d: f64,
    tol2d: f64,
) -> Result<()> {
    let sp = spine_of(stripe)?;
    let st = stripe.get();
    let (Some(sdf), Some(sdl)) = (st.set_of_surf_data().first(), st.set_of_surf_data().last()) else {
        return Err(null("ChFi3d_MakeExtremities: no surface"));
    };
    let mut c3d = None;
    if !sp.get().is_periodic() {
        make_free_extremity(stripe, &sp, dstr, ef_map, sdf, true, &mut c3d, tol3d, tol2d)?;
        return make_free_extremity(stripe, &sp, dstr, ef_map, sdl, false, &mut c3d, tol3d, tol2d);
    }

    let first = sdf.get();
    let (cv1, cv2) = (first.vertex_first_on_s1(), first.vertex_first_on_s2());
    if is_degenerated(&first, true) {
        // Case of the single extremity
        if cv1.is_vertex() {
            singular_extremity(stripe, dstr, cv1.vertex()?, tol3d, tol2d)?;
        }
        return Ok(());
    }
    let mut end = EndCurve { pardeb: 0.0, parfin: 0.0, tolreached: 0.0 };
    let mut pcurve = st.p_curve(true).cloned();
    compute_arete(
        cv1,
        &end_on_surf(first.interference_on_s1(), true)?,
        cv2,
        &end_on_surf(first.interference_on_s2(), true)?,
        &surface_in_ds(dstr, first.surf())?,
        &mut c3d,
        &mut pcurve,
        &mut end.pardeb,
        &mut end.parfin,
        tol3d,
        tol2d,
        &mut end.tolreached,
        0,
    )?;
    stripe.change(|s| *s.change_p_curve(true) = pcurve);
    end.store(stripe, dstr, &first, &c3d, true)?;
    let icurv = stripe.get().curve(true);
    stripe.change(|s| {
        s.set_parameters(false, end.pardeb, end.parfin);
        s.set_curve(icurv, false);
        s.set_index_point(s.index_point(true, 1), false, 1);
        s.set_index_point(s.index_point(true, 2), false, 2);
    });

    let last = sdl.get();
    let mut pcurve = st.p_curve(false).cloned();
    compute_pcurv_geom(
        c3d.as_ref().ok_or(null("ChFi3d_MakeExtremities: C3d"))?,
        &end_on_surf(last.interference_on_s1(), false)?,
        &end_on_surf(last.interference_on_s2(), false)?,
        &mut pcurve,
        &surface_in_ds(dstr, last.surf())?,
        end.pardeb,
        end.parfin,
        tol3d,
        &mut end.tolreached,
        false,
    )?;
    stripe.change(|s| *s.change_p_curve(false) = pcurve);
    dstr.change_curve(icurv, |c| c.set_tolerance(std_max(c.tolerance(), end.tolreached)));

    let (mut b1, mut b2) = (BndBox::default(), BndBox::default());
    enlarge_box_at(cv1, ef_map, &mut b1)?;
    enlarge_box_at(cv2, ef_map, &mut b2)?;
    enlarge_box_by_surf_data(dstr, Some(stripe), sdf, &mut b1, &mut b2, true)?;
    enlarge_box_by_surf_data(dstr, Some(stripe), sdl, &mut b1, &mut b2, false)?;
    set_point_tolerances(dstr, stripe, [cv1, cv2], [&b1, &b2], true)
}

/// The part of `ChFi3d_MakeExtremities` for one end of a contour that is not periodic, when that end is on a free border.
fn make_free_extremity(
    stripe: &HStripe,
    sp: &HSpine,
    dstr: &DataStructure,
    ef_map: &ChFiDSMap,
    hsd: &HSurfData,
    isfirst: bool,
    c3d: &mut Option<HCurve>,
    tol3d: f64,
    tol2d: f64,
) -> Result<()> {
    let sd = hsd.get();
    let (cp1, cp2) = (sd.vertex(isfirst, 1), sd.vertex(isfirst, 2));
    let mut free = sp.get().status(isfirst) == ChFiDSState::FreeBoundary;
    if !free && cp1.is_on_arc() && cp2.is_on_arc() {
        free = is_free(cp1.arc()?, ef_map)? && is_free(cp2.arc()?, ef_map)?;
    }
    if !free {
        return Ok(());
    }
    sp.change(|s| s.set_status(ChFiDSState::FreeBoundary, isfirst));
    if is_degenerated(&sd, isfirst) {
        // Case of a singular extremity
        if cp1.is_vertex() {
            singular_extremity(stripe, dstr, cp1.vertex()?, tol3d, tol2d)?;
        }
        return Ok(());
    }

    let uv1 = end_on_surf(sd.interference_on_s1(), isfirst)?;
    let uv2 = end_on_surf(sd.interference_on_s2(), isfirst)?;
    // The intersection of the fillet by a plane is attempted
    let h_conge = bound_surf(dstr, hsd, 1, 2)?;
    let mut end = EndCurve { pardeb: 0.0, parfin: 0.0, tolreached: 0.0 };
    let mut pcurve = stripe.get().p_curve(isfirst).cloned();
    let mut plane = false;
    coupe_par_plan(
        cp1,
        cp2,
        &h_conge,
        &uv1,
        &uv2,
        tol3d,
        tol2d,
        c3d,
        &mut pcurve,
        &mut end.tolreached,
        &mut end.pardeb,
        &mut end.parfin,
        &mut plane,
    )?;
    if !plane {
        compute_arete(
            cp1,
            &uv1,
            cp2,
            &uv2,
            &surface_in_ds(dstr, sd.surf())?,
            c3d,
            &mut pcurve,
            &mut end.pardeb,
            &mut end.parfin,
            tol3d,
            tol2d,
            &mut end.tolreached,
            0,
        )?;
    }
    stripe.change(|s| *s.change_p_curve(isfirst) = pcurve);
    end.store(stripe, dstr, &sd, c3d, isfirst)?;
    let (mut b1, mut b2) = (BndBox::default(), BndBox::default());
    enlarge_box_at(cp1, ef_map, &mut b1)?;
    enlarge_box_at(cp2, ef_map, &mut b2)?;
    enlarge_box_by_surf_data(dstr, Some(stripe), hsd, &mut b1, &mut b2, isfirst)?;
    set_point_tolerances(dstr, stripe, [cp1, cp2], [&b1, &b2], isfirst)
}

/// `ChFi3d_Purge`, ChFi3d_Builder_2.cxx line 2119: cleans the infos on the plane of extension from the last surface of the
/// path, or takes that surface away when the other side is not on an arc either.
pub(crate) fn purge(
    stripe: &HStripe,
    sd: &HSurfData,
    v_ref: &ChFiDSCommonPoint,
    isfirst: bool,
    ons: i32,
    intf: &mut i32,
    intl: &mut i32,
) -> Result<()> {
    if isfirst {
        *intf = 1;
    } else {
        *intl = 1; // End.
    }
    let data = sd.get();
    if !data.vertex(isfirst, 3 - ons).is_on_arc() || data.twist_on_s1() || data.twist_on_s2() {
        return stripe.change(|s| {
            let seq = s.change_set_of_surf_data();
            if seq.is_empty() {
                return Err(Error::OutOfRange("ChFi3d_Purge: no surface"));
            }
            seq.remove(if isfirst { 0 } else { seq.len() - 1 });
            Ok(())
        });
    }
    sd.change(|d| {
        if ons == 1 {
            d.change_index_of_s1(0);
        } else {
            d.change_index_of_s2(0);
        }

        *d.change_vertex(!isfirst, ons) = v_ref.clone();
        *d.change_vertex(isfirst, ons) = v_ref.clone();

        let fi = d.change_interference(ons);
        let other_end = fi.parameter(!isfirst);
        fi.set_parameter(other_end, isfirst);
        fi.set_line_index(0);
    });
    Ok(())
}

/// The place of a surface in the sequence.
fn position(seq: &[HSurfData], sd: &HSurfData) -> Option<usize> {
    seq.iter().position(|x| Handle::is_same(x, sd))
}

/// `InsertAfter`, ChFi3d_Builder_2.cxx line 2180: inserts `item` after `ref_`, at the beginning when `ref_` is null.
pub(crate) fn insert_after(stripe: &HStripe, ref_: Option<&HSurfData>, item: &HSurfData) -> Result<()> {
    if ref_.is_some_and(|r| Handle::is_same(r, item)) {
        return Err(Error::Construction("InsertAfter : twice the same surfdata."));
    }
    stripe.change(|s| {
        let seq = s.change_set_of_surf_data();
        match ref_ {
            Some(r) if !seq.is_empty() => {
                if let Some(i) = position(seq, r) {
                    seq.insert(i + 1, item.clone());
                }
            }
            _ => seq.insert(0, item.clone()),
        }
    });
    Ok(())
}

/// `RemoveSD`, ChFi3d_Builder_2.cxx line 2208: takes what lies between two surfaces out of the sequence. A null surface
/// stands for the beginning or the end.
pub(crate) fn remove_sd(stripe: &HStripe, prev: Option<&HSurfData>, next: Option<&HSurfData>) -> Result<()> {
    stripe.change(|s| {
        let seq = s.change_set_of_surf_data();
        if seq.is_empty() {
            return Ok(());
        }
        // The range to remove, from `iprev` up to and without `inext`.
        let inext = match next {
            None => seq.len(),
            Some(n) => position(seq, n).unwrap_or(0),
        };
        let iprev = match prev {
            None => 0,
            // The C++ looks no further than the next one.
            Some(p) => match seq[..seq.len().min(inext + 1)].iter().rposition(|x| Handle::is_same(x, p)) {
                Some(i) => i + 1,
                None if inext == 0 => return Ok(()),
                None => return Err(Error::OutOfRange("RemoveSD: the surface is not in the stripe")),
            },
        };
        if iprev < inext {
            seq.drain(iprev..inext);
        }
        Ok(())
    })
}

/// `InsertBefore`, ChFi3d_Builder_2.cxx line 2251: inserts `item` before `ref_`, at the end when `ref_` is null.
pub(crate) fn insert_before(stripe: &HStripe, ref_: Option<&HSurfData>, item: &HSurfData) -> Result<()> {
    if ref_.is_some_and(|r| Handle::is_same(r, item)) {
        return Err(Error::Construction("InsertBefore : twice the same surfdata."));
    }
    stripe.change(|s| {
        let seq = s.change_set_of_surf_data();
        match ref_ {
            Some(r) if !seq.is_empty() => {
                if let Some(i) = position(seq, r) {
                    seq.insert(i, item.clone());
                }
            }
            _ => seq.push(item.clone()),
        }
    });
    Ok(())
}

/// `ChFi3d_BoxDiag`, ChFi3d_Builder_2.cxx line 3354.
pub(crate) fn box_diag(box_: &BndBox) -> Result<f64> {
    let (a, b, c, d, e, f) = box_.get().map_err(|_| Error::Construction("Bnd_Box is void"))?;
    let (d, e, f) = (d - a, e - b, f - c);
    Ok((d * d + e * e + f * f).sqrt())
}

/// `ChFi3d::NextSide` with the orientations of the stripe.
fn next_side_of(stripe: &HStripe, or1: &mut Orientation, or2: &mut Orientation, choix: i32) -> Result<i32> {
    let st = stripe.get();
    next_side(or1, or2, st.orientation_on_s(1), st.orientation_on_s(2), choix)
}

/// `ChFi3d::NextSide` for two faces: the number for the blend functions, and the side of the fillet on each face.
fn choix_of(stripe: &HStripe, f1: &Face, f2: &Face, choix: i32) -> Result<(i32, Orientation, Orientation)> {
    let (mut or1, mut or2) = (f1.orientation(), f2.orientation());
    let choix = next_side_of(stripe, &mut or1, &mut or2, choix)?;
    Ok((choix, or1, or2))
}

impl Builder {
    /// The first face of an edge of a contour, as `PerformElement` chose it.
    fn first_face_of(&self, e: &Edge) -> Result<Face> {
        Ok(topods::face(self.my_edge_first_face.seek(e).ok_or(null("ChFi3d_Builder: myEdgeFirstFace"))?)?)
    }

    /// The two faces of an edge of a contour, the first one first.
    fn faces_of_edge(&self, e: &Edge) -> Result<(Face, Face)> {
        let (mut ff1, mut ff2) = (Face::default(), Face::default());
        conexfaces(e, &mut ff1, &mut ff2, &self.my_ef_map)?;
        if ff2.is_same(self.first_face_of(e)?.as_shape()) {
            std::mem::swap(&mut ff1, &mut ff2);
        }
        Ok((ff1, ff2))
    }

    /// `SimulSurf` or `PerformSurf` on two faces, from the points `pp` on.
    fn walk_on_faces(
        &mut self,
        simul: bool,
        seq_sd: &mut Vec<HSurfData>,
        sd: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        [hs1, hs2]: [&BRepAdaptorSurface; 2],
        [pp1, pp2]: [Pnt2d; 2],
        choix: i32,
        [rec_on_s1, rec_on_s2]: [bool; 2],
        max_step: f64,
        fleche: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        forward: bool,
        intf: &mut i32,
        intl: &mut i32,
    ) -> Result<bool> {
        // Definition of the domain of path It1, It2
        let it1 = Domain::from_face(hs1.face())?;
        let it2 = Domain::from_face(hs2.face())?;
        let soldep = Vector::from_slice(1, &[pp1.x(), pp1.y(), pp2.x(), pp2.y()]);
        let tolesp = self.tolesp;
        if simul {
            self.simul_surf(
                sd, h_guide, spine, choix, hs1, &it1, hs2, &it2, tolesp, first, last, inside, inside, forward,
                rec_on_s1, rec_on_s2, &soldep, intf, intl,
            )
        } else {
            self.perform_surf(
                seq_sd, h_guide, spine, choix, hs1, &it1, hs2, &it2, max_step, fleche, tolesp, first, last, inside,
                inside, forward, rec_on_s1, rec_on_s2, &soldep, intf, intl,
            )
        }
    }

    /// `ChFi3d_Builder::CallPerformSurf`, ChFi3d_Builder_2.cxx line 640: `PerformSurf` or `SimulSurf`, and once more with
    /// another face on one side when there is one and the first try fails. The supports keep the faces of the last try.
    pub(crate) fn call_perform_surf(
        &mut self,
        stripe: &HStripe,
        simul: bool,
        seq_sd: &mut Vec<HSurfData>,
        sd: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        s1: &mut Support,
        s2: &mut Support,
        max_step: f64,
        fleche: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        forward: bool,
        intf: &mut i32,
        intl: &mut i32,
    ) -> Result<()> {
        let rec = [s1.rec_s, s2.rec_s];
        let choix_ref = stripe.get().choix();
        let (choix, mut or1, mut or2) = choix_of(stripe, s1.hs.face(), s2.hs.face(), choix_ref)?;
        let (thef, thel) = (*first, *last);
        let isdone = self.walk_on_faces(
            simul, seq_sd, sd, h_guide, spine, [&s1.hs, &s2.hs], [s1.pp, s2.pp], choix, rec, max_step, fleche, first,
            last, inside, forward, intf, intl,
        )?;

        // Case of error
        if !isdone {
            *first = thef;
            *last = thel;
            let (mut pp1, mut pp2) = (s1.pp, s2.pp);
            if let Some(hs3) = &s1.hs_bis {
                s1.hs = hs3.clone();
                pp1 = s1.pp_bis;
                or1 = s1.hs.face().orientation();
            } else if let Some(hs4) = &s2.hs_bis {
                s2.hs = hs4.clone();
                pp2 = s2.pp_bis;
                or2 = s2.hs.face().orientation();
            } else {
                return Ok(());
            }
            // As in the C++, the side that stays enters with the orientation that came out of the first NextSide.
            let choix = next_side_of(stripe, &mut or1, &mut or2, choix_ref)?;
            self.walk_on_faces(
                simul, seq_sd, sd, h_guide, spine, [&s1.hs, &s2.hs], [pp1, pp2], choix, rec, max_step, fleche, first,
                last, inside, forward, intf, intl,
            )?;
        }
        Ok(())
    }

    /// `ChFi3d_Builder::StripeOrientations`, ChFi3d_Builder_2.cxx line 831: calculates the reference orientation
    /// determining the concave face for construction of the fillet.
    pub fn stripe_orientations(
        &self,
        spine: &HSpine,
        or1: &mut Orientation,
        or2: &mut Orientation,
        choix_conge: &mut i32,
    ) -> Result<bool> {
        let an_edge = spine.get().edges(1)?.clone();
        let (ff1, ff2) = self.faces_of_edge(&an_edge)?;
        let sb1 = BRepAdaptorSurface::new(&ff1.oriented(Orientation::Forward), true)?;
        let sb2 = BRepAdaptorSurface::new(&ff2.oriented(Orientation::Forward), true)?;

        *choix_conge = concave_side(&sb1, &sb2, &an_edge, or1, or2)?;
        *or1 = or1.compose(ff1.orientation());
        *or2 = or2.compose(ff2.orientation());
        Ok(true)
    }

    /// `ChFi3d_Builder::ConexFaces`, ChFi3d_Builder_2.cxx line 864: the surfaces of the two faces of an edge of the contour.
    pub fn conex_faces(
        &self,
        spine: &HSpine,
        i_edge: i32,
        hs1: &mut BRepAdaptorSurface,
        hs2: &mut BRepAdaptorSurface,
    ) -> Result<()> {
        let (ff1, ff2) = self.faces_of_edge(spine.get().edges(i_edge)?)?;
        hs1.initialize(&ff1, true)?;
        hs2.initialize(&ff2, true)?;
        Ok(())
    }

    /// The edge as `StartSol` asks each of its two faces for a pcurve: with both directions where both are one face. A face
    /// that ends at the seam of its surface has the edge once, with two pcurves. OCCT takes the one of the edge as it is
    /// given, which can lie a period beside the face; repaired, it is the one that the face uses.
    fn start_edges(&self, e: &Edge, f1: &Face, f2: &Face) -> Result<[Edge; 2]> {
        if f1.is_same(f2) {
            return Ok([e.clone(), topods::edge(&e.reversed())?]);
        }
        let of = |f: &Face| -> Result<Edge> {
            let used = if self.repaired { edge_in_face(e, &topods::face(&f.oriented(Orientation::Forward))?)? } else { None };
            Ok(used.unwrap_or_else(|| e.clone()))
        };
        Ok([of(f1)?, of(f2)?])
    }

    /// `ChFi3d_Builder::StartSol`, ChFi3d_Builder_2.cxx line 905: calculates a starting solution:
    ///  - one starts by parsing about ten points on the spine,
    ///  - in case of fail one finds the solution on neighbor faces; section plane of edges of the adjacent face and
    ///    identification of the face by connection to that edge.
    pub(crate) fn start_sol(
        &self,
        stripe: &HStripe,
        h_guide: &HElSpine,
        s1: &mut Support,
        s2: &mut Support,
        first: &mut f64,
    ) -> Result<()> {
        let spine = spine_of(stripe)?;
        let sp = spine.get();
        let els = h_guide.get();
        let nbed = sp.nb_edges();
        let nbessaimax = i32::max(3 * nbed, 10);
        let unsurnbessaimax = 1.0 / f64::from(nbessaimax);
        let wf = 0.9981 * sp.first_parameter_of(1)? + 0.0019 * sp.last_parameter_of(1)?;
        let wl = 0.9973 * sp.last_parameter_of(nbed)? + 0.0027 * sp.first_parameter_of(nbed)?;
        let at = |nbessai: i32| {
            let t = f64::from(nbessai) * unsurnbessaimax;
            wf * (1.0 - t) + wl * t
        };

        let mut tol_e = 1.0e-7;
        let mut iedge = 0;
        let rc = stripe.get().choix();
        let mut cured = Edge::default();
        let mut choix = 0;
        let (mut f1, mut f2) = (Face::default(), Face::default());
        let mut p_ext =
            ExtPC::initialized(&*els, sp.first_parameter_of(1)?, sp.last_parameter_of(nbed)?, precision::confusion())?;
        let (mut pos1, mut pos2) = (State::Unknown, State::Unknown);
        for nbessai in 0..=nbessaimax {
            let mut w = at(nbessai);
            let ie = sp.index(w, true)?;
            if iedge != ie {
                iedge = ie;
                cured = sp.edges(iedge)?.clone();
                tol_e = brep_tool::tolerance_edge(&cured);
                self.conex_faces(&spine, iedge, &mut s1.hs, &mut s2.hs)?;
                (f1, f2) = (s1.hs.face().clone(), s2.hs.face().clone());
                choix = choix_of(stripe, &f1, &f2, rc)?.0;
            }

            let woned = sp.parameter_on(iedge, w, true)?;
            let [on1, on2] = self.start_edges(&cured.oriented(Orientation::Forward), &f1, &f2)?;
            let pc = get_curve_on_surface(&on1, &f1.oriented(Orientation::Forward));
            let pc = pc.ok_or(null("StartSol: no pcurve"))?;
            let i1 = Domain::from_face(s1.hs.face())?;
            let on_pc = pc.d1(woned)?;
            s1.pp = on_pc.p;
            // There are points on the border, and internal points are found
            let mut derive = on_pc.d1;
            if derive.magnitude() > precision::p_confusion() {
                derive.normalize()?;
                derive.rotate(PI / 2.0);
                let a_s = BRepAdaptorSurface::new(&f1, true)?;
                let res_u = a_s.u_resolution(tol_e);
                let res_v = a_s.v_resolution(tol_e);
                derive.multiply(2.0 * (derive.x().abs() * res_u + derive.y().abs() * res_v));
                for d in [derive, derive.reversed()] {
                    let p2d = s1.pp.translated(&d);
                    if i1.classify(p2d, std_min(res_u, res_v), false)? == State::In {
                        s1.pp = p2d;
                        break;
                    }
                }
            }
            s2.pp = value_on_face(&on2, &f2.oriented(Orientation::Forward), woned)?;
            let i2 = Domain::from_face(s2.hs.face())?;

            let mut sol_dep = Vector::from_slice(1, &[s1.pp.x(), s1.pp.y(), s2.pp.x(), s2.pp.y()]);
            let pnt = sp.current_elementary_spine(iedge)?.d0(woned)?;

            if projection(&mut p_ext, &pnt, &*els, &mut w, self.tolapp3d)?
                && self.perform_first_section(
                    &spine, h_guide, choix, &mut s1.hs, &mut s2.hs, &i1, &i2, w, &mut sol_dep, &mut pos1, &mut pos2,
                )?
            {
                s1.pp.set_coord(sol_dep.value(1), sol_dep.value(2));
                s2.pp.set_coord(sol_dep.value(3), sol_dep.value(4));
                *first = w;
                return Ok(());
            }
        }
        // No solution was found for the faces adjacent to the trajectory.
        // Now one tries the neighbor faces.
        for nbessai in 0..=nbessaimax {
            let mut w = at(nbessai);
            let iedge = sp.index(w, true)?;
            let cured = sp.edges(iedge)?;
            self.conex_faces(&spine, iedge, &mut s1.hs, &mut s2.hs)?;
            let mut choix = choix_of(stripe, s1.hs.face(), s2.hs.face(), rc)?.0;
            let woned = sp.parameter_on(iedge, w, true)?;
            let [on1, on2] = match (s1.hs.face(), s2.hs.face()) {
                (f1, f2) if f1.is_same(f2) => [cured.clone(), cured.clone()],
                (f1, f2) => self.start_edges(cured, f1, f2)?,
            };
            s1.pp = value_on_face(&on1, &s1.hs.face().oriented(Orientation::Forward), woned)?;
            s2.pp = value_on_face(&on2, &s2.hs.face().oriented(Orientation::Forward), woned)?;
            let i1 = Domain::from_face(s1.hs.face())?;
            let i2 = Domain::from_face(s2.hs.face())?;
            let mut sol_dep = Vector::from_slice(1, &[s1.pp.x(), s1.pp.y(), s2.pp.x(), s2.pp.y()]);
            let pnt = sp.current_elementary_spine(iedge)?.d0(woned)?;
            if !projection(&mut p_ext, &pnt, &*els, &mut w, self.tolapp3d)? {
                continue;
            }
            self.perform_first_section(
                &spine, h_guide, choix, &mut s1.hs, &mut s2.hs, &i1, &i2, w, &mut sol_dep, &mut pos1, &mut pos2,
            )?;
            let on_guide = els.d1(w)?;
            let Ok(v) = Dir::from_vec(on_guide.d1) else {
                continue;
            };
            let pl = Arc::new(Surface::Plane(Plane::from_pnt_dir(on_guide.p, v)));
            let plane = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&pl)?);
            let neighbor = |s: &mut Support, sol_dep: &mut Vector, i: i32| -> Result<bool> {
                let (mut x, mut y) = (sol_dep.value(i), sol_dep.value(i + 1));
                let f = s.hs.face().clone();
                let (p, ef_map, tol3d) = (&on_guide.p, &self.my_ef_map, self.tolapp3d);
                let found = bon_voisin(p, &mut s.hs, &f, &plane, cured, &mut x, &mut y, ef_map, tol3d)?;
                *sol_dep.value_mut(i) = x;
                *sol_dep.value_mut(i + 1) = y;
                Ok(found)
            };

            for _ in 1..5 {
                let bonvoisin = (pos1 == State::In || neighbor(s1, &mut sol_dep, 1)?)
                    && (pos2 == State::In || neighbor(s2, &mut sol_dep, 3)?);
                if !bonvoisin {
                    break;
                }
                choix = choix_of(stripe, s1.hs.face(), s2.hs.face(), rc)?.0;
                let i1 = Domain::from_face(s1.hs.face())?;
                let i2 = Domain::from_face(s2.hs.face())?;
                if self.perform_first_section(
                    &spine, h_guide, choix, &mut s1.hs, &mut s2.hs, &i1, &i2, w, &mut sol_dep, &mut pos1, &mut pos2,
                )? {
                    s1.pp.set_coord(sol_dep.value(1), sol_dep.value(2));
                    s2.pp.set_coord(sol_dep.value(3), sol_dep.value(4));
                    *first = w;
                    return Ok(());
                }
            }
        }
        spine.change(|s| s.set_error_status(ErrorStatus::StartsolFailure));
        Err(Error::Construction("StartSol echec"))
    }
}

impl Builder {
    /// `ChFi3d_Builder::StartSol`, ChFi3d_Builder_2.cxx line 1167: where the path goes on beside the end of a surface, on
    /// the side `ons`. `false` when there is no face to go on; the support is then the old one.
    ///
    /// If the commonpoint is not OnArc the input face is returned and 2D point is updated, if it is OnArc
    ///  - if it is detached the input face is returned and 2D point is updated,
    ///  - otherwise
    ///     - either there is a neighbor tangent face and it is returned with recalculated 2D point
    ///     - or if there is no face
    ///        - if the reference arc is Vref (extremity of the spine) this is the end and the input face is returned
    ///        - otherwise this is an obstacle and HC is updated.
    pub(crate) fn start_sol_beside(
        &self,
        spine: &HSpine,
        s: &mut Support,
        sd: &HSurfData,
        isfirst: bool,
        ons: i32,
        vref: &Vertex,
    ) -> Result<bool> {
        s.rec_p = false;
        s.rec_s = false;
        s.rec_rst = false;
        s.obstacle = false;

        let mut fref = s.hs_ref.face().clone();
        let sd = sd.get();
        let f = topods::face(&self.my_ds.shape(sd.index(ons), true))?;
        if f.is_null() {
            return Ok(false);
        }

        let cp = sd.vertex(isfirst, ons);
        s.hs_bis = None;

        if cp.is_on_arc() {
            let notons = if ons == 1 { 2 } else { 1 };
            let c_pbis = sd.vertex(isfirst, notons);
            if c_pbis.is_on_arc() {
                // It is checked if it is not the extension zone
                // In case aCommonPoint is not at the end of surfdata and it is not necessary to take it into
                // account except for separate cases (ie pointus)
                let ts = sd.interference(ons).parameter(isfirst);
                let tns = sd.interference(notons).parameter(isfirst);
                // Arbitrary test (to precise)
                let is_extend =
                    if isfirst { ts - tns > 100.0 * self.tolesp } else { tns - ts > 100.0 * self.tolesp };
                if is_extend && !cp.point().is_equal(c_pbis.point(), 0.0) {
                    //  the state is preserved and False is returned (extension by the expected plane).
                    let Some(pc) = sd.interference(ons).p_curve_on_face() else {
                        return Ok(false);
                    };
                    s.hs.initialize(&f, true)?;
                    // The 2nd point is given by its trace on the support surface
                    s.rec_s = false;
                    s.pp = pc.value(tns)?;
                    return Ok(false);
                }
            }
        }

        if cp.is_vertex() && s.hc.is_some() && !s.decroch {
            // The edge is changed, the parameter is updated and
            // eventually the support face and(or) the reference face.
            return self.next_obstacle(s, &sd, cp, isfirst, ons, &mut fref);
        } else if cp.is_on_arc() && s.hc.is_some() && !s.decroch {
            // Nothing is changed, the parameter is only updated.
            s.w = cp.parameter_on_arc()?;
            s.obstacle = true;
            return Ok(true);
        }

        s.hc = None;

        if !cp.is_on_arc() {
            s.hs.initialize(&f, true)?;
            let fi = sd.interference(ons);
            s.pp = match fi.p_curve_on_face() {
                None => sd.get_2d_point(isfirst, ons),
                Some(pc) => pc.value(fi.parameter(isfirst))?,
            };
            return Ok(true);
        }

        let an_arc_edge = cp.arc()?;
        if an_arc_edge.is_null() {
            return Ok(false);
        }

        if s.decroch {
            if fref.is_null() || !s.start_on(an_arc_edge, &fref, cp)? {
                s.start_on(an_arc_edge, &f, cp)?;
                return Ok(false);
            }
            s.rec_s = true;
            return Ok(true);
        }

        let mut fv = Face::default();
        if self.search_face(Some(spine), cp, &f, &mut fv)? {
            if fv.is_null() {
                s.start_on(an_arc_edge, &f, cp)?;
                return Ok(false);
            }
            s.hs.initialize(&fv, true)?;
            s.rec_s = true;
            if cp.is_vertex() {
                // One goes directly by the Vertex
                // And it is checked that there are no other candidates
                let mut aux = Face::default();
                let nb = search_face_on_v(cp, &f, &self.my_ve_map, &self.my_ef_map, &mut fv, &mut aux)?;

                s.pp = brep_tool::parameters(cp.vertex()?, &fv)?;
                s.hs.initialize(&fv, true)?;
                if nb >= 2 {
                    s.hs_bis = Some(BRepAdaptorSurface::new(&aux, true)?);
                    s.pp_bis = brep_tool::parameters(cp.vertex()?, &aux)?;
                }
                return Ok(true);
            }
            // otherwise one passes by the arc...
            let pc = if !fv.is_same(&f) {
                fv.set_orientation(Orientation::Forward);
                let newedge = edge_in_face(an_arc_edge, &fv)?;
                //  In cas of Tangent output, the current face becomes the support face
                if is_tangent_to_arc(cp, 0.1)? {
                    let Some(pc) = get_curve_on_surface(an_arc_edge, &f) else {
                        return Ok(false);
                    };
                    s.hs_bis = Some(BRepAdaptorSurface::new(&f, true)?);
                    s.pp_bis = pc.value(cp.parameter_on_arc()?)?;
                }
                newedge.and_then(|e| get_curve_on_surface(&e, &fv))
            } else {
                fv.set_orientation(Orientation::Forward);
                get_curve_on_surface(&an_arc_edge.reversed(), &fv)
            };
            let Some(pc) = pc else {
                s.start_on(an_arc_edge, &f, cp)?;
                return Ok(false);
            };
            s.pp = pc.value(cp.parameter_on_arc()?)?;
            Ok(true)
        } else if !fv.is_null() {
            s.obstacle = vref.is_null() || !has_vertex(an_arc_edge, vref);
            if !s.obstacle {
                s.start_on(an_arc_edge, &f, cp)?;
                return Ok(false);
            }
            s.hs.initialize(&fv, true)?;
            s.hs_ref.initialize(&f, true)?;
            s.w = cp.parameter_on_arc()?;
            let Some(newedge) = edge_in_face(an_arc_edge, &fv.oriented(Orientation::Forward))? else {
                spine.change(|sp| sp.set_error_status(ErrorStatus::StartsolFailure));
                return Err(Error::Construction("StartSol: no matching obstacle edge"));
            };
            let hc: HArc = Rc::new(DomainArc::from_edge(&newedge, &fv)?);
            s.pp = hc.curve().value(s.w)?;
            s.hc = Some(hc);
            s.hc_ref = Some(Rc::new(DomainArc::from_edge(an_arc_edge, &f)?));
            if cp.is_vertex() {
                s.rec_p = true;
            } else {
                s.rec_rst = true;
            }
            Ok(true)
        } else {
            // there is no neighbor face, the state is preserved and False is returned.
            s.start_on(an_arc_edge, &f, cp)?;
            Ok(false)
        }
    }

    /// The part of `StartSol` for a path along an edge that has come to the vertex at its end: it goes on along the next
    /// edge.
    fn next_obstacle(
        &self,
        s: &mut Support,
        sd: &ChFiDSSurfData,
        cp: &ChFiDSCommonPoint,
        isfirst: bool,
        ons: i32,
        fref: &mut Face,
    ) -> Result<bool> {
        let vcp = cp.vertex()?;
        let hc = s.hc.clone().ok_or(null("StartSol: HC"))?;
        let Some(ehc) = hc.edge().filter(|e| !e.is_null()) else {
            return Ok(false);
        };
        if vcp.is_null() || fref.is_null() {
            return Ok(false);
        }
        let mut fv = Face::default();
        // One starts by searching in Fref another edge referencing VCP.
        let mut newedge = Edge::default();
        let mut edgereg = Edge::default();
        let mut facereg = Face::default();
        let mut ex1 = Explorer::find(&fref.oriented(Orientation::Forward), ShapeEnum::Edge);
        while ex1.more() && newedge.is_null() {
            occt_parallel::tick();
            let cured = topods::edge(ex1.current())?;
            ex1.next();
            if cured.is_same(ehc) {
                continue;
            }
            let mut ex2 = Explorer::find(&cured, ShapeEnum::Vertex);
            while ex2.more() && newedge.is_null() {
                occt_parallel::tick();
                if ex2.current().is_same(vcp) {
                    if is_g1(&self.my_ef_map, &cured, fref, &mut fv)? {
                        edgereg = cured.clone();
                        facereg = fv.clone();
                    } else {
                        newedge = cured.clone();
                    }
                }
                ex2.next();
            }
        }
        if newedge.is_null() {
            // It is checked if EHC is not a closed edge.
            let (v1, v2) = top_exp::vertices(ehc, false);
            if v1.is_same(&v2) {
                let w1 = brep_tool::parameter(&v1, ehc)?;
                let w2 = brep_tool::parameter(&v2, ehc)?;
                let fi = sd.interference(ons);
                let pww = match fi.p_curve_on_face() {
                    None => sd.get_2d_point(isfirst, ons),
                    Some(pcf) => pcf.value(fi.parameter(isfirst))?,
                };
                let p1 = hc.curve().value(w1)?;
                let p2 = hc.curve().value(w2)?;

                (s.w, s.pp) = if p1.distance(&pww) > p2.distance(&pww) { (w1, p1) } else { (w2, p2) };
                s.rec_p = true;
                s.obstacle = true;
                return Ok(true);
            } else if !edgereg.is_null() {
                // the reference edge and face are changed.
                *fref = facereg.clone();
                s.hs_ref.initialize(fref, true)?;
                let mut ex1 = Explorer::find(&facereg, ShapeEnum::Edge);
                while ex1.more() && newedge.is_null() {
                    occt_parallel::tick();
                    let cured = topods::edge(ex1.current())?;
                    ex1.next();
                    if cured.is_same(&edgereg) {
                        continue;
                    }
                    let mut ex2 = Explorer::find(&cured, ShapeEnum::Vertex);
                    while ex2.more() {
                        occt_parallel::tick();
                        if ex2.current().is_same(vcp) && !is_g1(&self.my_ef_map, &cured, fref, &mut fv)? {
                            newedge = cured.clone();
                        }
                        ex2.next();
                    }
                }
            }
        }
        // it is necessary to find the new support face of the fillet :
        // connected to FRef along the newedge.
        if newedge.is_null() {
            return Err(Error::Construction("StartSol : chain is not possible, new obstacle not found"));
        }
        if is_g1(&self.my_ef_map, &newedge, fref, &mut fv)? {
            return Err(Error::Construction("StartSol : chain is not possible, config non processed"));
        } else if fv.is_null() {
            return Err(Error::Construction("StartSol : chain is not possible, new obstacle not found"));
        }
        if get_curve_on_surface(&newedge, fref).is_none() {
            return Ok(false);
        }
        if let Some(e) = edge_in_face(&newedge, &fv.oriented(Orientation::Forward))? {
            newedge = e;
        }
        if get_curve_on_surface(&newedge, &fv).is_none() {
            return Ok(false);
        }
        s.hs.initialize(&fv, true)?;
        s.w = brep_tool::parameter(vcp, &newedge)?;
        s.hc_ref = Some(Rc::new(DomainArc::from_edge(&newedge, fref)?));
        let hc: HArc = Rc::new(DomainArc::from_edge(&newedge, &fv)?);
        s.pp = hc.curve().value(s.w)?;
        s.hc = Some(hc);
        s.rec_p = true;
        s.obstacle = true;
        Ok(true)
    }

    /// `ChFi3d_Builder::SearchFace`, ChFi3d_Builder_2.cxx line 1595: the face that the path enters at a point on the border
    /// of `f_ref`. When it is `false`, `f_voi` is a face behind the border that is not tangent, if there is one. The spine
    /// is only needed at a vertex where the path has no direction.
    pub fn search_face(
        &self,
        spine: Option<&HSpine>,
        pc: &ChFiDSCommonPoint,
        f_ref: &Face,
        f_voi: &mut Face,
    ) -> Result<bool> {
        if !pc.is_on_arc() {
            return Ok(false);
        }
        *f_voi = Face::default();
        if !pc.is_vertex() {
            return is_g1(&self.my_ef_map, pc.arc()?, f_ref, f_voi);
        }
        // attention it is necessary to analyze all faces that turn around of the vertex
        if pc.has_vector() {
            // General processing
            let mut fbis = Face::default();
            return Ok(search_face_on_v(pc, f_ref, &self.my_ve_map, &self.my_ef_map, f_voi, &mut fbis)? > 0);
        }
        // Processing using the spine
        let sp = spine.ok_or(null("ChFi3d_Builder::SearchFace: no spine"))?.get();
        let mut vec_spine = sp.d1(pc.parameter())?.1;
        let vertex = pc.vertex()?;

        // It is checked if one leaves from the current face.
        let mut find_face = is_input(&vec_spine, vertex, f_ref)?;
        if find_face {
            vec_spine.reverse();
            find_face = is_input(&vec_spine, vertex, f_ref)?;
        }
        // If one does not leave, it is ended
        if find_face {
            *f_voi = f_ref.clone();
            return Ok(true);
        }

        // Otherwise one finds the next among shared Faces
        // by a common edge G1
        for it in self.my_ve_map.find_from_key(vertex)? {
            let e = topods::edge(it)?;
            if !self.my_ef_map.find_from_key(&e)?.iter().any(|f| f.is_same(f_ref))
                || !is_g1(&self.my_ef_map, &e, f_ref, f_voi)?
            {
                continue;
            }
            // It is checked if the selected face actually possesses edges of the spine
            // containing the vertex on its front
            // This processing should go only if the Vertex belongs to the spine
            // This is a single case, for other vertexes it is required to do other things
            for ie in 1..=sp.nb_edges() {
                let e = sp.edges(ie)?;
                let (vf, vl) = top_exp::vertices(e, false);
                if (vf.is_same(vertex) || vl.is_same(vertex))
                    && self.my_ef_map.find_from_key(e)?.iter().any(|f| f.is_same(f_voi))
                {
                    // The C++ stops here with the face in FVoi, and says that it has found none.
                    return Ok(false);
                }
            }
        }
        Ok(false)
    }
}

impl Builder {
    /// `ChFi3d_Builder::PerformSetOfSurfOnElSpine`, ChFi3d_Builder_2.cxx line 2279: the surfaces along one elementary
    /// spine, from the surface before it or behind it on, or both ways from a start in the middle.
    /// C++ defaults: `simul = false`.
    pub(crate) fn perform_set_of_surf_on_el_spine(
        &mut self,
        h_guide: &HElSpine,
        stripe: &HStripe,
        simul: bool,
    ) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        let tolesp = self.tolesp;
        let spine = spine_of(stripe)?;

        // The guideline and the one of its offset take the same bounds.
        let mut offset_h_guide = None;
        if spine.get().mode() == ChamfMode::ConstThroatWithPenetrationChamfer {
            let sp = spine.get();
            for (els, offset) in sp.el_spines().iter().zip(sp.offset_el_spines()) {
                if Handle::is_same(els, h_guide) {
                    offset_h_guide = Some(offset.clone());
                }
            }
        }
        let guides = |f: &dyn Fn(&mut ChFiDSElSpine)| {
            h_guide.change(|g| f(g));
            if let Some(o) = &offset_h_guide {
                o.change(|g| f(g));
            }
        };

        let mut wf = h_guide.get().first_parameter();
        let mut wl = h_guide.get().last_parameter();
        let locfleche = (wl - wf) * self.fleche;
        let (wfsav, wlsav) = (wf, wl);
        let periodic = h_guide.get().is_periodic();
        if !periodic {
            // Now the ElSpine is artificially extended to help rsnld.
            let prab = 0.01;
            guides(&|g| {
                g.set_first_parameter(wf - prab * (wl - wf));
                g.set_last_parameter(wl + prab * (wl - wf));
            });
        }
        let mut nbed = spine.get().nb_edges();
        let lastedlastp = spine.get().last_parameter_of(nbed)?;
        let spine_is_periodic = spine.get().is_periodic();

        let mut ref_ = h_guide.get().previous().cloned();
        let raf = h_guide.get().next().cloned();
        remove_sd(stripe, ref_.as_ref(), raf.as_ref())?;

        let (mut s1, mut s2) = (Support::default(), Support::default());

        // Restore a neighboring KPart.
        // If no neighbor calculation start point.
        let mut forward = true;
        let mut inside = false;
        let mut first = wf;
        let mut last = wl;
        // Restore the next KPart if it exists
        let mut vref = Vertex::default();
        if ref_.is_none() && raf.is_none() {
            // sinon solution approchee.
            inside = true;

            self.start_sol(stripe, h_guide, &mut s1, &mut s2, &mut first)?;

            last = wf;
            if periodic {
                last = first - h_guide.get().period()?;
                guides(&|g| {
                    g.save_first_parameter();
                    g.set_first_parameter(last);
                    g.save_last_parameter();
                    g.set_last_parameter(first * 1.1); // Extension to help rsnld.
                });
            }
        } else {
            if !spine_is_periodic && (wl - lastedlastp > -tolesp) {
                vref = spine.get().last_vertex()?;
            }
            if ref_.is_none() {
                if !spine_is_periodic && (wf < tolesp) {
                    vref = spine.get().first_vertex()?;
                }
                ref_ = raf;
                forward = false;
                first = wl;
                last = h_guide.get().first_parameter();
            }

            let sd = ref_.as_ref().ok_or(null("PerformSetOfSurfOnElSpine: no reference"))?;
            let ok1 = self.start_sol_beside(&spine, &mut s1, sd, !forward, 1, &vref)?;
            let ok2 = self.start_sol_beside(&spine, &mut s2, sd, !forward, 2, &vref)?;
            s1.hc = None;
            s2.hc = None;

            if ok1 && ok2 {
                if forward {
                    guides(&|g| g.set_first_parameter(wf));
                } else {
                    guides(&|g| g.set_last_parameter(wl));
                }
            }
        }
        let mut fini = false;
        let mut complete = inside;
        if !periodic {
            let sp = spine.get();
            let indf = sp.index(wf, true)?;
            let mut indl = sp.index(wl, false)?;
            if spine_is_periodic && indl < indf {
                indl += nbed;
            }
            nbed = indl - indf + 1;
        }
        // No Max at the touch : 20 points by edge at average without
        // counting the extensions.

        let (mut bidf, mut bidl) = (wf, wl);
        if !spine_is_periodic {
            bidf = std_max(0.0, wf);
            bidl = std_min(wl, lastedlastp);
            // Attention in case if there is only extension
            if (bidl - bidf) < 0.01 * lastedlastp {
                bidf = wf;
                bidl = wl;
            }
        }
        let max_step = (bidl - bidf) * 0.05 / f64::from(nbed);
        let mut firstsov = 0.0;
        let (mut intf, mut intl) = (0, 0);
        while !fini {
            // Every change of the stripe copies its whole list of surfaces, and a walk that gets nowhere makes it long.
            occt_parallel::ticks(1 + 8 * stripe.get().set_of_surf_data().len());
            // are these the ends (no extension on periodic).
            let (mut ok1, mut ok2) = (true, true);
            if !spine_is_periodic {
                let sp = spine.get();
                if wf < tolesp && (complete == inside) {
                    intf = if sp.first_status() == ChFiDSState::OnSame { 2 } else { 1 };
                }
                if sp.is_tangency_extremity(true) {
                    intf = 4;
                    guides(&|g| g.set_first_parameter(wfsav));
                }
                if wl - lastedlastp > -tolesp {
                    intl = if sp.last_status() == ChFiDSState::OnSame { 2 } else { 1 };
                }
                if sp.is_tangency_extremity(false) {
                    intl = 4;
                    guides(&|g| g.set_last_parameter(wlsav));
                }
            }
            if intf != 0 && !forward {
                vref = spine.get().first_vertex()?;
            }
            if intl != 0 && forward {
                vref = spine.get().last_vertex()?;
            }
            if let Some(sd) = &ref_ {
                ok1 = self.start_sol_beside(&spine, &mut s1, sd, !forward, 1, &vref)?;
                ok2 = self.start_sol_beside(&spine, &mut s2, sd, !forward, 2, &vref)?;
            }

            // No more connected faces. Construction of the tangent plane to continue the path
            // till the output on the other face.
            if (!ok1 && s1.hc.is_none()) || (!ok2 && s2.hc.is_none()) {
                if !((intf != 0 && !forward) || (intl != 0 && forward)) {
                    return Err(Error::Construction("PerformSetOfSurfOnElSpine : Chaining is impossible."));
                }
                let sd = ref_.as_ref().ok_or(null("PerformSetOfSurfOnElSpine: no reference"))?;
                if !ok1 {
                    build_plane(dstr, &mut s1.hs, &mut s1.pp, sd, !forward, 1)?;
                }
                if !ok2 {
                    build_plane(dstr, &mut s2.hs, &mut s2.pp, sd, !forward, 2)?;
                }
                if intf != 0 {
                    intf = 5;
                } else if intl != 0 {
                    intl = 5;
                }
                if forward {
                    guides(&|g| g.set_first_parameter(wf));
                } else {
                    guides(&|g| g.set_last_parameter(wl));
                }
            }

            // Calculate one (several if singularity) SurfaData
            let mut sd = HSurfData::new(ChFiDSSurfData::new());
            let mut seq_sd = vec![sd.clone()];
            let choix_ref = stripe.get().choix();

            if s1.obstacle && s2.obstacle {
                let (choix, or1, or2) = choix_of(stripe, s1.hs_ref.face(), s2.hs_ref.face(), choix_ref)?;
                // Calculate the criterion of Choice edge / edge
                let choix = if choix % 2 == 0 { 4 } else { 1 };
                let soldep = Vector::from_slice(1, &[s1.w, s2.w]);
                let (it1, it2) = domains(&s1, &s2)?;
                let (hc1, hcref1) = s1.obstacle_arcs()?;
                let (hc2, hcref2) = s2.obstacle_arcs()?;
                if simul {
                    self.simul_surf_rst_rst(
                        &mut sd, h_guide, &spine, choix, &s1.hs, &it1, &hc1, &s1.hs_ref, &hcref1, &mut s1.decroch, or1,
                        &s2.hs, &it2, &hc2, &s2.hs_ref, &hcref2, &mut s2.decroch, or2, locfleche, tolesp, &mut first,
                        &mut last, inside, inside, forward, s1.rec_p, s1.rec_rst, s2.rec_p, s2.rec_rst, &soldep,
                    )?;
                } else {
                    self.perform_surf_rst_rst(
                        &mut seq_sd, h_guide, &spine, choix, &s1.hs, &it1, &hc1, &s1.hs_ref, &hcref1, &mut s1.decroch,
                        or1, &s2.hs, &it2, &hc2, &s2.hs_ref, &hcref2, &mut s2.decroch, or2, max_step, locfleche, tolesp,
                        &mut first, &mut last, inside, inside, forward, s1.rec_p, s1.rec_rst, s2.rec_p, s2.rec_rst,
                        &soldep,
                    )?;
                }
                set_indices_of_faces(dstr, &sd, &s1, &s2);
            } else if s1.obstacle {
                let (mut choix, _, or2) = choix_of(stripe, s1.hs_ref.face(), s2.hs.face(), -choix_ref)?;
                if choix % 2 == 1 {
                    choix += 1;
                } else {
                    choix -= 1;
                }
                let soldep = Vector::from_slice(1, &[s2.pp.x(), s2.pp.y(), s1.w]);
                let (it1, it2) = domains(&s1, &s2)?;
                let (hc1, hcref1) = s1.obstacle_arcs()?;
                if simul {
                    self.simul_surf_rst1(
                        &mut sd, h_guide, &spine, choix, &s1.hs, &it1, &hc1, &s1.hs_ref, &hcref1, &mut s1.decroch,
                        &s2.hs, &it2, or2, locfleche, tolesp, &mut first, &mut last, inside, inside, forward, s1.rec_p,
                        s2.rec_s, s1.rec_rst, &soldep,
                    )?;
                } else {
                    self.perform_surf_rst1(
                        &mut seq_sd, h_guide, &spine, choix, &s1.hs, &it1, &hc1, &s1.hs_ref, &hcref1, &mut s1.decroch,
                        &s2.hs, &it2, or2, max_step, locfleche, tolesp, &mut first, &mut last, inside, inside, forward,
                        s1.rec_p, s2.rec_s, s1.rec_rst, &soldep,
                    )?;
                }
                set_indices_of_faces(dstr, &sd, &s1, &s2);
                s2.decroch = false;
            } else if s2.obstacle {
                let (choix, or1, _) = choix_of(stripe, s1.hs.face(), s2.hs_ref.face(), choix_ref)?;
                let soldep = Vector::from_slice(1, &[s1.pp.x(), s1.pp.y(), s2.w]);
                let (it1, it2) = domains(&s1, &s2)?;
                let (hc2, hcref2) = s2.obstacle_arcs()?;
                if simul {
                    self.simul_surf_rst2(
                        &mut sd, h_guide, &spine, choix, &s1.hs, &it1, or1, &s2.hs, &it2, &hc2, &s2.hs_ref, &hcref2,
                        &mut s2.decroch, locfleche, tolesp, &mut first, &mut last, inside, inside, forward, s2.rec_p,
                        s1.rec_s, s2.rec_rst, &soldep,
                    )?;
                } else {
                    self.perform_surf_rst2(
                        &mut seq_sd, h_guide, &spine, choix, &s1.hs, &it1, or1, &s2.hs, &it2, &hc2, &s2.hs_ref, &hcref2,
                        &mut s2.decroch, max_step, locfleche, tolesp, &mut first, &mut last, inside, inside, forward,
                        s2.rec_p, s1.rec_s, s2.rec_rst, &soldep,
                    )?;
                }
                set_indices_of_faces(dstr, &sd, &s1, &s2);
                s1.decroch = false;
            } else {
                self.call_perform_surf(
                    stripe, simul, &mut seq_sd, &mut sd, h_guide, &spine, &mut s1, &mut s2, max_step, locfleche,
                    &mut first, &mut last, inside, forward, &mut intf, &mut intl,
                )?;
                s1.decroch = false;
                s2.decroch = false;
            }

            if !self.done {
                // Case of fail
                if (!ok1 && !s1.obstacle) || (!ok2 && !s2.obstacle) {
                    // Fail in a part of extension is not serious
                    // Here one stops.
                    self.done = true;
                    inside = false;
                    if forward {
                        intl = 1;
                    } else {
                        intf = 1;
                    }
                } else {
                    // Otherwise invalidation of the stripe.
                    spine.change(|s| s.set_error_status(ErrorStatus::WalkingFailure));
                    return Err(Error::Construction("CallPerformSurf : Path failed!"));
                }
            } else {
                let mut refbis = ref_.clone();
                if !forward {
                    seq_sd.reverse();
                }
                for x in &seq_sd {
                    sd = x.clone();
                    set_indices_of_faces(dstr, &sd, &s1, &s2);
                    if s1.obstacle {
                        let i = dstr.add_shape(edge_of(&s1.hc)?);
                        sd.change(|d| d.set_index_of_c1(i));
                    }
                    if s2.obstacle {
                        let i = dstr.add_shape(edge_of(&s2.hc)?);
                        sd.change(|d| d.set_index_of_c2(i));
                    }
                    if forward {
                        insert_after(stripe, refbis.as_ref(), &sd)?;
                    } else {
                        insert_before(stripe, refbis.as_ref(), &sd)?;
                    }
                    refbis = Some(sd.clone());
                }

                // clean infos on the plane of extension.
                for (ok, s, ons) in [(ok1, &s1, 1), (ok2, &s2, 2)] {
                    if !ok && !s.obstacle {
                        let r = ref_.as_ref().ok_or(null("PerformSetOfSurfOnElSpine: no reference"))?.get();
                        purge(stripe, &sd, r.vertex(!forward, ons), !forward, ons, &mut intf, &mut intl)?;
                    }
                }

                // The end. The reference is changed.
                ref_ = refbis;
            }

            if inside {
                // There are starting solutions for the next.
                inside = false;
                firstsov = first;
                if periodic {
                    complete = false;
                    wf = h_guide.get().first_parameter();
                    wl = h_guide.get().last_parameter();
                }
            }
            let obstacle = s1.obstacle || s2.obstacle;
            if forward {
                // General case
                fini = (wl - last) <= 10.0 * tolesp || (intl != 0 && !obstacle);

                if !fini && periodic && (wl - last) < h_guide.get().period()? * 1.0e-3 {
                    // It is tested if reframing of extremes is done at the same edge
                    // Loop Condition
                    let st = stripe.get();
                    let (Some(thefirst), Some(thelast)) = (st.set_of_surf_data().first(), st.set_of_surf_data().last())
                    else {
                        return Err(null("PerformSetOfSurfOnElSpine: no surface"));
                    };
                    for ons in [1, 2] {
                        let (f, l) = (thefirst.get(), thelast.get());
                        let (f, l) = (f.vertex(true, ons), l.vertex(false, ons));
                        if !fini && f.is_on_arc() && l.is_on_arc() {
                            fini = f.arc()?.is_same(l.arc()?);
                        }
                    }

                    if fini {
                        return Ok(()); // It is ended!
                    }
                }

                if fini && complete {
                    // restart in the opposite direction.
                    ref_ = stripe.get().set_of_surf_data().first().cloned();
                    forward = false;
                    fini = false;
                    first = firstsov;
                } else {
                    first = last;
                    last = wl;
                }
            }
            if !forward {
                fini = (first - wf) <= 10.0 * tolesp || (intf != 0 && !obstacle);
                complete = false;
                last = wf;
            }
        }
        // The initial state is restored
        if !periodic {
            guides(&|g| {
                g.set_first_parameter(wfsav);
                g.set_last_parameter(wlsav);
            });
        }
        Ok(())
    }

    /// `ChFi3d_Builder::PerformSetOfKPart`, ChFi3d_Builder_2.cxx line 3076: the surfaces that are known in advance, and the
    /// elementary spines between them.
    /// C++ defaults: `simul = false`.
    pub fn perform_set_of_kpart(&mut self, stripe: &mut HStripe, simul: bool) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        let spine = spine_of(stripe)?;
        let (mut hs1, mut hs2) = (BRepAdaptorSurface::default(), BRepAdaptorSurface::default());
        let (mut ref_or1, mut ref_or2) = (Orientation::Forward, Orientation::Forward);
        let mut ref_choix = 0;
        let tolesp = self.tolesp;

        // initialization of the stripe.
        stripe.change(|s| {
            s.reset()?;
            s.change_set_of_surf_data().clear();
            Ok::<(), Error>(())
        })?;

        self.stripe_orientations(&spine, &mut ref_or1, &mut ref_or2, &mut ref_choix)?;
        stripe.change(|s| {
            s.set_orientation_on_s(ref_or1, 1);
            s.set_orientation_on_s(ref_or2, 2);
            s.set_choix(ref_choix);
        });

        let mut w_last = 0.0;
        let mut intl = false;

        let nb_edges = spine.get().nb_edges();
        let periodic = spine.get().is_periodic();
        let mut current = CurrentElSpines::new();
        let w_start = spine.get().first_parameter();
        current.start(w_start, spine.get().d1(w_start)?, None);

        let mut ya_kpart = false;
        let mut iedgelastkpart = 0;

        let mut w_start_periodic = 0.0;
        let mut w_end_periodic = spine.get().last_parameter_of(nb_edges)?;
        let mut end_periodic = spine.get().d1(w_end_periodic)?;

        // Construction of particular cases.

        for iedge in 1..=nb_edges {
            self.conex_faces(&spine, iedge, &mut hs1, &mut hs2)?;

            if !kparticular(&spine, iedge, &hs1, &hs2)? {
                continue;
            }
            let mut intf = iedge == 1 && !periodic;
            intl = iedge == nb_edges && !periodic;
            let mut or1 = hs1.face().orientation();
            let mut or2 = hs2.face().orientation();
            next_side(&mut or1, &mut or2, ref_or1, ref_or2, ref_choix)?;
            let it1 = Domain::from_face(hs1.face())?;
            let it2 = Domain::from_face(hs2.face())?;
            let (as1, as2) = (hs1.to_surface(), hs2.to_surface());

            let sd = HSurfData::new(ChFiDSSurfData::new());
            let mut lsd: Vec<HSurfData> = Vec::new();

            spine.change(|s| {
                if let AnySpine::Chamf(c) = s {
                    c.repair(self.repaired);
                }
            });
            if !sd.change(|d| chfikpart::compute(dstr, d, &as1, &as2, or1, or2, &spine.get(), iedge))? {
            } else if !self.split_kpart(&sd, &mut lsd, &spine, iedge, &as1, &it1, &as2, &it2, &mut intf, &mut intl)? {
                lsd.clear();
            } else {
                iedgelastkpart = iedge;
            }
            if periodic {
                order_on_period(&mut lsd, &spine, ya_kpart, w_start_periodic, w_end_periodic, tolesp)?;
            }
            let mut li = Vec::new();
            for sd in &lsd {
                if simul {
                    self.simul_kpart(sd)?;
                }
                stripe.change(|s| s.change_set_of_surf_data().push(sd.clone()));
                if !simul {
                    li.push(sd.get().surf());
                }
                let mut w_first = sd.get().first_spine_param();
                w_last = sd.get().last_spine_param();
                if periodic {
                    w_first = in_period(w_first, w_start_periodic, w_end_periodic, tolesp)?;
                    w_last = in_period(w_last, w_start_periodic, w_end_periodic, tolesp)?;
                    if w_last <= w_first + tolesp {
                        w_last += spine.get().period()?;
                    }
                }
                let at_first = tgt_kp(&sd.get(), &spine, iedge, true)?;
                let at_last = tgt_kp(&sd.get(), &spine, iedge, false)?;

                // Determine the sections to approximate
                if !ya_kpart {
                    if periodic {
                        w_start_periodic = w_first;
                        w_end_periodic = w_start_periodic + spine.get().period()?;
                        w_last = elclib::in_period(w_last, w_start_periodic, w_end_periodic);
                        if w_last <= w_first + tolesp {
                            w_last += spine.get().period()?;
                        }
                        end_periodic = at_first;
                        spine.change(|s| {
                            s.set_first_parameter(w_start_periodic);
                            s.set_last_parameter(w_end_periodic);
                        });
                    } else if !intf || iedge > 1 {
                        // start section -> first KPart
                        // update of extension.
                        spine.change(|s| s.set_first_tgt(std_min(0.0, w_first)))?;
                        current.end(&spine, w_first, at_first, Some(sd))?;
                    }
                    ya_kpart = true;
                } else if w_first - current.first_parameter() > tolesp {
                    // section between two KPart
                    current.end(&spine, w_first, at_first, Some(sd))?;
                }
                current.start(w_last, at_last, Some(sd));
            }
            if !li.is_empty() {
                bind(&mut self.my_evi_map, spine.get().edges(iedge)?, li);
            }
        }

        if !intl || iedgelastkpart < nb_edges {
            // section last KPart(or start of the spine) -> End of the spine.
            // update of the extension.

            if periodic {
                if w_end_periodic - w_last > tolesp {
                    current.set_last(w_end_periodic, end_periodic);
                    if !ya_kpart {
                        current.set_periodic();
                    }
                    current.append_to(&spine)?;
                }
            } else {
                let w_end = spine.get().last_parameter()?;
                let at_last = spine.get().d1(w_end)?;
                let w_tgt = std_max(spine.get().last_parameter_of(nb_edges)?, w_last);
                spine.change(|s| s.set_last_tgt(w_tgt))?;
                let w_end = spine.get().last_parameter()?;
                if w_end - w_last > tolesp {
                    current.set_last(w_end, at_last);
                    current.append_to(&spine)?;
                }
            }
        }

        // The distances of a chamfer are measured from the curve of the elementary spine.
        let near = match &*spine.get() {
            AnySpine::Chamf(c) if self.repaired => Some(NearEdges { within: tolesp, reach: c.reach() }),
            _ => None,
        };
        for els in spine.get().el_spines() {
            perform_el_spine(&mut els.clone(), &mut spine.clone(), self.my_conti, tolesp, false, near)?;
        }
        if spine.get().mode() == ChamfMode::ConstThroatWithPenetrationChamfer {
            for els in spine.get().offset_el_spines() {
                perform_el_spine(&mut els.clone(), &mut spine.clone(), self.my_conti, tolesp, true, near)?;
            }
        }
        spine.change(|s| s.set_split_done(true));
        Ok(())
    }

    /// `ChFi3d_Builder::PerformSetOfKGen`, ChFi3d_Builder_2.cxx line 3370: the surfaces along the elementary spines, then
    /// those that are twisted once more as a filling, and the tolerances of the points between them.
    /// C++ defaults: `simul = false`.
    pub fn perform_set_of_kgen(&mut self, stripe: &mut HStripe, simul: bool) -> Result<()> {
        let spine = spine_of(stripe)?;
        let el_spines = spine.get().el_spines().to_vec();
        for els in &el_spines {
            self.perform_set_of_surf_on_el_spine(els, stripe, simul)?;
        }
        if simul {
            return Ok(());
        }
        let seq_surf = stripe.get().set_of_surf_data().to_vec();
        // It is attempted to reprocess the squares that bore.
        for i in 0..seq_surf.len() {
            self.fill_twisted(&spine, &seq_surf, i)?;
        }
        // The tolerance of points is updated.
        let len = seq_surf.len();
        let last = if spine.get().is_periodic() { len } else { len.saturating_sub(1) };
        for i in 0..last {
            self.join_points(&seq_surf[i], &seq_surf[(i + 1) % len])?;
        }
        // The connections edge/new faces are updated.
        for els in &el_spines {
            self.connect_edges(&spine, els, &seq_surf)?;
        }
        Ok(())
    }

    /// The part of `PerformSetOfKGen` for one surface: when the walk has twisted it, a filling between its neighbors
    /// takes its place.
    fn fill_twisted(&mut self, spine: &HSpine, seq_surf: &[HSurfData], i: usize) -> Result<()> {
        // For the moment only the surfaces where the twist is
        // detected at the path are corrected, it is necessary to control
        // more subtly the ugly traces (size, curvature, inflexion... )
        let cur = seq_surf[i].get();
        let tw = [cur.twist_on_s1(), cur.twist_on_s2()];
        if tw == [false; 2] {
            return Ok(());
        }
        let hds = self.hds();
        let dstr = hds.ds();
        let periodic = spine.get().is_periodic();
        let len = seq_surf.len();
        let prevsd = if i > 0 { seq_surf.get(i - 1) } else { seq_surf.last().filter(|_| periodic) };
        let nextsd = if i + 1 < len { seq_surf.get(i + 1) } else { seq_surf.first().filter(|_| periodic) };

        // It is decided (fairly at random) if the extended surface is ready for the filling.
        let at = |first, ons| *cur.vertex(first, ons).point();
        let ddeb = at(true, 1).distance(&at(true, 2));
        let dfin = at(false, 1).distance(&at(false, 2));
        for ons in [1, 2] {
            let possible = at(true, ons).distance(&at(false, ons)) < 2.0 * (ddeb + dfin);
            if tw[ons as usize - 1] && !possible {
                spine.change(|s| s.set_error_status(ErrorStatus::TwistedSurface));
                return Err(Error::Construction("adjustment by reprocessing the non-written points"));
            }
        }

        // A contour of filling is constructed
        let mut cursd = seq_surf[i].clone();
        let mut pcs = [None, None];
        let mut faces = [Face::default(), Face::default()];
        let mut surfs = [BRepAdaptorSurface::default(), BRepAdaptorSurface::default()];
        for ons in [1, 2] {
            let k = ons as usize - 1;
            pcs[k] = cur.interference(ons).p_curve_on_face().cloned();
            faces[k] = topods::face(&dstr.shape(cur.index(ons), true))?;
            surfs[k].initialize(&faces[k], true)?;
        }
        let ssurfs = [surfs[0].to_surface(), surfs[1].to_surface()];
        // `None` for a side that is only a point.
        let mut bon: [Option<HBoundary>; 2] = [None, None];
        for ons in [1, 2] {
            let k = ons as usize - 1;
            if !tw[k] {
                let pc = pcs[k].as_ref().ok_or(null("PerformSetOfKGen: no pcurve"))?;
                bon[k] = Some(mkbound_curve(&ssurfs[k], pc, self.tolapp3d, 2.0e-4, false)?);
                continue;
            }
            // It is checked if there are presentable neighbors
            let (Some(prevsd), Some(nextsd)) = (prevsd, nextsd) else {
                return Err(self.no_neighbor(spine, ons));
            };
            let twisted = |sd: &HSurfData| if ons == 1 { sd.get().twist_on_s1() } else { sd.get().twist_on_s2() };
            if twisted(prevsd) || twisted(nextsd) {
                return Err(self.no_neighbor(spine, ons));
            }
            let samesurf =
                prevsd.get().index(ons) == cur.index(ons) && nextsd.get().index(ons) == cur.index(ons);
            bon[k] = self.boundary_between(prevsd, &cur, nextsd, ons, samesurf, &ssurfs[k], &mut pcs[k])?;
        }

        // The parameters of neighbor traces are updated, so
        // straight lines uv are pulled.
        let (Some(prevsd), Some(nextsd)) = (prevsd, nextsd) else {
            return Err(null("PerformSetOfKGen: a neighbor"));
        };
        let line_uv = |sd: &ChFiDSSurfData, isfirst: bool| -> Result<HBoundary> {
            let p1 = end_on_surf(sd.interference_on_s1(), isfirst)?;
            let p2 = end_on_surf(sd.interference_on_s2(), isfirst)?;
            mkbound_geom(&surface_in_ds(dstr, sd.surf())?, &p1, &p2, self.tolapp3d, 2.0e-4, false)
        };
        let bdeb = line_uv(&prevsd.get(), false)?;
        let bfin = line_uv(&nextsd.get(), true)?;

        let mut fil = ConstrainedFilling::new(11, 20);
        match &bon {
            [None, Some(bon2)] => fil.init3(bon2, &bfin, &bdeb, true)?,
            [Some(bon1), None] => fil.init3(bon1, &bfin, &bdeb, true)?,
            [Some(bon1), Some(bon2)] => fil.init4(bon1, &bfin, bon2, &bdeb, true)?,
            [None, None] => return Err(null("PerformSetOfKGen: Bon2")),
        }

        let [mut pc1, mut pc2] = pcs;
        reparam_pcurv(0.0, 1.0, &mut pc1)?;
        reparam_pcurv(0.0, 1.0, &mut pc2)?;
        let mut newsurf = fil.surface()?;
        let pointuon1 = bon[0].is_none();
        if pointuon1 {
            Arc::make_mut(&mut newsurf).v_reverse(); // we return to direction 1 from  2;
        }
        let or = faces[if pointuon1 { 1 } else { 0 }].orientation();
        self.done = self.complete_data_of_surface(
            &mut cursd,
            &newsurf,
            &ssurfs[0],
            pc1.as_ref(),
            &ssurfs[1],
            pc2.as_ref(),
            or,
            !pointuon1,
            false,
            false,
            false,
            false,
        )?;
        cursd.change(|d| {
            if pointuon1 {
                d.change_index_of_s1(0);
            } else if bon[1].is_none() {
                d.change_index_of_s2(0);
            }
        });
        for ons in [1, 2] {
            if tw[ons as usize - 1] {
                let (deb, fin) = (*cursd.get().vertex(true, ons).point(), *cursd.get().vertex(false, ons).point());
                prevsd.change(|d| d.change_vertex(false, ons).set_point(deb));
                nextsd.change(|d| d.change_vertex(true, ons).set_point(fin));
            }
        }
        Ok(())
    }

    /// The error of `PerformSetOfKGen` for a twisted side without good neighbors. The C++ sets the status for the first
    /// side only.
    fn no_neighbor(&self, spine: &HSpine, ons: i32) -> Error {
        if ons == 1 {
            spine.change(|s| s.set_error_status(ErrorStatus::TwistedSurface));
        }
        Error::Construction("adjustment by reprocessing the non-written points: no neighbor")
    }

    /// The side of a filling that joins the traces of the two neighbors: `None` when these meet in a point, where they are
    /// then cut and `pc` is taken away.
    fn boundary_between(
        &self,
        prevsd: &HSurfData,
        cur: &ChFiDSSurfData,
        nextsd: &HSurfData,
        ons: i32,
        samesurf: bool,
        s: &SurfaceAdaptor,
        pc: &mut Option<HCurve2d>,
    ) -> Result<Option<HBoundary>> {
        let (prev, next) = (prevsd.get(), nextsd.get());
        let (previntf, nextintf) = (prev.interference(ons), next.interference(ons));
        let prevpar = previntf.last_parameter();
        let nextpar = nextintf.first_parameter();
        let no_pcurve = null("PerformSetOfKGen: no pcurve");
        if samesurf {
            // It is checked if it is possible to intersect traces of neighbors
            // to create a sharp end.
            let (mut nprevpar, mut nnextpar) = (0.0, 0.0);
            let p2d = Pnt2d::default();
            if int_traces(
                prevsd, prevpar, &mut nprevpar, ons, 1, nextsd, nextpar, &mut nnextpar, ons, -1, &p2d, false, true,
            )? {
                prevsd.change(|d| d.change_interference(ons).set_last_parameter(nprevpar));
                nextsd.change(|d| d.change_interference(ons).set_first_parameter(nnextpar));
                *pc = None;
                return Ok(None);
            }
            let deb = previntf.p_curve_on_face().ok_or(no_pcurve.clone())?.d1(prevpar)?;
            let fin = nextintf.p_curve_on_face().ok_or(no_pcurve)?.d1(nextpar)?;
            return Ok(Some(mkbound_vec2d(s, pc, -1, &deb.p, &deb.d1, 1, &fin.p, &fin.d1, self.tolapp3d, 2.0e-4)?));
        }
        // here the base is on 3D tangents of neighbors.
        let dstr = self.my_ds.ds();
        let no_curve = null("PerformSetOfKGen: no curve");
        let mut vdeb = dstr.curve(previntf.line_index()).curve().ok_or(no_curve.clone())?.d1(prevpar)?.d1;
        let mut vfin = dstr.curve(nextintf.line_index()).curve().ok_or(no_curve)?.d1(nextpar)?.d1;
        let intf = cur.interference(ons);
        let pcurve = pc.clone().ok_or(no_pcurve)?;
        let pdeb = pcurve.value(intf.first_parameter())?;
        let pfin = pcurve.value(intf.last_parameter())?;
        Ok(Some(mkbound_vec(s, pc, -1, &pdeb, &mut vdeb, 1, &pfin, &mut vfin, self.tolapp3d, 2.0e-4)?))
    }

    /// The part of `PerformSetOfKGen` for the points between two surfaces: both surfaces take the arc that one of them
    /// has, and the tolerance of all that meets there.
    fn join_points(&self, cursd: &HSurfData, nextsd: &HSurfData) -> Result<()> {
        let (cur, next) = (cursd.get(), nextsd.get());
        for ons in [1, 2] {
            let index = |sd: &ChFiDSSurfData| if sd.is_on_curve(ons) { sd.index_of_c(ons) } else { sd.index(ons) };
            let (curs, nexts) = (index(&cur), index(&next));
            let mut curp = cur.vertex(false, ons).clone();
            let mut nextp = next.vertex(true, ons).clone();
            let tol = std_max(curp.tolerance(), nextp.tolerance());

            if !curp.is_on_arc() && nextp.is_on_arc() {
                curp = nextp.clone();
                if curs == nexts && !next.is_on_curve(ons) {
                    // Case when it is not possible to pass along the border without leaving
                    change_transition(&nextp, &mut curp, curs, &self.my_ds)?;
                }
            } else if curp.is_on_arc() && !nextp.is_on_arc() {
                nextp = curp.clone();
                if curs == nexts && !cur.is_on_curve(ons) {
                    change_transition(&curp, &mut nextp, curs, &self.my_ds)?;
                }
            }

            curp.set_tolerance(tol);
            nextp.set_tolerance(tol);
            cursd.change(|d| *d.change_vertex(false, ons) = curp);
            nextsd.change(|d| *d.change_vertex(true, ons) = nextp);
        }

        let dstr = self.my_ds.ds();
        let mut boxes = [BndBox::default(), BndBox::default()];
        for (ons, b) in [1, 2].into_iter().zip(&mut boxes) {
            enlarge_box_at(cursd.get().vertex(false, ons), &self.my_ef_map, b)?;
        }
        let [b1, b2] = &mut boxes;
        enlarge_box_by_surf_data(dstr, None, cursd, b1, b2, false)?;
        enlarge_box_by_surf_data(dstr, None, nextsd, b1, b2, true)?;
        for (ons, b) in [1, 2].into_iter().zip(&boxes) {
            let tol = box_diag(b)?;
            cursd.change(|d| d.change_vertex(false, ons).set_tolerance(tol));
            nextsd.change(|d| d.change_vertex(true, ons).set_tolerance(tol));
        }
        Ok(())
    }

    /// The part of `PerformSetOfKGen` for one elementary spine: which edges of the contour each surface comes from.
    fn connect_edges(&mut self, spine: &HSpine, els: &HElSpine, seq_surf: &[HSurfData]) -> Result<()> {
        let sp = spine.get();
        let periodic = sp.is_periodic();
        let tolesp = self.tolesp;
        let curhels = els.get();
        let wf = curhels.first_parameter();
        let wl = curhels.last_parameter();
        let nbed = sp.nb_edges();
        let period = if periodic { sp.period()? } else { 0.0 };
        let (i_f, mut i_l);
        if periodic {
            let nwf = elclib::in_period(wf, -tolesp, period - tolesp);
            i_f = sp.index(nwf, true)?;
            let nwl = elclib::in_period(wl, tolesp, period + tolesp);
            i_l = sp.index(nwl, false)?;
            if nwl < nwf + tolesp {
                i_l += nbed;
            }
        } else {
            i_f = sp.index(wf, true)?;
            i_l = sp.index(wl, false)?;
        }
        let on_period = |i: i32| if periodic { (i - 1) % nbed + 1 } else { i };
        // Where the edges meet, on the elementary spine.
        let mut wv = Vec::new();
        for i in i_f..i_l {
            let mut wi = sp.last_parameter_of(on_period(i))?;
            if periodic {
                wi = elclib::in_period(wi, wf, wf + period);
            }
            let pv = sp.value(wi)?;
            let ext = LocateExtPC::new(&pv, &*curhels, wi, 1.0e-8)?;
            wv.push(if ext.is_done() { ext.point()?.parameter() } else { wi });
        }
        if i_f > i_l {
            return Ok(());
        }
        for cursd in seq_surf {
            let cursd = cursd.get();
            let fp = cursd.first_spine_param();
            let lp = cursd.last_spine_param();
            if lp < wf + tolesp || fp > wl - tolesp {
                continue;
            }
            // The first and the last edge below the surface: at most the one before the last.
            let up_to = |below: &dyn Fn(f64) -> bool| {
                let j = wv.iter().position(|&w| below(w)).unwrap_or(wv.len().saturating_sub(1));
                i_f + j as i32
            };
            let jf = up_to(&|w| fp < w - tolesp);
            let jl = up_to(&|w| lp < w + tolesp);
            for j in jf..=jl {
                let ej = sp.edges(on_period(j))?;
                match self.my_evi_map.change_seek(ej) {
                    Some(l) => l.push(cursd.surf()),
                    None => {
                        self.my_evi_map.add(ej, vec![cursd.surf()]);
                    }
                }
            }
        }
        Ok(())
    }

    /// `ChFi3d_Builder::PerformSetOfSurf`, ChFi3d_Builder_2.cxx line 3954.
    /// C++ defaults: `simul = false`.
    pub fn perform_set_of_surf(&mut self, stripe: &mut HStripe, simul: bool) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();

        let sp = spine_of(stripe)?;
        let si = solid_index(&sp, dstr, &mut self.my_eso_map, &mut self.my_esh_map)?;
        stripe.change(|s| s.set_solid_index(si));
        if !sp.get().split_done() {
            self.perform_set_of_kpart(stripe, simul)?;
        }

        self.perform_set_of_kgen(stripe, simul)?;

        if !simul {
            make_extremities(stripe, dstr, &self.my_ef_map, self.tolapp3d, self.tol2d)?;
        }
        Ok(())
    }
}

/// `It1` and `It2`: the domains of the two faces.
fn domains(s1: &Support, s2: &Support) -> Result<(HDomain, HDomain)> {
    Ok((Domain::from_face(s1.hs.face())?, Domain::from_face(s2.hs.face())?))
}

/// `SD->ChangeIndexOfS1(DStr.AddShape(HS1->Face()))`, and the same for the second side.
fn set_indices_of_faces(dstr: &DataStructure, sd: &HSurfData, s1: &Support, s2: &Support) {
    let i1 = dstr.add_shape(s1.hs.face());
    let i2 = dstr.add_shape(s2.hs.face());
    sd.change(|d| {
        d.change_index_of_s1(i1);
        d.change_index_of_s2(i2);
    });
}

/// `HC->Edge()`.
fn edge_of(hc: &Option<HArc>) -> Result<&Edge> {
    hc.as_ref().and_then(|a| a.edge()).ok_or(null("PerformSetOfSurfOnElSpine: no obstacle"))
}

/// `CurrentHE` and `CurrentOffsetHE` of `PerformSetOfKPart`: the elementary spine that is being made, and its offset, which
/// always get the same ends.
struct CurrentElSpines([HElSpine; 2]);

impl CurrentElSpines {
    fn new() -> Self {
        Self([HElSpine::default(), HElSpine::default()])
    }

    fn first_parameter(&self) -> f64 {
        self.0[0].get().first_parameter()
    }

    /// The start of the spine, behind the surface `previous`.
    fn start(&self, w: f64, (p, t): (Pnt, Vec3), previous: Option<&HSurfData>) {
        for he in &self.0 {
            he.change(|h| {
                h.set_first_parameter(w);
                h.set_first_point_and_tgt(p, t);
                if previous.is_some() {
                    h.set_previous(previous.cloned());
                }
            });
        }
    }

    fn set_last(&self, w: f64, (p, t): (Pnt, Vec3)) {
        for he in &self.0 {
            he.change(|h| {
                h.set_last_parameter(w);
                h.set_last_point_and_tgt(p, t);
            });
        }
    }

    fn set_periodic(&self) {
        for he in &self.0 {
            he.change(|h| h.set_periodic(true));
        }
    }

    fn append_to(&self, spine: &HSpine) -> Result<()> {
        let [he, offset] = &self.0;
        spine.change(|s| s.append_el_spine(he))?;
        spine.change(|s| s.append_offset_el_spine(offset));
        Ok(())
    }

    /// Ends the spine before the surface `next`, gives it to the contour and begins a new one.
    fn end(&mut self, spine: &HSpine, w: f64, at: (Pnt, Vec3), next: Option<&HSurfData>) -> Result<()> {
        self.set_last(w, at);
        self.append_to(spine)?;
        for he in &self.0 {
            he.change(|h| h.set_next(next.cloned()));
        }
        *self = Self::new();
        Ok(())
    }
}

/// The part of `PerformSetOfKPart` for a periodic contour: the surfaces of one edge arrive in disorder.
fn order_on_period(
    lsd: &mut [HSurfData],
    spine: &HSpine,
    ya_kpart: bool,
    mut wfp: f64,
    mut wlp: f64,
    tolesp: f64,
) -> Result<()> {
    let period = spine.get().period()?;
    if let Some(first_sd) = lsd.first().filter(|_| !ya_kpart) {
        wfp = in_period(first_sd.get().first_spine_param(), wfp, wlp, tolesp)?;
        wlp = wfp + period;
    }
    for j in 0..lsd.len() {
        let j_sd = lsd[j].clone();
        for k in j + 1..lsd.len() {
            let k_sd = lsd[k].clone();
            let jwf = in_period(j_sd.get().first_spine_param(), wfp, wlp, tolesp)?;
            let kwf = in_period(k_sd.get().first_spine_param(), wfp, wlp, tolesp)?;
            if kwf < jwf {
                lsd[j] = k_sd;
                lsd[k] = j_sd.clone();
            }
        }
    }
    Ok(())
}
