// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_6.cxx`: the approximation of a line of contacts, and its simulation.

use std::rc::Rc;

use occt_approx2::geomlib::extend_surf_by_length;
use occt_blend::blend::{
    BlendCurvPointFuncInv, BlendFuncInv, BlendFunction, BlendPoint, BlendRstRstFunction, BlendSurfCurvFuncInv,
    BlendSurfPointFuncInv, BlendSurfRstFunction,
};
use occt_blend::chfids::{ChFiDSCommonPoint, ChFiDSMap, ChamfMode, HElSpine, HSpine, HSurfData};
use occt_blend::linear::{std_max, std_min};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, SurfaceAdaptor};
use occt_bspl::bsplclib;
use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geomfill::sweep_approx::ApproxSweepFunction;
use occt_geom::{
    BSplineSurface, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomSurface, HCurve, HSurface, Surface,
};
use occt_gp::{precision, Dir2d, Pnt2d, Vec2d};
use occt_int2d::GInter;
use occt_math::Vector;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{top_exp, topods, Edge, Face, MapOfShape, Orientation, Shape, Vertex};
use occt_topopebrep::ds;

use super::builder::MOST_PIECES;
use super::builder_0::{check_same_parameter, fil_common_point, same_parameter, trsf_trans};
use super::unchecked;
use super::Builder;
use crate::brep_blend::app_surface::AppSurface;
use crate::brep_blend::{
    AppFunc, AppFuncRst, AppFuncRstRst, Extremity, HArc, HDomain, Line, RstRstLineBuilder, SurfRstLineBuilder, Walking,
};
use crate::error::{Error, Result};

/// A handle that the C++ uses without a look whether it is null.
fn there<T>(h: Option<T>, what: &'static str) -> Result<T> {
    h.ok_or(Error::NoSuchObject(what))
}

/// The parameter on the guide of a section of the line, from 1.
fn guide_parameter(lin: &Line, index: usize) -> Result<f64> {
    Ok(lin.point(index)?.parameter())
}

/// `SearchIndex`, ChFi3d_Builder_6.cxx line 94: the first section of the line that is not before a parameter.
pub(super) fn search_index(value: f64, lin: &Line) -> Result<usize> {
    let mut ind = 1;
    while ind < lin.nb_points() && guide_parameter(lin, ind)? < value {
        occt_parallel::tick();
        ind += 1;
    }
    Ok(ind)
}

/// `nbedconnex`, ChFi3d_Builder_6.cxx line 107: the number of different shapes in a list.
pub(super) fn nbedconnex(l: &[Shape]) -> usize {
    l.iter().enumerate().filter(|(i, s)| !l.iter().take(*i).any(|t| s.is_same(t))).count()
}

/// `IsVois`, ChFi3d_Builder_6.cxx line 132: whether a chain of edges leads from an edge to a vertex. Each vertex with
/// more than two edges on the way counts, up to `profmax`.
pub(super) fn is_vois(
    e: &Edge,
    vref: &Vertex,
    ve_map: &ChFiDSMap,
    done: &mut MapOfShape,
    prof: i32,
    profmax: i32,
) -> Result<bool> {
    if prof > profmax || done.contains(e) {
        return Ok(false);
    }
    let (v1, v2) = top_exp::vertices(e, false);
    if vref.is_same(&v1) || vref.is_same(&v2) {
        return Ok(true);
    }
    done.add(e);
    let l1 = ve_map.find_from_key(&v1)?;
    // The number of edges at the first vertex counts for the second one too.
    let next = if nbedconnex(l1) <= 2 { prof } else { prof + 1 };
    for l in [l1, ve_map.find_from_key(&v2)?] {
        for cur_e in l {
            if is_vois(&topods::edge(cur_e)?, vref, ve_map, done, next, profmax)? {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// `IsObst`, ChFi3d_Builder_6.cxx line 195: whether the edge that a walk ended on is far from the end of the spine.
pub(super) fn is_obst(cp: &ChFiDSCommonPoint, vref: &Vertex, ve_map: &ChFiDSMap) -> Result<bool> {
    if !cp.is_on_arc() {
        return Ok(false);
    }
    Ok(!is_vois(cp.arc()?, vref, ve_map, &mut MapOfShape::new(), 0, 4)?)
}

/// `CompParam`, ChFi3d_Builder_6.cxx line 209: where a pcurve of the fillet meets a restriction of the face. Gives
/// `(parc, ptg)`.
pub(super) fn comp_param(carc: &Geom2dAdaptorCurve, ctg: &HCurve2d, prefarc: f64, preftg: f64) -> Result<(f64, f64)> {
    // (1) The parameters may be good already, when the pcurves have the parameters of the spine.
    let point = carc.value(prefarc)?;
    let distini = point.distance(&ctg.value(preftg)?);
    if distini <= precision::p_confusion() {
        return Ok((prefarc, preftg));
    }
    // (2) Intersection.
    let mut found = None;
    let mut intersection = GInter::new();
    let tol = precision::p_intersection();
    intersection.perform(&Geom2dAdaptorCurve::new(ctg)?, carc, tol, tol)?;
    if intersection.is_done() {
        let mut dist = precision::infinite();
        for p in intersection.points() {
            let (p1, p2) = (p.param_on_first(), p.param_on_second());
            if (prefarc - p2).abs() < dist {
                dist = (prefarc - p2).abs();
                found = Some((p2, p1));
            }
        }
    }
    if let Some(at) = found {
        return Ok(at);
    }
    // (3) Projection. There may be none when a vertex lies at the end of the spine.
    let projector = ProjectPointOnCurve2d::init(&point, ctg, ctg.first_parameter(), ctg.last_parameter())?;
    if projector.nb_points() > 0 && projector.lower_distance()? < distini {
        Ok((prefarc, projector.lower_distance_parameter()?))
    } else {
        Ok((prefarc, preftg))
    }
}

/// `CompBlendPoint`, ChFi3d_Builder_6.cxx line 310: the section where the surface shrinks to a vertex. `None` without a
/// pcurve.
pub(super) fn comp_blend_point(v: &Vertex, e: &Edge, w: f64, f1: &Face, f2: &Face) -> Result<Option<BlendPoint>> {
    let p3d = brep_tool::pnt(v);
    let on = |f: &Face| -> Result<Option<Pnt2d>> {
        let param = brep_tool::parameter_on_face(v, e, f)?;
        let pc = brep_tool::curve_on_surface(e, f).0;
        Ok(pc.map(|pc| pc.value(param)).transpose()?)
    };
    let Some(p1) = on(f1)? else { return Ok(None) };
    let Some(p2) = on(f2)? else { return Ok(None) };
    let mut bp = BlendPoint::default();
    bp.set_value_ss(p3d, p3d, w, p1.x(), p1.y(), p2.x(), p2.y());
    Ok(Some(bp))
}

/// `UpdateLine`, ChFi3d_Builder_6.cxx line 346: moves the ends of a line to its first or last section, after others were
/// taken away.
pub(super) fn update_line(line: &mut Line, isfirst: bool) -> Result<()> {
    let bp = *line.point(if isfirst { 1 } else { line.nb_points() })?;
    let tguide = bp.parameter();
    // The C++ calls the `SetValue` of a point on a curve: V becomes the parameter on the guide.
    let end = |p, (u, v): (f64, f64)| {
        let mut be = Extremity::default();
        be.set_value_on_curve(p, u, v, precision::confusion());
        be
    };
    if isfirst {
        if line.start_point_on_first().parameter_on_guide() < tguide {
            let be = end(bp.point_on_s1(), bp.parameters_on_s1()?);
            line.set_start_points(be, line.start_point_on_second().clone());
        }
        if line.start_point_on_second().parameter_on_guide() < tguide {
            let be = end(bp.point_on_s2(), bp.parameters_on_s2()?);
            line.set_start_points(line.start_point_on_first().clone(), be);
        }
    } else {
        if line.end_point_on_first().parameter_on_guide() > tguide {
            let be = end(bp.point_on_s1(), bp.parameters_on_s1()?);
            line.set_end_points(be, line.end_point_on_second().clone());
        }
        if line.end_point_on_second().parameter_on_guide() > tguide {
            let be = end(bp.point_on_s2(), bp.parameters_on_s2()?);
            line.set_end_points(line.end_point_on_first().clone(), be);
        }
    }
    Ok(())
}

/// `ChFi3d_FilCommonPoint` for an end of the line on its first or second side: the point becomes a vertex of the surface
/// on the side `on_s`.
pub(crate) fn fil_vertex(data: &HSurfData, lin: &Line, start: bool, side: i32, on_s: i32, tol: f64) -> Result<()> {
    let (sp, trans) = match (start, side) {
        (true, 1) => (lin.start_point_on_first(), lin.transition_on_s1()?),
        (true, _) => (lin.start_point_on_second(), lin.transition_on_s2()?),
        (false, 1) => (lin.end_point_on_first(), lin.transition_on_s1()?),
        (false, _) => (lin.end_point_on_second(), lin.transition_on_s2()?),
    };
    data.change(|d| fil_common_point(sp, trans, start, d.change_vertex(start, on_s), tol))
}

/// A line in the parameters of a surface between two of its corners.
fn line_between(p: Pnt2d, q: Pnt2d) -> HCurve2d {
    let dir: Dir2d = unchecked::dir2d(&Vec2d::from_points(&p, &q));
    Curve2d::Line(Line2d::from_pnt_dir(p, dir)).into()
}

/// Which side of the approximation lies on which support, and what the caller knows of its ends.
struct Side<'a> {
    s: &'a SurfaceAdaptor,
    /// 1 for the first support, 2 for the second.
    on_s: i32,
    /// The curve of the approximation, from 1.
    ion: usize,
    /// The U of the isoparametric curve.
    uon: f64,
    tol: f64,
    /// The vertices of the first and the last end are known already.
    known: (bool, bool),
}

/// How a walk ends on the two supports, at its start or at its end.
#[derive(Default)]
struct WalkEnd {
    /// The walk ended on an edge of the face.
    arc: [bool; 2],
    /// No face follows behind that edge.
    cas: [bool; 2],
    continue_failed: bool,
    /// The last section lies inside a face.
    dead: bool,
}

impl Builder {
    /// `ChFi3d_Builder::CompleteData`, ChFi3d_Builder_6.cxx line 395: puts a surface that a filling made into the data
    /// structure, with its curves and vertices. A side without a pcurve has no curve in space.
    pub fn complete_data_of_surface(
        &mut self,
        data: &mut HSurfData,
        surfcoin: &HSurface,
        s1: &SurfaceAdaptor,
        pc1: Option<&HCurve2d>,
        s2: &SurfaceAdaptor,
        pc2: Option<&HCurve2d>,
        or: Orientation,
        on1: bool,
        gd1: bool,
        gd2: bool,
        gf1: bool,
        gf2: bool,
    ) -> Result<bool> {
        let hds = self.hds();
        let dstr = hds.ds();
        let isurf = dstr.add_surface(&ds::Surface::new(Some(surfcoin.clone()), self.tolapp3d));
        data.change(|d| d.change_surf(isurf));

        let (u_first, u_last, v_first, v_last) = surfcoin.bounds();
        for (known, first, on_s, u, v) in [
            (gd1, true, 1, u_first, v_first),
            (gd2, true, 2, u_first, v_last),
            (gf1, false, 1, u_last, v_first),
            (gf2, false, 2, u_last, v_last),
        ] {
            if !known {
                let p = surfcoin.d0(u, v)?;
                data.change(|d| d.change_vertex(first, on_s).set_point(p));
            }
        }

        let mut orsurf = or;
        let w = 0.5 * (u_first + u_last);
        let mut tolreached = 1.0e-5;
        // The second side keeps the pcurve of the first one when it has none.
        let mut c2dtrim: Option<HCurve2d> = None;
        for (on_s, s, pc, v) in [(1, s1, pc1, v_first), (2, s2, pc2, v_last)] {
            let crv3d: Option<HCurve> = if pc.is_some() { Some(surfcoin.v_iso(v)?.into()) } else { None };
            let p_curve_on_surf = line_between(Pnt2d::new(u_first, v), Pnt2d::new(u_last, v));
            let mut tra = Orientation::Forward;
            if let (Some(pc), Some(crv3d)) = (pc, &crv3d) {
                let hc = GeomAdaptorCurve::new(crv3d)?.into();
                c2dtrim = Some(Curve2d::Trimmed(TrimmedCurve2d::new(pc.clone(), u_first, u_last, true, true)?).into());
                same_parameter(&hc, &mut c2dtrim, s, self.tolapp3d, &mut tolreached)?;
                let uv = there(c2dtrim.as_ref(), "ChFi3d_Builder::CompleteData: no pcurve")?.value(w)?;
                let on_face = s.d1(uv.x(), uv.y())?;
                let nf = on_face.d1u.crossed(&on_face.d1v);
                let on_surf = surfcoin.d1(w, v)?;
                let ns = on_surf.d1u.crossed(&on_surf.d1v);
                if on_s == 1 {
                    if nf.dot(&ns) > 0.0 {
                        tra = Orientation::Reversed;
                    } else if on1 {
                        orsurf = orsurf.reverse();
                    }
                } else if nf.dot(&ns) < 0.0 {
                    tra = Orientation::Reversed;
                    if !on1 {
                        orsurf = orsurf.reverse();
                    }
                }
            }
            let index_of_curve = dstr.add_curve(&mut ds::Curve::new(crv3d, tolreached, false));
            data.change(|d| {
                let fint = d.change_interference(on_s);
                fint.set_first_parameter(u_first);
                fint.set_last_parameter(u_last);
                fint.set_interference(index_of_curve, tra, c2dtrim.clone(), Some(p_curve_on_surf));
            });
        }
        data.change(|d| *d.change_orientation() = orsurf);
        Ok(true)
    }

    /// `ChFi3d_Builder::CompleteData`, ChFi3d_Builder_6.cxx line 516: approximates the sections of a blend between two
    /// faces by a surface, and stores it.
    /// C++ defaults: `reversed = false`.
    pub fn complete_data(
        &mut self,
        data: &mut HSurfData,
        func: &mut dyn BlendFunction,
        lin: &mut Option<Rc<Line>>,
        s1: &SurfaceAdaptor,
        s2: &SurfaceAdaptor,
        or1: Orientation,
        gd1: bool,
        gd2: bool,
        gf1: bool,
        gf2: bool,
        reversed: bool,
    ) -> Result<bool> {
        let walked = there(lin.clone(), "ChFi3d_Builder::CompleteData: no line")?;
        let mut line = (*walked).clone();
        let mut the_func = AppFunc::new(&mut line, func, self.tolapp3d, 1.0e-5)?;
        let stored = {
            let approx = self.approximation(&mut the_func, &walked, 20, 5000)?;
            approx.is_done()
                && self.store_data(data, &approx, &walked, s1, s2, or1, gd1, gd2, gf1, gf2, reversed)?
        };
        // The function puts the sections that it computed between those of the walk.
        *lin = Some(Rc::new(line));
        Ok(stored)
    }

    /// `ChFi3d_Builder::CompleteData`, ChFi3d_Builder_6.cxx line 559: the same with a restriction as one support.
    pub fn complete_data_rst(
        &mut self,
        data: &mut HSurfData,
        func: &mut dyn BlendSurfRstFunction,
        lin: &mut Option<Rc<Line>>,
        s1: &SurfaceAdaptor,
        s2: &SurfaceAdaptor,
        or: Orientation,
        reversed: bool,
    ) -> Result<bool> {
        let walked = there(lin.clone(), "ChFi3d_Builder::CompleteData: no line")?;
        let mut line = (*walked).clone();
        let mut the_func = AppFuncRst::new(&mut line, func, self.tolapp3d, 1.0e-5)?;
        let stored = {
            let approx = self.approximation(&mut the_func, &walked, 11, 50)?;
            approx.is_done()
                && self.store_data(data, &approx, &walked, s1, s2, or, false, false, false, false, reversed)?
        };
        *lin = Some(Rc::new(line));
        Ok(stored)
    }

    /// `ChFi3d_Builder::CompleteData`, ChFi3d_Builder_6.cxx line 596: the same between two restrictions.
    pub fn complete_data_rst_rst(
        &mut self,
        data: &mut HSurfData,
        func: &mut dyn BlendRstRstFunction,
        lin: &mut Option<Rc<Line>>,
        s1: &SurfaceAdaptor,
        s2: &SurfaceAdaptor,
        or: Orientation,
    ) -> Result<bool> {
        let walked = there(lin.clone(), "ChFi3d_Builder::CompleteData: no line")?;
        let mut line = (*walked).clone();
        let mut the_func = AppFuncRstRst::new(&mut line, func, self.tolapp3d, 1.0e-5)?;
        let stored = {
            let approx = self.approximation(&mut the_func, &walked, 11, 50)?;
            approx.is_done()
                && self.store_data(data, &approx, &walked, s1, s2, or, false, false, false, false, false)?
        };
        *lin = Some(Rc::new(line));
        Ok(stored)
    }

    /// Is there a surface that keeps to all sections of a walk?
    fn can_follow(&self, func: &mut dyn BlendFunction, walked: &Line) -> Result<bool> {
        let mut line = walked.clone();
        let mut the_func = AppFunc::new(&mut line, func, self.tolapp3d, 1.0e-5)?;
        match self.approximation(&mut the_func, walked, 20, 5000) {
            Err(e @ Error::NotImplemented(_)) => Err(e),
            Err(_) => Ok(false),
            Ok(approx) => Ok(approx.is_done() && approx.tol_reached()?.0 <= self.tolapp3d),
        }
    }

    /// The `BRepBlend_AppSurface` of the three `CompleteData` above.
    fn approximation<'a>(
        &self,
        the_func: &'a mut dyn ApproxSweepFunction,
        lin: &Line,
        degmax: i32,
        segmax: i32,
    ) -> Result<AppSurface<'a>> {
        let segmax = if self.repaired { segmax.min(MOST_PIECES) } else { segmax };
        // A shorter piece than the tolerance does not bring the surface nearer.
        let shortest = if self.repaired { self.tolapp3d } else { 0.0 };
        let mut approx = AppSurface::new(
            the_func,
            guide_parameter(lin, 1)?,
            guide_parameter(lin, lin.nb_points())?,
            self.tolapp3d,
            1.0e-5,
            self.tolappangle,
            self.my_conti,
            degmax,
            segmax,
            shortest,
        )?;
        // The last piece takes what is left when there may be no more, however bad it fits.
        if self.repaired && approx.surf_v_knots()?.len() > MOST_PIECES as usize {
            approx.give_up();
        }
        Ok(approx)
    }

    /// `ChFi3d_Builder::StoreData`, ChFi3d_Builder_6.cxx line 631: puts an approximation into the data structure and
    /// into the `SurfData`. `false` when the normals vanish along the whole surface.
    /// C++ defaults: `reversed = false`.
    pub fn store_data(
        &mut self,
        data: &mut HSurfData,
        approx: &AppSurface<'_>,
        lin: &Rc<Line>,
        s1: &SurfaceAdaptor,
        s2: &SurfaceAdaptor,
        or1: Orientation,
        gd1: bool,
        gd2: bool,
        gf1: bool,
        gf2: bool,
        reversed: bool,
    ) -> Result<bool> {
        let (tolget3d, tolget2d) = approx.tol_reached()?;
        let tol_c1 = tolget3d + approx.tol_curve_on_surf(1)?;
        let tol_c2 = tolget3d + approx.tol_curve_on_surf(2)?;

        let hds = self.hds();
        let dstr = hds.ds();
        // The surface gets U in the size of its V, as if it were a square.
        let kv = approx.surf_v_knots()?;
        let larg = there(kv.last(), "ChFi3d_Builder::StoreData: no knots")? - there(kv.first(), "no knots")?;
        let mut kku = approx.surf_u_knots()?.to_vec();
        bsplclib::reparametrize(0.0, larg, &mut kku);
        let mut surf = BSplineSurface::new_rational(
            approx.surf_poles()?,
            approx.surf_weights()?,
            approx.surf_shape()?.3,
            &kku,
            kv,
            approx.surf_u_mults()?,
            approx.surf_v_mults()?,
            approx.u_degree()?,
            approx.v_degree()?,
            false,
            false,
        )?;

        // The extensions of the surface. A side that is a point is not extended.
        let length1 = data.get().first_extension_value();
        let length2 = data.get().last_extension_value();
        let eps = std_max(tolget3d, 2.0 * precision::confusion());
        let is_side = |j: i32| -> Result<bool> { Ok(surf.pole(1, j)?.distance(&surf.pole(surf.nb_u_poles(), j)?) > eps) };
        let ext1 = length1 > eps && is_side(1)?;
        let ext2 = length2 > eps && is_side(surf.nb_v_poles())?;
        if ext1 || ext2 {
            let mut a_bnd_surf: HSurface = Surface::BSpline(surf).into();
            if ext1 {
                extend_surf_by_length(&mut a_bnd_surf, length1, 1, false, false)?;
            }
            if ext2 {
                extend_surf_by_length(&mut a_bnd_surf, length2, 1, false, true)?;
            }
            surf = match &*a_bnd_surf {
                Surface::BSpline(s) => s.clone(),
                _ => return Err(Error::NoSuchObject("ChFi3d_Builder::StoreData: no B-spline surface")),
            };
        }
        // The corners of the surface where it is not extended.
        let (nu, nv) = (surf.nb_u_poles(), surf.nb_v_poles());
        if !ext1 {
            surf.set_pole(1, 1, lin.start_point_on_first().value());
            surf.set_pole(nu, 1, lin.start_point_on_second().value());
        }
        if !ext2 {
            surf.set_pole(1, nv, lin.end_point_on_first().value());
            surf.set_pole(nu, nv, lin.end_point_on_second().value());
        }
        let surf: HSurface = Surface::BSpline(surf).into();
        let isurf = dstr.add_surface(&ds::Surface::new(Some(surf.clone()), tolget3d));
        data.change(|d| d.change_surf(isurf));

        let (u_first, u_last, v_first, v_last) = surf.bounds();
        let (uon1, uon2, ion1, ion2) = if reversed { (u_last, u_first, 2, 1) } else { (u_first, u_last, 1, 2) };
        // Both curves have the bounds of the first pcurve.
        let mut bounds = None;
        let mut tols = [0.0; 2];
        for (side, tol) in [
            Side { s: s1, on_s: 1, ion: ion1, uon: uon1, tol: tol_c1, known: (gd1, gf1) },
            Side { s: s2, on_s: 2, ion: ion2, uon: uon2, tol: tol_c2, known: (gd2, gf2) },
        ]
        .iter()
        .zip(&mut tols)
        {
            *tol = store_side(dstr, data, approx, lin, &surf, side, &mut bounds, (v_first, v_last))?;
        }
        let [tol_c1, tol_c2] = tols;

        // The orientation of the surface in relation to that of the first face.
        let (sref, on_sref) = if reversed { (s2, 2) } else { (s1, 1) };
        let p_curve_on_face = data.get().interference(on_sref).p_curve_on_face().cloned();
        let p_curve_on_face = there(p_curve_on_face, "ChFi3d_Builder::StoreData: no pcurve")?;
        let delta = v_last - v_first;
        let mut denom = 2_i64;
        loop {
            occt_parallel::tick();
            let deltav = delta / denom as f64;
            let param = v_first + deltav;
            let puv = p_curve_on_face.value(param)?;
            let on_face = sref.d1(puv.x(), puv.y())?;
            let mut n1 = on_face.d1u.crossed(&on_face.d1v);
            if or1 == Orientation::Reversed {
                n1.reverse();
            }
            let on_surf = surf.d1(u_first, param)?;
            let n2 = on_surf.d1u.crossed(&on_surf.d1v);
            if n1.magnitude() <= tolget3d || n2.magnitude() <= tolget3d {
                // Where the surface is a point nearly everywhere, OCCT takes hundreds of millions of these steps, or never
                // ends because its divisor overflows.
                denom += 1.max(denom / 1000);
                if !(deltav.abs() > tolget2d.max(precision::p_confusion())) {
                    return Ok(false);
                }
                continue;
            }
            let or = if n1.dot(&n2) > 0.0 { Orientation::Forward } else { Orientation::Reversed };
            data.change(|d| *d.change_orientation() = or);
            break;
        }

        for (known, start, side, on_s, tol) in [
            (gd1, true, 1, ion1, tol_c1),
            (gf1, false, 1, ion1, tol_c1),
            (gd2, true, 2, ion2, tol_c2),
            (gf2, false, 2, ion2, tol_c2),
        ] {
            if !known {
                fil_vertex(data, lin, start, side, on_s as i32, tol)?;
            }
        }
        // Parameters on ElSpine
        let (first, last) = (guide_parameter(lin, 1)?, guide_parameter(lin, lin.nb_points())?);
        data.change(|d| {
            d.set_first_spine_param(first);
            d.set_last_spine_param(last);
        });
        Ok(true)
    }
}

/// The part of `StoreData` that fills the `SurfData` with what concerns one support. Gives the tolerance of the curve.
fn store_side(
    dstr: &ds::DataStructure,
    data: &HSurfData,
    approx: &AppSurface<'_>,
    lin: &Line,
    surf: &HSurface,
    side: &Side<'_>,
    bounds: &mut Option<(f64, f64)>,
    (v_first, v_last): (f64, f64),
) -> Result<f64> {
    let crv3d: HCurve = surf.u_iso(side.uon)?.into();
    let p_curve_on_surf: HCurve2d = Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(side.uon, 0.0), Dir2d::DY)).into();
    let p_curve_on_face: HCurve2d = Curve2d::BSpline(BSplineCurve2d::new(
        approx.curve2d_poles(side.ion)?.to_vec(),
        approx.curves2d_knots()?.to_vec(),
        approx.curves2d_mults()?.to_vec(),
        approx.curves2d_degree()?,
        false,
    )?)
    .into();
    let (par1, par2) = *bounds.get_or_insert((p_curve_on_face.first_parameter(), p_curve_on_face.last_parameter()));
    let checkcurve = GeomAdaptorCurve::with_bounds(&crv3d, par1, par2)?.into();
    let (mut tol, mut tolcheck) = (side.tol, 0.0);
    if !check_same_parameter(&checkcurve, &mut Some(p_curve_on_face.clone()), side.s, tol, &mut tolcheck)? {
        tol = tolcheck;
    }
    let index_of_curve = dstr.add_curve(&mut ds::Curve::new(Some(crv3d), tol, false));

    // Where the pcurve meets the edge that a known vertex lies on.
    let on_arc = |first: bool| -> Result<f64> {
        let face = there(side.s.brep_face(), "ChFi3d_Builder::StoreData: no face")?.oriented(Orientation::Forward);
        let v = data.get().vertex(first, side.on_s).clone();
        let arc = v.arc()?;
        let brc = BRepAdaptorCurve2d::new(arc, &face)?;
        let (uarc, utg) = comp_param(brc.adaptor(), &p_curve_on_face, v.parameter_on_arc()?, v.parameter())?;
        let tolcheck = BRepAdaptorCurve::new(arc)?.d0(uarc)?.distance(v.point());
        let transition = v.transition_on_arc()?;
        data.change(|d| d.change_vertex(first, side.on_s).set_arc(tol + tolcheck, arc.clone(), uarc, transition));
        Ok(utg)
    };
    let pppdeb = if side.known.0 { on_arc(true)? } else { v_first };
    let pppfin = if side.known.1 { on_arc(false)? } else { v_last };
    let transition = trsf_trans(if side.ion == 1 { lin.transition_on_s1()? } else { lin.transition_on_s2()? })?;
    data.change(|d| {
        let fint = d.change_interference(side.on_s);
        fint.set_first_parameter(pppdeb);
        fint.set_last_parameter(pppfin);
        fint.set_interference(index_of_curve, transition, Some(p_curve_on_face.clone()), Some(p_curve_on_surf));
    });
    Ok(tol)
}

/// The walks. That between a face and a restriction and that between two restrictions are the same for a surface and for a
/// simulation, but for the number of sections that is enough. `decroch` is whether the contact left the restriction.
impl Builder {
    /// `ChFi3d_Builder::ComputeData`, ChFi3d_Builder_6.cxx line 1012: the walk with an edge as one support, round an
    /// obstacle.
    pub fn compute_data_rst(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        lin: &mut Option<Rc<Line>>,
        s1: &SurfaceAdaptor,
        i1: &HDomain,
        s2: &SurfaceAdaptor,
        pc2: &HArc,
        i2: &HDomain,
        decroch: &mut bool,
        func: &mut dyn BlendSurfRstFunction,
        f_inv: &mut dyn BlendFuncInv,
        f_inv_p: &mut dyn BlendSurfPointFuncInv,
        f_inv_c: &mut dyn BlendSurfCurvFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        soldep: &Vector,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
    ) -> Result<bool> {
        no_extension(data);
        self.simul_data_rst(
            data, h_guide, lin, s1, i1, s2, pc2, i2, decroch, func, f_inv, f_inv_p, f_inv_c, p_first, max_step, fleche,
            tol_guide, first, last, soldep, 3, inside, appro, forward, rec_p, rec_s, rec_rst,
        )
    }

    /// `ChFi3d_Builder::ComputeData`, ChFi3d_Builder_6.cxx line 1178: the walk between two edges, round an obstacle.
    pub fn compute_data_rst_rst(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        lin: &mut Option<Rc<Line>>,
        s1: &SurfaceAdaptor,
        pc1: &HArc,
        i1: &HDomain,
        decroch1: &mut bool,
        s2: &SurfaceAdaptor,
        pc2: &HArc,
        i2: &HDomain,
        decroch2: &mut bool,
        func: &mut dyn BlendRstRstFunction,
        f_inv1: &mut dyn BlendSurfCurvFuncInv,
        f_inv_p1: &mut dyn BlendCurvPointFuncInv,
        f_inv2: &mut dyn BlendSurfCurvFuncInv,
        f_inv_p2: &mut dyn BlendCurvPointFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        soldep: &Vector,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p1: bool,
        rec_rst1: bool,
        rec_p2: bool,
        rec_rst2: bool,
    ) -> Result<bool> {
        no_extension(data);
        self.simul_data_rst_rst(
            data, h_guide, lin, s1, pc1, i1, decroch1, s2, pc2, i2, decroch2, func, f_inv1, f_inv_p1, f_inv2, f_inv_p2,
            p_first, max_step, fleche, tol_guide, first, last, soldep, 3, inside, appro, forward, rec_p1, rec_rst1, rec_p2,
            rec_rst2,
        )
    }

    /// `ChFi3d_Builder::SimulData`, ChFi3d_Builder_6.cxx line 1349: the walk of `compute_data_rst` for a simulation,
    /// with more than `nb_sec_min` sections.
    pub fn simul_data_rst(
        &mut self,
        _data: &mut HSurfData,
        h_guide: &HElSpine,
        lin: &mut Option<Rc<Line>>,
        s1: &SurfaceAdaptor,
        i1: &HDomain,
        s2: &SurfaceAdaptor,
        pc2: &HArc,
        i2: &HDomain,
        decroch: &mut bool,
        func: &mut dyn BlendSurfRstFunction,
        f_inv: &mut dyn BlendFuncInv,
        f_inv_p: &mut dyn BlendSurfPointFuncInv,
        f_inv_c: &mut dyn BlendSurfCurvFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        soldep: &Vector,
        nb_sec_min: i32,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
    ) -> Result<bool> {
        let mut the_walk = SurfRstLineBuilder::new(s1.clone(), i1.clone(), s2.clone(), pc2.clone(), i2.clone());
        the_walk.repair(self.repaired);
        let reverse = !forward || inside;
        let sp_last = h_guide.get().last_parameter();
        let target = if reverse { h_guide.get().first_parameter() } else { sp_last };
        // The start is moved to the bound of a support if necessary.
        let mut par_sol = soldep.clone();
        let mut new_first = p_first;
        if rec_p || rec_s || rec_rst {
            par_sol = Vector::new(1, 3);
            if !the_walk.perform_first_section(
                func,
                f_inv,
                f_inv_p,
                f_inv_c,
                p_first,
                target,
                soldep,
                self.tolapp3d,
                self.tolapp2d,
                tol_guide,
                rec_rst,
                rec_p,
                rec_s,
                &mut new_first,
                &mut par_sol,
            )? {
                return Ok(false);
            }
        }

        let mut ms = max_step;
        let mut again = 0;
        loop {
            occt_parallel::tick();
            the_walk.perform(
                func,
                f_inv,
                f_inv_p,
                f_inv_c,
                new_first,
                *last,
                ms,
                self.tolapp3d,
                self.tolapp2d,
                tol_guide,
                &par_sol,
                fleche,
                appro,
            )?;
            if !the_walk.is_done() {
                return Ok(false);
            }
            if reverse {
                the_walk.complete(func, f_inv, f_inv_p, f_inv_c, sp_last)?;
            }
            match next_step(the_walk.line()?, again, nb_sec_min, ms)? {
                Step::Enough => break,
                Step::Again(shorter) => ms = shorter,
                Step::Failed => return Ok(false),
            }
            again += 1;
        }
        *decroch = if forward { the_walk.decroch_end() } else { the_walk.decroch_start() };
        (*first, *last) = line_bounds(the_walk.line()?)?;
        *lin = Some(Rc::new(the_walk.line()?.clone()));
        Ok(true)
    }

    /// `ChFi3d_Builder::SimulData`, ChFi3d_Builder_6.cxx line 1509: the walk of `compute_data_rst_rst` for a simulation,
    /// with more than `nb_sec_min` sections.
    pub fn simul_data_rst_rst(
        &mut self,
        _data: &mut HSurfData,
        h_guide: &HElSpine,
        lin: &mut Option<Rc<Line>>,
        s1: &SurfaceAdaptor,
        pc1: &HArc,
        i1: &HDomain,
        decroch1: &mut bool,
        s2: &SurfaceAdaptor,
        pc2: &HArc,
        i2: &HDomain,
        decroch2: &mut bool,
        func: &mut dyn BlendRstRstFunction,
        f_inv1: &mut dyn BlendSurfCurvFuncInv,
        f_inv_p1: &mut dyn BlendCurvPointFuncInv,
        f_inv2: &mut dyn BlendSurfCurvFuncInv,
        f_inv_p2: &mut dyn BlendCurvPointFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        soldep: &Vector,
        nb_sec_min: i32,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p1: bool,
        rec_rst1: bool,
        rec_p2: bool,
        rec_rst2: bool,
    ) -> Result<bool> {
        let mut the_walk =
            RstRstLineBuilder::new(s1.clone(), pc1.clone(), i1.clone(), s2.clone(), pc2.clone(), i2.clone());
        the_walk.repair(self.repaired);
        let reverse = !forward || inside;
        let sp_last = h_guide.get().last_parameter();
        let target = if reverse { h_guide.get().first_parameter() } else { sp_last };
        // The start is moved to the end of a support if necessary.
        let mut par_sol = soldep.clone();
        let mut new_first = p_first;
        if rec_p1 || rec_rst1 || rec_p2 || rec_rst2 {
            par_sol = Vector::new(1, 2);
            if !the_walk.perform_first_section(
                func,
                f_inv1,
                f_inv_p1,
                f_inv2,
                f_inv_p2,
                p_first,
                target,
                soldep,
                self.tolapp3d,
                tol_guide,
                rec_rst1,
                rec_p1,
                rec_rst2,
                rec_p2,
                &mut new_first,
                &mut par_sol,
            )? {
                return Ok(false);
            }
        }

        let mut ms = max_step;
        let mut again = 0;
        loop {
            occt_parallel::tick();
            the_walk.perform(
                func,
                f_inv1,
                f_inv_p1,
                f_inv2,
                f_inv_p2,
                new_first,
                *last,
                ms,
                self.tolapp3d,
                tol_guide,
                &par_sol,
                fleche,
                appro,
            )?;
            if !the_walk.is_done() {
                return Ok(false);
            }
            if reverse {
                the_walk.complete(func, f_inv1, f_inv_p1, f_inv2, f_inv_p2, sp_last)?;
            }
            match next_step(the_walk.line()?, again, nb_sec_min, ms)? {
                Step::Enough => break,
                Step::Again(shorter) => ms = shorter,
                Step::Failed => return Ok(false),
            }
            again += 1;
        }
        (*decroch1, *decroch2) = if forward {
            (the_walk.decroch1_end(), the_walk.decroch2_end())
        } else {
            (the_walk.decroch1_start(), the_walk.decroch2_start())
        };
        (*first, *last) = line_bounds(the_walk.line()?)?;
        *lin = Some(Rc::new(the_walk.line()?.clone()));
        Ok(true)
    }

    /// `ChFi3d_Builder::ComputeData`, ChFi3d_Builder_6.cxx line 1677: the walk along a guide between two faces, and how
    /// far the surface goes on at its ends. `intf` and `intl` say what the caller wants of the ends, and get whether
    /// the surface ends there.
    /// C++ defaults: `rec_on_s1 = false`, `rec_on_s2 = false`. A corner of three fillets has no spine.
    pub fn compute_data(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: Option<&HSpine>,
        lin: &mut Option<Rc<Line>>,
        s1: &SurfaceAdaptor,
        i1: &HDomain,
        s2: &SurfaceAdaptor,
        i2: &HDomain,
        func: &mut dyn BlendFunction,
        f_inv: &mut dyn BlendFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tolguide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        soldep: &Vector,
        intf: &mut i32,
        intl: &mut i32,
        gd1: &mut bool,
        gd2: &mut bool,
        gf1: &mut bool,
        gf2: &mut bool,
        rec_on_s1: bool,
        rec_on_s2: bool,
    ) -> Result<bool> {
        let spine_now = spine.map(|s| s.get());
        // The guide of the offset spine, if there is one.
        let mut offset_h_guide = None;
        if let Some(sp) = spine_now.as_ref().filter(|sp| sp.mode() == ChamfMode::ConstThroatWithPenetrationChamfer) {
            for (els, offset) in sp.el_spines().iter().zip(sp.offset_el_spines()) {
                if HElSpine::is_same(els, h_guide) {
                    offset_h_guide = Some(offset.clone());
                }
            }
        }

        // The extensions are made when two domains end directly and not by the walk, which is too risky.
        no_extension(data);

        // The faces, to see whether the walk goes over an edge.
        let faces = [s1, s2].map(|s| s.brep_face().cloned().unwrap_or_default());

        let mut tol_guide = tolguide;
        let nbptmin = 4;
        let mut the_walk = Walking::new(s1.clone(), s2.clone(), i1.clone(), i2.clone(), h_guide.get());
        the_walk.repair(self.repaired);
        // The controls in 2D do not suit surfaces with uneven parameters.
        the_walk.check2d(false);

        let mut ms = max_step;
        let mut sp_first = h_guide.get().first_parameter();
        let mut sp_last = h_guide.get().last_parameter();

        // When the start point is inside, the path goes first to the left, to find the end of a closed one.
        let reverse = !forward || inside;
        let mut target = match (reverse, *intf != 0, *intl != 0) {
            (true, true, _) => sp_first,
            (false, _, true) => sp_last + sp_last.abs(),
            _ => *last,
        };

        // The places where the surface shrinks to a point are known in advance.
        if let Some(sp) = &spine_now {
            for is_first in [true, false] {
                if !sp.is_tangency_extremity(is_first) {
                    continue;
                }
                let (v, e, param) = if is_first {
                    (sp.first_vertex()?, sp.edges(1)?, sp.first_parameter())
                } else {
                    (sp.last_vertex()?, sp.edges(sp.nb_edges())?, sp.last_parameter()?)
                };
                if let Some(bp) = comp_blend_point(&v, e, param, &faces[0], &faces[1])? {
                    let mut vec = Vector::new(1, 4);
                    (vec[1], vec[2]) = bp.parameters_on_s1()?;
                    (vec[3], vec[4]) = bp.parameters_on_s2()?;
                    func.set_param(param)?;
                    if func.is_solution(&vec, self.tolapp3d)? {
                        the_walk.add_singular_point(bp);
                    }
                }
            }
        }

        // The start is moved to the bound of a face if necessary.
        let mut par_sol = soldep.clone();
        let mut new_first = p_first;
        if rec_on_s1 || rec_on_s2 {
            par_sol = Vector::new(1, 4);
            if !the_walk.perform_first_section_on_rst(
                func,
                f_inv,
                p_first,
                target,
                soldep,
                self.tolapp3d,
                tol_guide,
                rec_on_s1,
                rec_on_s2,
                &mut new_first,
                &mut par_sol,
            )? {
                return Ok(false);
            }
        }

        // First the part that has to be there, without the extensions. Too great a step does not see the twists.
        let mut again = 0;
        let mut tchernobyl = false;
        let (mut u1sov, mut u2sov) = (0.0, 0.0);
        if (*last - *first).abs() <= ms * 5.0 && (*last - *first).abs() >= 0.01 * (new_first - target).abs() {
            ms = (*last - *first).abs() * 0.2;
        }
        while again < 3 {
            occt_parallel::tick();
            fit_step_and_tolerance(again, &mut ms, &mut tol_guide);
            the_walk.perform(func, f_inv, new_first, target, ms, self.tolapp3d, tol_guide, &par_sol, fleche, appro)?;
            if !the_walk.is_done() {
                return Ok(false);
            }
            if h_guide.get().is_periodic() && inside {
                sp_first = guide_parameter(the_walk.line()?, 1)?;
                sp_last = sp_first + h_guide.get().period()?;
                for guide in [Some(h_guide), offset_h_guide.as_ref()].into_iter().flatten() {
                    guide.change(|g| {
                        g.set_first_parameter(sp_first);
                        g.set_last_parameter(sp_last);
                        g.set_origin(sp_first)
                    })?;
                }
                the_walk.set_guide(h_guide.get());
            }
            if inside && !the_walk.complete(func, f_inv, sp_last)? {
                return Ok(false);
            }

            // There have to be enough points, and the walk has to have gone far enough.
            let line = the_walk.line()?;
            let nbpnt = line.nb_points();
            if nbpnt == 0 {
                return Ok(false);
            }
            let (fpointpar, lpointpar) = line_bounds(line)?;
            let on_rst = |a: &Extremity, b: &Extremity| a.nb_point_on_rst() > 0 || b.nb_point_on_rst() > 0;
            let okdeb = (forward && !inside)
                || on_rst(line.start_point_on_first(), line.start_point_on_second())
                || (fpointpar - *first) < 10.0 * tol_guide;
            let okfin = (!forward && !inside)
                || on_rst(line.end_point_on_first(), line.end_point_on_second())
                || (*last - lpointpar) < 10.0 * tol_guide;
            let factor = 1.0 / (nbptmin + 1) as f64;
            if !okdeb || !okfin || nbpnt == 1 {
                // It drags: once more without the controls, with a step that may do.
                if tchernobyl {
                    return Ok(false);
                }
                tchernobyl = true;
                the_walk.check(false);
                if nbpnt == 1 {
                    ms *= 0.01;
                } else {
                    ms = (lpointpar - fpointpar) / nbpnt as f64;
                }
            } else if nbpnt < nbptmin as usize {
                if again == 0 {
                    u1sov = fpointpar;
                    u2sov = lpointpar;
                    ms = (lpointpar - fpointpar) * factor;
                } else if again == 1 {
                    if (fpointpar - u1sov).abs() >= tol_guide || (lpointpar - u2sov).abs() >= tol_guide {
                        ms = (lpointpar - fpointpar) * factor;
                    } else {
                        return Ok(false);
                    }
                }
                again += 1;
            } else {
                again = 3;
            }
        }

        if the_walk.twist_on_s1() {
            data.change(|d| d.set_twist_on_s1(true));
        }
        if the_walk.twist_on_s2() {
            data.change(|d| d.set_twist_on_s2(true));
        }

        // The result covers what it has to. Now the extensions.
        (*gd1, *gd2, *gf1, *gf2) = (false, false, false, false);
        let unseulsuffitdeb = *intf >= 2;
        let unseulsuffitfin = *intl >= 2;
        let rab = 0.03 * (sp_last - sp_first);

        let mut deb = WalkEnd::default();
        let mut fin = WalkEnd::default();
        let mut bif = Face::default();
        if reverse && *intf != 0 {
            let noprol = *intf >= 3;
            deb = self.go_on(&mut the_walk, true, target, noprol, data, spine, &faces, &mut bif, func, f_inv)?;
        }
        if forward && *intl != 0 {
            target = sp_last;
            let noprol = *intl >= 3;
            fin = self.go_on(&mut the_walk, false, target, noprol, data, spine, &faces, &mut bif, func, f_inv)?;
        }
        let mut line = the_walk.line()?.clone();
        (*first, *last) = line_bounds(&line)?;

        // Sections at an end in the middle of a face that no surface can follow are left out.
        let dead = if self.repaired && line.nb_points() > 0 {
            let start = if reverse && *intf != 0 && deb.dead && *first != sp_first {
                dead_end(&line, true, end_on_arc(data, true, &deb))?
            } else {
                0
            };
            let end = if forward && *intl != 0 && fin.dead && *last != sp_last {
                dead_end(&line, false, end_on_arc(data, false, &fin))?
            } else {
                0
            };
            let end = end.min(line.nb_points().saturating_sub(start + LEAST_LEFT));
            if start + end > 0 && !self.can_follow(func, &line)? { [start, end] } else { [0; 2] }
        } else {
            [0; 2]
        };

        // ------ Preparation of the extensions by a tangent plane -----
        if reverse && *intf != 0 {
            [*gd1, *gd2] = deb.cas;
            let nbpnt = line.nb_points();
            let mut cut = None;
            if deb.arc[0] != deb.arc[1] && !unseulsuffitdeb && *first != sp_first {
                // The path is incomplete and ends badly: the result is cut instead of giving up.
                let d = data.get();
                let sortie = d.vertex(true, if deb.arc[0] { 1 } else { 2 }).parameter();
                if sortie - *first > self.tolesp {
                    cut = Some(before(&line, sortie)?);
                }
            } else if *intf >= 5 && !deb.arc[0] && !deb.arc[1] && *first != sp_first {
                let sortie = (2.0 * *first + *last) / 3.0;
                if sortie - *first > self.tolesp {
                    let ind = before(&line, sortie)?;
                    cut = Some(if nbpnt as i64 - (ind as i64) < 3 { nbpnt.saturating_sub(3) } else { ind });
                }
            } else if dead[0] > 0 {
                cut = Some(dead[0]);
            }
            if let Some(ind) = cut {
                if ind >= 1 {
                    line.remove(1, ind)?;
                    update_line(&mut line, true)?;
                }
                *first = guide_parameter(&line, 1)?;
            }
            if *gd1 && *gd2 {
                let start = guide_parameter(&line, 1)?;
                target = std_max(std_min(start - rab, *first), sp_first);
                data.change(|d| d.set_first_extension_value((start - target).abs()));
            }
            *intf = end_status(*intf, unseulsuffitdeb, &deb);
        }

        if forward && *intl != 0 {
            [*gf1, *gf2] = fin.cas;
            let mut nbpnt = line.nb_points();
            let mut cut = None;
            if fin.arc[0] != fin.arc[1] && !unseulsuffitfin && *last != sp_last {
                let d = data.get();
                let sortie = d.vertex(false, if fin.arc[0] { 1 } else { 2 }).parameter();
                if *last - sortie > self.tolesp {
                    cut = Some(after(&line, sortie)?);
                }
            } else if *intl >= 5 && !fin.arc[0] && !fin.arc[1] && *last != sp_last {
                // The same when the entire line is an extension.
                let sortie = (*first + 2.0 * *last) / 3.0;
                if *last - sortie > self.tolesp {
                    cut = Some(after(&line, sortie)?.max(3));
                }
            } else if dead[1] > 0 {
                cut = Some(nbpnt + 1 - dead[1]);
            }
            if let Some(ind) = cut {
                if ind <= nbpnt {
                    line.remove(ind, nbpnt)?;
                    update_line(&mut line, false)?;
                }
                nbpnt = line.nb_points();
                *last = guide_parameter(&line, nbpnt)?;
            }
            if *gf1 && *gf2 {
                let end = guide_parameter(&line, nbpnt)?;
                target = std_min(std_max(end + rab, *last), sp_last);
                data.change(|d| d.set_last_extension_value((target - end).abs()));
            }
            *intl = end_status(*intl, unseulsuffitfin, &fin);
        }
        *lin = Some(Rc::new(line));
        Ok(true)
    }

    /// The part of `ComputeData` that looks where the walk ended, at its start or at its end, and goes on when only one
    /// side is over: line 1990 for the start, line 2166 for the end.
    fn go_on(
        &self,
        the_walk: &mut Walking,
        start: bool,
        target: f64,
        noprol: bool,
        data: &HSurfData,
        spine: Option<&HSpine>,
        faces: &[Face; 2],
        bif: &mut Face,
        func: &mut dyn BlendFunction,
        f_inv: &mut dyn BlendFuncInv,
    ) -> Result<WalkEnd> {
        let nb_arcs = |lin: &Line, side: usize| match (start, side) {
            (true, 0) => lin.start_point_on_first().nb_point_on_rst(),
            (true, _) => lin.start_point_on_second().nb_point_on_rst(),
            (false, 0) => lin.end_point_on_first().nb_point_on_rst(),
            (false, _) => lin.end_point_on_second().nb_point_on_rst(),
        };
        let vertex = |side: usize| data.get().vertex(start, side as i32 + 1).clone();
        let mut end = WalkEnd::default();
        let mut obst = [false; 2];
        for side in [0, 1] {
            if nb_arcs(the_walk.line()?, side) == 0 {
                continue;
            }
            let on_s = side as i32 + 1;
            fil_vertex(data, the_walk.line()?, start, on_s, on_s, self.tolapp3d)?;
            end.arc[side] = true;
            if !self.search_face(spine, &vertex(side), &faces[side], bif)? {
                // It is checked if there is not an obstacle.
                end.cas[side] = true;
                if let Some(sp) = spine.map(|s| s.get()) {
                    obst[side] = if start && sp.is_periodic() {
                        true
                    } else {
                        let vref = if start { sp.first_vertex()? } else { sp.last_vertex()? };
                        is_obst(&vertex(side), &vref, &self.my_ve_map)?
                    };
                }
            }
        }
        let ends = |side: usize| !end.cas[side] && end.arc[side];
        end.dead = !(end.arc[0] || end.arc[1]);
        if noprol
            || !(end.arc[0] || end.arc[1])
            || obst[0]
            || obst[1]
            || (end.cas[0] && end.cas[1])
            || ends(0)
            || ends(1)
        {
            return Ok(end);
        }

        the_walk.classification_on_s1(!end.arc[0]);
        the_walk.classification_on_s2(!end.arc[1]);
        the_walk.check2d(true); // It should be strict (PMN)
        the_walk.continu(func, f_inv, target)?;
        the_walk.classification_on_s1(true);
        the_walk.classification_on_s2(true);
        the_walk.check2d(false);
        for side in [0, 1] {
            if end.arc[side] {
                continue;
            }
            let line = the_walk.line()?;
            if nb_arcs(line, side) == 0 {
                let reached = match (start, side) {
                    (true, 0) => line.start_point_on_first(),
                    (true, _) => line.start_point_on_second(),
                    (false, 0) => line.end_point_on_first(),
                    (false, _) => line.end_point_on_second(),
                }
                .parameter_on_guide();
                end.continue_failed = if start { reached > target } else { reached < target };
                end.dead = end.continue_failed;
            } else {
                let on_s = side as i32 + 1;
                fil_vertex(data, line, start, on_s, on_s, self.tolapp3d)?;
                end.arc[side] = true;
                if !self.search_face(spine, &vertex(side), &faces[side], bif)? {
                    end.cas[side] = true;
                }
            }
        }
        // The walk stops in this direction, unless there are no more faces on the side with the edge.
        if end.continue_failed && vertex(if end.arc[0] { 0 } else { 1 }).is_on_arc() && bif.is_null() {
            end.continue_failed = false;
        }
        Ok(end)
    }

    /// `ChFi3d_Builder::SimulData`, ChFi3d_Builder_6.cxx line 2512: the walk along a guide between two faces for a
    /// simulation, with at least `nb_sec_min` sections.
    /// C++ defaults: `rec_on_s1 = false`, `rec_on_s2 = false`.
    pub fn simul_data(
        &mut self,
        _data: &mut HSurfData,
        h_guide: &HElSpine,
        additional_h_guide: Option<&HElSpine>,
        lin: &mut Option<Rc<Line>>,
        s1: &SurfaceAdaptor,
        i1: &HDomain,
        s2: &SurfaceAdaptor,
        i2: &HDomain,
        func: &mut dyn BlendFunction,
        f_inv: &mut dyn BlendFuncInv,
        p_first: f64,
        max_step: f64,
        fleche: f64,
        tolguide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        soldep: &Vector,
        nb_sec_min: i32,
        rec_on_s1: bool,
        rec_on_s2: bool,
    ) -> Result<bool> {
        let mut the_walk = Walking::new(s1.clone(), s2.clone(), i1.clone(), i2.clone(), h_guide.get());
        the_walk.repair(self.repaired);
        the_walk.check2d(false);

        let mut ms = max_step;
        let mut tol_guide = tolguide;
        let mut sp_last = h_guide.get().last_parameter();
        let reverse = !forward || inside;
        let target = if reverse { h_guide.get().first_parameter() } else { sp_last };
        let (mut u1sov, mut u2sov) = (0.0, 0.0);
        // The start is moved to the bound of a face if necessary.
        let mut par_sol = soldep.clone();
        let mut new_first = p_first;
        if rec_on_s1 || rec_on_s2 {
            par_sol = Vector::new(1, 4);
            if !the_walk.perform_first_section_on_rst(
                func,
                f_inv,
                p_first,
                target,
                soldep,
                self.tolapp3d,
                tol_guide,
                rec_on_s1,
                rec_on_s2,
                &mut new_first,
                &mut par_sol,
            )? {
                return Ok(false);
            }
        }
        let nb_min = nb_sec_min.max(0) as usize;
        let mut again = 0;
        while again < 3 {
            occt_parallel::tick();
            // When the start point is inside, the path goes first to the left, to find the end of a closed one.
            fit_step_and_tolerance(again, &mut ms, &mut tol_guide);
            the_walk.perform(func, f_inv, new_first, target, ms, self.tolapp3d, tol_guide, &par_sol, fleche, appro)?;
            if !the_walk.is_done() {
                return Ok(false);
            }
            if reverse {
                if h_guide.get().is_periodic() {
                    let sp_first = guide_parameter(the_walk.line()?, 1)?;
                    sp_last = sp_first + h_guide.get().period()?;
                    for guide in [Some(h_guide), additional_h_guide].into_iter().flatten() {
                        guide.change(|g| {
                            g.set_first_parameter(sp_first);
                            g.set_last_parameter(sp_last);
                        });
                    }
                    the_walk.set_guide(h_guide.get());
                }
                if inside && !the_walk.complete(func, f_inv, sp_last)? {
                    return Ok(false);
                }
            }
            let line = the_walk.line()?;
            let nbpnt = line.nb_points();
            let factor = 1.0 / f64::from(nb_sec_min + 1);
            if nbpnt == 0 {
                return Ok(false);
            } else if nbpnt == 1 && again == 0 {
                again += 1;
                ms *= 0.01;
                u1sov = guide_parameter(line, 1)?;
                u2sov = u1sov;
            } else if nbpnt < nb_min && again == 0 {
                again += 1;
                (u1sov, u2sov) = line_bounds(line)?;
                ms = (u2sov - u1sov) * factor;
            } else if nbpnt < nb_min && again == 1 {
                let (u1, u2) = line_bounds(line)?;
                if (u1 - u1sov).abs() >= tol_guide || (u2 - u2sov).abs() >= tol_guide {
                    again += 1;
                    ms /= 100.0;
                } else {
                    return Ok(false);
                }
            } else if nbpnt < nb_min {
                return Ok(false);
            } else {
                again = 3;
            }
        }
        (*first, *last) = line_bounds(the_walk.line()?)?;
        *lin = Some(Rc::new(the_walk.line()?.clone()));
        Ok(true)
    }
}

fn no_extension(data: &HSurfData) {
    data.change(|d| {
        d.set_first_extension_value(0.0);
        d.set_last_extension_value(0.0);
    });
}

/// The parameters of the first and the last section of a line.
fn line_bounds(lin: &Line) -> Result<(f64, f64)> {
    Ok((guide_parameter(lin, 1)?, guide_parameter(lin, lin.nb_points())?))
}

/// What a walk with a restriction does after a try.
enum Step {
    Enough,
    /// Once more with this step.
    Again(f64),
    Failed,
}

/// The first try may have too few sections, not more than `nb_min`; the second one may not.
fn next_step(lin: &Line, again: i32, nb_min: i32, ms: f64) -> Result<Step> {
    let nbpnt = lin.nb_points();
    let few = nbpnt <= nb_min.max(0) as usize;
    Ok(if nbpnt <= 1 && again == 0 {
        Step::Again(ms / 50.0)
    } else if few && again == 0 {
        let (u1, u2) = line_bounds(lin)?;
        Step::Again((u2 - u1) / f64::from(nb_min + 1))
    } else if few {
        Step::Failed
    } else {
        Step::Enough
    })
}

/// The step has to be five times the tolerance on the guide: at first the step gives way, later the tolerance.
fn fit_step_and_tolerance(again: i32, ms: &mut f64, tol_guide: &mut f64) {
    if again == 0 && *ms < 5.0 * *tol_guide {
        *ms = 5.0 * *tol_guide;
    } else if 5.0 * *tol_guide > *ms {
        *tol_guide = *ms / 5.0;
    }
}

/// The last section to take away in front of a parameter, 0 for none.
fn before(line: &Line, sortie: f64) -> Result<usize> {
    let ind = search_index(sortie, line)?;
    Ok(if guide_parameter(line, ind)? == sortie { ind - 1 } else { ind })
}

/// The first section to take away behind a parameter.
fn after(line: &Line, sortie: f64) -> Result<usize> {
    let ind = search_index(sortie, line)?;
    Ok(if guide_parameter(line, ind)? == sortie { ind + 1 } else { ind })
}

/// The parameter where a walk reached the bound of one face, before it went on alone on the other one.
fn end_on_arc(data: &HSurfData, start: bool, end: &WalkEnd) -> Option<f64> {
    let side = end.arc.iter().position(|a| *a)?;
    Some(data.get().vertex(start, side as i32 + 1).parameter())
}

/// So many sections of a walk stay at least.
const LEAST_LEFT: usize = 5;

/// How many sections to take away at the start or at the end of a walk that ended in the middle of a face. Where the
/// sections turn into the direction of the lines on the faces, these run faster and faster, and no surface follows them.
/// The section with the parameter `needed` stays.
fn dead_end(line: &Line, at_start: bool, needed: Option<f64>) -> Result<usize> {
    const FASTEST: f64 = 30.0;
    let nb = line.nb_points();
    let mut away = 0;
    while away + LEAST_LEFT < nb {
        occt_parallel::tick();
        let (a, b) = if at_start { (away + 1, away + 2) } else { (nb - away - 1, nb - away) };
        let (a, b) = (line.point(a)?, line.point(b)?);
        let way = a.point_on_s1().distance(&b.point_on_s1()).max(a.point_on_s2().distance(&b.point_on_s2()));
        let too_far = needed.is_some_and(|w| if at_start { b.parameter() > w } else { a.parameter() < w });
        if too_far || way <= FASTEST * (b.parameter() - a.parameter()) {
            break;
        }
        away += 1;
    }
    Ok(away)
}

/// What `intf` or `intl` of `ComputeData` becomes: whether the surface ends there.
fn end_status(wanted: i32, one_is_enough: bool, end: &WalkEnd) -> i32 {
    let ends = |side: usize| !end.cas[side] && end.arc[side];
    if !one_is_enough {
        i32::from((end.cas[0] && end.cas[1]) || end.continue_failed)
    } else if wanted < 5 {
        // One side is enough, if there is no new face on the other one.
        i32::from((end.cas[0] || end.cas[1]) && !ends(0) && !ends(1))
    } else {
        wanted
    }
}
