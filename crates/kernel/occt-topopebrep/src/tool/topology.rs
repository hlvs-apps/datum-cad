// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_TOPOLOGY.{hxx,cxx}`: the functions of the file that `HBuilder` reaches.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomAdaptorSurface, GeomCurve, SurfaceType};
use occt_gp::{elclib, precision, Pnt, Pnt2d, Vec3};
use occt_topo::brep::tool as bt;
use occt_topo::{top_exp, topods, Builder, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, Vertex};

use crate::error::{Error, Result};
use crate::tool::project::{ext_pc, nearest_of};
use crate::tool::{
    basis_surface_of_face, fc2d_curve_on_surface, fun_tool_bounds, fun_tool_closed, fun_tool_ng_s,
    fun_tool_proj_pon_e, fun_tool_proj_pon_f, tggeom_e, CurveTool,
};

/// `FUN_tool_value(par, E, P)`: the point at a parameter in the range of the edge.
pub fn fun_tool_value_on_edge(par: f64, e: &Edge, p: &mut Pnt) -> Result<bool> {
    let bac = BRepAdaptorCurve::new(e)?;
    if !(bac.first_parameter() <= par && par <= bac.last_parameter()) {
        return Ok(false);
    }
    *p = bac.d0(par)?;
    Ok(true)
}

/// `FUN_tool_value(UV, F, P)`.
pub fn fun_tool_value_on_face(uv: &Pnt2d, f: &Face, p: &mut Pnt) -> Result<bool> {
    *p = BRepAdaptorSurface::new(f, true)?.d0(uv.x(), uv.y())?;
    Ok(true)
}

/// `FUN_tool_orientEinF(E, F, oriEinF)`: the orientation of the edge in the face; false when it is not there.
pub fn fun_tool_orient_e_in_f(e: &Edge, f: &Face, ori_ein_f: &mut Orientation) -> Result<bool> {
    let ef = Explorer::find(f, ShapeEnum::Edge).find(|ef| ef.is_same(e));
    *ori_ein_f = ef.as_ref().map_or(Orientation::Forward, |ef| ef.orientation());
    Ok(ef.is_some())
}

/// `FUN_tool_orientEinFFORWARD(E, F, oriEinF)`: the orientation of the edge in the face oriented FORWARD, EXTERNAL when
/// it is not there.
pub fn fun_tool_orient_e_in_f_forward(e: &Edge, f: &Face, ori_ein_f: &mut Orientation) -> Result<bool> {
    let ok = fun_tool_orient_e_in_f(e, &f.oriented(Orientation::Forward), ori_ein_f)?;
    if !ok {
        *ori_ein_f = Orientation::External;
    }
    Ok(ok)
}

/// `FUN_tool_nggeomF(p2d, F)`: the normal of the surface of the face.
pub fn fun_tool_nggeom_f(p2d: &Pnt2d, f: &Face) -> Result<Vec3> {
    let s = bt::surface_transformed(f)?.ok_or(Error::NullObject("FUN_tool_nggeomF"))?;
    Ok(Vec3::from_dir(&fun_tool_ng_s(p2d, &s)?))
}

/// `FUN_tool_plane(F)`: does the face lie on a plane?
pub fn fun_tool_plane(f: &Shape) -> Result<bool> {
    let s = basis_surface_of_face(&topods::face(f)?).ok_or(Error::NullObject("FUN_tool_plane"))?;
    Ok(GeomAdaptorSurface::new(&s)?.get_type() == SurfaceType::Plane)
}

/// `FUN_tool_closedS(F, uclosed, uperiod, vclosed, vperiod)`: is the surface under the face closed and periodic, and
/// with which periods?
pub fn fun_tool_closed_s_periods(
    f: &Shape,
    uclosed: &mut bool,
    uperiod: &mut f64,
    vclosed: &mut bool,
    vperiod: &mut f64,
) -> Result<bool> {
    match basis_surface_of_face(&topods::face(f)?) {
        Some(s) => fun_tool_closed(&s, uclosed, uperiod, vclosed, vperiod),
        None => Ok(false),
    }
}

/// `FUN_tool_closedS(F)`.
pub fn fun_tool_closed_s(f: &Shape) -> Result<bool> {
    fun_tool_closed_s_periods(f, &mut false, &mut 0.0, &mut false, &mut 0.0)
}

/// `FUN_tool_parE(E0, par0, E, par, tol)`: the parameter on `E` of the point `par0` of `E0`; false when it is not
/// nearer than `tol`.
pub fn fun_tool_par_e_with_tol(e0: &Edge, par0: f64, e: &Edge, par: &mut f64, tol: f64) -> Result<bool> {
    let (mut p, mut dist) = (Pnt::default(), 0.0);
    if !fun_tool_value_on_edge(par0, e0, &mut p)? || !fun_tool_proj_pon_e(&p, e, par, &mut dist)? {
        return Ok(false);
    }
    Ok(dist < tol)
}

/// `FUN_tool_parE(E0, par0, E, par)`: within a hundred tolerances of the edge.
pub fn fun_tool_par_e(e0: &Edge, par0: f64, e: &Edge, par: &mut f64) -> Result<bool> {
    fun_tool_par_e_with_tol(e0, par0, e, par, bt::tolerance_edge(e) * 1.0e2)
}

/// `FUN_tool_parF(E, par, F, UV, tol3d)`: the parameters on the face of the point `par` of the edge; false when it is
/// not nearer than `tol3d`.
pub fn fun_tool_par_f_with_tol(e: &Edge, par: f64, f: &Face, uv: &mut Pnt2d, tol3d: f64) -> Result<bool> {
    let (mut p, mut dist) = (Pnt::default(), 0.0);
    if !fun_tool_value_on_edge(par, e, &mut p)?
        || !fun_tool_proj_pon_f(&p, f, uv, &mut dist, ExtFlag::MinMax, ExtAlgo::Grad)?
    {
        return Ok(false);
    }
    Ok(dist < tol3d)
}

/// `FUN_tool_parF(E, par, F, UV)`: within a hundred tolerances of the face.
pub fn fun_tool_par_f(e: &Edge, par: f64, f: &Face, uv: &mut Pnt2d) -> Result<bool> {
    fun_tool_par_f_with_tol(e, par, f, uv, bt::tolerance_face(f) * 1.0e2)
}

/// `FUN_tool_paronEF(E, par, F, UV, tol3d)`: the same for an edge on the face, from its curve there.
pub fn fun_tool_paron_ef_with_tol(e: &Edge, par: f64, f: &Face, uv: &mut Pnt2d, tol3d: f64) -> Result<bool> {
    let (mut first, mut last, mut tol) = (0.0, 0.0, 0.0);
    let Some(pc) = fc2d_curve_on_surface(e, f, &mut first, &mut last, &mut tol, false)? else {
        return fun_tool_par_f_with_tol(e, par, f, uv, tol3d);
    };
    if !(first <= par && par <= last) {
        return Ok(false);
    }
    *uv = pc.d0(par)?;
    Ok(true)
}

/// `FUN_tool_paronEF(E, par, F, UV)`.
pub fn fun_tool_paron_ef(e: &Edge, par: f64, f: &Face, uv: &mut Pnt2d) -> Result<bool> {
    fun_tool_paron_ef_with_tol(e, par, f, uv, bt::tolerance_face(f) * 1.0e2)
}

/// `FUN_tool_findPinBAC(BAC, P, par)`: a point inside the curve.
pub fn fun_tool_find_pin_bac(bac: &BRepAdaptorCurve, p: &mut Pnt, par: &mut f64) -> Result<bool> {
    fun_tool_findpar_in_bac(bac, par)?;
    *p = bac.d0(*par)?;
    Ok(true)
}

/// `FUN_tool_findparinBAC(BAC, par)`.
pub fn fun_tool_findpar_in_bac(bac: &BRepAdaptorCurve, par: &mut f64) -> Result<bool> {
    let t = 0.34567237;
    *par = (1.0 - t) * bac.first_parameter() + t * bac.last_parameter();
    Ok(true)
}

/// `FUN_tool_findPinE(E, P, par)`.
pub fn fun_tool_find_pin_e(e: &Shape, p: &mut Pnt, par: &mut f64) -> Result<bool> {
    fun_tool_find_pin_bac(&BRepAdaptorCurve::new(&topods::edge(e)?)?, p, par)
}

/// `FUN_tool_maxtol(S, typ, maxtol)`: raises `maxtol` to the largest tolerance of the faces, edges or vertices in `S`.
/// False when there are none.
pub fn fun_tool_maxtol_of_type(s: &Shape, typ: ShapeEnum, maxtol: &mut f64) -> Result<bool> {
    let mut has = false;
    for ss in Explorer::find(s, typ) {
        has = true;
        let tolss = match typ {
            ShapeEnum::Face => bt::tolerance_face(&topods::face(&ss)?),
            ShapeEnum::Edge => bt::tolerance_edge(&topods::edge(&ss)?),
            ShapeEnum::Vertex => bt::tolerance_vertex(&topods::vertex(&ss)?),
            _ => 0.0,
        };
        if tolss > *maxtol {
            *maxtol = tolss;
        }
    }
    Ok(has)
}

/// `FUN_tool_maxtol(S)`.
pub fn fun_tool_maxtol(s: &Shape) -> Result<f64> {
    let mut maxtol = 0.0;
    for typ in [ShapeEnum::Face, ShapeEnum::Edge, ShapeEnum::Vertex] {
        fun_tool_maxtol_of_type(s, typ, &mut maxtol)?;
    }
    Ok(maxtol)
}

/// `FUN_tool_pcurveonF(F, E)`: gives the edge a pcurve on the face, projected from its 3D curve.
pub fn fun_tool_pcurveon_f(f: &Face, e: &Edge) -> Result<bool> {
    let (Some(c3d), first, last) = bt::curve_transformed(e)? else {
        return Ok(false);
    };
    let mut tol_reached2d = 0.0;
    let Some(c2d) = CurveTool::make_pcurve_on_face(f, &c3d, &mut tol_reached2d, first, last)? else {
        return Ok(false);
    };
    Builder.update_edge_pcurve_face(e, Some(c2d), f, bt::tolerance_edge(e))?;
    Ok(true)
}

/// `FUN_tool_curvesSO(E1, p1, E2, p2, so)`: do the tangents at the parameters point the same way? The result is false
/// when they are not parallel.
pub fn fun_tool_curves_so_at(e1: &Edge, p1: f64, e2: &Edge, p2: f64, so: &mut bool) -> Result<bool> {
    let (mut tg1, mut tg2) = (Vec3::default(), Vec3::default());
    if !tggeom_e(p1, e1, &mut tg1)? || !tggeom_e(p2, e2, &mut tg2)? {
        return Ok(false);
    }
    let tola = precision::angular() * 1.0e3;
    if tg1.is_opposite(&tg2, tola)? {
        *so = false;
    } else if tg1.is_parallel(&tg2, tola)? {
        *so = true;
    } else {
        return Ok(false);
    }
    Ok(true)
}

/// `FUN_tool_curvesSO(E1, p1, E2, so)`: at the point of `E2` where the point `p1` of `E1` lies.
pub fn fun_tool_curves_so_near(e1: &Edge, p1: f64, e2: &Edge, so: &mut bool) -> Result<bool> {
    let mut p2 = 0.0;
    Ok(fun_tool_par_e(e1, p1, e2, &mut p2)? && fun_tool_curves_so_at(e1, p1, e2, p2, so)?)
}

/// `FUN_tool_curvesSO(E1, E2, so)`: for an edge `E1` that lies on `E2`: from a vertex they share, or from the tangents.
pub fn fun_tool_curves_so(e1: &Edge, e2: &Edge, so: &mut bool) -> Result<bool> {
    let (vf1, vl1) = top_exp::vertices(e1, false);
    let (vf2, vl2) = top_exp::vertices(e2, false);
    if !vf1.is_same(&vl1) && !vf2.is_same(&vl2) {
        if vf1.is_same(&vf2) || vl1.is_same(&vl2) {
            *so = true;
            return Ok(true);
        }
        if vf1.is_same(&vl2) || vl1.is_same(&vf2) {
            *so = false;
            return Ok(true);
        }
    }
    let (mut f, mut l) = (0.0, 0.0);
    fun_tool_bounds(e1, &mut f, &mut l)?;
    let x = 0.45678;
    fun_tool_curves_so_near(e1, (1.0 - x) * l + x * f, e2, so)
}

/// `FUN_ds_CopyEdge(Ein, Eou)`: an edge with the geometry and the range of `ein`, without vertices.
pub fn fun_ds_copy_edge(ein: &Shape, eou: &mut Shape) -> Result<()> {
    let (f, l) = bt::range(&topods::edge(ein)?);
    *eou = ein.empty_copied();
    Ok(Builder.range(&topods::edge(eou)?, f, l, false)?)
}

/// `FUN_ds_Parameter(E, V, P)`: sets the parameter of the vertex on the edge. That of a REVERSED vertex on a periodic
/// curve is moved behind the start of the edge.
pub fn fun_ds_parameter(e: &Shape, v: &Shape, p: f64) -> Result<()> {
    let (e, v) = (topods::edge(e)?, topods::vertex(v)?);
    let mut p = p;
    if let (Some(c), _, f, _) = bt::curve(&e) {
        if c.is_periodic() {
            let per = c.period()?;
            let vofe = Explorer::find(&e, ShapeEnum::Vertex).find(|x| x.is_same(&v));
            if vofe.is_some_and(|x| x.orientation() == Orientation::Reversed) && p < f {
                p = elclib::in_period(p, f, f + per);
            }
        }
    }
    Ok(Builder.update_vertex_on_edge(&v, p, &e, 0.0)?)
}

/// `FUN_tool_orientVinE(v, e)`: 0 when the vertex is not at an end of the edge, 1 at the first end, 2 at the last, 3 at
/// both.
pub fn fun_tool_orient_vin_e(v: &Vertex, e: &Edge) -> i32 {
    let (vf, vl) = top_exp::vertices(e, false);
    match (v.is_same(&vf), v.is_same(&vl)) {
        (false, false) => 0,
        (true, false) => 1,
        (false, true) => 2,
        (true, true) => 3,
    }
}

/// `FUN_tool_nggeomF(paronE, E, F, nggeomF, tol)`: the normal of the surface at a point of an edge. False when the point
/// is not nearer than `tol` to the surface.
pub fn fun_tool_nggeom_f_at_edge_with_tol(
    paron_e: f64,
    e: &Edge,
    f: &Face,
    nggeom: &mut Vec3,
    tol: f64,
) -> Result<bool> {
    let curve_on_f = || -> Result<Option<Pnt2d>> {
        let (mut first, mut last, mut ttol) = (0.0, 0.0, 0.0);
        let c2d = fc2d_curve_on_surface(e, f, &mut first, &mut last, &mut ttol, false)?;
        c2d.map(|c| Ok(c.value(paron_e)?)).transpose()
    };
    let mut oef = Orientation::External;
    let mut p2d = if fun_tool_orient_e_in_f_forward(e, f, &mut oef)? { curve_on_f()? } else { None };
    if p2d.is_none() {
        let p3d = BRepAdaptorCurve::new(e)?.d0(paron_e)?;
        let (mut p, mut d) = (Pnt2d::default(), 0.0);
        if fun_tool_proj_pon_f(&p3d, f, &mut p, &mut d, ExtFlag::MinMax, ExtAlgo::Grad)? {
            p2d = Some(p);
        } else {
            // try to compute new pcurve
            p2d = curve_on_f()?;
        }
        let Some(p) = p2d else {
            return Ok(false);
        };
        let mut p3duv = Pnt::default();
        fun_tool_value_on_face(&p, f, &mut p3duv)?;
        if p3duv.distance(&p3d) > tol {
            return Ok(false);
        }
    }
    if let Some(p) = p2d {
        *nggeom = fun_tool_nggeom_f(&p, f)?;
    }
    Ok(true)
}

/// `FUN_tool_nggeomF(paronE, E, F, nggeomF)`: within a hundred tolerances of the face.
pub fn fun_tool_nggeom_f_at_edge(paron_e: f64, e: &Edge, f: &Face, nggeom: &mut Vec3) -> Result<bool> {
    fun_tool_nggeom_f_at_edge_with_tol(paron_e, e, f, nggeom, bt::tolerance_face(f) * 1.0e2)
}

/// `FUN_tool_Eshared(v, F1, F2, Eshared)`: the edge that both faces have and that ends at the vertex.
pub fn fun_tool_e_shared(v: &Shape, f1: &Shape, f2: &Shape, eshared: &mut Shape) -> bool {
    let e1s: Vec<Shape> = Explorer::find(f1, ShapeEnum::Edge)
        .filter(|e1| Explorer::find(e1, ShapeEnum::Vertex).any(|x| x.is_same(v)))
        .collect();
    let mut of_f2 = Explorer::find(f2, ShapeEnum::Edge).filter(|e2| e1s.iter().any(|e1| e1.is_same(e2)));
    match of_f2.next() {
        Some(e2) => {
            *eshared = e2;
            true
        }
        None => false,
    }
}

/// `FUN_tool_parVonE(v, E, par)`: the parameter of a vertex on an edge. A vertex that is not of the edge may be where one
/// of its vertices is, or on its curve.
pub fn fun_tool_par_von_e(v: &Vertex, e: &Edge, par: &mut f64) -> Result<bool> {
    let tol = precision::confusion();
    let vertices = || Explorer::find(e, ShapeEnum::Vertex);
    let pt = bt::pnt(v);
    let mut of_e = vertices().find(|x| x.is_same(v));
    if of_e.is_none() {
        for vex in vertices() {
            if bt::pnt(&topods::vertex(&vex)?).is_equal(&pt, tol) {
                of_e = Some(vex);
                break;
            }
        }
    }
    if let Some(vex) = of_e {
        *par = bt::parameter(&topods::vertex(&vex)?, e)?;
        return Ok(true);
    }

    let bac = BRepAdaptorCurve::new(e)?;
    let ext = ext_pc(&pt, &bac, bac.first_parameter(), bac.last_parameter())?;
    match ext.as_deref().and_then(nearest_of) {
        Some((p, _)) => {
            *par = p;
            Ok(true)
        }
        None => Ok(false),
    }
}
