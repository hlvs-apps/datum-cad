// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_TOOL.{hxx,cxx}`: the functions of `TopOpeBRepTool_TOOL` that `HBuilder` and `ChFi3d` reach

use std::sync::Arc;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{GeomSurface, SurfaceType};
use occt_gp::{precision, Dir, Dir2d, Pnt2d, Vec2d, Vec3};
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Builder, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex,
};

use crate::error::{Error, Result};
use crate::tool::curves_2d::fc2d_change_new_curve;
use crate::tool::{basis_curve2d, basis_surface_of_face, fc2d_curve_on_surface, fun_ds_copy_edge, fun_ds_parameter};

/// `CheckEdgeLength`: is an edge with one vertex longer than nothing?
pub(crate) fn check_edge_length(e: &Edge) -> Result<bool> {
    let bc = BRepAdaptorCurve::new(e)?;
    let mut a_m = IndexedMapOfShape::new();
    top_exp::map_shapes(e, ShapeEnum::Vertex, &mut a_m);
    if a_m.extent() != 1 {
        return Ok(true);
    }
    const N: i32 = 10;
    let (f, l) = (bc.first_parameter(), bc.last_parameter());
    let dt = (l - f) / f64::from(N);
    let mut ln = 0.0;
    let mut p1 = bc.d0(f)?;
    for i in 1..=N {
        let p2 = bc.d0(if i == N { l } else { f + f64::from(i) * dt })?;
        ln += p1.distance(&p2);
        p1 = p2;
    }
    Ok(ln > precision::confusion())
}

/// `TopOpeBRepTool_TOOL::ClosedE(E, vclo)`: the vertex at both ends of the edge. An INTERNAL one does not count.
pub fn closed_e(e: &Edge) -> Result<Option<Vertex>> {
    if bt::degenerated(e) {
        return Ok(None);
    }
    let mut vertices = Explorer::find(e, ShapeEnum::Vertex).filter(|v| v.orientation() != Orientation::Internal);
    let Some(vv) = vertices.next() else {
        return Ok(None);
    };
    Ok(if vertices.any(|v| v.is_same(&vv)) { Some(topods::vertex(&vv)?) } else { None })
}

/// `FUN_tool_sortVonE`: sorts the vertices by their parameter on the edge. Of several with one parameter the last stays.
fn fun_tool_sort_von_e(lov: &mut Vec<Shape>, e: &Edge) -> Result<()> {
    let mut by_parameter: Vec<(f64, Shape)> = Vec::with_capacity(lov.len());
    for v in lov.iter() {
        let par = bt::parameter(&topods::vertex(v)?, e)?;
        match by_parameter.iter_mut().find(|(p, _)| *p == par) {
            Some(known) => known.1 = v.clone(),
            None => by_parameter.push((par, v.clone())),
        }
    }
    by_parameter.sort_by(|a, b| a.0.total_cmp(&b.0));
    *lov = by_parameter.into_iter().map(|(_, v)| v).collect();
    Ok(())
}

/// `TopOpeBRepTool_TOOL::SplitE(Eanc, Splits)`: appends the parts of the edge between its vertices. False for an edge
/// with two vertices or less.
pub fn split_e(eanc: &Edge, splits: &mut Vec<Shape>) -> Result<bool> {
    let o_eanc = eanc.orientation();
    let efor = eanc.oriented(Orientation::Forward);
    let mut lov: Vec<Shape> = Explorer::find(&efor, ShapeEnum::Vertex).collect();
    if lov.len() <= 2 {
        return Ok(false);
    }
    fun_tool_sort_von_e(&mut lov, &efor)?;
    let mut vertices = lov.iter();
    let Some(v0) = vertices.next() else {
        return Ok(false);
    };
    let mut v0 = topods::vertex(v0)?;
    for v in vertices {
        let v = topods::vertex(v)?;
        let par0 = bt::parameter(&v0, &efor)?;
        let par = bt::parameter(&v, &efor)?;
        let mut ed = Shape::default();
        fun_ds_copy_edge(&efor, &mut ed)?;
        v0 = v0.oriented(Orientation::Forward);
        Builder.add(&ed, &v0)?;
        fun_ds_parameter(&ed, &v0, par0)?;
        let v = v.oriented(Orientation::Reversed);
        Builder.add(&ed, &v)?;
        fun_ds_parameter(&ed, &v, par)?;
        splits.push(ed.oriented(o_eanc));
        v0 = v;
    }
    Ok(true)
}

/// `TopOpeBRepTool_TOOL::TggeomE`: the tangent at the parameter, which has to be on the curve.
pub fn tggeom_e_on_curve(par: f64, bc: &BRepAdaptorCurve, tg: &mut Vec3) -> Result<bool> {
    let (f, l) = (bc.first_parameter(), bc.last_parameter());
    let tolp = bc.resolution(bc.tolerance())?;
    let onf = (f - par).abs() < tolp;
    let onl = (l - par).abs() < tolp;
    let inbounds = f < par && par < l;
    if !inbounds && !onf && !onl {
        return Ok(false);
    }
    *tg = bc.d1(par)?.d1;
    tg.normalize()?;
    Ok(true)
}

/// `TopOpeBRepTool_TOOL::TggeomE` of an edge. False for a degenerated one and one without length.
pub fn tggeom_e(par: f64, e: &Edge, tg: &mut Vec3) -> Result<bool> {
    if bt::degenerated(e) || !check_edge_length(e)? {
        return Ok(false);
    }
    tggeom_e_on_curve(par, &BRepAdaptorCurve::new(e)?, tg)
}

/// `TopOpeBRepTool_TOOL::UVISO(PC, isoU, isoV, d2d, o2d)`: is the curve a line along v (`iso_u`) or along u (`iso_v`)?
/// Its direction is given for every line, its origin for one of these.
pub fn uviso(pc: Option<&HCurve2d>, iso_u: &mut bool, iso_v: &mut bool, d2d: &mut Dir2d, o2d: &mut Pnt2d) -> bool {
    *iso_u = false;
    *iso_v = false;
    let Some(pc) = pc else {
        return false;
    };
    let lll = basis_curve2d(pc);
    let Curve2d::Line(l) = &*lll else {
        return false;
    };
    *d2d = *l.direction();
    let tol = precision::parametric(precision::confusion());
    *iso_u = d2d.x().abs() < tol;
    *iso_v = d2d.y().abs() < tol;
    if !*iso_u && !*iso_v {
        return false;
    }
    *o2d = *l.location();
    true
}

/// `TopOpeBRepTool_TOOL::TrslUVModifE(t2d, F, E)`: moves the curve of the edge on the face. The C++ moves the curve
/// itself, and with it all other edges that share it.
pub fn trsl_uv_modif_e(t2d: &Vec2d, f: &Face, e: &Edge) -> Result<bool> {
    let (mut first, mut last, mut tol) = (0.0, 0.0, 0.0);
    let Some(mut pc) = fc2d_curve_on_surface(e, f, &mut first, &mut last, &mut tol, false)? else {
        return Ok(false);
    };
    Arc::make_mut(&mut pc).translate(t2d)?;
    fc2d_change_new_curve(e, f, &pc);
    Builder.update_edge_pcurve_face(e, Some(pc), f, tol)?;
    Ok(true)
}

/// `TopOpeBRepTool_TOOL::Nt(uv, f, normt)`: the normal of the face with its orientation.
pub fn nt(uv: &Pnt2d, f: &Face, normt: &mut Dir) -> Result<bool> {
    let mut ng = Vec3::default();
    if !nggeom_f(uv, f, &mut ng)? {
        return Ok(false);
    }
    *normt = Dir::from_vec(ng)?;
    if f.orientation() == Orientation::Reversed {
        normt.reverse();
    }
    Ok(true)
}

/// `TopOpeBRepTool_TOOL::NggeomF(uv, f, ng)`, `FUN_ngF`: the normal of the surface, taken beside the apex of a cone and
/// from the centre at the pole of a sphere.
pub fn nggeom_f(uv: &Pnt2d, f: &Face, ng: &mut Vec3) -> Result<bool> {
    let bs = BRepAdaptorSurface::new(f, true)?;
    let tol3d = bs.tolerance();
    let tolu = bs.u_resolution(tol3d);
    let tolv = bs.v_resolution(tol3d);
    let r = bs.d1(uv.x(), uv.y())?;
    let delta = min_duv(f)? * 1.0e-1;
    let du = r.d1u.magnitude();
    let dv = r.d1v.magnitude();
    if du < tolu || dv < tolv {
        let st = bs.get_type();
        if st == SurfaceType::Cone {
            let apex = uv.x().abs() < tolu && uv.y().abs() < tolv;
            if apex {
                *ng = Vec3::from_dir(bs.cone()?.axis().direction());
                ng.reverse();
                return Ok(true);
            } else if du < tolu {
                let vf = bs.first_v_parameter();
                let y = if (vf - uv.y()).abs() < tolu { vf + delta } else { vf - delta };
                let r = bs.d1(uv.x(), y)?;
                *ng = r.d1u.crossed(&r.d1v);
                return Ok(true);
            }
        }
        if st == SurfaceType::Sphere {
            let pisur2 = std::f64::consts::PI * 0.5;
            let (u, v) = (uv.x(), uv.y());
            if (v - pisur2).abs() < tolv || (v + pisur2).abs() < tolv {
                *ng = Vec3::from_points(bs.sphere()?.location(), &bs.d0(u, v)?);
                return Ok(true);
            }
        }
        return Ok(false);
    }
    *ng = Vec3::from_dir(&Dir::from_vec(r.d1u)?.crossed(&Dir::from_vec(r.d1v)?)?);
    Ok(true)
}

/// `TopOpeBRepTool_TOOL::minDUV(F)`: the smaller range of the parameters.
pub fn min_duv(f: &Face) -> Result<f64> {
    let bs = BRepAdaptorSurface::new(f, true)?;
    let delta = bs.last_u_parameter() - bs.first_u_parameter();
    let tmp = bs.last_v_parameter() - bs.first_v_parameter();
    Ok(if tmp < delta { tmp } else { delta })
}

/// How a shape lies in the shape it is part of, as `TopOpeBRepTool_TOOL` numbers it. 0: not at all.
pub const FORWARD: i32 = 1;
pub const REVERSED: i32 = 2;
pub const INTERNAL: i32 = 3;
pub const EXTERNAL: i32 = 4;
/// The vertex at both ends of an edge, or the seam of a face.
pub const CLOSING: i32 = 5;

/// `TopOpeBRepTool_TOOL::ClosedS(F)`: is the surface closed and periodic?
pub fn closed_s(f: &Face) -> bool {
    basis_surface_of_face(f)
        .is_some_and(|s| (s.is_u_closed() && s.is_u_periodic()) || (s.is_v_closed() && s.is_v_periodic()))
}

/// `TopOpeBRepTool_TOOL::IsClosingE(E, F)`: is the edge a seam that the face has on both sides?
pub fn is_closing_e(e: &Edge, f: &Face) -> bool {
    Explorer::find(f, ShapeEnum::Edge).filter(|x| x.is_same(e)).count() == 2 && bt::is_closed_on_face(e, f)
}

/// `TopOpeBRepTool_TOOL::OriinSor(sub, S, checkclo)`: how a vertex lies in an edge, an edge in a face, or any shape in
/// another. `CLOSING` only with `checkclo`.
pub fn oriin_sor(sub: &Shape, s: &Shape, checkclo: bool) -> Result<i32> {
    if checkclo {
        match s.shape_type() {
            ShapeEnum::Edge => {
                if sub.shape_type() != ShapeEnum::Vertex {
                    return Ok(0);
                }
                if closed_e(&topods::edge(s)?)?.is_some_and(|vclo| sub.is_same(&vclo)) {
                    return Ok(CLOSING);
                }
            }
            ShapeEnum::Face => {
                if sub.shape_type() != ShapeEnum::Edge {
                    return Ok(0);
                }
                let f = topods::face(s)?;
                if closed_s(&f) && is_closing_e(&topods::edge(sub)?, &f) {
                    return Ok(CLOSING);
                }
            }
            _ => {}
        }
    }
    let found = Explorer::find(s, sub.shape_type()).find(|x| x.is_same(sub));
    Ok(found.map_or(0, |x| match x.orientation() {
        Orientation::Forward => FORWARD,
        Orientation::Reversed => REVERSED,
        Orientation::Internal => INTERNAL,
        Orientation::External => EXTERNAL,
    }))
}

/// `TopOpeBRepTool_TOOL::Vertices(E, Vces)`: the vertices of the edge, the FORWARD one first if the edge is FORWARD, the
/// REVERSED one first if it is REVERSED.
pub fn vertices(e: &Edge) -> Result<[Vertex; 2]> {
    let (v1, v2) = top_exp::vertices(e, false);
    if v1.is_null() || v2.is_null() {
        return Err(Error::NullObject("TopOpeBRepTool_TOOL::Vertices"));
    }
    let in_order = bt::parameter(&v1, e)? < bt::parameter(&v2, e)?;
    Ok(if in_order != (e.orientation() == Orientation::Reversed) { [v1, v2] } else { [v2, v1] })
}

/// `TopOpeBRepTool_TOOL::ParE(Iv, E)`: the parameter of the first (1) or second (2) of those vertices.
pub fn par_e(iv: i32, e: &Edge) -> Result<f64> {
    let [v1, v2] = vertices(e)?;
    Ok(bt::parameter(if iv == FORWARD { &v1 } else { &v2 }, e)?)
}

/// `TopOpeBRepTool_TOOL::TgINSIDE(v, E, Tg, OvinE)`: the tangent of the edge at one of its vertices, into the edge.
/// `ov_in_e` is how the vertex lies in the edge.
pub fn tg_inside(v: &Vertex, e: &Edge, tg: &mut Vec3, ov_in_e: &mut i32) -> Result<bool> {
    let efor = e.oriented(Orientation::Forward);
    let ov_e = oriin_sor(v, &efor, true)?;
    if ov_e == 0 {
        return Ok(false);
    }
    *ov_in_e = ov_e;
    let par = match ov_e {
        CLOSING => par_e(FORWARD, &efor)?,
        FORWARD | REVERSED => par_e(ov_e, &efor)?,
        _ => bt::parameter(v, e)?,
    };
    if !tggeom_e(par, &efor, tg)? {
        return Ok(false);
    }
    if ov_e == REVERSED {
        tg.reverse();
    }
    Ok(true)
}
