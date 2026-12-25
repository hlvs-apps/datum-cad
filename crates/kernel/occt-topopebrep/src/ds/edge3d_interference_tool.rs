// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Edge3dInterferenceTool.{hxx,cxx}`.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d};
use occt_gp::{precision, Dir, Pnt, Vec3};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Edge, Face, Orientation, Shape, ShapeEnum, State};

use crate::ds::{HInterference, Kind};
use crate::error::{Error, Result};
use crate::tool::{
    fun_tool_nggeom_f, fun_tool_nggeom_f_at_edge, fun_tool_orient_e_in_f_forward, fun_tool_par_von_e,
    fun_tool_proj_pon_e, tggeom_e,
};
use crate::top_trans::SurfaceTransition;

/// `FUN_Raise`.
const RAISE: Error = Error::Program("Edge3dInterferenceTool");

/// Computes edge / face complex transitions. The interferences of the reference edge are
/// `I = (T on face, G = point or vertex, S = edge)`.
#[derive(Clone, Debug)]
pub struct Edge3dInterferenceTool {
    face_oriented: i32,
    tool: SurfaceTransition,
    tole: f64,
    ref_def: bool,
    /// 0: the edges meet at a point. 1: at a vertex on the shape of the reference edge. 2: at a vertex on the shape of
    /// the other edge. 3: at a vertex on both.
    is_vertex: i32,
    /// Only for 2 and 3.
    v_on_oo: Shape,
    /// Only for 0 and 1.
    p3d: Pnt,
    tgtref: Dir,
}

impl Default for Edge3dInterferenceTool {
    /// `TopOpeBRepDS_Edge3dInterferenceTool()`. The C++ leaves the tolerance and `myIsVertex` unwritten.
    fn default() -> Self {
        Self {
            face_oriented: 0,
            tool: SurfaceTransition::new(),
            tole: 0.0,
            ref_def: false,
            is_vertex: 0,
            v_on_oo: Shape::default(),
            p3d: Pnt::default(),
            tgtref: Dir::default(),
        }
    }
}

/// `FUN_hasparam`, TopOpeBRepDS_Edge3dInterferenceTool.cxx line 58: the parameter of the geometry on the edge that holds
/// the interference.
fn fun_hasparam(i: &HInterference, paron_e: &mut f64) -> bool {
    let i = i.get();
    let par = match i.geometry_type() {
        Kind::Point => i.as_curve_point().map(|c| c.parameter()),
        Kind::Vertex => i.as_edge_vertex().map(|c| c.parameter()),
        _ => return true,
    };
    match par {
        Some(p) => {
            *paron_e = p;
            true
        }
        None => false,
    }
}

/// `FUN_paronOOE`, TopOpeBRepDS_Edge3dInterferenceTool.cxx line 88.
fn fun_paron_ooe(oo_e: &Edge, is_vertex: i32, v_on_oo: &Shape, p3d: &Pnt, paron_oo_e: &mut f64) -> Result<bool> {
    if is_vertex > 1 {
        return fun_tool_par_von_e(&topods::vertex(v_on_oo)?, oo_e, paron_oo_e);
    }
    let mut dist = 0.0;
    let ok = fun_tool_proj_pon_e(p3d, oo_e, paron_oo_e, &mut dist)?;
    let mut tol = brep_tool::tolerance_edge(oo_e) * 1.0e3;
    if tol > 1.0e-2 {
        tol = 1.0e-2;
    }
    Ok(ok && dist <= tol)
}

/// `FUN_keepIonF`, TopOpeBRepDS_Edge3dInterferenceTool.cxx line 119: is an interference
/// `I=(TonF,G=point/vertex,S=<E>)` to add to the tool that resolves 3d complex transitions on the edge E?
fn fun_keep_ion_f(tgref: &Vec3, par_e: f64, e: &Edge, f: &Face, tola: f64) -> Result<bool> {
    let mut tmp = Vec3::default();
    if !tggeom_e(par_e, e, &mut tmp)? {
        return Ok(false);
    }
    let tg_e = Vec3(Dir::from_vec(tmp)?.xyz());
    let prod = tgref.dot(&tg_e).abs();
    if (1.0 - prod).abs() < tola {
        // <Eref> & <E> are tangent edges
        return Ok(false);
    }
    let mut dd = Vec3::default();
    let ok = fun_tool_nggeom_f_at_edge(par_e, e, f, &mut dd)?;
    let ng_f = Vec3(Dir::from_vec(dd)?.xyz());
    if !ok {
        return Ok(false);
    }
    let prod = tgref.crossed(&tg_e).dot(&ng_f).abs();
    Ok((1.0 - prod).abs() >= tola)
}

/// Is the transition FORWARD or REVERSED? It then describes a 2d transition.
fn is2d(i: &HInterference) -> bool {
    matches!(i.get().transition().orientation(State::In), Orientation::Forward | Orientation::Reversed)
}

impl Edge3dInterferenceTool {
    pub fn new() -> Self {
        Self::default()
    }

    /// `TopOpeBRepDS_Edge3dInterferenceTool::InitPointVertex`, TopOpeBRepDS_Edge3dInterferenceTool.cxx line 171.
    pub fn init_point_vertex(&mut self, is_vertex: i32, v_on_oo: &Shape) {
        self.is_vertex = is_vertex;
        if is_vertex > 1 {
            self.v_on_oo = v_on_oo.clone();
        }
    }

    /// `TopOpeBRepDS_Edge3dInterferenceTool::Init`, TopOpeBRepDS_Edge3dInterferenceTool.cxx line 189: the reference data
    /// for `I = (T on <F>, G=POINT/VERTEX, S=<E>)`, an interference on `eref`. `e` is an edge of `f`.
    pub fn init(&mut self, eref: &Shape, e: &Shape, f: &Shape, i: &HInterference) -> Result<()> {
        let eref = topods::edge(eref)?;
        let e = topods::edge(e)?;
        let f = topods::face(f)?;
        self.ref_def = false;

        self.tole = precision::angular();

        let mut pref = 0.0;
        if !fun_hasparam(i, &mut pref) {
            return Err(RAISE);
        }
        self.p3d = BRepAdaptorCurve::new(&eref)?.d0(pref)?;
        let mut tmp = Vec3::default();
        if !tggeom_e(pref, &eref, &mut tmp)? {
            return Err(RAISE);
        }
        let tgref = Dir::from_vec(tmp)?;

        let mut p_oo = 0.0;
        if !fun_paron_ooe(&e, self.is_vertex, &self.v_on_oo, &self.p3d, &mut p_oo)? {
            return Err(RAISE);
        }
        if !tggeom_e(p_oo, &e, &mut tmp)? {
            return Err(RAISE);
        }
        let tg_oo = Dir::from_vec(tmp)?;

        let dot = 1.0 - tgref.dot(&tg_oo).abs();
        if dot.abs() < precision::confusion() {
            return Ok(());
        }

        // <myrefdef> :
        if !fun_keep_ion_f(&Vec3(tgref.xyz()), p_oo, &e, &f, self.tole)? {
            // <Eref> is tangent to <F>,
            // If the transition is FORWARD or REVERSED, it describes a 2d
            // transition (while crossing <E> on <F>), we do not keep it.
            if is2d(i) {
                return Ok(());
            }
        }
        self.ref_def = true;

        // <myFaceOriented> :
        self.face_oriented = i.get().transition().index()?;

        // <myTgtref>
        self.tgtref = tgref;

        let norm = tg_oo.crossed(&tgref)?;
        self.tool.reset_flat(&tg_oo, &norm)
    }

    /// `TopOpeBRepDS_Edge3dInterferenceTool::Add`, TopOpeBRepDS_Edge3dInterferenceTool.cxx line 276, for
    /// `I = (T on <F>, G=POINT/VERTEX, S=<E>)`, an interference on `eref`.
    pub fn add(&mut self, eref: &Shape, e: &Shape, f: &Shape, i: &HInterference) -> Result<()> {
        if !self.ref_def {
            self.init(eref, e, f, i)?;
        }
        if !self.ref_def {
            return Ok(());
        }

        let e = topods::edge(e)?;
        let f = topods::face(f)?;

        let mut p_oo = 0.0;
        if !fun_paron_ooe(&e, self.is_vertex, &self.v_on_oo, &self.p3d, &mut p_oo)? {
            return Ok(());
        }
        let uv = BRepAdaptorCurve2d::new(&e, &f)?.adaptor().d0(p_oo)?;

        if !fun_keep_ion_f(&Vec3(self.tgtref.xyz()), p_oo, &e, &f, self.tole)? && is2d(i) {
            return Ok(());
        }

        let oriloc = i.get().transition().orientation(State::In);
        let mut oritan = Orientation::Forward;
        if !fun_tool_orient_e_in_f_forward(&e, &f, &mut oritan)? {
            return Ok(());
        }

        let norm = Dir::from_vec(fun_tool_nggeom_f(&uv, &f)?)?;
        self.tool.compare_flat(self.tole, &norm, oriloc, oritan)
    }

    /// `TopOpeBRepDS_Edge3dInterferenceTool::Transition`, TopOpeBRepDS_Edge3dInterferenceTool.cxx line 332.
    pub fn transition(&self, i: &HInterference) -> Result<()> {
        let stb = self.tool.state_before()?;
        let sta = self.tool.state_after()?;
        i.change(|i| {
            i.set_support(self.face_oriented);
            i.change_transition().set(stb, sta, ShapeEnum::Face, ShapeEnum::Face);
        });
        Ok(())
    }
}
