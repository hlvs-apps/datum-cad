// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_ProcessFaceInterferences.cxx`.

use occt_gp::{Dir, Pnt2d, Vec3};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, State};

use super::process_edge_interferences::is_tangent_to_face;
use crate::ds::{
    fun_unk_fstasta, fun_unkeep_unknown, DataMapOfShapeListOfShapeOn1State, DataStructure, HInterference, Kind,
    Transition,
};
use crate::error::Result;
use crate::tool::{
    fun_tool_bounds, fun_tool_curves_so, fun_tool_nggeom_f, fun_tool_par_f, nt, tggeom_e, ShapeClassifier,
};

/// A parameter inside an edge, away from its middle.
fn par_inside(e: &Edge) -> Result<f64> {
    let (mut f, mut l) = (0.0, 0.0);
    fun_tool_bounds(e, &mut f, &mut l)?;
    let par_t = 0.456789;
    Ok((1.0 - par_t) * f + par_t * l)
}

/// `FUN_mkTonF`, TopOpeBRepDS_ProcessFaceInterferences.cxx line 69: computes the transition face `f` / face `fs`, or edge
/// `e`, from the normals at a point of the edge. `e` has to be IN 2dmatter(f) and IN 2dmatter(fs). `false`: the edge is
/// degenerated, or the faces are tangent.
pub fn fun_mk_ton_f(f: &Face, fs: &Face, e: &Edge, t: &mut Transition) -> Result<bool> {
    if brep_tool::degenerated(e) {
        return Ok(false);
    }
    t.set(State::Unknown, State::Unknown, ShapeEnum::Face, ShapeEnum::Face);

    let tola = 1.0e-6;
    let pmil = par_inside(e)?;
    let mut tg_e = Vec3::default();
    if !tggeom_e(pmil, e, &mut tg_e)? {
        return Ok(false);
    }

    let mut uv_f = Pnt2d::default();
    if !fun_tool_par_f(e, pmil, f, &mut uv_f)? {
        return Ok(false);
    }

    let mut uv_fs = Pnt2d::default();
    if !fun_tool_par_f(e, pmil, fs, &mut uv_fs)? {
        return Ok(false);
    }

    // `ngF.Dot(tgE)` and `ngF ^ tgE` take a direction: the tangent is normalised.
    let ng_f = Dir::from_vec(fun_tool_nggeom_f(&uv_f, f)?)?;
    let tg_e = Dir::from_vec(tg_e)?;
    let xx = ng_f.dot(&tg_e).abs();
    if (1.0 - xx).abs() < tola {
        return Ok(false);
    }

    let mut nt_fs = Dir::default();
    if !nt(&uv_fs, fs, &mut nt_fs)? {
        return Ok(false);
    }
    let beafter = ng_f.crossed(&tg_e)?;
    let yy = beafter.dot(&nt_fs);
    if yy.abs() < tola {
        return Ok(false);
    }

    t.set_orientation(if yy < 0.0 { Orientation::Forward } else { Orientation::Reversed });
    Ok(true)
}

/// `FUN_edgeofface`, TopOpeBRepDS_ProcessFaceInterferences.cxx line 146: is `e` an edge of `f`?
pub fn fun_edgeofface(e: &Shape, f: &Shape) -> bool {
    let mut ex = Explorer::find(f, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        if ex.current().is_same(e) {
            return true;
        }
        ex.next();
    }
    false
}

/// `FUN_keepFinterference`, TopOpeBRepDS_ProcessFaceInterferences.cxx line 165: not when its edge is an edge of the face
/// that holds the interference.
pub fn fun_keep_f_interference(ds: &DataStructure, i: &HInterference, f: &Shape) -> bool {
    let i = i.get();
    i.as_face_edge().is_none() || !fun_edgeofface(&ds.shape(i.geometry(), true), f)
}

/// `FUN_unkeepFdoubleGBoundinterferences`, TopOpeBRepDS_ProcessFaceInterferences.cxx line 189: interferences at one edge
/// with two faces, bound in both, go.
pub fn fun_unkeep_f_double_g_bound_interferences(li: &mut Vec<HInterference>, bds: &DataStructure, six: i32) {
    let _ = (bds, six);
    let bound = |i: &HInterference| {
        let i = i.get();
        if i.transition().is_unknown() {
            return None;
        }
        i.as_shape_shape().map(|s| s.g_bound())
    };
    let mut it1 = 0;
    while let Some(i1) = li.get(it1).cloned() {
        occt_parallel::tick();
        let mut cond1 = false;
        if bound(&i1) == Some(true) {
            let (gt1, g1, st1, s1) = i1.get().gkgsks();
            let mut it2 = it1 + 1;
            while let Some(i2) = li.get(it2) {
                occt_parallel::tick();
                let (gt2, g2, st2, s2) = i2.get().gkgsks();
                let cond2 = bound(i2) == Some(true)
                    && gt2 == gt1
                    && gt1 == Kind::Edge
                    && g2 == g1
                    && st2 == st1
                    && st1 == Kind::Face
                    && s2 != s1;
                if cond2 {
                    cond1 = true;
                    li.remove(it2);
                } else {
                    it2 += 1;
                }
            }
        }
        if cond1 {
            li.remove(it1);
        } else {
            it1 += 1;
        }
    }
}

/// `FUN_resolveFUNKNOWN`, TopOpeBRepDS_ProcessFaceInterferences.cxx line 280: finds the states of unknown transitions of
/// the face `six` where it is tangent to another face along an edge. The others go.
pub fn fun_resolve_funknown(
    li: &mut Vec<HInterference>,
    bds: &DataStructure,
    six: i32,
    m_esp: &DataMapOfShapeListOfShapeOn1State,
    mut p_classif: Option<&mut ShapeClassifier>,
) -> Result<()> {
    let ff = topods::face(&bds.shape(six, true))?;

    // process interferences of LI with UNKNOWN transition
    for i1 in li.iter().filter(|i| is_tangent_to_face(i, Kind::Edge)) {
        let i = i1.get();
        let Some(fei) = i.as_face_edge() else {
            continue;
        };
        let ee = topods::edge(&bds.shape(i.geometry(), true))?;
        let fs = topods::face(&bds.shape(i.support(), true))?;

        // The face FF goes through the unknown transition T1 at the edge EE, relative to the face FS.
        // EE is an edge of FF or not. EE is a section edge. EE is a seam.
        let mut is_ee_gb = fei.g_bound();
        let mut ee_sp = ee.clone();
        if let Some(los1) = m_esp.seek(&ee).filter(|l| l.is_split()) {
            let los = los1.list_on_state();
            if let Some(first) = los.first() {
                ee_sp = topods::edge(first)?;
                if !ee_sp.is_same(&ee) {
                    is_ee_gb = false;
                }
                if los.len() > 1 {
                    // treat the case of multiple splits:
                    // select the split which lies on both faces
                    for a_e in los {
                        let a_e = topods::edge(a_e)?;
                        let pmil = par_inside(&a_e)?;
                        let mut uv_f = Pnt2d::default();
                        if fun_tool_par_f(&a_e, pmil, &ff, &mut uv_f)? && fun_tool_par_f(&a_e, pmil, &fs, &mut uv_f)? {
                            ee_sp = a_e;
                            break;
                        }
                    }
                }
            }
        }
        let mut is_so = true;
        if !ee_sp.is_same(&ee) && !fun_tool_curves_so(&ee_sp, &ee, &mut is_so)? {
            continue;
        }

        let (mut stateb, mut statea) = (State::Unknown, State::Unknown);
        let mut t = Transition::new();
        if fun_mk_ton_f(&ff, &fs, &ee_sp, &mut t)? {
            stateb = t.before();
            statea = t.after();
        } else {
            let mut p_class = None;
            if let Some(c) = p_classif.as_deref_mut() {
                // find Solids of the same object rank as FS
                // to determine transition relatively solid rather then face
                // if possible
                let rank_fs = bds.ancestor_rank(i.support());
                let s_ref = bds.shape(rank_fs, true);
                if Explorer::find(&s_ref, ShapeEnum::Solid).more() {
                    c.set_reference(&s_ref)?;
                    p_class = Some(c);
                }
            }
            fun_unk_fstasta(&ff, &fs, &ee_sp, is_ee_gb, &mut stateb, &mut statea, p_class)?;
        }
        if stateb == State::Unknown || statea == State::Unknown {
            continue;
        }

        if !is_so {
            std::mem::swap(&mut stateb, &mut statea);
        }
        i1.change(|i| i.change_transition().set(stateb, statea, ShapeEnum::Face, ShapeEnum::Face));
    }
    fun_unkeep_unknown(li, bds, six)
}
