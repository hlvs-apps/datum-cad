// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_ProcessInterferencesTool.{hxx,cxx}`.

use std::collections::BTreeSet;

use occt_gp::precision;
use occt_topo::brep::tool as brep_tool;
use occt_topo::topods;
use occt_topo::{Orientation, Shape, ShapeEnum, State};

use super::export::{fds_assign, fds_copy, fun_ds_get_vsdm, fun_ds_sdm, idata};
use super::interference_tool::{make_curve_interference, make_edge_interference, make_edge_vertex_interference};
use crate::ds::{Config, DataStructure, HInterference, Interference, Kind, Tki, Transition};
use crate::error::Result;
use crate::tool::{closed_e, fun_tool_e_shared, fun_tool_maxtol};

/// `MakeCPVInterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 37: a transition at the point or vertex `gi`
/// (`gk`) with the parameter `p` on the curve `si`.
pub fn make_cpv_interference(t: &Transition, si: i32, gi: i32, p: f64, gk: Kind) -> HInterference {
    make_curve_interference(t, Kind::Curve, si, gk, gi, p)
}

/// `MakeEPVInterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 52: a transition at the point or vertex `gi`
/// (`gk`) with the parameter `p` on the edge `si`. `b`: the geometry is a vertex of the shape that holds the
/// interference. An error when `gk` is neither: the C++ returns a null handle.
pub fn make_epv_interference(t: &Transition, si: i32, gi: i32, p: f64, gk: Kind, b: bool) -> Result<HInterference> {
    match gk {
        Kind::Point => make_edge_interference(t, Kind::Edge, si, gk, gi, p),
        Kind::Vertex => {
            let i = make_edge_vertex_interference(*t, si, gi, b, Config::UnshGeometry, p);
            i.change(|i| i.set_geometry_type(gk));
            Ok(i)
        }
        _ => Err(crate::error::Error::NullObject("MakeEPVInterference")),
    }
}

/// `MakeEPVInterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 81: with the kind `sk` of the support `s`.
pub fn make_epv_interference_on(
    t: &Transition,
    s: i32,
    g: i32,
    p: f64,
    gk: Kind,
    sk: Kind,
    b: bool,
) -> Result<HInterference> {
    let i = make_epv_interference(t, s, g, p, gk, b)?;
    i.change(|i| i.set_support_type(sk));
    Ok(i)
}

/// `FUN_hasStateShape`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 99: is the transition `(state, shape)` before or
/// after?
pub fn fun_has_state_shape(t: &Transition, state: State, shape: ShapeEnum) -> bool {
    let b = t.before() == state && t.shape_before() == shape;
    let a = t.after() == state && t.shape_after() == shape;
    b || a
}

/// Moves the interferences that `sel` takes from `l1` to the end of `l2` and returns the length of `l2`.
fn select(l1: &mut Vec<HInterference>, l2: &mut Vec<HInterference>, sel: impl Fn(&Interference) -> bool) -> i32 {
    l1.retain(|i| {
        let taken = sel(&i.get());
        if taken {
            l2.push(i.clone());
        }
        !taken
    });
    l2.len() as i32
}

/// `FUN_selectTRASHAinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 111.
pub fn fun_select_trash_ainterference(
    l1: &mut Vec<HInterference>,
    sha2: ShapeEnum,
    l2: &mut Vec<HInterference>,
) -> Result<i32> {
    Ok(select(l1, l2, |i| i.transition().shape_before() == sha2 || i.transition().shape_after() == sha2))
}

/// `FUN_selectITRASHAinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 141.
pub fn fun_select_itrash_ainterference(
    l1: &mut Vec<HInterference>,
    index: i32,
    l2: &mut Vec<HInterference>,
) -> Result<i32> {
    if index == 0 {
        return Ok(0);
    }
    for i in l1.iter() {
        i.get().transition().index()?;
    }
    Ok(select(l1, l2, |i| i.transition().index_before() == index))
}

/// `FUN_selectTRAUNKinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 173.
pub fn fun_select_traun_kinterference(l1: &mut Vec<HInterference>, l2: &mut Vec<HInterference>) -> Result<i32> {
    Ok(select(l1, l2, |i| i.transition().is_unknown()))
}

/// `FUN_selectTRAORIinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 200.
pub fn fun_select_traor_iinterference(
    l1: &mut Vec<HInterference>,
    o: Orientation,
    l2: &mut Vec<HInterference>,
) -> Result<i32> {
    Ok(select(l1, l2, |i| i.transition().orientation(State::In) == o))
}

/// `FUN_selectGKinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 229.
pub fn fun_select_g_kinterference(l1: &mut Vec<HInterference>, gk: Kind, l2: &mut Vec<HInterference>) -> Result<i32> {
    Ok(select(l1, l2, |i| i.geometry_type() == gk))
}

/// `FUN_selectSKinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 254.
pub fn fun_select_s_kinterference(l1: &mut Vec<HInterference>, sk: Kind, l2: &mut Vec<HInterference>) -> Result<i32> {
    Ok(select(l1, l2, |i| i.support_type() == sk))
}

/// `FUN_selectGIinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 280.
pub fn fun_select_g_iinterference(l1: &mut Vec<HInterference>, gi: i32, l2: &mut Vec<HInterference>) -> i32 {
    if gi == 0 {
        return 0;
    }
    select(l1, l2, |i| i.geometry() == gi)
}

/// `FUN_selectSIinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 310.
pub fn fun_select_s_iinterference(l1: &mut Vec<HInterference>, si: i32, l2: &mut Vec<HInterference>) -> i32 {
    if si == 0 {
        return 0;
    }
    select(l1, l2, |i| i.support() == si)
}

/// `FUN_interfhassupport`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 340: is `s` the support of the interference?
pub fn fun_interfhassupport(ds: &DataStructure, i: &HInterference, s: &Shape) -> bool {
    ds.shape(i.get().support(), true).is_same(s)
}

/// `FUN_transitionEQUAL`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 355.
pub fn fun_transition_equal(t1: &Transition, t2: &Transition) -> Result<bool> {
    Ok(fun_transition_stateequal(t1, t2)? && fun_transition_shapeequal(t1, t2)? && fun_transition_indexequal(t1, t2)?)
}

/// `FUN_transitionSTATEEQUAL`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 367.
pub fn fun_transition_stateequal(t1: &Transition, t2: &Transition) -> Result<bool> {
    Ok(t1.before() == t2.before() && t1.after() == t2.after())
}

/// `FUN_transitionSHAPEEQUAL`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 376.
pub fn fun_transition_shapeequal(t1: &Transition, t2: &Transition) -> Result<bool> {
    Ok(t1.shape_before() == t2.shape_before() && t1.shape_after() == t2.shape_after())
}

/// `FUN_transitionINDEXEQUAL`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 385.
pub fn fun_transition_indexequal(t1: &Transition, t2: &Transition) -> Result<bool> {
    Ok(t1.index_before() == t2.index_before() && t1.index_after() == t2.index_after())
}

/// `FUN_reducedoublons`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 394.
pub fn fun_reducedoublons(li: &mut Vec<HInterference>, bds: &DataStructure, six: i32) -> Result<()> {
    let e = bds.shape(six, true);

    // process interferences of LI with VERTEX geometry
    let mut it1 = 0;
    while let Some(i1) = li.get(it1).map(|i| i.get()) {
        occt_parallel::tick();
        let mut it2 = it1 + 1;
        while let Some(i2) = li.get(it2).map(|i| i.get()) {
            occt_parallel::tick();
            if i1.gkgsks() != i2.gkgsks() || !fun_transition_equal(i1.transition(), i2.transition())? {
                it2 += 1;
                continue;
            }
            let mut idt = true;
            if let (Some(evi1), Some(evi2)) = (i1.as_edge_vertex(), i2.as_edge_vertex()) {
                // On the closing vertex of E any two are the same. The C++ means to ask whether the geometry is that
                // vertex, but compares it with itself.
                if closed_e(&topods::edge(&e)?)?.is_none() {
                    // if interf are EVI compare parameters
                    let tol_e = fun_tool_maxtol(&e)?;
                    let t = precision::parametric(tol_e);
                    let dd = evi1.parameter() - evi2.parameter();
                    idt = dd.abs() <= t;
                }
            }
            if idt {
                // I1 and I2 are identical: I2 goes.
                li.remove(it2);
            } else {
                it2 += 1;
            }
        }
        it1 += 1;
    }
    Ok(())
}

/// `FUN_unkeepUNKNOWN`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 501.
pub fn fun_unkeep_unknown(li: &mut Vec<HInterference>, bds: &DataStructure, six: i32) -> Result<()> {
    let _ = (bds, six);
    li.retain(|i| !i.get().transition().is_unknown());
    Ok(())
}

/// Where the vertex of an interference lies, and that vertex on the other shape: `Gsta` and `OOv` of the C++.
///
/// `sta` is 1 on the edge's shape, 2 on the other one, 3 on both.
#[derive(Clone, Debug, Default)]
pub(crate) struct VertexOnShapes {
    pub sta: i32,
    pub oov: Shape,
    /// The index of the vertex with the same domain, 0 when there is none.
    pub oog: i32,
}

impl VertexOnShapes {
    /// For the vertex `g` at an edge whose shape has the rank `rank_e`. What is not set anew stays.
    pub fn set(&mut self, bds: &DataStructure, g: i32, rank_e: i32) -> Result<()> {
        let vg = bds.shape(g, true);
        let hsd = fun_ds_get_vsdm(bds, g, &mut self.oog)?;
        if bds.ancestor_rank_of(&vg) != rank_e {
            // vG not on E
            self.oov = vg;
            self.sta = if hsd { 3 } else { 2 };
        } else {
            // vG on E
            if hsd {
                self.oov = bds.shape(self.oog, true);
            }
            self.sta = if hsd { 3 } else { 1 };
        }
        Ok(())
    }
}

/// `FUN_select3dI`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 531.
///
/// Attached to a given edge, `lfe = {I=(T(face),G=POINT,S=EDGE)}/ {I=(T(face),G=VERTEX,S=EDGE)}` is a set of
/// interferences of the same kind of geometry. It is split into `l3dfe`, sets of interferences with the same geometry
/// that describe 3d complex transitions, and the rest.
fn fun_select3d_i(
    six: i32,
    bds: &DataStructure,
    lfe: &mut Vec<HInterference>,
    lferesi: &mut Vec<HInterference>,
    l3dfe: &mut Vec<HInterference>,
) -> Result<i32> {
    l3dfe.clear();
    lferesi.clear();
    if lfe.len() <= 1 {
        return Ok(0);
    }

    let e = topods::edge(&bds.shape(six, true))?;
    let rank_e = bds.ancestor_rank_of(&e);
    let mut vos = VertexOnShapes::default();

    let mut it1 = 0;
    while let Some(i1) = lfe.get(it1).cloned() {
        occt_parallel::tick();
        let mut complex3d = false;
        let mut d1 = idata(&i1);
        if d1.gt == Kind::Vertex {
            vos.set(bds, d1.g, rank_e)?;
        }

        let mut it2 = it1 + 1;
        while let Some(i2) = lfe.get(it2).cloned() {
            occt_parallel::tick();
            let d2 = idata(&i2);
            if d2.gt != d1.gt {
                break;
            }

            let f1 = bds.shape(d1.ib, true);
            let f2 = bds.shape(d2.ib, true);

            // same domain faces, -> 2d interferences
            if d1.ib == d2.ib || fun_ds_sdm(bds, &f1, &f2) {
                lferesi.push(i2);
                lfe.remove(it2);
                continue;
            }

            // a. if (S2 == S1) ->ok
            // b. else :
            //     if (G is POINT on Fi i = 1,2) ->continue
            //     else : look for E1(edge S1) on F1(IB1) shared by F2(IB2)
            //            with bound G.
            let mut same_s_or_shared_e = d2.st == d1.st && d2.s == d1.s;
            if !same_s_or_shared_e && vos.sta > 1 {
                let mut eshared = Shape::default();
                if !fun_tool_e_shared(&vos.oov, &f1, &f2, &mut eshared) {
                    it2 += 1;
                    continue;
                }
                same_s_or_shared_e = true;
                if !bds.has_shape(&eshared, true) {
                    bds.add_shape_with_rank(&eshared, bds.ancestor_rank_of(&vos.oov));
                }
                d1.s = bds.shape_index(&eshared, true);
            }

            if same_s_or_shared_e && !fun_ds_sdm(bds, &e, &bds.shape(d1.s, true)) {
                l3dfe.push(i2);
                lfe.remove(it2);
                complex3d = true;
            } else {
                it2 += 1;
            }
        }

        if complex3d {
            l3dfe.push(i1);
            lfe.remove(it1);
        } else {
            it1 += 1;
        }
    }

    // (I1(T1(F),G,S1),I1'(T2(F),G,S2), I2): (I1,I2) -> to reduce => I1' to delete
    let n3d = l3dfe.len() as i32;
    if lferesi.is_empty() {
        return Ok(n3d);
    }

    if n3d != 0 {
        // The C++ removes from `lFE` with an iterator of `lFEresi`, which breaks both lists.
        let mut it = 0;
        while let Some(tra) = lferesi.get(it).map(|i| i.get().transition().index()) {
            occt_parallel::tick();
            let mut lcopy = Vec::new();
            fds_assign(l3dfe, &mut lcopy)?;
            let mut lfound = Vec::new();
            if fun_select_itrash_ainterference(&mut lcopy, tra?, &mut lfound)? == 0 {
                lferesi.remove(it);
            } else {
                it += 1;
            }
        }
    } else {
        lfe.append(lferesi);
    }
    Ok(n3d)
}

/// `FUN_find3dISEsameISF`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 733: with `I1 = (T0,G0,S)`, where in the list
/// an interference `(T0,G0,S')` is.
fn fun_find3d_ise_same_isf(i1: &HInterference, l: &[HInterference]) -> Option<usize> {
    let o1 = i1.get().transition().orientation(State::In);
    let d1 = idata(i1);
    l.iter().position(|i2| {
        let o2 = i2.get().transition().orientation(State::In);
        let d2 = idata(i2);
        let same_t = d1.sb == d2.sb && d1.ib == d2.ib && o1 == o2;
        let same_g = d1.gt == d2.gt && d1.g == d2.g;
        same_t && same_g
    })
}

/// `FUN_select3dISEsameISF`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 773.
///
/// To each `I3d = (T(face),G=POINT/VERTEX,S=EDGE)` of `l3dfe` belongs an `I3d' = (T(face),G=POINT/VERTEX,S=FACE)` in
/// `l3df`:
/// - `l3dfe` keeps those with an `I3d'`, the others go to `lfe`;
/// - the `I3d'` go from `lf` to `l3df`.
fn fun_select3d_ise_same_isf(
    lfe: &mut Vec<HInterference>,
    l3dfe: &mut Vec<HInterference>,
    l3dferesi: &mut Vec<HInterference>,
    lf: &mut Vec<HInterference>,
    l3df: &mut Vec<HInterference>,
) -> i32 {
    let mut it1 = 0;
    while let Some(i1) = l3dfe.get(it1).cloned() {
        occt_parallel::tick();
        // {IFE = (T0,G0,Sedge); IFF = (T0,G0,Sface)}
        // => l3dFE += IFE, l3dF += iFF
        if let Some(it2) = fun_find3d_ise_same_isf(&i1, lf) {
            l3df.push(lf.remove(it2));
            it1 += 1;
        } else {
            // IFE1 = (T0,G0,Sedge1), IFE2 = (T0,G0,Sedge2)
            // IFF = (T0,G0,Sface)
            // => l3dFE += IFE1, l3dF += iFF,
            //    l3dFEresi += IFE2
            if fun_find3d_ise_same_isf(&i1, l3df).is_some() {
                l3dferesi.push(i1);
            } else {
                lfe.push(i1);
            }
            l3dfe.remove(it1);
        }
    }
    l3df.len() as i32
}

/// `FUN_select2dI`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 847: `li` -> `l2di` + `li`.
///
/// - `trasha_k` is a face: `l2di = {I2d = (T on same domain faces, G,S)}`;
/// - `trasha_k` is an edge: `l2di = {I2d = (T on same edge, G,S)}`.
pub fn fun_select2d_i(
    six: i32,
    bds: &DataStructure,
    trasha_k: ShapeEnum,
    li: &mut Vec<HInterference>,
    l2di: &mut Vec<HInterference>,
) -> Result<i32> {
    l2di.clear();
    if li.len() <= 1 {
        return Ok(0);
    }

    // check FEI is not 3dFEI
    let mut lie = Vec::new();
    fds_copy(&bds.shape_interferences(six, true)?, &mut lie)?;
    let mut l3df = Vec::new();
    fun_select_s_kinterference(&mut lie, Kind::Face, &mut l3df)?;
    let mapftra: BTreeSet<i32> = l3df.iter().map(|i| i.get().support()).collect();
    for i in li.iter() {
        i.get().transition().index()?;
    }
    let mut lii = Vec::new();
    select(li, &mut lii, |i| !mapftra.contains(&i.transition().index_before()));

    let mut it1 = 0;
    while let Some(i1) = lii.get(it1).cloned() {
        occt_parallel::tick();
        let d1 = idata(&i1);
        if d1.sb != trasha_k {
            it1 += 1;
            continue;
        }

        let mut complex2d = false;
        let mut it2 = it1 + 1;
        while let Some(i2) = lii.get(it2).cloned() {
            occt_parallel::tick();
            let d2 = idata(&i2);
            let cond = d1.sb == d2.sb && d1.ib == d2.ib && d1.ia == d2.ia;
            let same_g = d2.gt == d1.gt && d2.g == d1.g;
            let same_st = d2.st == d1.st;
            if !cond || !same_g || !same_st {
                it2 += 1;
                continue;
            }
            // The C++ also asks here whether two faces have the same domain, but only one index gets here.
            complex2d = true;
            l2di.push(i2);
            lii.remove(it2);
        }
        if complex2d {
            l2di.push(i1);
            lii.remove(it1);
        } else {
            it1 += 1;
        }
    }
    li.append(&mut lii);
    Ok(l2di.len() as i32)
}

/// `FUN_selectpure2dI`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 981: `lfe` -> `lfe` + `l2dfe`, with
/// `l2dfe = {I2dFE = (T(face),G,S=edge) / we cannot find (T(face),G,face)}`.
pub fn fun_selectpure2d_i(lf: &[HInterference], lfe: &mut Vec<HInterference>, l2dfe: &mut Vec<HInterference>) -> i32 {
    l2dfe.clear();
    select(lfe, l2dfe, |ife| {
        let ib = ife.transition().index_before();
        ib == ife.transition().index_after() && !lf.iter().any(|i| i.get().support() == ib)
    })
}

/// `FUN_select1dI`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 1028: attached to an edge E,
/// `li = {I=(T(ES),G,ES)}` -> `l1di` + `li`.
///
/// `l1di` contains `{(I1,I2) / I1=(T1(ES1),VG,ES1), I2=(T2(ES2),VG,ES2), E sdm ES1, ES2}`.
pub fn fun_select1d_i(
    six: i32,
    bds: &DataStructure,
    li: &mut Vec<HInterference>,
    l1di: &mut Vec<HInterference>,
) -> Result<i32> {
    l1di.clear();
    if li.len() <= 1 {
        return Ok(0);
    }

    let mut new_li = Vec::new();
    let eix = bds.shape(six, true);
    let mut tki = Tki::new();
    tki.fill_on_geometry(li)?;
    for (k, g) in tki.places() {
        let loi = tki.interferences(k, g);
        if k != Kind::Vertex || loi.len() <= 1 {
            new_li.extend_from_slice(loi);
            continue;
        }

        for (n, i1) in loi.iter().enumerate() {
            let d1 = idata(i1);
            if d1.sb != ShapeEnum::Edge || d1.ib != d1.ia || !fun_ds_sdm(bds, &eix, &bds.shape(d1.s, true)) {
                new_li.push(i1.clone());
                continue;
            }

            let mut complex1d = false;
            for i2 in loi.iter().skip(n + 1) {
                let d2 = idata(i2);
                if d1.sb != d2.sb || d2.ib != d2.ia {
                    new_li.push(i2.clone());
                    continue;
                }
                complex1d = fun_ds_sdm(bds, &eix, &bds.shape(d2.s, true));
                if complex1d {
                    l1di.push(i2.clone());
                } else {
                    new_li.push(i2.clone());
                }
            }
            if complex1d {
                l1di.push(i1.clone());
            }
        }
    }
    *li = new_li;
    Ok(l1di.len() as i32)
}

/// `FUN_select3dinterference`, TopOpeBRepDS_ProcessInterferencesTool.cxx line 1148, for the interferences of an edge.
///
/// In:
/// - `lf  = {I=(T(face),G=POINT/VERTEX,S=FACE)}`,
/// - `lfe = {I=(T(face),G=POINT/VERTEX,S=EDGE)}`.
///
/// Out:
/// - `lfe -> l3dfe + lfe + lferesi`, `l3dfe = {I describing 3d interferences on S=EDGE}` is the list of 3d interferences
///   to reduce;
/// - `lf  -> l3df + lf`, `l3df = {I describing 3d interferences on S=FACE}`: to each `I = (T(face),G,S=EDGE)` of
///   `l3dfe` belongs `I' = (T(face),G,S=FACE)` in `l3df`.
pub fn fun_select3dinterference(
    six: i32,
    bds: &DataStructure,
    lf: &mut Vec<HInterference>,
    l3df: &mut Vec<HInterference>,
    lfe: &mut Vec<HInterference>,
    lferesi: &mut Vec<HInterference>,
    l3dfe: &mut Vec<HInterference>,
    l3dferesi: &mut Vec<HInterference>,
    l2dfe: &mut Vec<HInterference>,
) -> Result<()> {
    let e = topods::edge(&bds.shape(six, true))?;
    if brep_tool::degenerated(&e) {
        return Ok(());
    }

    l3df.clear();
    l3dfe.clear();
    fun_select3d_i(six, bds, lfe, lferesi, l3dfe)?;
    fun_select3d_ise_same_isf(lfe, l3dfe, l3dferesi, lf, l3df);
    fun_select2d_i(six, bds, ShapeEnum::Face, lfe, l2dfe)?;
    Ok(())
}
