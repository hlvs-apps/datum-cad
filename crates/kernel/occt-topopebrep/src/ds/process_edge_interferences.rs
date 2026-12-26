// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_ProcessEdgeInterferences.cxx`.

use std::rc::Rc;

use occt_geom::GeomCurve;
use occt_gp::precision;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Builder, Explorer, MapOfShape, Shape, ShapeEnum, State};

use super::connex::fdscnx_edge_connexity_same_shape;
use super::export::idata;
use super::process_interferences_tool::fun_interfhassupport;
use crate::ds::{
    fun_transition_shapeequal, fun_unkeep_unknown, DataStructure, HDataStructure, HInterference, Interference, Kind,
    Tki,
};
use crate::error::Result;
use crate::tool::fsc_get_psc_of;

/// `FUN_vertexofedge`, TopOpeBRepDS_ProcessEdgeInterferences.cxx line 35: is `v` a vertex of `e`?
pub fn fun_vertexofedge(v: &Shape, e: &Shape) -> bool {
    let mut ex = Explorer::find(e, ShapeEnum::Vertex);
    while ex.more() {
        occt_parallel::tick();
        if ex.current().is_same(v) {
            return true;
        }
        ex.next();
    }
    false
}

/// `FUN_keepEinterference`, TopOpeBRepDS_ProcessEdgeInterferences.cxx line 55. Of an interference at a vertex the C++
/// also looks for vertices of the edge with its domain, but does nothing with them.
fn fun_keep_e_interference(ds: &DataStructure, h: &HInterference, e: &Shape) -> Result<bool> {
    let i = h.get();
    if i.as_edge_vertex().is_some() {
        // EVI I is rejected if its support edge is E, which holds I
        let k1 = !fun_interfhassupport(ds, h, e);

        // EVI is rejected if the transition is ON EDGE before or after
        let t = i.transition();
        let k2 = (t.shape_before() != ShapeEnum::Edge || t.before() != State::On)
            && (t.shape_after() != ShapeEnum::Edge || t.after() != State::On);
        return Ok(k1 && k2);
    }
    if let Some(cpi) = i.as_curve_point() {
        // reject interference having the parameter coinciding with
        // one of sides of the edge range
        let eps = precision::p_confusion();
        let par = cpi.parameter();
        let (f, l) = brep_tool::range(&topods::edge(e)?);
        return Ok(!((par - f).abs() < eps || (par - l).abs() < eps));
    }
    Ok(true)
}

/// `FUN_unkeepEinterferences`, TopOpeBRepDS_ProcessEdgeInterferences.cxx line 134.
pub fn fun_unkeep_e_interferences(li: &mut Vec<HInterference>, bds: &DataStructure, six: i32) -> Result<i32> {
    let e = topods::edge(&bds.shape(six, true))?;
    if !brep_tool::degenerated(&e) {
        let mut it1 = 0;
        while let Some(i1) = li.get(it1) {
            occt_parallel::tick();
            if fun_keep_e_interference(bds, i1, &e)? {
                it1 += 1;
            } else {
                li.remove(it1);
            }
        }
    }
    Ok(li.len() as i32)
}

/// `FUN_unkeepEsymetrictransitions`, TopOpeBRepDS_ProcessEdgeInterferences.cxx line 245: makes up for the
/// `TopTrans_CurveTransition`, which cannot take the same edge (FORWARD,REVERSED) twice at a vertex, as in a shell of two
/// faces that share an edge. Interferences whose transitions differ only in their states, IN for OUT, go.
pub fn fun_unkeep_e_symetrictransitions(li: &mut Vec<HInterference>, bds: &DataStructure, six: i32) -> Result<()> {
    if brep_tool::degenerated(&topods::edge(&bds.shape(six, true))?) {
        return Ok(());
    }

    let opposite = |a: State, b: State| matches!((a, b), (State::Out, State::In) | (State::In, State::Out));
    let mut it1 = 0;
    while let Some(i1) = li.get(it1).cloned() {
        occt_parallel::tick();
        let mut it1toremove = false;
        let d1 = idata(&i1);
        let t1 = *i1.get().transition();

        let mut it2 = it1 + 1;
        while let Some(i2) = li.get(it2) {
            occt_parallel::tick();
            let d2 = idata(i2);
            let t2 = *i2.get().transition();
            let id_gs = d2.gt == d1.gt && d2.g == d1.g && d2.st == d1.st && d2.s == d1.s;
            let id_iba = d1.ib == d2.ib && d1.ia == d2.ia;
            // the 2 interferences only differ by their states (symmetric)
            let sym = id_gs
                && id_iba
                && fun_transition_shapeequal(&t1, &t2)?
                && opposite(t1.before(), t2.before())
                && opposite(t1.after(), t2.after());
            if sym {
                li.remove(it2);
                it1toremove = true;
            } else {
                it2 += 1;
            }
        }
        if it1toremove {
            li.remove(it1);
        } else {
            it1 += 1;
        }
    }
    Ok(())
}

/// Puts the interferences that `first` takes before the others.
fn order(li: &mut Vec<HInterference>, first: impl Fn(&HInterference) -> bool) {
    let (mut l1, mut l2): (Vec<_>, Vec<_>) = li.drain(..).partition(first);
    li.append(&mut l1);
    li.append(&mut l2);
}

/// `FUN_orderFFsamedomain`, TopOpeBRepDS_ProcessEdgeInterferences.cxx line 352: puts the interferences whose transition
/// is defined on faces with other faces of the same domain first.
pub fn fun_order_ff_same_domain(li: &mut Vec<HInterference>, hds: &Rc<HDataStructure>, _six: i32) {
    order(li, |i| {
        let d = idata(i);
        // T1 states are defined on FACEs
        d.sb == ShapeEnum::Face
            && d.sa == ShapeEnum::Face
            && hds.has_same_domain(&hds.shape(d.ib, true), true)
            && hds.has_same_domain(&hds.shape(d.ia, true), true)
    });
}

/// `FUN_orderSTATETRANSonG`, TopOpeBRepDS_ProcessEdgeInterferences.cxx line 408: for interferences at one geometry, puts
/// those whose transition has equal states first.
pub fn fun_order_state_trans_on_g(li: &mut Vec<HInterference>) {
    order(li, |i| {
        let d = idata(i);
        let i = i.get();
        d.sb == d.sa && d.ib == d.ia && i.transition().before() == i.transition().after()
    });
}

/// `FUN_orderSTATETRANS`, TopOpeBRepDS_ProcessEdgeInterferences.cxx line 455: sorts by geometry, and at each geometry
/// puts the interferences whose transition has equal states first.
pub fn fun_order_state_trans(li: &mut Vec<HInterference>, _hds: &Rc<HDataStructure>, _six: i32) -> Result<()> {
    let mut tki = Tki::new();
    tki.fill_on_geometry(li)?;
    li.clear();
    for (k, g) in tki.places() {
        let mut loi = tki.interferences(k, g).to_vec();
        fun_order_state_trans_on_g(&mut loi);
        li.append(&mut loi);
    }
    Ok(())
}

/// Is the transition unknown, at a point, and on one face that is the support too?
pub(crate) fn is_tangent_to_face(i: &HInterference, gt: Kind) -> bool {
    let d = idata(i);
    let idt = d.sb == ShapeEnum::Face && d.sa == ShapeEnum::Face && d.gt == gt && d.st == Kind::Face;
    let idi = d.ib == d.s && d.ia == d.s;
    i.get().transition().is_unknown() && idt && idi
}

/// `FUN_resolveEUNKNOWN`, TopOpeBRepDS_ProcessEdgeInterferences.cxx line 488: finds the states of unknown transitions of
/// an edge that is tangent to a face at a point, from two points of the edge. The others go.
pub fn fun_resolve_e_unknown(li: &mut Vec<HInterference>, bds: &DataStructure, six: i32) -> Result<()> {
    let ee = topods::edge(&bds.shape(six, true))?;
    let (f_e, l_e) = brep_tool::range(&ee);

    // process interferences of LI with UNKNOWN transition
    for i1 in li.iter().filter(|i| is_tangent_to_face(i, Kind::Point)) {
        let i: Rc<Interference> = i1.get();
        let Some(cpi) = i.as_curve_point() else {
            continue;
        };
        let Some(ce) = brep_tool::curve_transformed(&ee)?.0 else {
            continue;
        };

        let parcpi = cpi.parameter();
        let ttb = 0.8;
        let parb = (1.0 - ttb) * f_e + ttb * parcpi;
        let tta = 0.2;
        let para = (1.0 - tta) * parcpi + tta * l_e;
        let pb = ce.d0(parb)?;
        let pa = ce.d0(para)?;

        let bb = Builder;
        let fs = bds.shape(i.support(), true);
        let sh = bb.make_shell();
        let so = bb.make_solid();
        bb.add(&sh, &fs)?;
        bb.add(&so, &sh)?;
        let mut psc = fsc_get_psc_of(&so)?;
        psc.state_p3d_reference(&pb)?;
        let stateb = psc.state();
        psc.state_p3d_reference(&pa)?;
        let statea = psc.state();
        if stateb == State::Unknown || statea == State::Unknown {
            continue;
        }

        i1.change(|i| i.change_transition().set(stateb, statea, ShapeEnum::Face, ShapeEnum::Face));
    }
    fun_unkeep_unknown(li, bds, six)
}

/// `FUN_purgeDSonSE`, TopOpeBRepDS_ProcessEdgeInterferences.cxx line 575.
///
/// recall  : `(I1,I2) / I1=(T(F),G,S=edge), I2=(T(F),G,S=F)` describes a 3d interference
///
/// purpose : attached to EIX (section edge SE), `I=(T(Fsdm),G,S)` / Fsdm shares same domain with Fanc ancestor face of
/// SE => SE has split ON near G => `I'=(T(Fsdm),G,S=Fsdm)` gives bad information (3d information whereas we should only
/// have 2d information)
pub fn fun_purge_ds_on_se(hds: &Rc<HDataStructure>, eix: i32, li: &mut Vec<HInterference>) -> Result<()> {
    let bds = hds.ds();
    let se = topods::edge(&bds.shape(eix, true))?;
    let rk_se = bds.ancestor_rank_of(&se);
    if !bds.is_section_edge(&se, true) {
        return Ok(());
    }

    let mut fsdm_fanc_se = MapOfShape::new();
    for f in fdscnx_edge_connexity_same_shape(&se, hds)? {
        for sdmf in bds.shape_same_domain_of(&f) {
            if bds.ancestor_rank_of(&sdmf) != rk_se {
                fsdm_fanc_se.add(&sdmf);
            }
        }
    }
    if fsdm_fanc_se.is_empty() {
        return Ok(());
    }

    let mut tki = Tki::new();
    tki.fill_on_geometry(li)?;
    li.clear();
    for (k, g) in tki.places() {
        li.extend(tki.interferences(k, g).iter().filter(|i| {
            let d = idata(i);
            d.sb != ShapeEnum::Face || d.st != Kind::Face || !fsdm_fanc_se.contains(&bds.shape(d.ib, true))
        }).cloned());
    }
    Ok(())
}
