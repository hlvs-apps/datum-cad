// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_TOOL.{hxx,cxx}`: which edges share geometry, and how they lie to each other.

use std::rc::Rc;

use occt_gp::{Dir, Vec3};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Edge, Explorer, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex};

use crate::ds::{
    fds_copy, fun_ds_getoov, fun_select_trash_ainterference, Config, DataMapOfShapeListOfShapeOn1State, HDataStructure,
    HInterference,
};
use crate::error::{Error, Result};
use crate::tool::{fun_tool_bounds, fun_tool_curves_so_at, fun_tool_par_e_with_tol, tg_inside, CLOSING, INTERNAL};

/// `FDS_sortGb`, TopOpeBRepDS_TOOL.cxx line 32: sorts interferences by where their vertex is: not a vertex of the edge
/// that holds them, or a vertex of it, or one that has a vertex with the same domain.
fn fds_sort_gb(
    hds: &Rc<HDataStructure>,
    li: &[HInterference],
    li_gb0: &mut Vec<HInterference>,
    li_gb1: &mut Vec<HInterference>,
    li_gbsd: &mut Vec<HInterference>,
) {
    li_gb0.clear();
    li_gb1.clear();
    li_gbsd.clear();
    for h in li {
        let i = h.get();
        let l = match i.as_shape_shape() {
            None => &mut *li_gb0,
            Some(_) if hds.has_same_domain(&hds.shape(i.geometry(), true), true) => &mut *li_gbsd,
            Some(ssi) if ssi.g_bound() => &mut *li_gb1,
            Some(_) => &mut *li_gb0,
        };
        l.push(h.clone());
    }
}

/// `TopOpeBRepDS_TOOL::EShareG`, TopOpeBRepDS_TOOL.cxx line 82: the edges that share the geometry of `e`, and their
/// number. The C++ gives them in the order of a hash of addresses, this in the order they are found.
pub fn e_share_g(hds: &Rc<HDataStructure>, e: &Edge, l_esd: &mut Vec<Shape>) -> Result<i32> {
    l_esd.clear();
    if brep_tool::degenerated(e) {
        if hds.has_same_domain(e, true) {
            *l_esd = hds.same_domain(e);
        }
        return Ok(l_esd.len() as i32);
    }

    let bds = hds.ds();
    let mut lii = Vec::new();
    fds_copy(&bds.shape_interferences_of(e, true), &mut lii)?;
    let mut l1d = Vec::new();
    if fun_select_trash_ainterference(&mut lii, ShapeEnum::Edge, &mut l1d)? == 0 {
        return Ok(0);
    }

    let mut mapesd = IndexedMapOfShape::new();
    let (mut l1gb0, mut l1gb1, mut l1gbsd) = (Vec::new(), Vec::new(), Vec::new());
    fds_sort_gb(hds, &l1d, &mut l1gb0, &mut l1gb1, &mut l1gbsd);
    for i in l1gb0.iter().chain(&l1gb1) {
        mapesd.add(&bds.shape(i.get().support(), true));
    }

    for i in &l1gbsd {
        let i = i.get();
        let esd = topods::edge(&bds.shape(i.support(), true))?;
        if mapesd.contains(&esd) {
            continue;
        }

        let vg = topods::vertex(&bds.shape(i.geometry(), true))?;
        let mut vsd = Shape::default();
        if !fun_ds_getoov(&vg, bds, &mut vsd)? {
            continue;
        }
        let vsd: Vertex = topods::vertex(&vsd)?;
        let gb1 = i.as_shape_shape().is_some_and(|s| s.g_bound());
        let (ve, vesd) = if gb1 { (&vg, &vsd) } else { (&vsd, &vg) };

        let mut ov_e = 0;
        let mut tg_e = Vec3::default();
        if !tg_inside(ve, e, &mut tg_e, &mut ov_e)? {
            continue;
        }
        let mut ov_esd = 0;
        let mut tg_esd = Vec3::default();
        if !tg_inside(vesd, &esd, &mut tg_esd, &mut ov_esd)? {
            continue;
        }
        let inside = |o: i32| o == CLOSING || o == INTERNAL;
        if inside(ov_e) || inside(ov_esd) || Dir::from_vec(tg_e)?.dot(&Dir::from_vec(tg_esd)?) > 0.0 {
            mapesd.add(&esd);
        }
    }
    l_esd.extend_from_slice(mapesd.keys());
    Ok(l_esd.len() as i32)
}

/// `TopOpeBRepDS_TOOL::ShareG`, TopOpeBRepDS_TOOL.cxx line 189: have the two shapes the same domain?
pub fn share_g(hds: &Rc<HDataStructure>, i1: i32, i2: i32) -> bool {
    let s1 = hds.shape(i1, true);
    let s2 = hds.shape(i2, true);
    hds.has_same_domain(&s1, true) && hds.same_domain(&s1).iter().any(|s| s.is_same(&s2))
}

/// `TopOpeBRepDS_TOOL::GetEsd`, TopOpeBRepDS_TOOL.cxx line 216: an edge of `s` with the domain of the edge `ie`.
pub fn get_esd(hds: &Rc<HDataStructure>, s: &Shape, ie: i32, iesd: &mut i32) -> bool {
    *iesd = 0;
    let mut mesd_s = IndexedMapOfShape::new();
    let mut ex = Explorer::find(s, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        let e = ex.current();
        if hds.has_shape(e, true) && hds.has_same_domain(e, true) {
            mesd_s.add(e);
        }
        ex.next();
    }
    match hds.same_domain(&hds.shape(ie, true)).iter().find(|esd| mesd_s.contains(esd)) {
        Some(esd) => {
            *iesd = hds.shape_index(esd, true);
            true
        }
        None => false,
    }
}

/// `TopOpeBRepDS_TOOL::ShareSplitON`, TopOpeBRepDS_TOOL.cxx line 261: a split ON that two edges of one domain have in
/// common.
pub fn share_split_on(
    hds: &Rc<HDataStructure>,
    m_esp_on: &DataMapOfShapeListOfShapeOn1State,
    i1: i32,
    i2: i32,
    sp_on: &mut Shape,
) -> Result<bool> {
    *sp_on = Shape::default();
    if !share_g(hds, i1, i2) {
        return Ok(false);
    }

    let find = |i: i32| {
        m_esp_on.seek(&hds.shape(i, true)).ok_or(Error::NoSuchObject("TopOpeBRepDS_TOOL::ShareSplitON"))
    };
    let los1 = find(i1)?;
    if !los1.is_split() || los1.list_on_state().is_empty() {
        return Ok(false);
    }
    let los2 = find(i2)?;
    if !los2.is_split() {
        return Ok(false);
    }
    match los2.list_on_state().iter().find(|esp| los1.list_on_state().iter().any(|x| x.is_same(esp))) {
        Some(esp) => {
            *sp_on = esp.clone();
            Ok(true)
        }
        None => Ok(false),
    }
}

/// `TopOpeBRepDS_TOOL::GetConfig`, TopOpeBRepDS_TOOL.cxx line 333: how two edges with the same domain lie to each other.
/// `config` is 1 (same) or 2 (different), 0 where it returns `false`.
pub fn get_config(
    hds: &Rc<HDataStructure>,
    m_esp_on: &DataMapOfShapeListOfShapeOn1State,
    ie: i32,
    iesd: i32,
    config: &mut i32,
) -> Result<bool> {
    *config = 0;
    if !share_g(hds, ie, iesd) {
        return Ok(false);
    }

    let e = topods::edge(&hds.shape(ie, true))?;
    let esd = topods::edge(&hds.shape(iesd, true))?;
    let conf = hds.same_domain_orientation(&e);
    let confsd = hds.same_domain_orientation(&esd);
    if conf != Config::UnshGeometry && confsd != Config::UnshGeometry {
        let mut sameori = conf == confsd;
        if e.orientation() == Orientation::Reversed {
            sameori = !sameori;
        }
        if esd.orientation() == Orientation::Reversed {
            sameori = !sameori;
        }
        *config = if sameori { 1 } else { 2 };
        return Ok(true);
    }

    let mut e_on = Shape::default();
    if !share_split_on(hds, m_esp_on, ie, iesd, &mut e_on)? {
        return Ok(false);
    }
    let e_on = topods::edge(&e_on)?;

    let (mut f, mut l) = (0.0, 0.0);
    fun_tool_bounds(&e_on, &mut f, &mut l)?;
    let x = 0.45678;
    let par_on = (1.0 - x) * f + x * l;
    let (mut pare, mut paresd) = (0.0, 0.0);
    if !fun_tool_par_e_with_tol(&e_on, par_on, &e, &mut pare, brep_tool::tolerance_edge(&e))?
        || !fun_tool_par_e_with_tol(&e_on, par_on, &esd, &mut paresd, brep_tool::tolerance_edge(&esd))?
    {
        return Ok(false);
    }
    let mut so = false;
    if !fun_tool_curves_so_at(&e, pare, &esd, paresd, &mut so)? {
        return Ok(false);
    }
    *config = if so { 1 } else { 2 };
    Ok(true)
}
