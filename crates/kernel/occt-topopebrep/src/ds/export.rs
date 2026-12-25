// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_EXPORT.{hxx,cxx}`: the functions of the file that `HBuilder` and the tools of this module reach.
//!
//! The others complete and purge a data structure after two solids were intersected (`FUN_ds_completeforSE1` to `SE9`,
//! `FUN_ds_PURGEforE9`, `FUN_ds_redusamsha`, `FUN_ds_FillSDMFaces` ...). Only `TopOpeBRep_DSFiller` calls them.

use std::rc::Rc;

use occt_gp::{precision, Dir, Pnt, Vec3};
use occt_topo::brep::tool as brep_tool;
use occt_topo::topods;
use occt_topo::{Edge, Face, Shape, ShapeEnum, State, Vertex};

use crate::ds::{
    fun_select_s_kinterference, fun_select_trash_ainterference, Config, DataStructure, HDataStructure, HInterference,
    Kind, Tki, Transition,
};
use crate::error::{Error, Result};
use crate::tool::{
    closed_e, fsc_get_psc_of, fsc_state_pon_face, fun_tool_bounds, fun_tool_find_pin_e, fun_tool_proj_pon_e,
    fun_tool_value_on_edge, tggeom_e,
};

/// `FDS_copy`, TopOpeBRepDS_EXPORT.cxx line 79.
pub fn fds_copy(li: &[HInterference], lii: &mut Vec<HInterference>) -> Result<()> {
    lii.extend_from_slice(li);
    Ok(())
}

/// `FDS_assign`, TopOpeBRepDS_EXPORT.cxx line 101.
pub fn fds_assign(li: &[HInterference], lii: &mut Vec<HInterference>) -> Result<()> {
    lii.clear();
    fds_copy(li, lii)
}

/// `FDS_Tdata`, TopOpeBRepDS_EXPORT.cxx line 144.
pub fn fds_tdata(i: &HInterference, sb: &mut ShapeEnum, ib: &mut i32, sa: &mut ShapeEnum, ia: &mut i32) -> Result<()> {
    let i = i.get();
    let t = i.transition();
    *sb = t.shape_before();
    *ib = t.index_before();
    *sa = t.shape_after();
    *ia = t.index_after();
    Ok(())
}

/// `FDS_data`, TopOpeBRepDS_EXPORT.cxx line 164.
pub fn fds_data(i: &HInterference, gt1: &mut Kind, g1: &mut i32, st1: &mut Kind, s1: &mut i32) -> Result<()> {
    (*gt1, *g1, *st1, *s1) = i.get().gkgsks();
    Ok(())
}

/// `FDS_Idata`, TopOpeBRepDS_EXPORT.cxx line 205.
pub fn fds_idata(
    i: &HInterference,
    sb: &mut ShapeEnum,
    ib: &mut i32,
    sa: &mut ShapeEnum,
    ia: &mut i32,
    gt1: &mut Kind,
    g1: &mut i32,
    st1: &mut Kind,
    s1: &mut i32,
) -> Result<()> {
    fds_tdata(i, sb, ib, sa, ia)?;
    fds_data(i, gt1, g1, st1, s1)
}

/// What `FDS_Idata` gives, in one piece.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Idata {
    pub sb: ShapeEnum,
    pub ib: i32,
    pub sa: ShapeEnum,
    pub ia: i32,
    pub gt: Kind,
    pub g: i32,
    pub st: Kind,
    pub s: i32,
}

pub(crate) fn idata(i: &HInterference) -> Idata {
    let i = i.get();
    let t = i.transition();
    let (gt, g, st, s) = i.gkgsks();
    Idata { sb: t.shape_before(), ib: t.index_before(), sa: t.shape_after(), ia: t.index_after(), gt, g, st, s }
}

/// `FUN_ds_getVsdm`, TopOpeBRepDS_EXPORT.cxx line 226.
pub fn fun_ds_get_vsdm(bds: &DataStructure, iv: i32, ivsdm: &mut i32) -> Result<bool> {
    *ivsdm = 0;
    // getting <Vsdm> shape same domain with <V>.
    if iv < 1 || iv > bds.nb_shapes() {
        return Ok(false);
    }
    let v = bds.shape(iv, true);
    for vv in bds.shape_same_domain_of(&v) {
        if v.is_same(&vv) {
            continue;
        }
        *ivsdm = bds.shape_index(&vv, true);
        return Ok(true);
    }
    Ok(false)
}

/// `FUN_ds_sdm`, TopOpeBRepDS_EXPORT.cxx line 255.
pub fn fun_ds_sdm(bds: &DataStructure, s1: &Shape, s2: &Shape) -> bool {
    if !bds.has_shape(s1, true) || !bds.has_shape(s2, true) {
        return false;
    }
    bds.shape_same_domain_of(s1).iter().any(|s| s.is_same(s2))
}

/// `FDS_Parameter`, TopOpeBRepDS_EXPORT.cxx line 478.
pub fn fds_parameter(i: &HInterference) -> Result<f64> {
    let i = i.get();
    if let Some(evi) = i.as_edge_vertex() {
        Ok(evi.parameter())
    } else if let Some(cpi) = i.as_curve_point() {
        Ok(cpi.parameter())
    } else {
        Err(Error::Failure("FDS_Parameter"))
    }
}

/// The shapes with the same domain as `E` whose configuration `ok` takes: `FDS_HasSameDomain3d` and
/// `FDS_HasSameDomain2d`.
fn has_same_domain(
    bds: &DataStructure,
    e: &Shape,
    mut plsd: Option<&mut Vec<Shape>>,
    ok: impl Fn(Config) -> bool,
) -> bool {
    let lssd = bds.shape_same_domain_of(e);
    if let Some(l) = plsd.as_deref_mut() {
        l.clear();
    }
    let mut hsd = false;
    for esd in &lssd {
        if ok(bds.same_domain_ori_of(esd)) {
            hsd = true;
            match plsd.as_deref_mut() {
                Some(l) => l.push(esd.clone()),
                None => break,
            }
        }
    }
    hsd
}

/// `FDS_HasSameDomain3d`, TopOpeBRepDS_EXPORT.cxx line 498.
/// C++ defaults: `plsd = nullptr`.
pub fn fds_has_same_domain3d(bds: &DataStructure, e: &Shape, plsd: Option<&mut Vec<Shape>>) -> Result<bool> {
    Ok(has_same_domain(bds, e, plsd, |c| c == Config::UnshGeometry))
}

/// `FDS_Config3d`, TopOpeBRepDS_EXPORT.cxx line 539.
pub fn fds_config3d(e1: &Shape, e2: &Shape, c: &mut Config) -> Result<bool> {
    let (e1, e2) = (topods::edge(e1)?, topods::edge(e2)?);
    let mut pe1 = Pnt::default();
    let mut par1 = 0.0;
    let mut ok1 = fun_tool_find_pin_e(&e1, &mut pe1, &mut par1)?;
    let mut ve1 = Vec3::default();
    if ok1 {
        ok1 = tggeom_e(par1, &e1, &mut ve1)?;
    }

    let (mut par2, mut d2) = (0.0, 0.0);
    let mut ok2 = fun_tool_proj_pon_e(&pe1, &e2, &mut par2, &mut d2)?;
    let mut ve2 = Vec3::default();
    if ok2 {
        ok2 = tggeom_e(par2, &e2, &mut ve2)?;
    }

    if !ok1 || !ok2 {
        return Ok(false);
    }

    let de1 = Dir::from_vec(ve1)?;
    let de2 = Dir::from_vec(ve2)?;
    *c = if de1.dot(&de2) > 0.0 { Config::SameOriented } else { Config::DiffOriented };
    Ok(true)
}

/// `FDS_HasSameDomain2d`, TopOpeBRepDS_EXPORT.cxx line 577.
/// C++ defaults: `plsd = nullptr`.
pub fn fds_has_same_domain2d(bds: &DataStructure, e: &Shape, plsd: Option<&mut Vec<Shape>>) -> Result<bool> {
    Ok(has_same_domain(bds, e, plsd, |c| c == Config::SameOriented || c == Config::DiffOriented))
}

/// The first shape of a list that is not `v`: the data structure binds at most two vertices with the same domain.
fn other_than(v: &Shape, l: Vec<Shape>, oov: &mut Shape) -> bool {
    *oov = Shape::default();
    match l.into_iter().find(|vcur| !vcur.is_same(v)) {
        Some(vcur) => {
            *oov = vcur;
            true
        }
        None => false,
    }
}

/// `FUN_ds_getoov`, TopOpeBRepDS_EXPORT.cxx line 647.
pub fn fun_ds_getoov(v: &Shape, bds: &DataStructure, oov: &mut Shape) -> Result<bool> {
    Ok(other_than(v, bds.shape_same_domain_of(v), oov))
}

/// `FUN_ds_getoov`, TopOpeBRepDS_EXPORT.cxx line 671.
pub fn fun_ds_getoov_in_hds(v: &Shape, hds: &Rc<HDataStructure>, oov: &mut Shape) -> Result<bool> {
    let l = if hds.has_same_domain(v, true) { hds.same_domain(v) } else { Vec::new() };
    Ok(other_than(v, l, oov))
}

/// `FUN_ds_hasI2d`, TopOpeBRepDS_EXPORT.cxx line 1997.
pub fn fun_ds_has_i2d(eix: i32, lli: &[HInterference], li2d: &mut Vec<HInterference>) -> Result<i32> {
    // LI : attached to EIX at given G
    // recall : I3d if I1=(T(FTRA),G,FTRA) && I2=(T(FTRA),G,E)
    //          I2d if only I=(T(FTRA),G,E) (=>EIX is on FF sdm with FTRA)
    let _ = eix;
    let mut li = Vec::new();
    fds_assign(lli, &mut li)?;
    let mut l1de = Vec::new();
    fun_select_trash_ainterference(&mut li, ShapeEnum::Edge, &mut l1de)?;
    let mut lif = Vec::new();
    fun_select_s_kinterference(&mut li, Kind::Face, &mut lif)?;
    let mut lie = Vec::new();
    fun_select_s_kinterference(&mut li, Kind::Edge, &mut lie)?;
    for ie in &lie {
        let d = idata(ie);
        let is3d = lif.iter().any(|i| {
            let (_, gf, _, sf) = i.get().gkgsks();
            d.g == gf && sf == d.ib
        });
        if !is3d {
            li2d.push(ie.clone());
        }
    }
    Ok(li2d.len() as i32)
}

/// `FDS_LOIinfsup`, TopOpeBRepDS_EXPORT.cxx line 3427.
pub fn fds_loi_inf_sup(
    bds: &DataStructure,
    e: &Edge,
    pe: f64,
    kds: Kind,
    gds: i32,
    loi: &[HInterference],
    pbef: &mut f64,
    paft: &mut f64,
    is_on_bound_per: &mut bool,
) -> Result<bool> {
    let _ = bds;
    let (mut f, mut l) = (0.0, 0.0);
    fun_tool_bounds(e, &mut f, &mut l)?;
    *pbef = f;
    *paft = l;
    if loi.is_empty() {
        return Ok(true);
    }

    let mut loi_sans_gds = Vec::new();
    let mut tki = Tki::new();
    tki.fill_on_geometry(loi)?;
    for (k, g) in tki.places() {
        if (k != Kind::Point && k != Kind::Vertex) || (k == kds && g == gds) {
            continue;
        }
        let first = tki.interferences(k, g).iter().find(|i| {
            let d = idata(i);
            let i = i.get();
            d.sb == ShapeEnum::Face
                && d.sa == ShapeEnum::Face
                && (i.as_curve_point().is_some() || i.as_edge_vertex().is_some())
        });
        loi_sans_gds.extend(first.cloned());
    }
    if loi_sans_gds.is_empty() {
        return Ok(true);
    }

    let mut v = Vertex::default();
    let eclosed = closed_e(e, &mut v)?;
    let tole = brep_tool::tolerance_edge(e);
    let mut tol = precision::parametric(tole);
    *is_on_bound_per = false;
    if eclosed {
        let tolv = precision::parametric(brep_tool::tolerance_vertex(&v));
        if tolv > tol {
            tol = tolv;
        }
        let pe_is_ef = (pe - f).abs() <= tol;
        let pe_is_el = (pe - l).abs() <= tol;
        *is_on_bound_per = pe_is_ef || pe_is_el;
    }

    for i in &loi_sans_gds {
        let p = fds_parameter(i)?;
        if *is_on_bound_per {
            // pbef > paft
            if p > *pbef {
                *pbef = p;
            }
            if p < *paft {
                *paft = p;
            }
        } else {
            if p > *pbef && p < pe {
                *pbef = p;
            }
            if p < *paft && p > pe {
                *paft = p;
            }
        }
    }
    Ok(true)
}

/// `FDS_parbefaft`, TopOpeBRepDS_EXPORT.cxx line 3571: on the edge `E`, with `pbef < pE < paft`, parameters `p1` in
/// `[pbef, pE[` and `p2` in `]pE, paft]`. With `isonboundper`, `pbef` and `paft` are taken from the ends of `E`.
pub fn fds_parbefaft(
    bds: &DataStructure,
    e: &Edge,
    pe: f64,
    pbef: f64,
    paft: f64,
    is_on_bound_per: bool,
    p1: &mut f64,
    p2: &mut f64,
) -> Result<bool> {
    let _ = bds;
    let t = 0.3178947713;
    let (mut f, mut l) = (0.0, 0.0);
    fun_tool_bounds(e, &mut f, &mut l)?;
    if is_on_bound_per {
        *p1 = (1.0 - t) * pbef + t * l;
        *p2 = (1.0 - t) * f + t * paft;
    } else {
        *p1 = (1.0 - t) * pbef + t * pe;
        *p2 = (1.0 - t) * pe + t * paft;
    }
    Ok(true)
}

/// `FDS_stateEwithF2d`, TopOpeBRepDS_EXPORT.cxx line 3598.
pub fn fds_state_e_with_f2d(
    bds: &DataStructure,
    e: &Edge,
    pe: f64,
    kds: Kind,
    gds: i32,
    f1: &Face,
    trmeme_s: &mut Transition,
) -> Result<bool> {
    let loi = bds.shape_interferences_of(e, true);
    let (mut pbef, mut paft) = (0.0, 0.0);
    let mut isonper = false;
    if !fds_loi_inf_sup(bds, e, pe, kds, gds, &loi, &mut pbef, &mut paft, &mut isonper)? {
        return Ok(false);
    }
    let (mut t1, mut t2) = (0.0, 0.0);
    fds_parbefaft(bds, e, pe, pbef, paft, isonper, &mut t1, &mut t2)?;
    let mut p1 = Pnt::default();
    let ok1 = fun_tool_value_on_edge(t1, e, &mut p1)?;
    let mut p2 = Pnt::default();
    let ok2 = fun_tool_value_on_edge(t2, e, &mut p2)?;
    if !ok1 || !ok2 {
        return Ok(false);
    }

    let mut psc = fsc_get_psc_of(f1)?;
    let mut sta1 = fsc_state_pon_face(&p1, f1, &mut psc)?;
    let mut sta2 = fsc_state_pon_face(&p2, f1, &mut psc)?;

    if sta1 == State::On {
        sta1 = State::In;
    }
    if sta2 == State::On {
        sta2 = State::In;
    }

    trmeme_s.set_before(sta1, ShapeEnum::Face);
    trmeme_s.set_after(sta2, ShapeEnum::Face);
    Ok(true)
}
