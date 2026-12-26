// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_EIR.{hxx,cxx}`.

use std::rc::Rc;

use occt_brepadaptor::BRepAdaptorCurve;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Edge, Orientation, Shape, ShapeEnum, State, Vertex};

use super::edge3d_interference_tool::Edge3dInterferenceTool;
use super::export::{fun_ds_sdm, idata};
use super::filter::indices_of_type;
use super::process_interferences_tool::{
    fun_has_state_shape, fun_select1d_i, fun_select2d_i, fun_select3dinterference, fun_selectpure2d_i,
    make_epv_interference_on, VertexOnShapes,
};
use super::repvg::fds_repvg;
use crate::ds::{
    fds_parameter, fun_ds_getoov, fun_select_s_kinterference, fun_select_trash_ainterference, Config,
    CurvePointInterference, DataStructure, EdgeVertexInterference, HDataStructure, HInterference, Interference, Kind,
    Tki, Transition,
};
use crate::error::{Error, Result};
use crate::handle::Handle;
use crate::tool::{
    closed_e, fun_tool_e_shared, fun_tool_orient_e_in_f_forward, fun_tool_orient_vin_e, fun_tool_proj_pon_e,
};

/// Reduces the interferences of the edges.
#[derive(Clone, Debug)]
pub struct Eir {
    hds: Rc<HDataStructure>,
}

fn orientation_in(i: &HInterference) -> Orientation {
    i.get().transition().orientation(State::In)
}

/// `FDS_reduceONFACEinterferences`, TopOpeBRepDS_EIR.cxx line 49: when a transition at a point is (ON,FACE), those at
/// points that are not go.
fn fds_reduce_onface_interferences(li: &mut Vec<HInterference>) {
    let is_point = |i: &Interference| i.geometry_type() == Kind::Point;
    let is_on_face = |i: &Interference| fun_has_state_shape(i.transition(), State::On, ShapeEnum::Face);
    let has_onface = li.iter().map(|i| i.get()).any(|i| is_point(&i) && is_on_face(&i));
    if has_onface {
        li.retain(|i| {
            let i = i.get();
            !is_point(&i) || is_on_face(&i)
        });
    }
}

/// The transition that the tool finds now.
fn transition_of(tool: &Edge3dInterferenceTool) -> Result<Transition> {
    let i = Handle::new(Interference::default());
    tool.transition(&i)?;
    let t = *i.get().transition();
    Ok(t)
}

/// `FUN_ReducerEdge3d`, TopOpeBRepDS_EIR.cxx line 107.
///
/// `li = { I3d = (TonFACE, G=POINT/VERTEX, S=EDGE) }`;
/// `{I3d}` --reducing processing-> `I3d' = (TonFACE, G=POINT/VERTEX, S=FACE)`; `li` -> `reduced_li` + `li`.
fn fun_reducer_edge3d(
    six: i32,
    bds: &DataStructure,
    li: &mut Vec<HInterference>,
    reduced_li: &mut Vec<HInterference>,
) -> Result<()> {
    reduced_li.clear();
    if li.len() <= 1 {
        return Ok(());
    }
    let e = topods::edge(&bds.shape(six, true))?;
    let rank_e = bds.ancestor_rank_of(&e);
    let mut vos = VertexOnShapes::default();

    // Interferences on an edge that is EXTERNAL in the face of the transition go.
    let mut it1 = 0;
    while let Some(d1) = li.get(it1).map(idata) {
        occt_parallel::tick();
        let mut torem = false;
        if d1.st == Kind::Edge {
            let ee = topods::edge(&bds.shape(d1.s, true))?;
            let ff = topods::face(&bds.shape(d1.ib, true))?;
            let mut o = Orientation::Forward;
            torem = fun_tool_orient_e_in_f_forward(&ee, &ff, &mut o)? && o == Orientation::External;
        }
        if torem {
            li.remove(it1);
        } else {
            it1 += 1;
        }
    }
    if li.len() <= 1 {
        return Ok(());
    }

    // The vertex of an interference, null when it is at a point.
    let vertex_of = |gt: Kind, g: i32| -> Result<Vertex> {
        if gt == Kind::Vertex && g != 0 {
            Ok(topods::vertex(&bds.shape(g, true))?)
        } else {
            Ok(Vertex::default())
        }
    };

    let mut it1 = 0;
    while let Some(i1) = li.get(it1).cloned() {
        occt_parallel::tick();
        let mut is_complex = false;
        let mut ef_tool = Edge3dInterferenceTool::new();
        let mut d1 = idata(&i1);
        let s1 = topods::edge(&bds.shape(d1.s, true))?;
        if !check_interference_is_valid(&i1, &e, &s1, &vertex_of(d1.gt, d1.g)?)? {
            li.remove(it1);
            continue;
        }

        let it2 = it1 + 1;
        let mut it2 = it2;
        while let Some(i2) = li.get(it2).cloned() {
            occt_parallel::tick();
            let mut d2 = idata(&i2);
            let s2 = topods::edge(&bds.shape(d2.s, true))?;
            if !check_interference_is_valid(&i2, &e, &s2, &vertex_of(d2.gt, d2.g)?)? {
                li.remove(it2);
                continue;
            }

            if d2.gt != d1.gt || d2.g != d1.g {
                break;
            }

            // <Gsta>, <OOv>
            if d1.gt == Kind::Vertex {
                vos.set(bds, d1.g, rank_e)?;
            }

            let f1 = bds.shape(d1.ib, true);
            let f2 = bds.shape(d2.ib, true);

            if d2.st != d1.st || d2.s != d1.s {
                let mut eshared = Shape::default();
                if !fun_tool_e_shared(&vos.oov, &f1, &f2, &mut eshared) || !bds.has_shape(&eshared, true) {
                    return Ok(());
                }
                d1.s = bds.shape_index(&eshared, true);
                d2.s = d1.s;
            }

            let e1 = bds.shape(d1.s, true);
            let e2 = bds.shape(d2.s, true);

            if fun_ds_sdm(bds, &e, &e1) {
                it2 += 1;
                continue;
            }

            if !is_complex || d1.gt == Kind::Vertex {
                if is_complex {
                    let o = transition_of(&ef_tool)?.orientation(State::In);
                    i1.change(|i| i.change_transition().set_orientation(o));
                } else {
                    ef_tool.init_point_vertex(vos.sta, &vos.oov);
                }
                is_complex = true;
                ef_tool.init(&e, &e1, &f1, &i1)?;
                ef_tool.add(&e, &e1, &f1, &i1)?;
            }

            ef_tool.add(&e, &e2, &f2, &i2)?;
            li.remove(it2);
        }

        if !is_complex {
            it1 += 1;
            continue;
        }
        let mut t = transition_of(&ef_tool)?;
        t.set_index(d1.ib);
        let i = i1.get();
        let new_i = if let Some(evi) = i.as_edge_vertex() {
            let g_bound = i.as_shape_shape().is_some_and(|s| s.g_bound());
            Some(EdgeVertexInterference::with_support_type(
                t,
                Kind::Face,
                d1.ib,
                d1.g,
                g_bound,
                Config::UnshGeometry,
                evi.parameter(),
            ))
        } else {
            i.as_curve_point()
                .map(|cpi| CurvePointInterference::new(t, Kind::Face, d1.ib, Kind::Point, d1.g, cpi.parameter()))
        };
        if let Some(new_i) = new_i {
            reduced_li.push(new_i);
            li.remove(it1);
        }
    }
    Ok(())
}

/// `FUN_ReducerEdge`, TopOpeBRepDS_EIR.cxx line 377.
fn fun_reducer_edge(
    six: i32,
    bds: &DataStructure,
    li: &mut Vec<HInterference>,
    reduced_li: &mut Vec<HInterference>,
) -> Result<()> {
    fds_repvg(bds, six, Kind::Vertex, li, reduced_li)?;
    fds_reduce_onface_interferences(li);
    fds_repvg(bds, six, Kind::Point, li, reduced_li)
}

fn is_forward_reversed(o1: Orientation, o2: Orientation) -> bool {
    o1 == Orientation::Forward && o2 == Orientation::Reversed
}

/// `FUN_ReducerSDEdge`, TopOpeBRepDS_EIR.cxx line 389.
fn fun_reducer_sd_edge(
    six: i32,
    bds: &DataStructure,
    li: &mut Vec<HInterference>,
    reduced_li: &mut Vec<HInterference>,
) -> Result<()> {
    reduced_li.clear();
    if li.len() <= 1 {
        return Ok(());
    }

    let mut new_li = Vec::new();
    let eix = bds.shape(six, true);
    let mut tki = Tki::new();
    tki.fill_on_geometry(li)?;
    for (k, g) in tki.places() {
        let mut loi = tki.interferences(k, g).to_vec();
        let mut it1 = 0;
        while let Some(i1) = loi.get(it1).cloned() {
            occt_parallel::tick();
            let o1 = orientation_in(&i1);
            let ib1 = i1.get().transition().index()?;
            if !fun_ds_sdm(bds, &eix, &bds.shape(ib1, true)) {
                new_li.push(i1);
                it1 += 1;
                continue;
            }

            let mut complex1d = false;
            let mut t = Transition::from_states(State::In, State::In, ShapeEnum::Edge, ShapeEnum::Edge);
            let mut it2 = it1 + 1;
            while let Some(i2) = loi.get(it2).cloned() {
                occt_parallel::tick();
                let o2 = orientation_in(&i2);
                let ib2 = i2.get().transition().index()?;
                if !fun_ds_sdm(bds, &eix, &bds.shape(ib2, true)) {
                    new_li.push(i2);
                    it2 += 1;
                    continue;
                }

                complex1d = is_forward_reversed(o1, o2) || is_forward_reversed(o2, o1);
                if !complex1d {
                    new_li.push(i2);
                    it2 += 1;
                    continue;
                }

                let (ib, ia) = if o1 == Orientation::Reversed { (ib1, ib2) } else { (ib2, ib1) };
                t.set_index_before(ib);
                t.set_index_after(ia);
                loi.remove(it2);
                // no more than 2 interferences on sdmTRASHA at same G
                break;
            }

            if complex1d {
                let i = i1.get();
                let (Some(evi), Some(ssi)) = (i.as_edge_vertex(), i.as_shape_shape()) else {
                    return Err(Error::NullObject("FUN_ReducerSDEdge: no TopOpeBRepDS_EdgeVertexInterference"));
                };
                let same = bds.same_domain_ori(six) == bds.same_domain_ori(ib1);
                let conf = if same { Config::SameOriented } else { Config::DiffOriented };
                reduced_li.push(EdgeVertexInterference::with_support_type(
                    t,
                    Kind::Edge,
                    ib1,
                    g,
                    ssi.g_bound(),
                    conf,
                    evi.parameter(),
                ));
                it1 += 1;
            } else {
                new_li.push(i1);
                loi.remove(it1);
            }
        }
    }

    *li = new_li;
    Ok(())
}

/// `FUN_reclSE2`, TopOpeBRepDS_EIR.cxx line 507: reducing `li = {I = (T(edge),G0,edge)}`.
///
/// The edge `six` is same domain with the edge SE: `{I1 = (OU/IN(SE),VG,SE), I2 = (IN/OU(SE),VG,SE))}` ->
/// `Ir = (IN/IN(SE),VG,SE)`.
fn fun_recl_se2(
    six: i32,
    bds: &DataStructure,
    li: &mut Vec<HInterference>,
    reduced_li: &mut Vec<HInterference>,
) -> Result<()> {
    reduced_li.clear();
    let e = bds.shape(six, true);

    let mut it1 = 0;
    while let Some(i1) = li.get(it1).cloned() {
        occt_parallel::tick();
        let d1 = idata(&i1);
        let o1 = orientation_in(&i1);
        if matches!(o1, Orientation::Internal | Orientation::External) {
            it1 += 1;
            continue;
        }

        let v1 = bds.shape(d1.g, true);
        let e1 = topods::edge(&bds.shape(d1.s, true))?;
        if !closed_e(&e1)?.is_some_and(|vclo1| vclo1.is_same(&v1)) || !fun_ds_sdm(bds, &e, &e1) {
            it1 += 1;
            continue;
        }

        let c_o1 = o1.complement();
        let other = li.iter().skip(it1 + 1).position(|i2| i2.get().support() == d1.s && orientation_in(i2) == c_o1);
        if let Some(n) = other {
            li.remove(it1 + 1 + n);
            i1.change(|i| i.change_transition().set_orientation(Orientation::Internal));
            reduced_li.push(i1);
            li.remove(it1);
        } else {
            it1 += 1;
        }
    }
    Ok(())
}

/// `FUN_reclSE`, TopOpeBRepDS_EIR.cxx line 610.
pub fn fun_recl_se(
    eix: i32,
    bds: &DataStructure,
    loi: &mut Vec<HInterference>,
    rloi: &mut Vec<HInterference>,
) -> Result<()> {
    let mut tki = Tki::new();
    tki.fill_on_geometry(loi)?;

    loi.clear();
    for (k, g) in tki.places() {
        if k != Kind::Vertex {
            continue;
        }
        let mut l = tki.interferences(k, g).to_vec();
        if l.len() > 1 {
            let mut rl = Vec::new();
            fun_recl_se2(eix, bds, &mut l, &mut rl)?;
            rloi.append(&mut rl);
        }
        loi.append(&mut l);
    }
    Ok(())
}

/// `FUN_unkeepEVIonGb1`, TopOpeBRepDS_EIR.cxx line 651: of `li = {I attached to <E> = (T,G,S)}`, unkeeps `I = EVI` with
/// `G` = vertex of E.
fn fun_unkeep_evi_on_gb1(bds: &DataStructure, eix: i32, li: &mut Vec<HInterference>) -> Result<()> {
    let e = topods::edge(&bds.shape(eix, true))?;
    let mut it = 0;
    while let Some(i) = li.get(it).map(|i| i.get()) {
        occt_parallel::tick();
        let on_e = i.as_edge_vertex().is_some()
            && i.geometry_type() == Kind::Vertex
            && fun_tool_orient_vin_e(&topods::vertex(&bds.shape(i.geometry(), true))?, &e) != 0;
        if on_e {
            li.remove(it);
        } else {
            it += 1;
        }
    }
    Ok(())
}

/// `FUN_keepl3dF`, TopOpeBRepDS_EIR.cxx line 690: `l3dfkeep` gets the interferences of `l3df` whose geometry has none in
/// `lr3dfe`.
fn fun_keepl3d_f(l3df: &[HInterference], lr3dfe: &[HInterference], l3dfkeep: &mut Vec<HInterference>) -> Result<()> {
    let mut tki = Tki::new();
    tki.fill_on_geometry(l3df)?;
    let mut tki_r = Tki::new();
    tki_r.fill_on_geometry(lr3dfe)?;
    for (k, g) in tki.places() {
        if !tki_r.is_bound(k, g) {
            l3dfkeep.extend_from_slice(tki.interferences(k, g));
        }
    }
    Ok(())
}

/// `FUN_reducepure2dI0`, TopOpeBRepDS_EIR.cxx line 719: `li` is attached to a section edge.
///
/// `2dI1=(REVERSED(ftrasha1),G,ES)`, `2dI2=(FORWARD(ftrasha2),G,ES)`: for the compute of splitON(EIX), reduce
/// `2dI1+2dI2 -> 2dR=(IN(ftrasha1,ftrasha2)`. `li` -> `rli` + `li`.
fn fun_reducepure2d_i0(li: &mut Vec<HInterference>, rli: &mut Vec<HInterference>) {
    let (Some(i1), Some(i2)) = (li.first().cloned(), li.last().cloned()) else {
        return;
    };
    let (o1, o2) = (orientation_in(&i1), orientation_in(&i2));
    let (d1, d2) = (idata(&i1), idata(&i2));

    if d1.ib == d2.ib {
        // FOR+REV ->INT/EXT
        return;
    }

    // recall : G1==G2 && ST1==ST2==EDGE
    if d1.g != d2.g || d1.sb != ShapeEnum::Face || d1.sb != d2.sb || d1.ib != d1.ia || d2.ib != d2.ia {
        return;
    }

    let int12 = is_forward_reversed(o2, o1);
    let int21 = is_forward_reversed(o1, o2);
    if !int12 && !int21 {
        return;
    }

    let mut new_t = Transition::from_orientation(Orientation::Internal);
    new_t.set_index_before(if int12 { d1.ib } else { d2.ib });
    new_t.set_index_after(if int21 { d1.ib } else { d2.ib });
    i1.change(|i| i.set_transition(new_t));
    rli.push(i1);
    li.clear();
}

/// `FUN_reducepure2dI`, TopOpeBRepDS_EIR.cxx line 774.
fn fun_reducepure2d_i(li: &mut Vec<HInterference>, rli: &mut Vec<HInterference>) -> Result<()> {
    let mut tki = Tki::new();
    tki.fill_on_geometry(li)?;
    li.clear();
    for (k, g) in tki.places() {
        let mut loi = tki.interferences(k, g).to_vec();
        if loi.len() == 2 && k == Kind::Point {
            fun_reducepure2d_i0(&mut loi, rli);
        }
        li.append(&mut loi);
    }
    Ok(())
}

/// `FUN_ProcessEdgeInterferences`, TopOpeBRepDS_EIR.cxx line 827: for the interferences `li` of the edge `eix` at one
/// geometry.
fn fun_process_edge_interferences(eix: i32, hds: &Rc<HDataStructure>, li: &mut Vec<HInterference>) -> Result<()> {
    let bds = hds.ds();
    let e = topods::edge(&bds.shape(eix, true))?;

    // LI -> (lF + lFE) + lE + [LI]
    // lF  = {interference on edge <EIX> :  (T(face),G=POINT/VERTEX,S)
    // lFE = {interference on edge <EIX> :  (T(face),G=POINT/VERTEX,S=EDGE)
    // lE  = {interference on edge <EIX> :  (T(edge),G=POINT/VERTEX,S)
    let (mut lf, mut lfe, mut le) = (Vec::new(), Vec::new(), Vec::new());
    fun_select_trash_ainterference(li, ShapeEnum::Face, &mut lf)?;
    fun_select_s_kinterference(&mut lf, Kind::Edge, &mut lfe)?;
    fun_select_trash_ainterference(li, ShapeEnum::Edge, &mut le)?;

    //   EIX is section edge
    //   2dI1=(REVERSED(ftrasha1),G,ES), 2dI2=(FORWARD(ftrasha2),G,ES)
    //   for the compute of splitON(EIX), reduce 2dI1+2dI2 -> 2dR=(IN(ftrasha1,ftrasha2)
    let isse = bds.is_section_edge(&e, true);
    if isse {
        // lF  -> lF
        // lFE -> lI2dFE + [lFE] / lI2dFE={FEI=(T(FTRASHA),G,SE) : no FFI=(T(FTRASHA),G,FTRASHA)}
        let (mut li2dfe, mut lri2dfe) = (Vec::new(), Vec::new());
        fun_selectpure2d_i(&lf, &mut lfe, &mut li2dfe);
        fun_reducepure2d_i(&mut li2dfe, &mut lri2dfe)?;
        lfe.append(&mut li2dfe);
        lfe.append(&mut lri2dfe);
    }

    // I -> 3dI +2dI + 1dI:
    // -------------------
    // lFE -> l3dFE [+l3dFEresi] +l2dFE [+lFE (+lFEresi)]
    //    : l3dFE={I3d } to reduce; for I3dFE=(T(F),G,SE) there is I3dF=(T(F),G,F)
    //      l2dFE={I2d} to reduce
    //      lFEresi to remove
    // lF  -> l3dF [+lF] : l3dF to remove

    // lE  -> l1dE +l1dEsd [+lE}
    //    : l1dE={I1d=(T(ETRA),G,ETRA)/same ETRA} to reduce
    //      l2dEsd={I1dsd=(T(ETRA),G,ETRA)/ E sdm ETRA}
    let (mut lferesi, mut l3dfe, mut l3df, mut l3dferesi, mut l2dfe) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    fun_select3dinterference(
        eix,
        bds,
        &mut lf,
        &mut l3df,
        &mut lfe,
        &mut lferesi,
        &mut l3dfe,
        &mut l3dferesi,
        &mut l2dfe,
    )?;
    let mut l1de = Vec::new();
    fun_select2d_i(eix, bds, ShapeEnum::Edge, &mut le, &mut l1de)?;
    let mut l1desd = Vec::new();
    fun_select1d_i(eix, bds, &mut le, &mut l1desd)?;

    // reducer3d :
    // ----------
    // l3dFE -> lR3dFE [+l3dFE (non reduced 3dI)]
    let mut lr3dfe = Vec::new();
    fun_reducer_edge3d(eix, bds, &mut l3dfe, &mut lr3dfe)?;

    // no reduction on G : we keep l3dF(G)
    fun_keepl3d_f(&l3df, &lr3dfe, &mut lf)?;

    // reducer2d :
    // ----------
    // l2dFE -> LR2dFE + l2dFE (non reduced 2dI)
    let mut lr2dfe = Vec::new();
    fun_reducer_edge(eix, bds, &mut l2dfe, &mut lr2dfe)?;

    // reducer1d :
    // ----------
    // reduce interferences I1(T1(esd1),VG,esd1), I2(T2(esd2),VG,esd2)
    // if EIX sdm {esd1,esd2}
    let mut lr1desd = Vec::new();
    fun_reducer_sd_edge(eix, bds, &mut l1desd, &mut lr1desd)?;

    // edge <EIX> same domain with closed support edge <SE>
    // at same G = vertex <VG>  = closing vertex of <SE>
    //  (I1 = (OU/IN(SE),VG,SE) && I2 = (IN/OU(SE),VG,SE)) -> Ir = (IN/IN(SE),VG,SE)
    let mut lr1dclosed_se = Vec::new();
    fun_recl_se(eix, bds, &mut l1de, &mut lr1dclosed_se)?;

    // l1dE  -> LR1dE + l1dE (non reduced 2dI)
    let mut lr1de = Vec::new();
    fun_reducer_edge(eix, bds, &mut l1de, &mut lr1de)?;

    //  attached to edge <EIX>,
    //  at same G : I  =(T,  G,S)   gives less information than
    //              Ir =(Tr,G,Sr) -reduced interference- with valid Tr
    //  -> I is added after Ir to help the edge builder.
    li.clear();
    for l in [
        // the reduced ones
        lr1desd,
        lr1de,
        lr1dclosed_se,
        lr2dfe,
        lr3dfe,
        // lE += l1dE + l1dEsd
        le,
        l1de,
        l1desd,
        // lF += LFE + l3dFE + l2dFE
        lf,
        lfe,
        l3dfe,
        l2dfe,
    ] {
        li.extend(l);
    }

    if isse {
        fun_unkeep_evi_on_gb1(bds, eix, li)?;
    }
    Ok(())
}

impl Eir {
    /// `TopOpeBRepDS_EIR(HDS)`.
    pub fn new(hds: &Rc<HDataStructure>) -> Self {
        Self { hds: Rc::clone(hds) }
    }

    /// `TopOpeBRepDS_EIR::ProcessEdgeInterferences`, TopOpeBRepDS_EIR.cxx line 809.
    pub fn process_edge_interferences(&mut self) -> Result<()> {
        for i in indices_of_type(self.hds.ds(), ShapeEnum::Edge) {
            self.process_edge_interferences_of(i)?;
        }
        Ok(())
    }

    /// `TopOpeBRepDS_EIR::ProcessEdgeInterferences`, TopOpeBRepDS_EIR.cxx line 962. What the C++ does behind
    /// `if (!performPNC) return`, with `performPNC` false, never runs and is left out.
    pub fn process_edge_interferences_of(&mut self, eix: i32) -> Result<()> {
        let bds = self.hds.ds();

        // E is the edge, LI is list of interferences to compact
        let e = topods::edge(&bds.shape(eix, true))?;
        if brep_tool::degenerated(&e) {
            return Ok(());
        }

        let li = bds.change_shape_interferences(eix, |l| l.clone())?;
        let mut newtki = Tki::new();
        newtki.fill_on_geometry(&li)?;
        let mut tki = Tki::new();
        tki.fill_on_geometry(&li)?;
        for (k, g) in tki.places() {
            let loi = tki.interferences(k, g);
            if k == Kind::Point {
                continue;
            }
            let mut oov_g = Shape::default();
            if !fun_ds_getoov(&bds.shape(g, true), bds, &mut oov_g)? {
                continue;
            }
            let oog = bds.shape_index(&oov_g, true);
            if oog == 0 {
                continue;
            }

            let isb = newtki.is_bound(k, oog);

            let first = loi.first().map(|i| i.get());
            let is_bound = first
                .filter(|i| i.as_edge_vertex().is_some())
                .and_then(|i| i.as_shape_shape().map(|s| s.g_bound()))
                .ok_or(Error::NullObject("TopOpeBRepDS_EIR::ProcessEdgeInterferences"))?;
            if is_bound {
                // replacing vG with oovG
                let mut newloi = Vec::new();
                for i in loi {
                    let par = fds_parameter(i)?;
                    let i = i.get();
                    let (_, _, st, s) = i.gkgsks();
                    newloi.push(make_epv_interference_on(i.transition(), s, oog, par, k, st, false)?);
                }
                if let Some(l) = newtki.change_interferences(k, g) {
                    l.clear();
                }
                newtki.add(k, oog)?;
                if let Some(l) = newtki.change_interferences(k, oog) {
                    l.append(&mut newloi);
                }
                continue;
            }

            if !isb {
                continue;
            }
            let mut l = newtki.change_interferences(k, oog).map(std::mem::take).unwrap_or_default();
            if let Some(to) = newtki.change_interferences(k, g) {
                to.append(&mut l);
            }
        }

        let mut li_new = Vec::new();
        for (k, g) in newtki.places() {
            let mut loi = newtki.interferences(k, g).to_vec();
            fun_process_edge_interferences(eix, &self.hds, &mut loi)?;
            li_new.append(&mut loi);
        }
        bds.change_shape_interferences(eix, |l| *l = li_new)
    }
}

/// `CheckInterferenceIsValid`, TopOpeBRepDS_EIR.cxx line 1163: is the point of the interference on both edges?
fn check_interference_is_valid(
    i: &HInterference,
    the_edge: &Edge,
    the_support_edge: &Edge,
    the_vertex: &Vertex,
) -> Result<bool> {
    let bc = BRepAdaptorCurve::new(the_edge)?;
    let i = i.get();
    let par = i.as_curve_point().map(|c| c.parameter()).or_else(|| i.as_edge_vertex().map(|c| c.parameter()));
    let Some(pref) = par else {
        return Ok(false);
    };

    let p3d1 = bc.d0(pref)?;
    let (mut paron_support_e, mut dist) = (0.0, 0.0);
    if !fun_tool_proj_pon_e(&p3d1, the_support_edge, &mut paron_support_e, &mut dist)? {
        return Ok(false);
    }
    let p3d2 = BRepAdaptorCurve::new(the_support_edge)?.d0(paron_support_e)?;
    let mut tolerance = brep_tool::tolerance_edge(the_edge);
    let tol_support = brep_tool::tolerance_edge(the_support_edge);
    if !(tolerance > tol_support) {
        tolerance = tol_support;
    }
    if !the_vertex.is_null() {
        let tol_vertex = brep_tool::tolerance_vertex(the_vertex);
        if tol_vertex > tolerance {
            tolerance = tol_vertex;
        }
    }
    Ok(!(p3d1.distance(&p3d2) > tolerance))
}
