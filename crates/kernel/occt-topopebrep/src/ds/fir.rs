// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_FIR.{hxx,cxx}`.

use std::rc::Rc;

use occt_brepadaptor::BRepAdaptorCurve;
use occt_gp::{Pnt, Pnt2d};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Edge, IndexedDataMapOfShape, Orientation, Shape, ShapeEnum, State};

use super::filter::indices_of_type;
use crate::ds::{
    fun_parameters, fun_reducedoublons, fun_select_g_kinterference, fun_select_s_kinterference,
    fun_select_trash_ainterference, DataMapOfShapeListOfShapeOn1State, DataStructure, FaceInterferenceTool,
    HDataStructure, HInterference, Kind, ShapeData,
};
use crate::error::Result;
use crate::tool::{fsc_get_psc_of, fun_tool_find_pin_bac, fun_tool_find_pin_e, fun_tool_orient_e_in_f_forward};

/// Reduces the interferences of the faces.
#[derive(Clone, Debug)]
pub struct Fir {
    hds: Rc<HDataStructure>,
}

impl Fir {
    /// `TopOpeBRepDS_FIR(HDS)`.
    pub fn new(hds: &Rc<HDataStructure>) -> Self {
        Self { hds: Rc::clone(hds) }
    }
}

/// `FUN_isPonF`, TopOpeBRepDS_FIR.cxx line 37: is the point on each face of the interferences that does not have the edge?
pub fn fun_is_pon_f(lif: &[HInterference], p: &Pnt, bds: &DataStructure, e: &Edge) -> Result<bool> {
    for i in lif {
        let f = topods::face(&bds.shape(i.get().support(), true))?;
        let mut o_ein_f = Orientation::External;
        if !fun_tool_orient_e_in_f_forward(e, &f, &mut o_ein_f)? {
            let (mut u, mut v) = (0.0, 0.0);
            if !fun_parameters(p, &f, &mut u, &mut v)? {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// `FUN_findPonF`, TopOpeBRepDS_FIR.cxx line 73: a point of the edge that is on all faces of the interferences `lif`:
/// one inside the edge, or where one of the interferences of the edge is.
pub fn fun_find_pon_f(
    e: &Edge,
    bds: &DataStructure,
    lif: &[HInterference],
    p: &mut Pnt,
    par: &mut f64,
) -> Result<bool> {
    let bac = BRepAdaptorCurve::new(e)?;
    let lie = bds.shape_interferences_of(e, true);
    if lie.is_empty() {
        fun_tool_find_pin_bac(&bac, p, par)?;
        return fun_is_pon_f(lif, p, bds, e);
    }

    for i in &lie {
        let i = i.get();
        if let Some(cpi) = i.as_curve_point() {
            *par = cpi.parameter();
        } else if i.as_shape_shape().is_some_and(|s| s.g_bound()) {
            let v = topods::vertex(&bds.shape(i.geometry(), true))?;
            *par = brep_tool::parameter(&v, e)?;
        } else {
            // Where the geometry is not a vertex of the edge, the C++ finds no parameter for it.
            continue;
        }

        *p = bac.d0(*par)?;
        if fun_is_pon_f(lif, p, bds, e)? {
            return Ok(true);
        }
    }
    Ok(false)
}

/// `FUN_reduceEDGEgeometry1`, TopOpeBRepDS_FIR.cxx line 174: the interferences of the face `i_fi` at the edge `i_eg` become
/// one, whose transition takes all their faces into account. `e_gsp` is a split of the edge, null when it is not split.
pub fn fun_reduce_edge_geometry1(
    li: &mut Vec<HInterference>,
    bds: &DataStructure,
    i_fi: i32,
    i_eg: i32,
    e_gsp: &Shape,
    m_esp: &DataMapOfShapeListOfShapeOn1State,
) -> Result<()> {
    let _ = m_esp;
    if li.is_empty() {
        return Ok(());
    }

    // the choice of the edge Ecpx, where the complex transition is resolved
    let fi = bds.shape(i_fi, true);
    let is_egsp = !e_gsp.is_null();
    let ecpx = if is_egsp { topods::edge(e_gsp)? } else { topods::edge(&bds.shape(i_eg, true))? };

    let mut fi_tool = FaceInterferenceTool::new(bds);
    if li.len() >= 2 {
        let mut pok = Pnt::default();
        let mut par_pok = 0.0;
        let is_pok = if is_egsp {
            fun_tool_find_pin_e(&ecpx, &mut pok, &mut par_pok)?
        } else {
            fun_find_pon_f(&ecpx, bds, li, &mut pok, &mut par_pok)?
        };
        if !is_pok {
            li.clear();
            return Ok(());
        }
        fi_tool.set_edge_pnt_par(&pok, par_pok);
    }

    // FI = reference face (shape), iFI (index)
    // E = edge, geometry of the interferences (shape), iEG (index)
    // LI = list of the interferences at iEG whose Support() give the complex transition
    let mut it1 = 0;
    while let Some(i1) = li.get(it1).cloned() {
        occt_parallel::tick();
        let (gt1, g1, st1, s1) = i1.get().gkgsks();
        if i1.get().transition().is_unknown() || gt1 != Kind::Edge {
            it1 += 1;
            continue;
        }

        // True if at least two interfs on the same edge
        let mut is_complex = false;
        let f1 = bds.shape(s1, true);

        let mut it2 = it1 + 1;
        while let Some(i2) = li.get(it2).cloned() {
            occt_parallel::tick();
            let (gt2, g2, st2, s2) = i2.get().gkgsks();
            if i2.get().transition().is_unknown() || gt2 != gt1 || g2 != g1 || st2 != st1 {
                it2 += 1;
                continue;
            }
            let f2 = bds.shape(s2, true);
            if !is_complex {
                is_complex = true;
                fi_tool.init(&fi, &ecpx, is_egsp, &i1)?;
                fi_tool.add(&fi, &f1, &ecpx, is_egsp, &i1)?;
            }
            fi_tool.add(&fi, &f2, &ecpx, is_egsp, &i2)?;
            li.remove(it2);
        }
        if is_complex {
            fi_tool.transition(&i1)?;
        }
        it1 += 1;
    }
    Ok(())
}

/// `FUN_GmapS`, TopOpeBRepDS_FIR.cxx line 318: the interferences of a face with faces by the edge they are at.
pub fn fun_gmap_s(
    li: &mut Vec<HInterference>,
    bds: &DataStructure,
    mosd: &mut IndexedDataMapOfShape<ShapeData>,
) -> Result<()> {
    mosd.clear();
    for i1 in li.iter() {
        let (gt1, g1, st1, _) = i1.get().gkgsks();
        if gt1 != Kind::Edge || st1 != Kind::Face {
            continue;
        }
        let sg1 = bds.shape(g1, true);
        if !mosd.contains(&sg1) {
            mosd.add(&sg1, ShapeData::new());
        }
        if let Some(d) = mosd.change_seek(&sg1) {
            d.change_interferences().push(i1.clone());
        }
    }
    Ok(())
}

/// `FUN_stateedgeface`, TopOpeBRepDS_FIR.cxx line 346: the state in the face of a point `p` inside the edge.
pub fn fun_stateedgeface(e: &Shape, f: &Shape, p: &mut Pnt) -> Result<State> {
    let mut par = 0.0;
    fun_tool_find_pin_e(e, p, &mut par)?;
    let (mut u, mut v) = (0.0, 0.0);
    if !fun_parameters(p, f, &mut u, &mut v)? {
        return Ok(State::Unknown);
    }
    let mut psc = fsc_get_psc_of(f)?;
    psc.state_p2d_reference(&Pnt2d::new(u, v))?;
    Ok(psc.state())
}

/// `FUN_reduceEDGEgeometry`, TopOpeBRepDS_FIR.cxx line 369: the interferences of the face `i_fi` with faces, edge by edge.
/// Of an edge that is split, split by split: those with the faces the split is in.
pub fn fun_reduce_edge_geometry(
    li: &mut Vec<HInterference>,
    bds: &DataStructure,
    i_fi: i32,
    m_esp: &DataMapOfShapeListOfShapeOn1State,
) -> Result<()> {
    if li.is_empty() {
        return Ok(());
    }

    let mut mosd = IndexedDataMapOfShape::new();
    fun_gmap_s(li, bds, &mut mosd)?;

    let mut li_out = Vec::new();
    for (eg, data) in mosd.iter() {
        let i_eg = bds.shape_index(eg, true);

        // same domain data attached to the edge iEG
        let eg_has_esd = !bds.shape_same_domain(i_eg).is_empty();
        let eg_is_sect = bds.is_section_edge(&topods::edge(eg)?, true);

        // LIEG = all interferences whose Support() is a face that has an interference with the Geometry() EG.
        let mut lieg = data.interferences().clone();
        if lieg.len() < 2 {
            li_out.append(&mut lieg);
            continue;
        }

        let Some(los) = m_esp.seek(eg).filter(|l| l.is_split()).map(|l| l.list_on_state()) else {
            // iFI = reference face (index)
            // E = edge, geometry of the interferences (shape), iEG (index)
            // LIEG = list of the interferences at EG whose Support() give the complex transition
            fun_reduce_edge_geometry1(&mut lieg, bds, i_fi, i_eg, &Shape::default(), m_esp)?;
            li_out.append(&mut lieg);
            continue;
        };
        for e_gsp in los {
            // EGsp is a split of EG.
            // LISFIN = the interferences of LI whose Support() is a face that contains the edge EGsp
            let mut lisfin = Vec::new();
            for ilieg in &lieg {
                let i = ilieg.get();
                if i.support_type() == Kind::Face {
                    let mut p = Pnt::default();
                    let staef = fun_stateedgeface(e_gsp, &bds.shape(i.support(), true), &mut p)?;
                    if staef == State::In || ((eg_has_esd || eg_is_sect) && staef == State::On) {
                        lisfin.push(ilieg.clone());
                    }
                }
            }

            if lisfin.len() >= 2 {
                let gb = lisfin.first().and_then(|i| i.get().as_shape_shape().map(|s| s.g_bound()));
                if gb == Some(true) {
                    // at least one interference on the face has to stay
                    lisfin.truncate(1);
                } else {
                    fun_reduce_edge_geometry1(&mut lisfin, bds, i_fi, i_eg, e_gsp, m_esp)?;
                }
            }
            li_out.append(&mut lisfin);
        }
    }
    *li = li_out;
    Ok(())
}

impl Fir {
    /// `TopOpeBRepDS_FIR::ProcessFaceInterferences`, TopOpeBRepDS_FIR.cxx line 524.
    pub fn process_face_interferences(&mut self, m: &DataMapOfShapeListOfShapeOn1State) -> Result<()> {
        for i in indices_of_type(self.hds.ds(), ShapeEnum::Face) {
            self.process_face_interferences_of(i, m)?;
        }
        Ok(())
    }

    /// `TopOpeBRepDS_FIR::ProcessFaceInterferences`, TopOpeBRepDS_FIR.cxx line 547.
    pub fn process_face_interferences_of(&mut self, six: i32, m_esp: &DataMapOfShapeListOfShapeOn1State) -> Result<()> {
        let bds = self.hds.ds();
        let mut lw = bds.change_shape_interferences(six, |l| l.clone())?;
        let (mut le, mut lfe, mut lfef, mut lf) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());

        fun_select_trash_ainterference(&mut lw, ShapeEnum::Face, &mut lf)?;
        fun_select_g_kinterference(&mut lf, Kind::Edge, &mut lfe)?;
        fun_select_s_kinterference(&mut lfe, Kind::Face, &mut lfef)?;
        fun_select_trash_ainterference(&mut lw, ShapeEnum::Edge, &mut le)?;
        fun_reduce_edge_geometry(&mut lfef, bds, six, m_esp)?;

        let mut li = lf;
        li.append(&mut lfe);
        li.append(&mut lfef);
        li.append(&mut le);
        // filter duplicates
        fun_reducedoublons(&mut li, bds, six)?;
        bds.change_shape_interferences(six, |l| *l = li)
    }
}
