// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_GridSS.cxx`: the functions of the file that `HBuilder` reaches.

use std::rc::Rc;

use occt_geom::GeomSurface;
use occt_gp::{Dir2d, Pnt, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, State};

use crate::build::Builder;
use crate::ds::{
    fun_select_g_kinterference, fun_select_s_kinterference, fun_select_trash_ainterference, CurvePointInterference,
    HDataStructure, HInterference, Kind, Transition,
};
use crate::error::{Error, Result};
use crate::tool::corriso::{Corriso, Recadre};
use crate::tool::{fc2d_curve_on_surface, fun_tool_closed_s, fun_tool_pcurveon_f, fun_tool_value_on_edge, uviso};

/// `FUN_getG(P, LI, HDS, iEinterf)`: the first point of the list that lies at `p` within its tolerance, and the
/// support of its interference.
fn fun_get_g(p: &Pnt, li: &[HInterference], hds: &HDataStructure) -> Result<Option<(i32, i32)>> {
    for i in li {
        let i = i.get();
        if i.as_curve_point().is_none() {
            continue;
        }
        let dsp = hds.point(i.geometry())?;
        if dsp.point().is_equal(p, dsp.tolerance()) {
            return Ok(Some((i.geometry(), i.support())));
        }
    }
    Ok(None)
}

/// `FUN_EPIforEvisoONperiodicF(E, F, EPIlist, HDS, loCPI)`: the interference that splits an edge along u where it
/// crosses the end of the period of the face, if a point of `ep_ilist` lies there.
fn fun_epi_for_eviso_on_periodic_f(
    e: &Edge,
    f: &Face,
    ep_ilist: &[HInterference],
    hds: &HDataStructure,
) -> Result<Option<HInterference>> {
    let mut corriso = Corriso::new(f)?;
    corriso.init(f)?;
    let (on_u, _) = corriso.refclosed(1);
    let tolu = corriso.tol(1, bt::tolerance_face(f));
    let (recadre, parone) = corriso.edge_out_of_bounds_uv(e, on_u, tolu)?;
    if recadre != Recadre::SplitEdge {
        return Ok(None);
    }
    let mut p3d = Pnt::default();
    if !fun_tool_value_on_edge(parone, e, &mut p3d)? {
        return Ok(None);
    }
    let Some((i_g, mut i_einterf)) = fun_get_g(&p3d, ep_ilist, hds)? else {
        return Ok(None);
    };
    let s = hds.shape(i_einterf, true);
    if s.is_null() {
        return Err(Error::NullObject("FUN_EPIforEvisoONperiodicF"));
    }
    if s.shape_type() != ShapeEnum::Edge {
        i_einterf = 0;
    }
    let mut t = Transition::from_states(State::In, State::In, ShapeEnum::Edge, ShapeEnum::Edge);
    t.set_index(hds.shape_index(e, true));
    Ok(Some(CurvePointInterference::new(t, Kind::Edge, i_einterf, Kind::Point, i_g, parone)))
}

/// `FUN_getEPIonEds(FOR, HDS, EPI)`, `FUN_getEPI(LI, EPI)`: the points on faces among the interferences of the edges.
fn fun_get_epi_on_eds(for_: &Shape, hds: &HDataStructure) -> Vec<HInterference> {
    let mut epi = Vec::new();
    for e in Explorer::find(for_, ShapeEnum::Edge) {
        if hds.has_shape(&e, true) {
            epi.extend(hds.ds().shape_interferences_of(&e, true).into_iter().filter(|i| {
                let i = i.get();
                i.as_curve_point().is_some() && i.geometry_type() == Kind::Point && i.support_type() == Kind::Face
            }));
        }
    }
    epi
}

/// `FUN_SplitEvisoONperiodicF(HDS, FF)`: always true.
fn fun_split_eviso_on_periodic_f(hds: &Rc<HDataStructure>, ff: &Shape) -> Result<()> {
    let bds = hds.ds();
    let mut li = bds.shape_interferences_of(ff, true);
    let (mut li1, mut li2, mut li3) = (Vec::new(), Vec::new(), Vec::new());
    fun_select_g_kinterference(&mut li, Kind::Edge, &mut li1)?;
    fun_select_s_kinterference(&mut li1, Kind::Face, &mut li2)?;
    fun_select_trash_ainterference(&mut li2, ShapeEnum::Face, &mut li3)?;
    for ssi in &li3 {
        let ssi = ssi.get();
        let fs = topods::face(&hds.shape(ssi.support(), true))?;
        if !fun_tool_closed_s(&fs)? {
            continue;
        }
        let eg = topods::edge(&hds.shape(ssi.geometry(), true))?;
        if !bds.is_section_edge(&eg, true) {
            continue;
        }
        let (mut pf, mut pl, mut tol) = (0.0, 0.0, 0.0);
        let mut pc = fc2d_curve_on_surface(&eg, &fs, &mut pf, &mut pl, &mut tol, false)?;
        if pc.is_none() {
            if !fun_tool_pcurveon_f(&fs, &eg)? {
                return Err(Error::Program("_Builder::SplitONVisolineonCyl"));
            }
            pc = fc2d_curve_on_surface(&eg, &fs, &mut pf, &mut pl, &mut tol, false)?;
        }
        let (mut is_u, mut is_v, mut d2d, mut o2d) = (false, false, Dir2d::DX, Pnt2d::default());
        uviso(pc.as_ref(), &mut is_u, &mut is_v, &mut d2d, &mut o2d);
        if !is_v {
            continue;
        }
        let ep_ilist = fun_get_epi_on_eds(&fs, hds);
        let cpi = fun_epi_for_eviso_on_periodic_f(&eg, &fs, &ep_ilist, hds)?;
        bds.change_shape_interferences_of(&eg, |l| l.extend(cpi));
    }
    Ok(())
}

impl Builder {
    /// `SplitEvisoONperiodicF()`: adds the point where a section edge along u crosses the end of the period of a face,
    /// so that it is split there.
    pub fn split_eviso_on_periodic_f(&mut self) -> Result<()> {
        let hds = self.hds()?;
        for i in 1..=hds.nb_shapes() {
            let for_ = hds.shape(i, true);
            if for_.is_null() || for_.shape_type() != ShapeEnum::Face {
                continue;
            }
            let s = bt::surface(&topods::face(&for_)?).0;
            let s = s.ok_or(Error::NullObject("TopOpeBRepBuild_Builder::SplitEvisoONperiodicF"))?;
            if s.is_u_periodic() || s.is_v_periodic() {
                fun_split_eviso_on_periodic_f(&hds, &for_.oriented(Orientation::Forward))?;
            }
        }
        Ok(())
    }
}
