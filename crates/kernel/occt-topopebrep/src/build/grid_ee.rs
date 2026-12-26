// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_GridEE.cxx`: the functions of the file that `HBuilder` reaches.

use std::rc::Rc;

use occt_geom::{CurveType, Geom2dAdaptorCurve, Surface};
use occt_gp::{elclib, elslib, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Orientation, Shape, ShapeEnum, State, Vertex};

use crate::build::{top_ope_b_rep_build_fun_aresamegeom, Builder, GTopo, Pave, PaveSet};
use crate::ds::{
    fds_parameter, fun_ds_get_tr, fun_ds_getoov, fun_ds_has_i2d, fun_select_s_kinterference, make_epv_interference,
    Config, HDataStructure, HInterference, Kind, PointIterator, Tki, Transition,
};
use crate::error::{Error, Result};
use crate::tool::{closed_e, fc2d_curve_on_surface, fun_tool_bounds};

/// `FUN_MoreSHAINT`: goes on to the next interference with a transition on shapes of type `sha`.
fn fun_more_shaint(e_pit: &mut PointIterator, sha: ShapeEnum) -> bool {
    while let Some(i) = e_pit.value() {
        occt_parallel::tick();
        let t = *i.get().transition();
        if t.shape_before() == sha && t.shape_after() == sha {
            return true;
        }
        e_pit.next();
    }
    false
}

/// `FUN_isonbound`: is the geometry a vertex of the edge that shares its domain with no other?
fn fun_isonbound(hds: &Rc<HDataStructure>, i: &HInterference) -> bool {
    let i = i.get();
    i.geometry_type() == Kind::Vertex
        && i.as_edge_vertex().is_some()
        && i.as_shape_shape().is_some_and(|s| s.g_bound())
        && !hds.has_same_domain(&hds.ds().shape(i.geometry(), true), true)
}

/// The interference that stands for all those of a section edge at one point or vertex, for the parts with the state
/// `issp`. `None` when nothing begins or ends there. `before` and `after`: the state and the index of the shape it
/// holds for, and the dimension of that shape.
fn section_edge_transition(
    issp: State,
    isfafa: bool,
    before: (State, i32, i32),
    after: (State, i32, i32),
) -> Option<Transition> {
    let (stb, isb, bdim) = before;
    let (sta, isa, adim) = after;
    let is_b = |s: State, dim: i32| stb == s && bdim == dim;
    let is_a = |s: State, dim: i32| sta == s && adim == dim;
    let both = |s: State| stb == s && sta == s;
    let mut new_t = Transition::new();
    let (mut in_b, mut in_a) = (false, false);
    let mut on = ShapeEnum::Face;
    match issp {
        State::On => {
            if both(State::Out) {
                return None;
            }
            in_b = is_b(State::In, 1) || (!isfafa && is_b(State::In, 2));
            in_a = is_a(State::In, 1) || (!isfafa && is_a(State::In, 2));
            new_t.set_index(isb);
            on = ShapeEnum::Edge;
        }
        State::In if isfafa => {
            in_b = is_b(State::In, 2);
            in_a = is_a(State::In, 2);
        }
        State::In => {
            if both(State::Out) {
                return None;
            }
            in_b = is_b(State::In, 3);
            in_a = is_a(State::In, 3);
            new_t.set_index(if in_b { isb } else { isa });
        }
        State::Out if isfafa => {
            in_b = !is_b(State::Out, 2);
            in_a = !is_a(State::Out, 2);
        }
        State::Out => {
            if both(State::In) {
                return None;
            }
            in_b = !is_b(State::Out, 3);
            in_a = !is_a(State::Out, 3);
            new_t.set_index(if in_b { isa } else { isb });
        }
        State::Unknown => {}
    }
    new_t.set_shape_before(on);
    new_t.set_shape_after(on);
    new_t.set_state_before(if in_b { State::In } else { State::Out });
    new_t.set_state_after(if in_a { State::In } else { State::Out });
    Some(new_t)
}

impl Builder {
    /// `GFillEdgePVS(E, LE2, G, PVS)`: adds the points and vertices on the edge. The C++ does not use the edges `LE2`.
    pub fn g_fill_edge_pvs(&mut self, e: &Shape, _le2: &[Shape], g: &GTopo, pvs: &mut PaveSet) -> Result<()> {
        self.g_fill_point_topology_pvs(&e.oriented(Orientation::Forward), g, pvs)
    }

    /// `GFillPointTopologyPVS(E, G, PVS)`: adds a pave for each point and vertex where a part of the edge begins or
    /// ends.
    pub fn g_fill_point_topology_pvs(&mut self, e: &Shape, g: &GTopo, pvs: &mut PaveSet) -> Result<()> {
        let hds = self.hds()?;
        let bds = hds.ds();
        let edge = topods::edge(e)?;
        let shape_interf = g.types().0;
        let i_eds = bds.shape_index(e, true);
        let is_se = bds.is_section_edge(&edge, true);
        let is_ed = bt::degenerated(&edge);
        if is_se && self.issp == State::Unknown {
            return Ok(());
        }

        let l_ie = bds.shape_interferences_of(e, true);
        let loi_shaint = if self.issp != State::Unknown {
            l_ie
        } else {
            let mut l = Vec::new();
            let mut e_pit = PointIterator::new(&l_ie);
            while fun_more_shaint(&mut e_pit, shape_interf) {
                occt_parallel::tick();
                l.extend(e_pit.value().cloned());
                e_pit.next();
            }
            l
        };
        let mut tki = Tki::new();
        tki.fill_on_geometry(&loi_shaint)?;

        // The vertex at both ends of a closed edge does not split it, unless it is all there is.
        let mut kp1 = 0;
        if let Some(vclo) = closed_e(&edge)? {
            let mut n_g = 0;
            tki.init();
            while let Some((kcur, gcur, _)) = tki.value() {
                occt_parallel::tick();
                n_g += 1;
                if kcur != Kind::Point {
                    let v = bds.shape(gcur, true);
                    let mut oov = Shape::default();
                    fun_ds_getoov(&v, bds, &mut oov)?;
                    if v.is_same(&vclo) || oov.is_same(&vclo) {
                        kp1 = gcur;
                    }
                }
                tki.next();
            }
            if n_g == 1 {
                kp1 = 0;
            }
        }

        // With a transition on a face inside the edge, those at its ends are not needed.
        let kp6 = !is_se
            && loi_shaint.iter().any(|i| {
                let x = i.get();
                x.support_type() == Kind::Face
                    && matches!(x.transition().orientation(State::In), Orientation::Forward | Orientation::Reversed)
                    && !fun_isonbound(&hds, i)
            });

        tki.init();
        while let Some((kcur, gcur, li_cur)) = tki.value() {
            occt_parallel::tick();
            let li_cur = li_cur.to_vec();
            tki.next();
            if kcur == Kind::Vertex && kp1 == gcur {
                continue;
            }
            let i = li_cur.first().ok_or(Error::NoSuchObject("TopOpeBRepBuild_Builder::GFillPointTopologyPVS"))?;
            let par_se = fds_parameter(i)?;

            if is_se {
                let (mut stb, mut isb, mut bdim) = (State::Unknown, 0, 0);
                let (mut sta, mut isa, mut adim) = (State::Unknown, 0, 0);
                fun_ds_get_tr(
                    bds, i_eds, gcur, &li_cur, &mut stb, &mut isb, &mut bdim, &mut sta, &mut isa, &mut adim,
                )?;
                let t = section_edge_transition(self.issp, bds.isfafa(), (stb, isb, bdim), (sta, isa, adim));
                let Some(new_t) = t else {
                    continue;
                };
                let b = if kcur == Kind::Point {
                    false
                } else {
                    let i = i.get();
                    let bound = i.as_edge_vertex().and(i.as_shape_shape()).map(|s| s.g_bound());
                    bound.ok_or(Error::NullObject("TopOpeBRepBuild_Builder::GFillPointTopologyPVS"))?
                };
                let new_i = make_epv_interference(&new_t, 0, gcur, par_se, kcur, b)?;
                self.g_fill_point_topology_pvs_at(e, &PointIterator::new(&[new_i]), g, pvs)?;
                continue;
            }

            let mut l3d_fcur = Vec::new();
            let n3d = fun_select_s_kinterference(&mut li_cur.clone(), Kind::Face, &mut l3d_fcur)?;
            let mut l2d_fecur = Vec::new();
            let n2d = fun_ds_has_i2d(i_eds, &li_cur, &mut l2d_fecur)?;
            let mut it_cur = PointIterator::new(&li_cur);
            while let Some(i1) = it_cur.value().cloned() {
                occt_parallel::tick();
                let keepinterf1 = if is_ed {
                    true
                } else if self.faces2d {
                    // Between faces with the same domain a transition on a face goes before one on an edge.
                    let has2d3d = n2d > 0 && n3d > 0;
                    !has2d3d || l3d_fcur.first().is_some_and(|i3d| HInterference::is_same(&i1, i3d))
                } else {
                    i1.get().support_type() == Kind::Face
                };
                if keepinterf1 {
                    if !kp6 || !fun_isonbound(&hds, &i1) {
                        self.g_fill_point_topology_pvs_at(e, &it_cur, g, pvs)?;
                    }
                    if !is_ed {
                        break;
                    }
                }
                it_cur.next();
            }
        }
        Ok(())
    }

    /// `GFillPointTopologyPVS(E, EPit, G1, PVS)`: adds a pave for the current point or vertex. One at both ends of the
    /// closed reference edge, where the whole edge is kept, gives two.
    pub fn g_fill_point_topology_pvs_at(
        &self,
        e: &Shape,
        e_pit: &PointIterator,
        g1: &GTopo,
        pvs: &mut PaveSet,
    ) -> Result<()> {
        let hds = self.hds()?;
        let epvs = pvs.edge().as_shape().clone();
        let i1 = e_pit.value().ok_or(Error::NoSuchObject("TopOpeBRepBuild_Builder::GFillPointTopologyPVS"))?;
        let st1 = i1.get().support_type();
        let (tb, _) = g1.states_on()?;
        let conf = g1.config1();

        let i_g = e_pit.current()?;
        let ispoint = e_pit.is_point()?;
        let vig = if ispoint { self.new_vertex(i_g)?.clone() } else { hds.shape(i_g, true) };
        if vig.is_null() {
            return Ok(());
        }
        let has_vsd = !ispoint && hds.has_same_domain(&vig, true);
        let i_vre = if has_vsd { hds.same_domain_reference(&vig) } else { 0 };
        let vpv = if has_vsd { hds.shape(i_vre, true) } else { vig.clone() };

        let mut par = e_pit.parameter()?;
        let mut ori = e_pit.orientation(tb)?;
        let samegeom = top_ope_b_rep_build_fun_aresamegeom(e, &epvs)?;
        if conf == Config::DiffOriented {
            ori = ori.complement();
        }
        if !samegeom {
            ori = ori.complement();
        }
        let lesmemes = e.is_equal(&self.edge_reference);
        if !lesmemes {
            self.g_param_on_reference(&topods::vertex(&vpv)?, &mut par)?;
        }

        let vclo = closed_e(&self.edge_reference)?;
        let ori_i = e_pit.orientation(State::In)?;
        let intext = (ori_i == Orientation::Internal && tb == State::In)
            || (ori_i == Orientation::External && tb == State::Out);
        let mut kpbound = false;
        if let (Some(vclo), true, true) = (&vclo, lesmemes, intext) {
            kpbound = vclo.is_same(&vig);
            if !kpbound {
                let mut vsd = Shape::default();
                kpbound = fun_ds_getoov(&vig, hds.ds(), &mut vsd)? && vclo.is_same(&vsd);
            }
        }

        let mut append = |ori: Orientation, par: f64| -> Result<()> {
            let vpv = vpv.oriented(ori);
            let pv = Pave::new(&vpv, par, false);
            let mut sd = None;
            if has_vsd {
                let l = hds.ds().shape_same_domain_of(&vpv);
                let vsd = l.into_iter().next();
                let vsd = vsd.ok_or(Error::NoSuchObject("TopOpeBRepBuild_Builder::GFillPointTopologyPVS"))?;
                sd = Some(if hds.shape_index(&vsd, true) == i_vre { vig.clone() } else { vsd });
            }
            pv.change(|l| {
                if let Some(p) = l.as_pave_mut() {
                    if let Some(sd) = &sd {
                        p.set_has_same_domain(true);
                        p.set_same_domain(sd);
                    }
                    p.set_interference_type(st1);
                }
            });
            pvs.append(pv);
            Ok(())
        };
        if kpbound {
            let (mut parf, mut parl) = (0.0, 0.0);
            fun_tool_bounds(&self.edge_reference, &mut parf, &mut parl)?;
            append(Orientation::Forward, parf)?;
            append(Orientation::Reversed, parl)?;
            pvs.remove_pv(false);
        } else {
            append(ori, par)?;
        }
        Ok(())
    }

    /// `GParamOnReference(V, E, P)`: the parameter of the vertex on the reference edge, from its curve on the plane of
    /// the reference face. False, and `p` as it was, on another surface or for a curve that is no line or conic. The
    /// C++ does not use the edge `E`.
    pub fn g_param_on_reference(&self, v: &Vertex, p: &mut f64) -> Result<bool> {
        let su = bt::surface_transformed(&self.face_reference)?;
        let Some(Surface::Plane(suplan)) = su.as_deref() else {
            return Ok(false);
        };
        let (u, v) = elslib::parameters_pln(&suplan.pln(), &bt::pnt(v));
        let p2 = Pnt2d::new(u, v);
        let (mut f, mut l, mut tolpc) = (0.0, 0.0, 0.0);
        let c2d =
            fc2d_curve_on_surface(&self.edge_reference, &self.face_reference, &mut f, &mut l, &mut tolpc, false)?;
        let c2d = c2d.ok_or(Error::Program("TopOpeBRepBuild_Builder::GParamOnReference"))?;
        let ac = Geom2dAdaptorCurve::new(&c2d)?;
        *p = match ac.get_type() {
            CurveType::Line => elclib::parameter_lin2d(&ac.line()?, &p2),
            CurveType::Circle => elclib::parameter_circ2d(&ac.circle()?, &p2),
            CurveType::Ellipse => elclib::parameter_elips2d(&ac.ellipse()?, &p2)?,
            CurveType::Hyperbola => elclib::parameter_hypr2d(&ac.hyperbola()?, &p2),
            CurveType::Parabola => elclib::parameter_parab2d(&ac.parabola()?, &p2),
            _ => return Ok(false),
        };
        Ok(true)
    }
}
