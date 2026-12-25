// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Section.cxx`: the functions of the file that `HBuilder` reaches.

use std::rc::Rc;

use occt_extrema::ProjectPointOnCurve;
use occt_geom::{GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, SurfaceType};
use occt_gp::{Dir2d, Pnt, Pnt2d, Vec2d};
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Edge, Explorer, Face, IndexedDataMapOfShape, Orientation, Shape, ShapeEnum, State,
};

use crate::build::{
    g_com_unsh, g_cut_unsh, Builder, EdgeBuilder, GTopo, PaveClassifier, PaveSet, ShapeListOfShape,
};
use crate::ds::{
    fds_has_same_domain3d, fdscnx_edge_connexity_same_shape, fun_ds_getoov, DataStructure, HDataStructure, Kind,
};
use crate::error::{Error, Result};
use crate::tool::{
    basis_surface_of_face, fc2d_curve_on_surface, fc2d_curve_on_surface_beside, fc2d_has_c3d,
    fc2d_has_curve_on_surface, fun_ds_copy_edge, fun_ds_parameter, fun_tool_bounds, fun_tool_par_f_with_tol, split_e,
    trsl_uv_modif_e, uviso,
};

/// `FUN_periodicS(F)`: is it a face on a cylinder, a cone or a sphere?
fn fun_periodic_s(f: &Shape) -> Result<bool> {
    if f.is_null() || f.shape_type() != ShapeEnum::Face {
        return Ok(false);
    }
    let sss = basis_surface_of_face(&topods::face(f)?).ok_or(Error::NullObject("FUN_periodicS"))?;
    let styp = GeomAdaptorSurface::new(&sss)?.get_type();
    Ok(matches!(styp, SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere))
}

/// `FUN_periodic(F, uper, vper)`: is the surface periodic in u, and in v?
fn fun_periodic(f: &Face) -> Result<(bool, bool)> {
    let su = bt::surface(f).0.ok_or(Error::NullObject("FUN_periodic"))?;
    Ok((su.is_u_periodic(), su.is_v_periodic()))
}

/// `FUN_onboundsper(uv, F)`: does the point lie on the end of the period of the surface? On a surface that is periodic
/// in u only u counts.
fn fun_onboundsper(uv: &Pnt2d, f: &Face) -> Result<bool> {
    let su = bt::surface(f).0.ok_or(Error::NullObject("FUN_onboundsper"))?;
    let (u1, u2, v1, v2) = su.bounds();
    let toluv = 1.0e-8 * 1.0e-2;
    let on = |x: f64, first: f64, last: f64| (first - x).abs() < toluv || (last - x).abs() < toluv;
    Ok(if su.is_u_periodic() {
        on(uv.x(), u1, u2)
    } else if su.is_v_periodic() {
        on(uv.y(), v1, v2)
    } else {
        false
    })
}

/// `FUN_onboundsper(E, F, uv)`: the same for a point of the edge, which is projected on the face.
fn fun_onboundsper_of_edge(e: &Edge, f: &Face, uv: &mut Pnt2d) -> Result<bool> {
    let (mut first, mut last) = (0.0, 0.0);
    fun_tool_bounds(e, &mut first, &mut last)?;
    let x = 0.45678;
    let par = first * x + (1.0 - x) * last;
    let tol_f = bt::tolerance_face(f) * 1.0e2;
    Ok(fun_tool_par_f_with_tol(e, par, f, uv, tol_f)? && fun_onboundsper(uv, f)?)
}

/// `FUN_PinC(P, C, pmin, pmax, tol)`: does the point lie on the curve? False when nothing is found.
fn fun_pin_c(p: &Pnt, c: &HCurve, pmin: f64, pmax: f64, tol: f64) -> Result<bool> {
    let mydm = ProjectPointOnCurve::with_range(p, c, pmin, pmax)?;
    Ok(mydm.nb_points() > 0 && mydm.lower_distance()? <= tol)
}

/// `FUN_PinE(P, E)`: with the tolerance of the edge.
fn fun_pin_e(p: &Pnt, e: &Edge) -> Result<bool> {
    let (ce, f, l) = bt::curve_transformed(e)?;
    fun_pin_c(p, &ce.ok_or(Error::NullObject("FUN_PinE"))?, f, l, bt::tolerance_edge(e))
}

/// `FUN_EstaEE(E, sta, EE)`: is the edge `e` in the state IN or OUT to the edge `ee`? A point of it decides. A
/// degenerated edge is outside.
fn fun_esta_ee(e: &Edge, sta: State, ee: &Edge) -> Result<bool> {
    if bt::degenerated(e) {
        return Ok(sta != State::In);
    }
    let (ce, f, l) = bt::curve_transformed(e)?;
    let t = 0.417789;
    let p = ce.ok_or(Error::NullObject("FUN_EstaEE"))?.d0((1.0 - t) * f + t * l)?;
    let e_in_ee = fun_pin_e(&p, ee)?;
    match sta {
        State::In => Ok(e_in_ee),
        State::Out => Ok(!e_in_ee),
        _ => Err(Error::Program("TopOpeBRepBuild FUN_EstaEE on invalid state")),
    }
}

/// `FUN_selLEE(LE, E, sta, LEsta)`: moves the edges with this state to `e` from `le` to the end of `l_esta`.
fn fun_sel_lee(le: &mut Vec<Shape>, e: &Edge, sta: State, l_esta: &mut Vec<Shape>) -> Result<()> {
    let mut rest = Vec::new();
    for ecur in std::mem::take(le) {
        if fun_esta_ee(&topods::edge(&ecur)?, sta, e)? {
            l_esta.push(ecur);
        } else {
            rest.push(ecur);
        }
    }
    *le = rest;
    Ok(())
}

/// `FUN_FindEinSLOS(E, loslos)`: is it the shape of an element of the list?
pub fn fun_find_ein_slos(e: &Shape, loslos: &[ShapeListOfShape]) -> bool {
    loslos.iter().any(|x| x.shape().is_same(e))
}

/// The faces and the edges that bound parts of them: `(FF, EG, GBound)` for the interferences of the face `ff` whose
/// support is a face, with the transition on faces or not.
struct FaceEdge {
    /// The face that is the support.
    support: i32,
    /// The edge that is the geometry.
    geometry: i32,
    g_bound: bool,
    on_faces: bool,
}

fn face_edges(bds: &DataStructure, ff: &Shape) -> Vec<FaceEdge> {
    let mut l = Vec::new();
    for i in bds.shape_interferences_of(ff, true) {
        let i = i.get();
        if let (Some(ssi), Kind::Face) = (i.as_shape_shape(), i.support_type()) {
            let t = i.transition();
            l.push(FaceEdge {
                support: i.support(),
                geometry: i.geometry(),
                g_bound: ssi.g_bound(),
                on_faces: t.shape_after() == ShapeEnum::Face && t.shape_before() == ShapeEnum::Face,
            });
        }
    }
    l
}

impl Builder {
    /// `InitSection()`.
    pub fn init_section(&mut self) {
        self.section_done = false;
        self.section.clear();
        self.split_section_edges_done = false;
        self.split_on.clear();
    }

    /// `SplitSectionEdges()`: splits the edges of the section, gives edges with the same domain common parts, and
    /// the parts their curves on the faces.
    pub fn split_section_edges(&mut self) -> Result<()> {
        if self.split_section_edges_done {
            return Ok(());
        }
        let hds = self.hds()?;
        let bds = hds.ds();
        let mut section_edges = Vec::new();
        for i in 1..=bds.nb_section_edges() {
            let e = bds.section_edge(i, true)?;
            if !e.is_null() {
                section_edges.push(e);
            }
        }
        for e in &section_edges {
            self.split_section_edge(e)?;
        }
        self.share_parts_of_same_domain(&section_edges)?;
        self.add_pcurves_of_same_domain(&section_edges)?;
        self.check_pcurves_on_quadrics()?;
        self.move_parts_into_period()?;
        self.split_section_edges_done = true;
        Ok(())
    }

    /// The steps 2 and 3 of `SplitSectionEdges`: of parts that two edges with the same domain have in common, only
    /// those of one edge are kept, for both.
    fn share_parts_of_same_domain(&mut self, section_edges: &[Edge]) -> Result<()> {
        let hds = self.hds()?;
        let bds = hds.ds();
        let mut mein: IndexedDataMapOfShape<Vec<ShapeListOfShape>> = IndexedDataMapOfShape::new();
        let mut meout: IndexedDataMapOfShape<Vec<Shape>> = IndexedDataMapOfShape::new();
        for e in section_edges {
            let lesd = bds.shape_same_domain_of(e);
            if !self.is_split(e, State::On) || lesd.is_empty() {
                continue;
            }
            let i_e = hds.shape_index(e, true);
            let r_e = bds.ancestor_rank_of(e);
            let i_ref = bds.same_domain_ref_of(e);
            let lespon = self.splits(e, State::On).to_vec();
            let mut leout_lesd = lespon.clone();
            for esd in &lesd {
                let esd = topods::edge(esd)?;
                let i_esd = hds.shape_index(&esd, true);
                let lesdspon = self.splits(&esd, State::On).to_vec();
                fun_sel_lee(&mut leout_lesd, &esd, State::In, &mut Vec::new())?;
                let take_e = match (lespon.is_empty(), lesdspon.is_empty()) {
                    (false, false) => (r_e == 1 && i_esd != i_ref) || i_e == i_ref,
                    (false, true) => true,
                    (true, false) => false,
                    (true, true) => continue,
                };
                let (e1, e2, mut le1) = if take_e { (e, &esd, lespon.clone()) } else { (&esd, e, lesdspon) };
                let mut le1_in_e2 = Vec::new();
                fun_sel_lee(&mut le1, e2, State::In, &mut le1_in_e2)?;
                if le1_in_e2.is_empty() {
                    continue;
                }
                let k1 = mein.add(e1, Vec::new());
                let k2 = mein.add(e2, Vec::new());
                if fun_find_ein_slos(e2, mein.find_from_index(k1)) || fun_find_ein_slos(e1, mein.find_from_index(k2))
                {
                    continue;
                }
                let mut lr = Vec::new();
                for x in &le1_in_e2 {
                    if !split_e(&topods::edge(x)?, &mut lr)? {
                        lr.push(x.clone());
                    }
                }
                mein.change_from_index(k1).push(ShapeListOfShape::with_list(e2, &lr));
                mein.change_from_index(k2).push(ShapeListOfShape::with_list(e1, &lr));
            }
            let k = meout.add(e, Vec::new());
            meout.change_from_index(k).append(&mut leout_lesd);
        }

        for e in section_edges {
            if !self.is_split(e, State::On) || bds.shape_same_domain_of(e).is_empty() {
                continue;
            }
            let (out, in_) = (meout.seek(e), mein.seek(e));
            if out.is_none() && in_.is_none() {
                continue;
            }
            let mut parts = out.cloned().unwrap_or_default();
            for slos in in_.into_iter().flatten() {
                parts.extend_from_slice(slos.list());
            }
            *self.change_split(e, State::On) = parts;
        }
        Ok(())
    }

    /// The step 4 of `SplitSectionEdges`: gives the parts of an edge a curve on the faces of the edges with the same
    /// domain.
    fn add_pcurves_of_same_domain(&mut self, section_edges: &[Edge]) -> Result<()> {
        let hds = self.hds()?;
        let bds = hds.ds();
        for e in section_edges {
            let lesd = bds.shape_same_domain_of(e);
            if lesd.is_empty() || bds.shape_index(e, true) != bds.same_domain_ref_of(e) {
                continue;
            }
            let mut l_f = Vec::new();
            for esd in &lesd {
                l_f.append(&mut fdscnx_edge_connexity_same_shape(esd, &hds)?);
            }
            let lon = self.change_split(e, State::On).clone();
            let tol_e = bt::tolerance_edge(e);
            for f in &l_f {
                let f = topods::face(f)?;
                let r_f = bds.ancestor_rank(bds.shape_index(&f, true));
                let esd_f = lesd.iter().find(|esd| {
                    bds.ancestor_rank(bds.shape_index(esd, true)) == r_f
                        && Explorer::find(&f, ShapeEnum::Edge).any(|ee| ee.is_equal(esd))
                });
                let esd_f = esd_f.map(topods::edge).transpose()?.unwrap_or_default();
                for eon in &lon {
                    let eon = topods::edge(eon)?;
                    if fc2d_has_curve_on_surface(&eon, &f)? {
                        continue;
                    }
                    let (mut first, mut last, mut tolpc) = (0.0, 0.0, 0.0);
                    let pc = fc2d_curve_on_surface_beside(
                        &eon, &f, &esd_f, &mut first, &mut last, &mut tolpc, true,
                    )?;
                    if pc.is_none() {
                        return Err(Error::Program("TopOpeBRepBuild_Builder::SSE null PC on F"));
                    }
                    occt_topo::Builder.update_edge_pcurve_face(&eon, pc, &f, tol_e.max(tolpc))?;
                }
            }
        }
        Ok(())
    }

    /// The step 5 of `SplitSectionEdges`: makes the curves of the edges on the cylinders, cones and spheres they
    /// bound, which are remembered after `fc2d_prepare`.
    fn check_pcurves_on_quadrics(&self) -> Result<()> {
        let hds = self.hds()?;
        let bds = hds.ds();
        for ff in faces_of(&hds) {
            for i in face_edges(bds, &ff) {
                if !i.on_faces {
                    continue;
                }
                let fs = topods::face(&hds.shape(i.support, true))?;
                if !fun_periodic_s(&fs)? {
                    continue;
                }
                let eg = topods::edge(&hds.shape(i.geometry, true))?;
                if !bds.is_section_edge(&eg, true) || fc2d_has_curve_on_surface(&eg, &fs)? {
                    continue;
                }
                if !fc2d_has_c3d(&eg) {
                    return Err(Error::Program("TopOpeBRepBuild_Builder::SSE EG without C3D"));
                }
                let (mut pf, mut pl, mut tolpc) = (0.0, 0.0, 0.0);
                if fc2d_curve_on_surface(&eg, &fs, &mut pf, &mut pl, &mut tolpc, true)?.is_none() {
                    return Err(Error::Program("TopOpeBRepBuild_Builder::SSE EG without PC on FS"));
                }
            }
        }
        Ok(())
    }

    /// The step 6 of `SplitSectionEdges`: moves the curves of parts that run along the end of the period of a face to
    /// the end where the part lies.
    fn move_parts_into_period(&mut self) -> Result<()> {
        let hds = self.hds()?;
        let bds = hds.ds();
        for ff in faces_of(&hds) {
            let ff = topods::face(&ff)?;
            let (ffuper, ffvper) = fun_periodic(&ff)?;
            if !ffuper && !ffvper {
                continue;
            }
            for i in face_edges(bds, &ff) {
                if i.g_bound {
                    continue;
                }
                let eg = topods::edge(&hds.shape(i.geometry, true))?;
                if !bds.is_section_edge(&eg, true) {
                    continue;
                }
                let iso_of = |e: &Edge| -> Result<(bool, bool, bool, Pnt2d)> {
                    let (mut pf, mut pl, mut tolpc) = (0.0, 0.0, 0.0);
                    let pc = fc2d_curve_on_surface(e, &ff, &mut pf, &mut pl, &mut tolpc, true)?;
                    let (mut iso_u, mut iso_v) = (false, false);
                    let (mut d2d, mut o2d) = (Dir2d::DX, Pnt2d::default());
                    let iso = uviso(pc.as_ref(), &mut iso_u, &mut iso_v, &mut d2d, &mut o2d);
                    Ok((iso, iso_u, iso_v, o2d))
                };
                let (iso, iso_u, iso_v, _) = iso_of(&eg)?;
                if !iso {
                    continue;
                }
                let parts = self.splits(&eg, State::On).to_vec();
                for eon in &parts {
                    let eon = topods::edge(eon)?;
                    let (is_oon, isouon, isovon, o2don) = iso_of(&eon)?;
                    if !is_oon || (iso_u && !isouon) || (iso_v && !isovon) {
                        return Err(Error::Program("TopOpeBRepBuild_Builder::splitON"));
                    }
                    if !((ffuper && iso_u) || (ffvper && iso_v)) {
                        continue;
                    }
                    let mut uvok = Pnt2d::default();
                    if fun_onboundsper_of_edge(&eon, &ff, &mut uvok)? {
                        continue;
                    }
                    if fun_onboundsper(&o2don, &ff)? {
                        let tr = if iso_u {
                            Vec2d::new(uvok.x() - o2don.x(), 0.0)
                        } else {
                            Vec2d::new(0.0, uvok.y() - o2don.y())
                        };
                        if tr.magnitude() > 1.0e-8 * 1.0e2 {
                            trsl_uv_modif_e(&tr, &ff, &eon)?;
                        }
                    }
                }
                self.change_split(&eg, State::On);
            }
        }
        Ok(())
    }

    /// The parts of the edge `ef` with the state `issp`, between the points and vertices on it.
    fn parts_of_section_edge(&mut self, ef: &Edge, issp: State, g: &GTopo) -> Result<Vec<Shape>> {
        self.edge_reference = ef.clone();
        let mut pvs = PaveSet::new(ef)?;
        self.issp = issp;
        let filled = self.g_fill_edge_pvs(ef, &[], g, &mut pvs);
        self.issp = State::Unknown;
        filled?;
        let mut vcl = PaveClassifier::new(ef)?;
        if pvs.has_equal_parameters()? {
            vcl.set_first_parameter(pvs.equal_parameters());
        }
        let mut edbu = EdgeBuilder::from_pave_set(&mut pvs, &mut vcl, false)?;
        let mut lem = Vec::new();
        self.gedbu_make_edges(ef, &mut edbu, &mut lem)?;
        Ok(lem)
    }

    /// Do all interferences of the edge have one of its vertices as geometry?
    fn all_on_bounds(bds: &DataStructure, eor: &Edge, rank_ef: i32) -> Result<bool> {
        let (vf, vl) = top_exp::vertices(eor, false);
        let mut all = false;
        for i in bds.shape_interferences_of(eor, true) {
            let i = i.get();
            if i.geometry_type() == Kind::Point {
                return Ok(false);
            }
            let v = bds.shape(i.geometry(), true);
            let v = if bds.ancestor_rank(i.geometry()) == rank_ef {
                v
            } else {
                let mut oov = Shape::default();
                fun_ds_getoov(&v, bds, &mut oov)?;
                oov
            };
            all = v.is_same(&vf) || v.is_same(&vl);
            if !all {
                break;
            }
        }
        Ok(all)
    }

    /// `SplitSectionEdge(EA)`: makes the parts ON, IN and OUT of an edge of the section. An edge without points, or
    /// with points at its ends only, is kept whole, with the reference vertices.
    pub fn split_section_edge(&mut self, ea: &Shape) -> Result<()> {
        if self.split_section_edges_done {
            return Ok(());
        }
        let hds = self.hds()?;
        let bds = hds.ds();
        let eor = topods::edge(ea)?;
        let ef = eor.oriented(Orientation::Forward);
        let rank_ef = bds.ancestor_rank_of(&ef);
        let hg = hds.has_geometry(&eor);
        let cond = hg || fds_has_same_domain3d(bds, &eor, None)?;

        if !cond || !hg || Self::all_on_bounds(bds, &eor, rank_ef)? {
            self.mark_split(&eor, State::On, true);
            let mut new_eor = Shape::default();
            fun_ds_copy_edge(&eor, &mut new_eor)?;
            let mut hasnew = false;
            for v in Explorer::find(&eor, ShapeEnum::Vertex) {
                let parv = bt::parameter(&topods::vertex(&v)?, &eor)?;
                let iv = bds.shape_index(&v, true);
                let mut vertex = v.clone();
                if iv != 0 && hds.has_same_domain(&v, true) {
                    let ivref = hds.same_domain_reference(&v);
                    if iv != ivref {
                        hasnew = true;
                        vertex = bds.shape(ivref, true).oriented(v.orientation());
                    }
                }
                occt_topo::Builder.add(&new_eor, &vertex)?;
                fun_ds_parameter(&new_eor, &vertex, parv)?;
            }
            self.change_split(&eor, State::On).push(if hasnew { new_eor } else { eor.into_shape() });
            return Ok(());
        }

        let lem = self.parts_of_section_edge(&ef, State::On, &g_com_unsh(ShapeEnum::Face, ShapeEnum::Face))?;
        let mut new_lem = Vec::new();
        for esp in lem {
            let mut lspe = Vec::new();
            let ok = split_e(&topods::edge(&esp)?, &mut lspe)?;
            if !ok || lspe.len() < 2 {
                new_lem.push(esp);
            } else {
                new_lem.append(&mut lspe);
            }
        }
        self.mark_split(&eor, State::On, true);
        self.change_split(&eor, State::On).append(&mut new_lem);

        let g_cut = g_cut_unsh(ShapeEnum::Face, ShapeEnum::Face);
        let mut lem = self.parts_of_section_edge(&ef, State::In, &g_cut.copy_permuted())?;
        self.mark_split(&eor, State::In, true);
        self.change_split(&eor, State::In).append(&mut lem);

        let mut lem = self.parts_of_section_edge(&ef, State::Out, &g_cut)?;
        self.mark_split(&eor, State::Out, true);
        self.change_split(&eor, State::Out).append(&mut lem);
        Ok(())
    }
}

/// The faces of the data structure.
fn faces_of(hds: &Rc<HDataStructure>) -> Vec<Shape> {
    let shapes = (1..=hds.ds().nb_shapes()).map(|i| hds.shape(i, true));
    shapes.filter(|s| !s.is_null() && s.shape_type() == ShapeEnum::Face).collect()
}
