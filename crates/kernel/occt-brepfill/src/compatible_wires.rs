// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `BRepFill_CompatibleWires.{hxx, cxx}`.
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

use std::f64::consts::{FRAC_PI_2, PI};

use occt_bnd::brep_bnd_lib::add as bnd_add_shape;
use occt_bnd::BndBox;
use occt_brepadaptor::brep::BRepAdaptorCurve;
use occt_brepadaptor::wire_explorer::WireExplorer;
use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder2::find_surface::FindSurface;
use occt_check::status::Status as CheckStatus;
use occt_check::wire::WireCheck;
use occt_brepextrema::{DistShapeShape, SupportType};
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::{CurveType, GeomAdaptorCurve, Shape as GeomShape, Surface};
use occt_gp::precision::{confusion, infinite, p_confusion, REAL_SMALL};
use occt_gp::{Ax1, Ax3, Dir, Lin, Pln, Pnt, Vec3};
use occt_gprop::brep_gprop::linear_properties;
use occt_gprop::gprops::GProps;
use occt_topo::brep::tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::top_tools::{IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape};
use occt_topo::topods::{Builder, Edge, Iterator as TIterator, Shape, Vertex, Wire};

use crate::brep_fill::{compute_acr, insert_acr};
use crate::enums::ThruSectionErrorStatus;
use crate::helpers::{bind, bound, brep_lprop_continuity, point, vertex_tolerance, wire_edges_and_vertices};
use crate::{Error, Result};

type ListMap = IndexedDataMapOfShape<Vec<Shape>>;

/// `AddNewEdge`: the pieces that an edge was cut into in the end.
fn add_new_edge(the_edge: &Shape, edge_new_edges: &ListMap, out: &mut Vec<Shape>) {
    if let Some(new_edges) = edge_new_edges.seek(the_edge) {
        for e in new_edges {
            add_new_edge(e, edge_new_edges, out);
        }
    } else {
        out.push(the_edge.clone());
    }
}

fn seq_of_vertices(w: &Wire) -> Result<Vec<Vertex>> {
    let mut s: Vec<Vertex> = Vec::new();
    let mut pe = Explorer::new(w.as_shape(), ShapeEnum::Vertex, ShapeEnum::Shape);
    while pe.more() {
        occt_parallel::tick();
        let v = occt_topo::topods::vertex(pe.current())?;
        if !s.iter().any(|existing| existing.is_same(&v)) {
            s.push(v);
        }
        pe.next();
    }
    Ok(s)
}

fn plane_of_wire(w: &Wire) -> Result<Option<Pln>> {
    let mut w_closed = w.closed();
    if !w_closed {
        let (v1, v2) = top_exp::wire_vertices(w);
        if v1.is_same(&v2) {
            w_closed = true;
        }
    }

    let mut bary = Pnt::new(0.0, 0.0, 0.0);
    let mut is_bary_defined = false;

    if w_closed {
        let mut it = TIterator::new(w.as_shape(), true, true);
        let mut nb_edges = 0usize;
        let mut first_edge = Edge::default();
        while it.more() {
            occt_parallel::tick();
            if nb_edges == 0 {
                first_edge = occt_topo::topods::edge(it.value())?;
            }
            nb_edges += 1;
            it.next();
        }
        if nb_edges == 1 {
            let (co, _f, _l) = tool::curve_transformed(&first_edge)?;
            if let Some(c) = co {
                let adc = GeomAdaptorCurve::new(&c)?;
                match adc.get_type() {
                    CurveType::Circle => {
                        bary = *adc.circle()?.location();
                        is_bary_defined = true;
                    }
                    CurveType::Ellipse => {
                        bary = *adc.ellipse()?.location();
                        is_bary_defined = true;
                    }
                    _ => {}
                }
            }
        }
    }

    // (OCCT leaves these empty when the centre is known already; such a wire is flat.)
    let mut gp = GProps::default();
    if !is_bary_defined {
        gp = linear_properties(w.as_shape(), false)?;
        bary = gp.centre_of_mass();
    }

    let fs = FindSurface::new(w.as_shape(), -1.0, true, false)?;
    if fs.found() {
        let mut s = fs.surface().cloned().unwrap();
        let l = fs.location();
        if !l.is_identity() {
            s = std::sync::Arc::new(s.transformed(l.transformation())?);
        }
        if let Surface::Plane(p) = &*s {
            let mut pln = p.pln();
            pln.set_location(bary);
            return Ok(Some(pln));
        }
    }

    // Wire not strictly planar: use principal properties of inertia
    let pp = gp.principal_properties()?;
    let (r1, r2, r3) = pp.radius_of_gyration();
    let tol = confusion();
    let rmax = r1.max(r2).max(r3);
    if ((rmax - r1).abs() < tol && (rmax - r2).abs() < tol)
        || ((rmax - r1).abs() < tol && (rmax - r3).abs() < tol)
        || ((rmax - r2).abs() < tol && (rmax - r3).abs() < tol)
    {
        return Ok(None);
    }
    let n_vec = if r1 >= r2 && r1 >= r3 {
        pp.first_axis_of_inertia()
    } else if r2 >= r1 && r2 >= r3 {
        pp.second_axis_of_inertia()
    } else {
        pp.third_axis_of_inertia()
    };
    let x_vec = if r3 <= r2 && r3 <= r1 {
        pp.third_axis_of_inertia()
    } else if r2 <= r1 && r2 <= r3 {
        pp.second_axis_of_inertia()
    } else {
        pp.first_axis_of_inertia()
    };
    let n_dir = Dir::from_xyz(n_vec.xyz())?;
    let x_dir = Dir::from_xyz(x_vec.xyz())?;
    let repere = Ax3::new(bary, n_dir, x_dir)?;
    Ok(Some(Pln::new(repere)))
}

fn wire_continuity(w: &Wire) -> Result<GeomShape> {
    let mut cont_w = GeomShape::CN;
    let mut is_degen = false;
    let mut edges: Vec<Edge> = Vec::new();
    let mut exp = WireExplorer::new(w)?;
    while exp.more() {
        occt_parallel::tick();
        let e = exp.current().clone();
        if tool::degenerated(&e) {
            is_degen = true;
        }
        edges.push(e);
        exp.next()?;
    }
    if !is_degen && !edges.is_empty() {
        let nb = edges.len();
        for j in 0..nb {
            let (e1, e2) = if j + 1 == nb {
                (&edges[nb - 1], &edges[0])
            } else {
                (&edges[j], &edges[j + 1])
            };
            let (_, v1) = top_exp::vertices(e1, true);
            let (v2, _) = top_exp::vertices(e2, true);
            let u1 = tool::parameter(&v1, e1)?;
            let u2 = tool::parameter(&v2, e2)?;
            let c1 = BRepAdaptorCurve::new(e1)?;
            let c2 = BRepAdaptorCurve::new(e2)?;
            let eps = vertex_tolerance(&v2)? + vertex_tolerance(&v1)?;
            let test_conti = if j + 1 == nb {
                c1.d0(u1)?.is_equal(&c2.d0(u2)?, eps)
            } else {
                true
            };
            if test_conti {
                let cont = brep_lprop_continuity(e1, e2, u1, u2, eps, occt_gp::precision::angular())?;
                if (cont as i32) <= (cont_w as i32) {
                    cont_w = cont;
                }
            }
        }
    }
    Ok(cont_w)
}

/// `TrimEdge`: cuts an edge at the values; what is there so far when a piece would be too short.
fn trim_edge(
    current_edge: &Edge,
    cut_values: &[f64],
    t0: f64,
    t1: f64,
    seq_order: bool,
) -> Result<Vec<Edge>> {
    let mut s = Vec::new();
    let ndec = cut_values.len();
    let (c_opt, first, last) = tool::curve_transformed(current_edge)?;
    let c = c_opt.ok_or(Error::NullObject("CompatibleWires TrimEdge: null curve"))?;
    let (vf, vl) = top_exp::vertices(current_edge, false);
    let current_orient = current_edge.orientation();
    let vbid = Vertex::default();

    if seq_order {
        let mut m0 = first;
        let mut v0 = vf;
        for (j, &cv) in cut_values.iter().enumerate() {
            let m1 = (cv - t0) * (last - first) / (t1 - t0) + first;
            if (m0 - m1).abs() < confusion() {
                return Ok(s);
            }
            let cut_e = MakeEdge::curve_vertices_params(&c, &v0, &vbid, m0, m1)?
                .edge()?
                .oriented(current_orient);
            s.push(cut_e.clone());
            m0 = m1;
            v0 = top_exp::last_vertex(&cut_e, false);
            if j + 1 == ndec {
                if (m0 - last).abs() < confusion() {
                    return Ok(s);
                }
                let last_e = MakeEdge::curve_vertices_params(&c, &v0, &vl, m0, last)?
                    .edge()?
                    .oriented(current_orient);
                s.push(last_e);
            }
        }
    } else {
        let mut m1 = last;
        let mut v1 = vl;
        for (idx, &cv) in cut_values.iter().rev().enumerate() {
            let m0 = (cv - t0) * (last - first) / (t1 - t0) + first;
            if (m0 - m1).abs() < confusion() {
                return Ok(s);
            }
            let cut_e = MakeEdge::curve_vertices_params(&c, &vbid, &v1, m0, m1)?
                .edge()?
                .oriented(current_orient);
            s.push(cut_e.clone());
            m1 = m0;
            v1 = top_exp::first_vertex(&cut_e, false);
            if idx + 1 == ndec {
                if (first - m1).abs() < confusion() {
                    return Ok(s);
                }
                let last_e = MakeEdge::curve_vertices_params(&c, &vf, &v1, first, m1)?
                    .edge()?
                    .oriented(current_orient);
                s.push(last_e);
            }
        }
    }
    Ok(s)
}

/// `SearchRoot`: the key whose list has the vertex. OCCT goes through the map in the order of addresses in memory, this
/// in the order in which the keys came.
fn search_root(v: &Shape, map: &ListMap) -> Option<Shape> {
    map.iter().find(|(_, list)| list.iter().any(|c| c.is_same(v))).map(|(root, _)| root.clone())
}

/// `SearchVertex`: whether a vertex of the wire is in the list.
fn has_vertex_of(list: &[Shape], w: &Wire) -> Result<bool> {
    Ok(seq_of_vertices(w)?.iter().any(|v| list.iter().any(|c| c.is_same(v))))
}

fn missing_key() -> Error {
    Error::NoSuchObject("NCollection_DataMap::Find")
}

/// `Transform`: takes a point from the plane of one wire to the plane of another.
fn transform_pnt_plane(
    with_rotation: bool,
    p: &Pnt,
    pos1: &Pnt,
    ax1: &Vec3,
    pos2: &Pnt,
    ax2: &Vec3,
) -> Result<Pnt> {
    let mut pnew = p.translated_2p(pos1, pos2);
    let mut axe1 = *ax1;
    let mut axe2 = *ax2;
    if !axe1.is_parallel(&axe2, 1.0e-4)? {
        let vtrans = Vec3::from_points(pos1, pos2);
        let mut sign = 1.0_f64;
        if vtrans.dot(&axe1) < -1.0e-7 {
            axe1.multiply(-1.0);
        }
        if vtrans.dot(&axe2) < 1.0e-7 {
            axe2.multiply(-1.0);
        }
        let norm2 = axe1.crossed(&axe2);
        let vsign = axe2
            .multiplied(vtrans.dot(&axe1))
            .added(&axe1.multiplied(-vtrans.dot(&axe2)));
        let alpha = vsign.dot(&axe1);
        let beta = vsign.dot(&axe2);
        let pasnul = alpha.abs() > 1.0e-4 && beta.abs() > 1.0e-4;
        if alpha * beta > 0.0 && pasnul {
            sign = -1.0;
        }
        let norm = Ax1::new(*pos2, Dir::from_xyz(norm2.xyz())?);
        let mut ang = axe1.angle_with_ref(&axe2, &norm2)?;
        if !with_rotation {
            if ang > FRAC_PI_2 {
                ang -= PI;
            }
            if ang < -FRAC_PI_2 {
                ang += PI;
            }
        }
        ang *= sign;
        pnew = pnew.rotated(&norm, ang);
    }
    Ok(pnew)
}

/// `EdgeIntersectOnWire`: where the half line from `p1` through `p2` meets the wire. The answer: whether the wire was
/// cut there, the vertex, and the wire.
fn edge_intersect_on_wire(
    p1: &Pnt,
    p2: &Pnt,
    percent: f64,
    map: &ListMap,
    w: &Wire,
    mut edge_new_edges: Option<&mut ListMap>,
) -> Result<(bool, Vertex, Wire)> {
    let dir = Dir::from_xyz(Vec3::from_points(p1, p2).xyz())?;
    let droite = Lin::new(Ax1::new(*p1, dir));
    let mut b = BndBox::new();
    bnd_add_shape(w.as_shape(), &mut b, true)?;
    let (x1, y1, z1, x2, y2, z2) = b
        .get()
        .map_err(|_| Error::Failure("BndBox::Get void box"))?;
    let diag = Pnt::new(x1, y1, z1).distance(&Pnt::new(x2, y2, z2));
    let lin_c: occt_geom::HCurve = std::sync::Arc::new(occt_geom::Curve::Line(occt_geom::Line::new(
        *droite.position(),
    )));
    let me = MakeEdge::curve_params(&lin_c, 0.0, diag)?;
    let dss = DistShapeShape::new(me.edge()?.as_shape(), w.as_shape(), ExtFlag::MinMax, ExtAlgo::Grad, 1)?;

    let mut new_vertex = false;
    let mut vsol = Vertex::default();
    let mut new_w = w.clone();

    if dss.is_done() && dss.nb_solution() >= 1 {
        let mut isol = 1;
        let mut d_min = p2.distance(&dss.point_on_shape2(1)?);
        for iss in 2..=dss.nb_solution() {
            let d = p2.distance(&dss.point_on_shape2(iss)?);
            if d_min > d {
                d_min = d;
                isol = iss;
            }
        }
        new_vertex = dss.support_type_shape2(isol)? != SupportType::IsVertex;
        if new_vertex {
            let e = occt_topo::topods::edge(&dss.support_on_shape2(isol)?)?;
            let (first, last) = tool::range(&e);
            let tol = p_confusion().max(percent * (last - first).abs());
            let param = dss.par_on_edge_s2(isol)?;
            if (first - param).abs() < tol {
                new_vertex = false;
                vsol = top_exp::first_vertex(&e, false);
            } else if (last - param).abs() < tol {
                new_vertex = false;
                vsol = top_exp::last_vertex(&e, false);
            }
            if !new_vertex && search_root(&vsol, map).is_some() {
                new_vertex = true;
            }
        } else {
            vsol = occt_topo::topods::vertex(&dss.support_on_shape2(isol)?)?;
        }

        if new_vertex {
            let e = occt_topo::topods::edge(&dss.support_on_shape2(isol)?)?;
            let param = dss.par_on_edge_s2(isol)?;
            let (first, last) = tool::range(&e);
            let mut mw = MakeWire::new();
            let mut exp = WireExplorer::new(w)?;
            while exp.more() {
                occt_parallel::tick();
                let cur_e = exp.current().clone();
                if e.is_same(&cur_e) {
                    let so = exp.current_vertex().is_same(&top_exp::first_vertex(&e, false));
                    let se = trim_edge(&e, &[param], first, last, so)?;
                    if se.is_empty() {
                        return Ok((false, vsol, new_w));
                    }
                    if let Some(m) = edge_new_edges.as_deref_mut() {
                        bind(m, e.as_shape(), se.iter().map(|ed| ed.as_shape().clone()).collect());
                    }
                    let (vv1, vv2) = top_exp::vertices(&se[0], false);
                    let ef = top_exp::first_vertex(&e, false);
                    let el = top_exp::last_vertex(&e, false);
                    if ef.is_same(&vv1) || el.is_same(&vv1) {
                        vsol = vv2.clone();
                    }
                    if ef.is_same(&vv2) || el.is_same(&vv2) {
                        vsol = vv1;
                    }
                    for seg in &se {
                        mw.add_edge(seg)?;
                    }
                } else {
                    mw.add_edge(&cur_e)?;
                }
                exp.next()?;
            }
            new_w = mw.wire()?.clone();
        }
    }
    Ok((new_vertex, vsol, new_w))
}

/// Points along each edge of a wire, moved by `to`, as seen from `centre`.
fn points_of_edges(w: &Wire, centre: &Pnt, to: impl Fn(Pnt) -> Result<Pnt>) -> Result<Vec<Vec<Vec3>>> {
    const PARTS: usize = 16;
    let mut edges = Vec::new();
    let mut exp = WireExplorer::new(w)?;
    while exp.more() {
        occt_parallel::tick();
        let c = BRepAdaptorCurve::new(exp.current())?;
        let (mut from, mut end) = (c.first_parameter(), c.last_parameter());
        if exp.current().orientation() == Orientation::Reversed {
            std::mem::swap(&mut from, &mut end);
        }
        let at = |k| Ok(Vec3::from_points(centre, &to(c.d0(from + (end - from) * k as f64 / PARTS as f64)?)?));
        edges.push((0..=PARTS).map(at).collect::<Result<Vec<_>>>()?);
        exp.next()?;
    }
    Ok(edges)
}

/// Which way round a closed wire runs: an axis, as long as twice the area inside.
fn way_round(edges: &[Vec<Vec3>]) -> Vec3 {
    let sides = edges.iter().flat_map(|points| points.windows(2));
    sides.fold(Vec3::default(), |sum, side| sum.added(&side[0].crossed(&side[1])))
}

/// The angle about `axis` that each edge goes round the centre.
fn angles_round(edges: &[Vec<Vec3>], axis: &Vec3) -> Vec<f64> {
    let one = |p: &Vec3, q: &Vec3| p.crossed(q).dot(axis).atan2(p.dot(q) * axis.magnitude());
    edges.iter().map(|points| points.windows(2).map(|side| one(&side[0], &side[1])).sum()).collect()
}

/// `BuildConnectedEdges`: the edges of a closed wire that follow an edge.
fn build_connected_edges(a_wire: &Wire, start_edge: &Edge, start_vertex: &Vertex) -> Result<Vec<Edge>> {
    let mut map_ve = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(a_wire.as_shape(), ShapeEnum::Vertex, ShapeEnum::Edge, &mut map_ve);
    let mut cur_edge = start_edge.clone();
    let mut cur_vertex = start_vertex.clone();
    let (v1, v2) = top_exp::vertices(start_edge, false);
    let origin = if v1.is_same(start_vertex) { v2 } else { v1 };
    let mut out = Vec::new();
    // (At most once along the wire; OCCT would run for ever on a wire that does not lead back.)
    for _ in 0..=map_ve.extent() {
        let list = map_ve.seek(cur_vertex.as_shape()).ok_or_else(missing_key)?;
        if let Some(next) = list.iter().find(|e| !e.is_same(&cur_edge)) {
            let edge = occt_topo::topods::edge(next)?;
            let (v1, v2) = top_exp::vertices(&edge, false);
            cur_vertex = if v1.is_same(&cur_vertex) { v2 } else { v1 };
            out.push(edge.clone());
            cur_edge = edge;
        }
        if cur_vertex.is_same(&origin) {
            return Ok(out);
        }
    }
    Err(Error::Failure("BuildConnectedEdges: the wire does not lead back"))
}

/// Port of `BRepFill_CompatibleWires`.
pub struct CompatibleWires {
    my_work: Vec<Wire>,
    my_map: ListMap,
    my_d1: bool,
    my_d2: bool,
    my_percent: f64,
    my_status: ThruSectionErrorStatus,
}

impl Default for CompatibleWires {
    fn default() -> Self {
        Self::new()
    }
}

impl CompatibleWires {
    pub fn new() -> Self {
        Self {
            my_work: Vec::new(),
            my_map: ListMap::new(),
            my_d1: false,
            my_d2: false,
            my_percent: 0.1,
            my_status: ThruSectionErrorStatus::NotDone,
        }
    }

    pub fn from_sections(sections: &[Wire]) -> Self {
        let mut slf = Self::new();
        slf.init(sections);
        slf
    }

    pub fn init(&mut self, sections: &[Wire]) {
        self.my_work = sections.to_vec();
        self.my_percent = 0.1;
        self.my_status = ThruSectionErrorStatus::NotDone;
        self.my_map.clear();
    }

    pub fn set_percent(&mut self, percent: f64) {
        if percent > 0.0 && percent < 1.0 {
            self.my_percent = percent;
        }
    }

    pub fn is_done(&self) -> bool {
        self.my_status == ThruSectionErrorStatus::Done
    }

    pub fn get_status(&self) -> ThruSectionErrorStatus {
        self.my_status
    }

    pub fn shapes(&self) -> &[Wire] {
        &self.my_work
    }

    pub fn is_degenerated_first_section(&self) -> bool {
        self.my_d1
    }

    pub fn is_degenerated_last_section(&self) -> bool {
        self.my_d2
    }

    pub fn generated_shapes(&self, sub_section: &Edge) -> &[Shape] {
        self.my_map.seek(sub_section.as_shape()).map_or(&[], Vec::as_slice)
    }

    /// Port of `BRepFill_CompatibleWires::Perform(WithRotation)`.
    pub fn perform(&mut self, with_rotation: bool) -> Result<()> {
        self.my_status = ThruSectionErrorStatus::Done;
        let nb_sects = self.my_work.len();
        if nb_sects == 0 {
            self.my_status = ThruSectionErrorStatus::Failed;
            return Ok(());
        }

        let mut nb_max = 0usize;
        let mut nb_min = 0usize;
        let mut cont_s = GeomShape::CN;

        for i in 0..nb_sects {
            let w = self.my_work[i].oriented(Orientation::Forward);
            let cont = wire_continuity(&w)?;
            if (cont as i32) < (cont_s as i32) {
                cont_s = cont;
            }
            let mut nb_e = 0usize;
            let mut exp = WireExplorer::new(&w)?;
            while exp.more() {
                occt_parallel::tick();
                nb_e += 1;
                exp.next()?;
            }
            if i == 0 {
                nb_min = nb_e;
            }
            nb_max = nb_max.max(nb_e);
            nb_min = nb_min.min(nb_e);
            self.my_work[i] = w;
        }
        let report = nb_max != nb_min || (cont_s as i32) >= (GeomShape::C1 as i32);

        self.my_map.clear();
        for w in &self.my_work {
            let mut exp = WireExplorer::new(w)?;
            while exp.more() {
                occt_parallel::tick();
                let e = exp.current().as_shape().clone();
                bind(&mut self.my_map, &e, vec![e.clone()]);
                exp.next()?;
            }
        }

        let mut ideb = 0usize;
        let mut ifin = nb_sects - 1;
        self.my_d1 = true;
        {
            let mut exp = WireExplorer::new(&self.my_work[ideb])?;
            while exp.more() {
                occt_parallel::tick();
                self.my_d1 = self.my_d1 && tool::degenerated(exp.current());
                exp.next()?;
            }
        }
        if self.my_d1 {
            ideb += 1;
        }
        self.my_d2 = true;
        {
            let mut exp = WireExplorer::new(&self.my_work[ifin])?;
            while exp.more() {
                occt_parallel::tick();
                self.my_d2 = self.my_d2 && tool::degenerated(exp.current());
                exp.next()?;
            }
        }
        if self.my_d2 {
            ifin = ifin.saturating_sub(1);
        }

        let mut all_closed = true;
        let mut all_open = true;
        for i in ideb..=ifin {
            let mut wc = self.my_work[i].closed();
            if !wc {
                let (v1, v2) = top_exp::wire_vertices(&self.my_work[i]);
                if v1.is_same(&v2) {
                    wc = true;
                }
            }
            all_closed = all_closed && wc;
            all_open = all_open && !wc;
        }

        if all_closed {
            if report {
                self.same_number_by_polar_method(with_rotation)?;
            } else {
                self.compute_origin(false)?;
            }
        } else if all_open {
            self.search_origin()?;
            if self.my_status != ThruSectionErrorStatus::Done {
                return Ok(());
            }
            if report {
                self.same_number_by_acr(report)?;
            }
        } else {
            self.my_status = ThruSectionErrorStatus::NotSameTopology;
        }
        Ok(())
    }

    fn same_number_by_polar_method(&mut self, with_rotation: bool) -> Result<()> {
        let nb_sects = self.my_work.len();
        let given = self.my_work.clone();
        let mut edge_new_edges = ListMap::new();

        let mut all_closed = true;
        for w in &self.my_work {
            let mut checker = WireCheck::new(w);
            let st = checker.closed(false)?;
            all_closed = all_closed && st == CheckStatus::NoError;
        }
        if !all_closed {
            self.my_status = ThruSectionErrorStatus::NotSameTopology;
            return Ok(());
        }

        let mut ideb = 0usize;
        let mut ifin = nb_sects - 1;
        if self.my_d1 {
            ideb += 1;
        }
        if self.my_d2 {
            ifin -= 1;
        }
        let v_closed = !self.my_d1 && !self.my_d2 && self.my_work[ideb].is_same(&self.my_work[ifin]);

        // Remove degenerated edges from non-punctual wires
        for i in ideb..=ifin {
            let mut has_deg = false;
            let mut it = TIterator::new(self.my_work[i].as_shape(), true, true);
            while it.more() {
                occt_parallel::tick();
                let e = occt_topo::topods::edge(it.value())?;
                if tool::degenerated(&e) {
                    has_deg = true;
                    break;
                }
                it.next();
            }
            if has_deg {
                let b = Builder;
                let nw = b.make_wire();
                let mut it2 = TIterator::new(self.my_work[i].as_shape(), true, true);
                while it2.more() {
                    occt_parallel::tick();
                    let e = occt_topo::topods::edge(it2.value())?;
                    if !tool::degenerated(&e) {
                        b.add(nw.as_shape(), e.as_shape())?;
                    }
                    it2.next();
                }
                self.my_work[i] = nw;
            }
        }

        let mut nb_max_v = 0usize;
        for w in &self.my_work {
            let mut exp = WireExplorer::new(w)?;
            while exp.more() {
                occt_parallel::tick();
                nb_max_v += 1;
                exp.next()?;
            }
        }

        let mut pos = vec![Pnt::default(); nb_sects];
        let mut axe = vec![Vec3::default(); nb_sects];
        for i in ideb..=ifin {
            if let Some(pln) = plane_of_wire(&self.my_work[i])? {
                pos[i] = *pln.location();
                axe[i] = Vec3::from_dir(pln.axis().direction());
            }
        }
        if self.my_d1 {
            let sv = seq_of_vertices(&self.my_work[0])?;
            pos[0] = point(&sv[0])?;
            axe[0] = axe[ideb];
        }
        if self.my_d2 {
            let sv = seq_of_vertices(&self.my_work[nb_sects - 1])?;
            pos[nb_sects - 1] = point(&sv[0])?;
            axe[nb_sects - 1] = axe[ifin];
        }

        // Which vertex of the wire before belongs to a vertex.
        let mut r_map = ListMap::new();
        for i in ((ideb + 1)..=ifin).rev() {
            let seq_v = seq_of_vertices(&self.my_work[i])?;
            if seq_v.len() > nb_max_v {
                self.my_status = ThruSectionErrorStatus::Failed;
                return Ok(());
            }
            for vi in seq_v {
                bound(&mut r_map, vi.as_shape());
                let pi = point(&vi)?;
                let pnew = transform_pnt_plane(
                    with_rotation,
                    &pi,
                    &pos[i],
                    &axe[i],
                    &pos[i - 1],
                    &axe[i - 1],
                )?;
                if pnew.distance(&pos[i - 1]) > confusion() {
                    let (new_v, vsol, newwire) = edge_intersect_on_wire(
                        &pos[i - 1],
                        &pnew,
                        self.my_percent,
                        &r_map,
                        &self.my_work[i - 1],
                        Some(&mut edge_new_edges),
                    )?;
                    if new_v {
                        self.my_work[i - 1] = newwire;
                    }
                    r_map.change_seek(vi.as_shape()).ok_or_else(missing_key)?.push(vsol.into_shape());
                }
            }
        }

        let seq_first = seq_of_vertices(&self.my_work[ideb])?;
        let size_map = seq_first.len();
        // For every vertex of the first wire its counterparts on the others.
        let mut map_vlv = ListMap::new();
        for vi in &seq_first {
            let mut chain = vec![vi.as_shape().clone()];
            while let Some(v) = search_root(&chain[chain.len() - 1], &r_map) {
                occt_parallel::tick();
                chain.push(v);
                // (Sections may loop.)
                if chain[chain.len() - 1].is_same(vi) || chain.len() >= nb_sects {
                    break;
                }
            }
            bind(&mut map_vlv, vi.as_shape(), chain);
        }

        for i in ideb..ifin {
            let seq_v = seq_of_vertices(&self.my_work[i])?;
            if seq_v.len() > nb_max_v || seq_v.len() > size_map {
                self.my_status = ThruSectionErrorStatus::Failed;
                return Ok(());
            }
            for vi in seq_v {
                let root = search_root(&vi, &map_vlv);
                let mut intersect = true;
                if let Some(list) = root.as_ref().and_then(|r| map_vlv.seek(r)) {
                    intersect = !has_vertex_of(list, &self.my_work[i + 1])?;
                }
                if intersect {
                    let pi = point(&vi)?;
                    let pnew = transform_pnt_plane(
                        with_rotation,
                        &pi,
                        &pos[i],
                        &axe[i],
                        &pos[i + 1],
                        &axe[i + 1],
                    )?;
                    if pnew.distance(&pos[i + 1]) > confusion() {
                        let ene = if v_closed && i + 1 == ifin {
                            None
                        } else {
                            Some(&mut edge_new_edges)
                        };
                        let (new_v, vsol, newwire) = edge_intersect_on_wire(
                            &pos[i + 1],
                            &pnew,
                            self.my_percent,
                            &map_vlv,
                            &self.my_work[i + 1],
                            ene,
                        )?;
                        let list = root.as_ref().and_then(|r| map_vlv.change_seek(r)).ok_or_else(missing_key)?;
                        list.push(vsol.into_shape());
                        if new_v {
                            self.my_work[i + 1] = newwire;
                        }
                    }
                }
            }
        }

        let ibout = if v_closed { ifin.saturating_sub(1) } else { ifin };
        let ref_wire = self.my_work[ideb].clone();
        for i in (ideb + 1)..=ibout {
            let mut mw = MakeWire::new();
            let mut exp = WireExplorer::new(&ref_wire)?;
            let mut e_cur = exp.current().clone();
            let (vf, vl) = top_exp::vertices(&e_cur, true);
            let u1 = tool::parameter(&vf, &e_cur)?;
            let u2 = tool::parameter(&vl, &e_cur)?;
            let c_cur = BRepAdaptorCurve::new(&e_cur)?;
            let mut pps = c_cur.d0(0.1 * (u1 + 9.0 * u2))?;

            let l_f = map_vlv.seek(vf.as_shape()).ok_or_else(missing_key)?;
            let l_l = map_vlv.seek(vl.as_shape()).ok_or_else(missing_key)?;
            let step = i - ideb;
            if step >= l_f.len() || step >= l_l.len() {
                self.my_status = ThruSectionErrorStatus::Failed;
                return Ok(());
            }
            let v1 = &occt_topo::topods::vertex(&l_f[step])?;
            let v2 = &occt_topo::topods::vertex(&l_l[step])?;
            let mut e_sol = Edge::default();
            // An edge between two vertices runs from the counterpart of the one to that of the other. (OCCT asks here too which
            // of its ends is nearer in angle, and where the vertices lie a little aside a whole section ran backwards.)
            let one_vertex = v1.is_same(v2);
            let mut scal_max = if one_vertex { 0.0 } else { f64::NEG_INFINITY };
            let mut it_w = TIterator::new(self.my_work[i].as_shape(), true, true);
            while it_w.more() {
                occt_parallel::tick();
                let e = occt_topo::topods::edge(it_w.value())?;
                let (vvf, vvl) = top_exp::vertices(&e, true);
                let along = v1.is_same(&vvf) && v2.is_same(&vvl);
                if along || (v2.is_same(&vvf) && v1.is_same(&vvl)) {
                    let u1p = tool::parameter(&vvf, &e)?;
                    let u2p = tool::parameter(&vvl, &e)?;
                    let ce = BRepAdaptorCurve::new(&e)?;
                    let mut pp1 = ce.d0(0.1 * (u1p + 9.0 * u2p))?;
                    let mut pp2 = ce.d0(0.1 * (9.0 * u1p + u2p))?;
                    for rang in ((ideb + 1)..=i).rev() {
                        pp1 = transform_pnt_plane(with_rotation, &pp1, &pos[rang], &axe[rang], &pos[rang - 1], &axe[rang - 1])?;
                        pp2 = transform_pnt_plane(with_rotation, &pp2, &pos[rang], &axe[rang], &pos[rang - 1], &axe[rang - 1])?;
                    }
                    let ns = Vec3::from_points(&pos[ideb], &pps).normalized()?;
                    let n1 = Vec3::from_points(&pos[ideb], &pp1).normalized()?;
                    let n2 = Vec3::from_points(&pos[ideb], &pp2).normalized()?;
                    let scal1 = n1.dot(&ns);
                    if (one_vertex || along) && scal1 > scal_max {
                        scal_max = scal1;
                        e_sol = e.clone();
                    }
                    let scal2 = n2.dot(&ns);
                    if (one_vertex || !along) && scal2 > scal_max {
                        scal_max = scal2;
                        e_sol = e.reversed();
                    }
                }
                it_w.next();
            }
            if e_sol.is_null() {
                self.my_status = ThruSectionErrorStatus::ProfilesInconsistent;
                return Ok(());
            }
            mw.add_edge(&e_sol)?;

            let connected = build_connected_edges(&self.my_work[i], &e_sol, v2)?;
            let mut reached = v2.clone();
            for e in connected {
                if !exp.more() {
                    break;
                }
                e_cur = exp.current().clone();
                let (vf_c, vl_c) = top_exp::vertices(&e_cur, true);
                let u1c = tool::parameter(&vf_c, &e_cur)?;
                let u2c = tool::parameter(&vl_c, &e_cur)?;
                let cc = BRepAdaptorCurve::new(&e_cur)?;
                pps = cc.d0(0.1 * (u1c + 9.0 * u2c))?;

                let (vvf, vvl) = top_exp::vertices(&e, true);
                let u1e = tool::parameter(&vvf, &e)?;
                let u2e = tool::parameter(&vvl, &e)?;
                let ce = BRepAdaptorCurve::new(&e)?;
                let mut pp1 = ce.d0(0.1 * (u1e + 9.0 * u2e))?;
                let mut pp2 = ce.d0(0.1 * (9.0 * u1e + u2e))?;
                for rang in ((ideb + 1)..=i).rev() {
                    pp1 = transform_pnt_plane(with_rotation, &pp1, &pos[rang], &axe[rang], &pos[rang - 1], &axe[rang - 1])?;
                    pp2 = transform_pnt_plane(with_rotation, &pp2, &pos[rang], &axe[rang], &pos[rang - 1], &axe[rang - 1])?;
                }
                let ns = Vec3::from_points(&pos[ideb], &pps).normalized()?;
                let n1 = Vec3::from_points(&pos[ideb], &pp1).normalized()?;
                let n2 = Vec3::from_points(&pos[ideb], &pp2).normalized()?;
                let backwards = if vvf.is_same(&vvl) { n2.dot(&ns) > n1.dot(&ns) } else { !vvf.is_same(&reached) };
                reached = if vvf.is_same(&reached) { vvl } else { vvf };
                if backwards {
                    mw.add_edge(&e.reversed())?;
                } else {
                    mw.add_edge(&e)?;
                }
                exp.next()?;
            }
            self.my_work[i] = mw.wire()?.clone();
        }

        // All sections run the same way round, and what lies on one side of the centre in the one does so in the others. (OCCT
        // does not look. A corner may go to one that is there and lies a little aside, and so two may change places; and of a
        // turned ellipse without another corner it may take the wrong way round. The body was valid, and inside out from there on.)
        let first = points_of_edges(&self.my_work[ideb], &pos[ideb], Ok)?;
        let axis = way_round(&first);
        let angles = angles_round(&first, &axis);
        for i in (ideb + 1)..=ibout {
            let edges = points_of_edges(&self.my_work[i], &pos[ideb], |mut p| {
                for rang in ((ideb + 1)..=i).rev() {
                    p = transform_pnt_plane(with_rotation, &p, &pos[rang], &axe[rang], &pos[rang - 1], &axe[rang - 1])?;
                }
                Ok(p)
            })?;
            let backwards = way_round(&edges).dot(&axis) < 0.0;
            if backwards && edges.len() == 1 {
                let edge = WireExplorer::new(&self.my_work[i])?.current().reversed();
                self.my_work[i] = MakeWire::from_edges(&[edge])?.wire()?.clone();
                continue;
            }
            let round = angles_round(&edges, &axis);
            let whole = |angles: &[f64]| angles.iter().sum::<f64>();
            let exchanged = (whole(&round) - whole(&angles)).abs() < PI && round.iter().zip(&angles).any(|(a, b)| (a - b).abs() > PI);
            if !backwards && !exchanged {
                continue;
            }
            // Once more, with fewer corners taken for one.
            if self.my_percent > 1e-6 {
                self.my_work = given;
                let percent = self.my_percent;
                self.my_percent = 0.1 * percent;
                let done = self.same_number_by_polar_method(with_rotation);
                self.my_percent = percent;
                return done;
            }
            if backwards {
                self.my_status = ThruSectionErrorStatus::ProfilesInconsistent;
                return Ok(());
            }
        }

        if v_closed {
            self.my_work[nb_sects - 1] = self.my_work[0].clone();
        }

        // Verify equal edge counts
        let mut nb_max = 0usize;
        let mut nb_min = usize::MAX;
        for i in ideb..=ifin {
            let mut count = 0usize;
            let mut exp = WireExplorer::new(&self.my_work[i])?;
            while exp.more() {
                occt_parallel::tick();
                count += 1;
                exp.next()?;
            }
            nb_max = nb_max.max(count);
            nb_min = nb_min.min(count);
        }
        if nb_min != nb_max {
            self.my_status = ThruSectionErrorStatus::Failed;
            return Ok(());
        }

        for i in 1..=self.my_map.extent() {
            let mut pieces = Vec::new();
            add_new_edge(self.my_map.find_key(i), &edge_new_edges, &mut pieces);
            *self.my_map.change_from_index(i) = pieces;
        }
        Ok(())
    }

    fn same_number_by_acr(&mut self, report: bool) -> Result<()> {
        let nb_sects = self.my_work.len();
        let mut ideb = 0usize;
        let mut ifin = nb_sects - 1;
        if self.my_d1 {
            ideb += 1;
        }
        if self.my_d2 {
            ifin -= 1;
        }
        let v_closed = !self.my_d1 && !self.my_d2 && self.my_work[ideb].is_same(&self.my_work[ifin]);

        let mut nb_edges = vec![0usize; nb_sects];
        let mut nb_max = 0usize;
        let mut nb_min = usize::MAX;
        for i in 0..nb_sects {
            let mut exp = WireExplorer::new(&self.my_work[i])?;
            while exp.more() {
                occt_parallel::tick();
                nb_edges[i] += 1;
                exp.next()?;
            }
            nb_max = nb_max.max(nb_edges[i]);
            nb_min = nb_min.min(nb_edges[i]);
        }

        if nb_max > 1 && (report || nb_min < nb_max) {
            let nbdec_cap = (nb_max - 1) * nb_sects + 1;
            let mut dec = vec![0.0_f64; nbdec_cap];
            if nbdec_cap > 1 {
                dec[1] = 1.0;
            }
            let mut wire_len = vec![0.0_f64; nb_sects];
            for i in 0..nb_sects {
                let acr = compute_acr(&self.my_work[i])?;
                wire_len[i] = acr[0];
                for &val in acr.iter().take(acr.len().saturating_sub(1)).skip(1) {
                    let mut k = 0usize;
                    while k < nbdec_cap && dec[k] < val {
                        occt_parallel::tick();
                        k += 1;
                    }
                    if k > 0 && k < nbdec_cap && dec[k - 1] < val && val < dec[k] {
                        for l in (k..(nbdec_cap - 1)).rev() {
                            dec[l + 1] = dec[l];
                        }
                        dec[k] = val;
                    }
                }
            }
            let mut nbdec = 0usize;
            while nbdec < nbdec_cap && dec[nbdec] < 1.0 {
                occt_parallel::tick();
                nbdec += 1;
            }
            let dec2: Vec<f64> = dec[..nbdec].to_vec();
            let mut cuts_to_remove = vec![false; nbdec];
            for k in 0..nbdec {
                let k1 = dec2[k];
                let k2 = if k + 1 == nbdec { 1.0 } else { dec2[k + 1] };
                let mut all_null = true;
                for &wl in &wire_len {
                    if (k2 - k1) * wl > confusion() {
                        all_null = false;
                        break;
                    }
                }
                cuts_to_remove[k] = all_null;
            }
            let dec3: Vec<f64> = dec2
                .into_iter()
                .enumerate()
                .filter(|(k, _)| !cuts_to_remove[*k])
                .map(|(_, v)| v)
                .collect();

            for i in 0..nb_sects {
                let oldwire = self.my_work[i].clone();
                let mut tol = confusion();
                if wire_len[i] > REAL_SMALL {
                    tol /= wire_len[i];
                }
                let newwire = insert_acr(&oldwire, &dec3, tol)?;
                self.note_pieces(&oldwire, &newwire)?;
                self.my_work[i] = newwire;
            }
        }

        if v_closed {
            self.my_work[nb_sects - 1] = self.my_work[0].clone();
        }

        let mut max_e = 0usize;
        let mut min_e = usize::MAX;
        for i in ideb..=ifin {
            let mut c = 0usize;
            let mut exp = WireExplorer::new(&self.my_work[i])?;
            while exp.more() {
                occt_parallel::tick();
                c += 1;
                exp.next()?;
            }
            max_e = max_e.max(c);
            min_e = min_e.min(c);
        }
        if max_e != min_e {
            self.my_status = ThruSectionErrorStatus::Failed;
        }
        Ok(())
    }

    /// Which edges of the wire with more cuts an edge of the old one became.
    fn note_pieces(&mut self, oldwire: &Wire, newwire: &Wire) -> Result<()> {
        let (old, new) = (wire_edges_and_vertices(oldwire)?, wire_edges_and_vertices(newwire)?);
        // The end that is not the current vertex.
        let far_end = |(e, v): &(Edge, Vertex)| -> Result<Pnt> {
            let (f, l) = top_exp::vertices(e, true);
            let mut p = Pnt::default();
            if v.is_same(&f) {
                p = point(&l)?;
            }
            if v.is_same(&l) {
                p = point(&f)?;
            }
            Ok(p)
        };
        let past_end = || Error::NoSuchObject("BRepTools_WireExplorer::Current");
        let mut k = 0;
        for step in &old {
            if step.0.is_same(&new.get(k).ok_or_else(past_end)?.0) {
                k += 1;
                continue;
            }
            let p1 = far_end(step)?;
            let mut pieces = Vec::new();
            // (OCCT notes nothing when the first piece ends where the edge does.)
            if p1.distance(&far_end(&new[k])?) > 1.0e-3 {
                loop {
                    occt_parallel::tick();
                    pieces.push(new[k].0.as_shape().clone());
                    k += 1;
                    if p1.distance(&far_end(new.get(k).ok_or_else(past_end)?)?) <= 1.0e-3 {
                        pieces.push(new[k].0.as_shape().clone());
                        k += 1;
                        break;
                    }
                }
            }
            for i in 1..=self.my_map.extent() {
                let list = self.my_map.change_from_index(i);
                if let Some(at) = list.iter().position(|e| e.is_same(&step.0)) {
                    list.splice(at..=at, pieces);
                    break;
                }
            }
        }
        Ok(())
    }

    fn compute_origin(&mut self, _polar: bool) -> Result<()> {
        let nb_sects = self.my_work.len();
        let mut ideb = 0usize;
        let mut ifin = nb_sects - 1;
        if self.my_d1 {
            ideb += 1;
        }
        if self.my_d2 {
            ifin -= 1;
        }
        let v_closed = !self.my_d1 && !self.my_d2 && self.my_work[ideb].is_same(&self.my_work[ifin]);

        let mut all_closed = true;
        for i in ideb..=ifin {
            let mut wc = self.my_work[i].closed();
            if !wc {
                let (v1, v2) = top_exp::wire_vertices(&self.my_work[i]);
                if v1.is_same(&v2) {
                    wc = true;
                }
            }
            all_closed = all_closed && wc;
        }
        if !all_closed {
            self.my_status = ThruSectionErrorStatus::NotSameTopology;
            return Ok(());
        }

        let mut prev_seq: Vec<Vertex> = Vec::new();
        let mut prev_eseq: Vec<Edge> = Vec::new();
        {
            let mut exp = WireExplorer::new(&self.my_work[ideb])?;
            while exp.more() {
                occt_parallel::tick();
                prev_seq.push(exp.current_vertex().clone());
                prev_eseq.push(exp.current().clone());
                exp.next()?;
            }
        }
        let the_length = prev_seq.len();
        let nb_samples: usize = if the_length <= 2 { 4 } else { 0 };
        let first_plane = plane_of_wire(&self.my_work[ideb])?.unwrap_or_default();
        let mut prev_bary = *first_plane.location();
        let normal_first = Vec3::from_dir(first_plane.axis().direction());

        for i in (ideb + 1)..=ifin {
            let a_wire = self.my_work[i].clone();
            let cur_plane = plane_of_wire(&a_wire)?.unwrap_or_default();
            let mut cur_bary = *cur_plane.location();
            let a_vec = Vec3::from_points(&prev_bary, &cur_bary);
            let offset_proj = normal_first.multiplied(a_vec.dot(&normal_first));
            cur_bary.translate(&offset_proj.multiplied(-1.0));
            let offset = Vec3::from_points(&cur_bary, &prev_bary);

            let mut seq_v: Vec<Vertex> = Vec::new();
            let mut seq_e: Vec<Edge> = Vec::new();
            {
                let mut exp = WireExplorer::new(&a_wire)?;
                while exp.more() {
                    occt_parallel::tick();
                    seq_v.push(exp.current_vertex().clone());
                    seq_e.push(exp.current().clone());
                    exp.next()?;
                }
            }

            let mut min_sum_dist = infinite();
            let mut jmin = 0usize;
            let mut forward = false;

            if i == nb_sects - 1 && self.my_d2 {
                jmin = 0;
                forward = true;
            } else {
                for j in 0..the_length {
                    // Forward
                    let mut sum_dist = 0.0_f64;
                    for n in 0..the_length {
                        let k = (j + n) % the_length;
                        let p_prev = point(&prev_seq[n])?;
                        let p = Pnt(point(&seq_v[k])?.xyz() + offset.xyz());
                        sum_dist += p_prev.distance(&p);
                        if nb_samples > 0 {
                            let pe = &prev_eseq[n];
                            let ce = &seq_e[k];
                            let pc = BRepAdaptorCurve::new(pe)?;
                            let ec = BRepAdaptorCurve::new(ce)?;
                            let sp = (pc.last_parameter() - pc.first_parameter()) / (nb_samples as f64);
                            let sc = (ec.last_parameter() - ec.first_parameter()) / (nb_samples as f64);
                            for nbs in 1..nb_samples {
                                let pp = if pe.orientation() == Orientation::Forward {
                                    pc.first_parameter() + (nbs as f64) * sp
                                } else {
                                    pc.first_parameter() + ((nb_samples - nbs) as f64) * sp
                                };
                                let pc_u = if ce.orientation() == Orientation::Forward {
                                    ec.first_parameter() + (nbs as f64) * sc
                                } else {
                                    ec.first_parameter() + ((nb_samples - nbs) as f64) * sc
                                };
                                let p1 = pc.d0(pp)?;
                                let p2 = Pnt(ec.d0(pc_u)?.xyz() + offset.xyz());
                                sum_dist += p1.distance(&p2);
                            }
                        }
                    }
                    if sum_dist < min_sum_dist {
                        min_sum_dist = sum_dist;
                        jmin = j;
                        forward = true;
                    }

                    // Backward
                    sum_dist = 0.0;
                    for n in 0..the_length {
                        let k = (j + the_length - n) % the_length;
                        let p_prev = point(&prev_seq[n])?;
                        let p = Pnt(point(&seq_v[k])?.xyz() + offset.xyz());
                        sum_dist += p_prev.distance(&p);
                        if nb_samples > 0 {
                            let k_cur = if k == 0 { the_length - 1 } else { k - 1 };
                            let pe = &prev_eseq[n];
                            let ce = &seq_e[k_cur];
                            let pc = BRepAdaptorCurve::new(pe)?;
                            let ec = BRepAdaptorCurve::new(ce)?;
                            let sp = (pc.last_parameter() - pc.first_parameter()) / (nb_samples as f64);
                            let sc = (ec.last_parameter() - ec.first_parameter()) / (nb_samples as f64);
                            for nbs in 1..nb_samples {
                                let pp = if pe.orientation() == Orientation::Forward {
                                    pc.first_parameter() + (nbs as f64) * sp
                                } else {
                                    pc.first_parameter() + ((nb_samples - nbs) as f64) * sp
                                };
                                let pc_u = if ce.orientation() == Orientation::Forward {
                                    ec.first_parameter() + ((nb_samples - nbs) as f64) * sc
                                } else {
                                    ec.first_parameter() + (nbs as f64) * sc
                                };
                                let p1 = pc.d0(pp)?;
                                let p2 = Pnt(ec.d0(pc_u)?.xyz() + offset.xyz());
                                sum_dist += p1.distance(&p2);
                            }
                        }
                    }
                    if sum_dist < min_sum_dist {
                        min_sum_dist = sum_dist;
                        jmin = j;
                        forward = false;
                    }
                }
            }

            let bb = Builder;
            let newwire = bb.make_wire();
            prev_seq.clear();
            prev_eseq.clear();
            if forward {
                for j in jmin..the_length {
                    bb.add(newwire.as_shape(), seq_e[j].as_shape())?;
                    prev_seq.push(seq_v[j].clone());
                    prev_eseq.push(seq_e[j].clone());
                }
                for j in 0..jmin {
                    bb.add(newwire.as_shape(), seq_e[j].as_shape())?;
                    prev_seq.push(seq_v[j].clone());
                    prev_eseq.push(seq_e[j].clone());
                }
            } else {
                for j in (0..jmin).rev() {
                    let re = seq_e[j].reversed();
                    bb.add(newwire.as_shape(), re.as_shape())?;
                    prev_eseq.push(re);
                }
                for j in (jmin..the_length).rev() {
                    let re = seq_e[j].reversed();
                    bb.add(newwire.as_shape(), re.as_shape())?;
                    prev_eseq.push(re);
                }
                for j in (0..=jmin).rev() {
                    prev_seq.push(seq_v[j].clone());
                }
                for j in ((jmin + 1)..the_length).rev() {
                    prev_seq.push(seq_v[j].clone());
                }
            }
            newwire.set_closed(true);
            self.my_work[i] = newwire.oriented(Orientation::Forward);
            prev_bary = cur_bary;
        }

        if v_closed {
            self.my_work[nb_sects - 1] = self.my_work[0].clone();
        }
        Ok(())
    }

    fn search_origin(&mut self) -> Result<()> {
        let nb_sects = self.my_work.len();
        let mut ideb = 0usize;
        let mut ifin = nb_sects - 1;
        if self.my_d1 {
            ideb += 1;
        }
        if self.my_d2 {
            ifin -= 1;
        }
        let v_closed = !self.my_d1 && !self.my_d2 && self.my_work[ideb].is_same(&self.my_work[ifin]);

        let mut all_open = true;
        for i in ideb..=ifin {
            all_open = all_open && !self.my_work[i].closed();
        }
        if !all_open {
            self.my_status = ThruSectionErrorStatus::NotSameTopology;
            return Ok(());
        }

        let wire1 = self.my_work[ideb].oriented(Orientation::Forward);
        let (vdeb0, vfin0) = top_exp::wire_vertices(&wire1);
        let mut pdeb = point(&vdeb0)?;
        let mut pfin = point(&vfin0)?;
        let mut isline0 = plane_of_wire(&wire1)?.is_none();
        self.my_work[ideb] = wire1.clone();
        let mut e0 = WireExplorer::new(&wire1)?.current().clone();

        for i in (ideb + 1)..=ifin {
            let wire = self.my_work[i].oriented(Orientation::Forward);
            let mut seq_edges: Vec<Edge> = Vec::new();
            let mut exp = WireExplorer::new(&wire)?;
            let e = exp.current().clone();
            while exp.more() {
                occt_parallel::tick();
                seq_edges.push(exp.current().clone());
                exp.next()?;
            }
            let (vdeb, vfin) = top_exp::wire_vertices(&wire);
            let isline = plane_of_wire(&wire)?.is_none();

            let parcours = if isline0 || isline {
                let p1 = point(&vdeb)?;
                let p2 = point(&vfin)?;
                let dist1 = pdeb.distance(&p1) + pfin.distance(&p2);
                let dist2 = pdeb.distance(&p2) + pfin.distance(&p1);
                dist2 >= dist1
            } else {
                let p1 = point(&vdeb)?;
                let p1o = pdeb;
                let mut p2 = point(&vfin)?;
                let mut p2o = pfin;
                if p1.is_equal(&p2, confusion()) || p1o.is_equal(&p2o, confusion()) {
                    let c0 = BRepAdaptorCurve::new(&e0)?;
                    let c = BRepAdaptorCurve::new(&e)?;
                    p2o = c0.d0(c0.first_parameter() + confusion())?;
                    p2 = c.d0(c.first_parameter() + confusion())?;
                }
                let vdf0 = Vec3::from_points(&p1o, &p2o);
                let vdf = Vec3::from_points(&p1, &p2);
                vdf0.angle(&vdf)? < FRAC_PI_2
            };

            let bw = Builder;
            let newwire = bw.make_wire();
            if parcours {
                for ed in &seq_edges {
                    bw.add(newwire.as_shape(), ed.as_shape())?;
                }
                pdeb = point(&vdeb)?;
                pfin = point(&vfin)?;
            } else {
                for ed in seq_edges.iter().rev() {
                    bw.add(newwire.as_shape(), ed.reversed().as_shape())?;
                }
                pfin = point(&vdeb)?;
                pdeb = point(&vfin)?;
            }
            self.my_work[i] = newwire.oriented(Orientation::Forward);
            isline0 = isline;
            e0 = e;
        }

        if v_closed {
            self.my_work[nb_sects - 1] = self.my_work[0].clone();
        }
        Ok(())
    }
}
