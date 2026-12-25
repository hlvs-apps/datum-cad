// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Inter2d.{hxx,cxx}`: intersection of the edges of an offset face with each other, in the face.
//!
//! The static functions of the class `BRepOffset_Inter2d` are free functions here, among those of the file.

use std::sync::Arc;

use occt_bopds::AlgoTools;
use occt_brepadaptor::{
    BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface, Curve2dAdaptor, CurveOnSurface, SurfaceAdaptor,
    WireExplorer,
};
use occt_brepalgo::{HAsDes, Image};
use occt_brepbuilder::make_edge::MakeVertex;
use occt_brepbuilder::tools::is_really_closed;
use occt_brepbuilder2::brep_lib::curves::{evaluate_max_segment, set_pcurve};
use occt_brepbuilder2::brep_lib::{build_curve3d, same_parameter_shape};
use occt_convert::geom2d_convert::CompCurveToBSplineCurve2d;
use occt_convert::geom_convert::CompCurveToBSplineCurve;
use occt_convert::ParameterisationType;
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{
    Curve, CurveType, Geom2dAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Line,
    Shape as Cont, Surface, TrimmedCurve,
};
use occt_gp::{precision, Ax1, Ax2d, Dir, Dir2d, Pnt, Pnt2d, Vec2d, Vec3};
use occt_int2d::{GInter, IntersectionPoint};
use occt_inttools::Tools as IntToolsTools;
use occt_topo::brep::tool as bt;
use occt_topo::brep::CurveRepresentation;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{
    top_exp, topods, Builder, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, Location,
    MapOfShape, Orientation, Shape, ShapeEnum, Vertex,
};

use crate::analyse::Analyse;
use crate::error::{Error, Result};
use crate::offset::Offset;
use crate::shape_maps::{DataMapOfShapeListOfShape, DataMapOfShapeShape};
use crate::tool;

/// `CommonVertex`: the vertex both edges have, the last one of `e1` first. Null when there is none.
pub fn common_vertex(e1: &Edge, e2: &Edge) -> Vertex {
    let v1 = top_exp::vertices(e1, true);
    let v2 = top_exp::vertices(e2, true);
    if v1.1.is_same(&v2.0) || v1.1.is_same(&v2.1) {
        return v1.1;
    }
    if v1.0.is_same(&v2.0) || v1.0.is_same(&v2.1) {
        return v1.0;
    }
    Vertex::default()
}

/// `DefineClosedness`: 0: no seam; 1: the seam runs along V; 2: along U.
pub fn define_closedness(the_face: &Face) -> Result<i32> {
    for x in Explorer::find(the_face, ShapeEnum::Edge) {
        let an_edge = topods::edge(&x)?;
        if is_really_closed(&an_edge, the_face) {
            let (c, fpar, _) = tool::curve_on_surface(&an_edge, the_face)?;
            let a_tangent = c.ok_or(Error::NullObject("DefineClosedness"))?.dn(fpar, 1)?;
            let a_cross_prod1 = a_tangent.crossed(&Vec2d::new(1.0, 0.0));
            let a_cross_prod2 = a_tangent.crossed(&Vec2d::new(0.0, 1.0));
            return Ok(if a_cross_prod2.abs() < a_cross_prod1.abs() { 1 } else { 2 });
        }
    }
    Ok(0)
}

/// `GetEdgesOrientedInFace`: the edges of `the_shape` that lie in the face, in the order in which they follow each
/// other. One null edge when they are closed and the face has no seam.
pub fn get_edges_oriented_in_face(
    the_shape: &Shape,
    the_face: &Face,
    the_as_des: &HAsDes,
    the_seq_edges: &mut Vec<Shape>,
) -> Result<()> {
    let a_edges = the_as_des.descendant(the_face);
    for an_edge in Explorer::find(the_shape, ShapeEnum::Edge) {
        if let Some(e) = a_edges.iter().find(|e| e.is_same(&an_edge)) {
            the_seq_edges.push(e.clone());
        }
    }
    if the_seq_edges.len() == 1 {
        return Ok(());
    }

    let mut a_ve_map = IndexedDataMapOfShapeListOfShape::new();
    for e in the_seq_edges.iter() {
        top_exp::map_shapes_and_ancestors(e, ShapeEnum::Vertex, ShapeEnum::Edge, &mut a_ve_map);
    }

    // The first edge: the one whose first vertex has no other edge.
    let mut a_first_vertex = Shape::default();
    let mut a_first_edge = Edge::default();
    for (a_vertex, a_elist) in a_ve_map.iter() {
        if let [e] = a_elist.as_slice() {
            let an_edge = topods::edge(e)?;
            if top_exp::vertices(&an_edge, true).0.is_same(a_vertex) {
                a_first_vertex = a_vertex.clone();
                a_first_edge = an_edge;
                break;
            }
        }
    }
    // The edges are closed: begin at the seam of the face, where the parameters jump most.
    if a_first_edge.is_null() {
        let ind_coord = define_closedness(the_face)?;
        if ind_coord != 0 {
            let coord = |p: Pnt2d| if ind_coord == 1 { p.x() } else { p.y() };
            let mut a_max_delta = 0.0;
            for (a_vertex, a_elist) in a_ve_map.iter() {
                let (Some(e1), Some(e2)) = (a_elist.first(), a_elist.last()) else {
                    continue;
                };
                let at = |e: &Shape| -> Result<Pnt2d> {
                    let e = topods::edge(e)?;
                    let a_param = bt::parameter(&topods::vertex(a_vertex)?, &e)?;
                    Ok(BRepAdaptorCurve2d::new(&e, the_face)?.value(a_param)?)
                };
                let a_delta = (coord(at(e1)?) - coord(at(e2)?)).abs();
                if a_delta > a_max_delta {
                    a_max_delta = a_delta;
                    a_first_vertex = a_vertex.clone();
                }
            }
            let a_elist = a_ve_map.seek(&a_first_vertex).ok_or(Error::NoSuchObject("GetEdgesOrientedInFace"))?;
            for e in a_elist {
                let an_edge = topods::edge(e)?;
                if top_exp::vertices(&an_edge, true).0.is_same(&a_first_vertex) {
                    a_first_edge = an_edge;
                    break;
                }
            }
        }
    }

    let a_nb_edges = the_seq_edges.len();
    the_seq_edges.clear();
    the_seq_edges.push(a_first_edge.as_shape().clone());
    let mut an_edge = a_first_edge;
    loop {
        occt_parallel::tick();
        let a_last_vertex = top_exp::last_vertex(&an_edge, true);
        if a_last_vertex.is_same(&a_first_vertex) {
            break;
        }
        let a_elist = a_ve_map.seek(&a_last_vertex).ok_or(Error::NoSuchObject("GetEdgesOrientedInFace"))?;
        let (Some(first), Some(last)) = (a_elist.first(), a_elist.last()) else {
            break;
        };
        if a_elist.len() == 1 {
            break;
        }
        an_edge = topods::edge(if first.is_same(&an_edge) { last } else { first })?;
        the_seq_edges.push(an_edge.as_shape().clone());
        // C++ tests for equality only, which holds when there is one edge from the start.
        if the_seq_edges.len() >= a_nb_edges {
            break;
        }
    }
    Ok(())
}

/// Adds `v` to the list of `k`.
fn append(m: &mut IndexedDataMapOfShapeListOfShape, k: &Shape, v: &[Shape]) {
    match m.change_seek(k) {
        Some(l) => l.extend_from_slice(v),
        None => {
            m.add(k, v.to_vec());
        }
    }
}

/// `Store`: stores the vertices of one edge, also those at the place of others. `the_dmvv` notes which lie on each
/// other; `fuse_vertices` makes one vertex of them later. `is_to_update`: the parameters on the edge are not known.
pub fn store_vertices(
    the_edge: &Edge,
    the_lv: &[Shape],
    the_tol: f64,
    is_to_update: bool,
    the_as_des2d: &HAsDes,
    the_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<()> {
    for v in the_lv {
        Builder.update_vertex_tol(&topods::vertex(v)?, the_tol)?;
    }
    let mut a_lvex = the_as_des2d.descendant(the_edge);
    // C++ looks at the list itself, so it sees the vertices added here, but only when the list was there before.
    let a_lvex_grows = !a_lvex.is_empty();
    if !is_to_update && a_lvex.is_empty() {
        the_as_des2d.add_list(the_edge, the_lv);
        return Ok(());
    }

    let mut a_curve = None;
    let mut a_tol_e = 0.0;
    if is_to_update {
        let (c, a_t1, a_t2) = bt::curve_transformed(the_edge)?;
        a_curve = Some((c.ok_or(Error::NullObject("BRepOffset_Inter2d: Store"))?, a_t1, a_t2));
        a_tol_e = bt::tolerance_edge(the_edge);
    }
    let mut a_mv = MapOfShape::new();
    for x in the_lv {
        if !a_mv.add(x) {
            continue;
        }
        let a_v = topods::vertex(x)?;
        let a_p = bt::try_pnt(&a_v)?;
        let a_tol = bt::try_tolerance_vertex(&a_v)?;
        if a_lvex.iter().any(|v| a_v.is_same(v)) {
            continue;
        }
        let mut a_lvc = Vec::new();
        for v in &a_lvex {
            let a_vex = topods::vertex(v)?;
            if a_p.is_equal(&bt::try_pnt(&a_vex)?, a_tol + bt::try_tolerance_vertex(&a_vex)?) {
                a_lvc.push(v.clone());
            }
        }
        if let Some((c, a_t1, a_t2)) = &a_curve {
            let a_proj_pc = ProjectPointOnCurve::with_range(&a_p, c, *a_t1, *a_t2)?;
            if a_proj_pc.nb_points() == 0 || a_proj_pc.lower_distance()? > a_tol + a_tol_e {
                continue;
            }
            let a_t = a_proj_pc.lower_distance_parameter()?;
            Builder.update_vertex_on_edge(&a_v.oriented(Orientation::Internal), a_t, the_edge, a_tol)?;
        }
        if !a_lvc.is_empty() {
            for a_vc in &a_lvc {
                append(the_dmvv, a_vc, std::slice::from_ref(x));
            }
            append(the_dmvv, x, &a_lvc);
        }
        the_as_des2d.add(the_edge, x);
        if a_lvex_grows {
            a_lvex.push(x.clone());
        }
    }
    Ok(())
}

/// `Store`: stores the vertices in which two edges meet.
pub fn store(
    the_e1: &Edge,
    the_e2: &Edge,
    the_lv1: &[Shape],
    the_lv2: &[Shape],
    the_tol: f64,
    the_as_des2d: &HAsDes,
    the_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<()> {
    store_vertices(the_e1, the_lv1, the_tol, false, the_as_des2d, the_dmvv)?;
    store_vertices(the_e2, the_lv2, the_tol, false, the_as_des2d, the_dmvv)
}

/// Two edges in a face, their ranges, and the vertices found on them. The parts that `EdgeInter` and `RefEdgeInter`
/// have in common.
struct EdgePair<'a> {
    f: &'a Face,
    b_asurf: &'a BRepAdaptorSurface,
    e: [&'a Edge; 2],
    range: [(f64, f64); 2],
    tol: f64,
    lv: [Vec<Shape>; 2],
}

/// TolDub: the tolerance of the crossing of two pcurves.
const TOL_DUB: f64 = 1.0e-7;

impl EdgePair<'_> {
    /// The point of a degenerated edge, if one of the two is.
    fn degenerated_point(&self) -> Result<Option<Pnt>> {
        let Some(e) = self.e.iter().find(|e| bt::degenerated(e)) else {
            return Ok(None);
        };
        let iter = TIterator::of(e);
        if iter.more() {
            return Ok(Some(bt::try_pnt(&topods::vertex(iter.value())?)?));
        }
        let c_edeg = BRepAdaptorCurve::on_face(e, self.f)?;
        Ok(Some(c_edeg.d0(c_edeg.first_parameter())?))
    }

    /// The pcurves of both edges and sets the ranges to theirs. Nothing when one is missing.
    fn pcurves(&mut self) -> Result<Option<[HCurve2d; 2]>> {
        let (c1, f1, l1) = tool::curve_on_surface(self.e[0], self.f)?;
        let (c2, f2, l2) = tool::curve_on_surface(self.e[1], self.f)?;
        self.range = [(f1, l1), (f2, l2)];
        Ok(c1.zip(c2).map(|(c1, c2)| [c1, c2]))
    }

    /// Makes a vertex of each crossing point of the pcurves. `or1`, `or2`: the orientations to give them; EXTERNAL: as
    /// the other edge crosses.
    fn add_crossings(
        &mut self,
        points: &[IntersectionPoint],
        with_ori: bool,
        or1: Orientation,
        or2: Orientation,
    ) -> Result<()> {
        let deg_point = self.degenerated_point()?;
        let [e1, e2] = self.e;
        let ce1 = BRepAdaptorCurve::on_face(e1, self.f)?;
        let ce2 = BRepAdaptorCurve::on_face(e2, self.f)?;
        for ip in points {
            let p = match deg_point {
                Some(p) => p,
                None => self.b_asurf.d0(ip.value().x(), ip.value().y())?,
            };
            let (a_t1, a_t2) = (ip.param_on_first(), ip.param_on_second());
            if precision::is_infinite(a_t1) || precision::is_infinite(a_t2) {
                continue;
            }
            let a_new_vertex = MakeVertex::new(&p).oriented(Orientation::Internal);
            Builder.update_vertex_on_edge(&a_new_vertex, a_t1, e1, self.tol)?;
            Builder.update_vertex_on_edge(&a_new_vertex, a_t2, e2, self.tol)?;
            let p1 = ce1.d0(a_t1)?;
            let p2 = ce2.d0(a_t2)?;
            let dist = p1.distance(&p).max(p2.distance(&p)).max(p1.distance(&p2));
            Builder.update_vertex_tol(&a_new_vertex, dist)?;

            let mut oo1 = Orientation::Reversed;
            let mut oo2 = Orientation::Reversed;
            if with_ori {
                let v1 = BRepAdaptorCurve2d::new(e1, self.f)?.d1(a_t1)?.d1;
                let v2 = BRepAdaptorCurve2d::new(e2, self.f)?.d1(a_t2)?.d1;
                let along = |v: Vec2d, e: &Edge| if e.orientation() == Orientation::Reversed { v.reversed() } else { v };
                if along(v2, e2).crossed(&v1) > 0.0 {
                    oo1 = Orientation::Forward;
                }
                if along(v1, e1).crossed(&v2) > 0.0 {
                    oo2 = Orientation::Forward;
                }
            }
            if or1 != Orientation::External {
                oo1 = or1;
            }
            if or2 != Orientation::External {
                oo2 = or2;
            }
            self.lv[0].push(a_new_vertex.oriented(oo1).into_shape());
            self.lv[1].push(a_new_vertex.oriented(oo2).into_shape());
        }
        Ok(())
    }

    /// Makes a vertex where an end of one edge lies on an end of the other. `with_vertex_tol`: the tolerance is the
    /// larger one of the two vertices.
    fn add_common_ends(&mut self, as_des: &HAsDes, with_vertex_tol: bool) -> Result<()> {
        let [e1, e2] = self.e;
        let v1 = top_exp::vertices(e1, false);
        let v2 = top_exp::vertices(e2, false);
        let ((f1, l1), (f2, l2)) = (self.range[0], self.range[1]);
        for (v1, u1) in [(&v1.0, f1), (&v1.1, l1)] {
            if v1.is_null() {
                continue;
            }
            for (v2, u2) in [(&v2.0, f2), (&v2.1, l2)] {
                if v2.is_null() || v1.is_same(v2) && as_des.has_ascendant(v1) {
                    continue;
                }
                let p1 = bt::try_pnt(v1)?;
                if p1.distance(&bt::try_pnt(v2)?) < self.tol {
                    let a_tol =
                        if with_vertex_tol { bt::try_tolerance_vertex(v1)?.max(bt::try_tolerance_vertex(v2)?) } else { self.tol };
                    let v = MakeVertex::new(&p1);
                    let internal = v.oriented(Orientation::Internal);
                    Builder.update_vertex_on_edge(&internal, u1, e1, a_tol)?;
                    Builder.update_vertex_on_edge(&internal, u2, e2, a_tol)?;
                    self.lv[0].insert(0, v.oriented(v1.orientation()).into_shape());
                    self.lv[1].insert(0, v.oriented(v2.orientation()).into_shape());
                }
            }
        }
        Ok(())
    }

    /// Keeps the first one of the vertices that lie on each other.
    fn purge(&mut self, with_vertex_tol: bool) -> Result<()> {
        let mut kept: Vec<Vertex> = Vec::new();
        let mut i = 0;
        while i < self.lv[0].len() {
            occt_parallel::tick();
            let v1 = topods::vertex(&self.lv[0][i])?;
            let p1 = bt::try_pnt(&v1)?;
            let mut is_double = false;
            for v2 in &kept {
                let a_tol =
                    if with_vertex_tol { bt::try_tolerance_vertex(&v1)?.max(bt::try_tolerance_vertex(v2)?) } else { self.tol };
                is_double = is_double || p1.is_equal(&bt::try_pnt(v2)?, a_tol);
            }
            if is_double {
                self.lv[0].remove(i);
                self.lv[1].remove(i);
            } else {
                kept.push(v1);
                i += 1;
            }
        }
        Ok(())
    }

    /// The tolerance of the new vertices.
    fn tol_store(&self) -> f64 {
        (bt::tolerance_edge(self.e[0]) + bt::tolerance_edge(self.e[1])).max(self.tol)
    }
}

/// `EdgeInter`: intersects two edges in the face `f` and stores the vertices.
pub fn edge_inter(
    f: &Face,
    b_asurf: &BRepAdaptorSurface,
    e1: &Edge,
    e2: &Edge,
    as_des: &HAsDes,
    tol: f64,
    with_ori: bool,
    a_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<()> {
    if e1.is_same(e2) {
        return Ok(());
    }
    let range = [bt::range(e1), bt::range(e2)];
    let mut pair = EdgePair { f, b_asurf, e: [e1, e2], range, tol, lv: Default::default() };
    if top_exp::common_vertex(e1, e2).is_none() {
        build_curve3d(e1, 1.0e-5, Cont::C1, 14, 0)?;
        build_curve3d(e2, 1.0e-5, Cont::C1, 14, 0)?;
        let [c1, c2] = pair.pcurves()?.ok_or(Error::NullObject("EdgeInter"))?;
        let gac1 = Geom2dAdaptorCurve::with_bounds(&c1, pair.range[0].0, pair.range[0].1)?;
        let gac2 = Geom2dAdaptorCurve::with_bounds(&c2, pair.range[1].0, pair.range[1].1)?;
        let mut inter2d = GInter::new();
        inter2d.perform(&gac1, &gac2, TOL_DUB, TOL_DUB)?;
        // Fails when the intersection does.
        inter2d.nb_points()?;
        pair.add_crossings(inter2d.points(), with_ori, Orientation::External, Orientation::External)?;
    }
    pair.add_common_ends(as_des, true)?;
    if pair.lv[0].is_empty() {
        return Ok(());
    }
    pair.purge(true)?;
    store(e1, e2, &pair.lv[0], &pair.lv[1], pair.tol_store(), as_des, a_dmvv)
}

/// `RefEdgeInter`: intersects two edges that follow each other in a wire at the vertex `the_vref`. One vertex is kept,
/// the one nearest to it. True when the edges coincide.
pub fn ref_edge_inter(
    f: &Face,
    ba_surf: &BRepAdaptorSurface,
    e1: &Edge,
    e2: &Edge,
    the_or1: Orientation,
    the_or2: Orientation,
    as_des: &HAsDes,
    tol: f64,
    with_ori: bool,
    the_vref: &Vertex,
    the_image_vv: &mut Image,
    a_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<bool> {
    if e1.is_same(e2) || e1.is_null() || e2.is_null() {
        return Ok(false);
    }
    let mut pair = EdgePair { f, b_asurf: ba_surf, e: [e1, e2], range: Default::default(), tol, lv: Default::default() };
    let Some([c1, c2]) = pair.pcurves()? else {
        return Ok(false);
    };
    build_curve3d(e1, 1.0e-5, Cont::C1, 14, 0)?;
    build_curve3d(e2, 1.0e-5, Cont::C1, 14, 0)?;

    let mut tol_ll = 0.0;
    let gac1 = Geom2dAdaptorCurve::with_bounds(&c1, pair.range[0].0, pair.range[0].1)?;
    let gac2 = Geom2dAdaptorCurve::with_bounds(&c2, pair.range[1].0, pair.range[1].1)?;
    let lines = gac1.get_type() == CurveType::Line && gac2.get_type() == CurveType::Line;
    if lines {
        let an_angle = gac1.line()?.direction().angle(gac2.line()?.direction()).abs();
        if an_angle <= 1.0e-8 || std::f64::consts::PI - an_angle <= 1.0e-8 {
            return Ok(true);
        }
        // The smaller the angle, the longer the part in which the lines touch.
        tol_ll = IntToolsTools::compute_int_range(TOL_DUB, TOL_DUB, an_angle).min(1.0e-5);
    }
    let mut inter2d = GInter::new();
    inter2d.perform(&gac1, &gac2, TOL_DUB, TOL_DUB)?;
    if !inter2d.is_done() || inter2d.nb_points()? == 0 {
        return Ok(inter2d.nb_segments()? != 0 && lines);
    }
    pair.add_crossings(inter2d.points(), with_ori, the_or1, the_or2)?;
    pair.add_common_ends(as_des, false)?;
    if pair.lv[0].is_empty() {
        return Ok(false);
    }
    pair.purge(false)?;

    if pair.lv[0].len() > 1 {
        if the_vref.is_null() {
            return Err(Error::NullObject("RefEdgeInter"));
        }
        let pref = bt::try_pnt(the_vref)?;
        let mut dmin = f64::MAX;
        let mut vmin = Vertex::default();
        for x in &pair.lv[0] {
            let v = topods::vertex(x)?;
            let d = bt::try_pnt(&v)?.square_distance(&pref);
            if d < dmin {
                dmin = d;
                vmin = v;
            }
        }
        // C++ steps over the vertex behind one that it removes, so another one may stay.
        let [lv1, lv2] = &mut pair.lv;
        let mut i = 0;
        while i < lv1.len() {
            occt_parallel::tick();
            if !vmin.is_same(&lv1[i]) {
                lv1.remove(i);
                lv2.remove(i);
            }
            i += 1;
        }
    }
    let vref = the_vref.oriented(Orientation::Forward);
    for x in &pair.lv[0] {
        let a_new_vertex = x.oriented(Orientation::Forward);
        if the_image_vv.has_image(&vref) {
            the_image_vv.add(&vref, &a_new_vertex)?;
        } else {
            the_image_vv.bind(&vref, &a_new_vertex)?;
        }
    }
    let tol_store = pair.tol_store().max(tol_ll);
    store(e1, e2, &pair.lv[0], &pair.lv[1], tol_store, as_des, a_dmvv)?;
    Ok(false)
}

/// Is the curve one of the kinds with ends (`Geom2d_BoundedCurve`)?
fn is_bounded_2d(c: &Curve2d) -> bool {
    matches!(c, Curve2d::Bezier(_) | Curve2d::BSpline(_) | Curve2d::Trimmed(_))
}

/// `ExtendPCurve`: a pcurve longer by `a2_offset` at both ends than the range from `an_ef` to `an_el`, or nothing when
/// it cannot be made longer. The curve must be a bounded one that is not long enough.
pub fn extend_pcurve(a_pcurve: &HCurve2d, an_ef: f64, an_el: f64, a2_offset: f64) -> Result<Option<HCurve2d>> {
    let basis = match a_pcurve.as_ref() {
        Curve2d::Trimmed(t) => t.basis_curve(),
        _ => a_pcurve,
    };
    if is_bounded_2d(basis)
        && (basis.first_parameter() > an_ef - a2_offset || basis.last_parameter() < an_el + a2_offset)
    {
        let ends = match basis.as_ref() {
            Curve2d::Bezier(b) if b.nb_poles() == 2 => Some((b.pole(1)?, b.pole(2)?)),
            Curve2d::BSpline(b) if b.nb_knots() == 2 && b.nb_poles() == 2 => Some((b.pole(1)?, b.pole(2)?)),
            _ => None,
        };
        if let Some((p1, p2)) = ends {
            let dir = Dir2d::from_vec(&Vec2d::from_points(&p1, &p2))?;
            return Ok(Some(Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(p1, dir))))));
        }
    }

    // Add a straight piece at each end that is too short.
    let first_par = a_pcurve.first_parameter();
    let last_par = a_pcurve.last_parameter();
    let a_tr_curve = Curve2d::Trimmed(TrimmedCurve2d::new(a_pcurve.clone(), first_par, last_par, true, true)?);
    let mut a_comp_curve = CompCurveToBSplineCurve2d::with_curve(&a_tr_curve, ParameterisationType::RationalC1)?;
    let a_delta = a2_offset.max(1.0);
    let segment = |p: Pnt2d, d: Dir2d| -> Result<Curve2d> {
        let a_lin = Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(p, d))));
        Ok(Curve2d::Trimmed(TrimmedCurve2d::new(a_lin, 0.0, a_delta, true, true)?))
    };
    if first_par > an_ef - a2_offset {
        let d = a_pcurve.d1(first_par)?;
        let a_dbnd = Dir2d::from_vec(&d.d1)?;
        let a_pbeg = d.p.translated(&Vec2d::from_dir(&a_dbnd).multiplied(-a_delta));
        if !a_comp_curve.add(&segment(a_pbeg, a_dbnd)?, precision::confusion(), false)? {
            return Ok(None);
        }
    }
    if last_par < an_el + a2_offset {
        let d = a_pcurve.d1(last_par)?;
        if !a_comp_curve.add(&segment(d.p, Dir2d::from_vec(&d.d1)?)?, precision::confusion(), false)? {
            return Ok(None);
        }
    }
    let c = a_comp_curve.bspline_curve().ok_or(Error::NullObject("ExtendPCurve"))?;
    Ok(Some(Arc::new(Curve2d::BSpline(c.clone()))))
}

/// Takes the range of the pcurve back to where it leaves the parameters of its surface.
fn range_in_surface(c: &HCurve2d, s: &HSurface, first_par: &mut f64, last_par: &mut f64) -> Result<()> {
    let (umin, umax, vmin, vmax) = s.bounds();
    let is_in = |p: &Pnt2d| p.x() >= umin && p.x() <= umax && p.y() >= vmin && p.y() <= vmax;
    let line = |p: Pnt2d, d: Dir2d| Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(p, d))));
    let (x, y) = (Dir2d::new(1.0, 0.0)?, Dir2d::new(0.0, 1.0)?);
    let mut bound_lines = Vec::new();
    for (bound, l) in [
        (vmin, line(Pnt2d::new(0.0, vmin), x)),
        (umin, line(Pnt2d::new(umin, 0.0), y)),
        (vmax, line(Pnt2d::new(0.0, vmax), x)),
        (umax, line(Pnt2d::new(umax, 0.0), y)),
    ] {
        if !precision::is_infinite(bound) {
            bound_lines.push(l);
        }
    }

    let mut params = Vec::new();
    let ga_curve = Geom2dAdaptorCurve::new(c)?;
    let mut int_cc = GInter::new();
    for l in &bound_lines {
        int_cc.perform(
            &ga_curve,
            &Geom2dAdaptorCurve::new(l)?,
            precision::p_confusion(),
            precision::p_confusion(),
        )?;
        if !int_cc.is_done() {
            continue;
        }
        let mut take = |ip: &IntersectionPoint| {
            if is_in(ip.value()) {
                params.push(ip.param_on_first());
            }
        };
        int_cc.points().iter().for_each(&mut take);
        for is in int_cc.segments() {
            if is.has_first_point() {
                take(is.first_point()?);
            }
            if is.has_last_point() {
                take(is.last_point()?);
            }
        }
    }
    match params.as_slice() {
        [] => {}
        [par] => {
            if is_in(&c.value(*first_par)?) {
                if *last_par > *par {
                    *last_par = *par;
                }
            } else if *first_par < *par {
                *first_par = *par;
            }
        }
        _ => {
            let (mut fpar, mut lpar) = (f64::MAX, f64::MIN);
            for &p in &params {
                if p < fpar {
                    fpar = p;
                }
                if p > lpar {
                    lpar = p;
                }
            }
            if *first_par < fpar {
                *first_par = fpar;
            }
            if *last_par > lpar {
                *last_par = lpar;
            }
        }
    }
    Ok(())
}

/// The curves of the edge, copied.
fn curves_of(e: &Edge) -> Vec<CurveRepresentation> {
    e.tshape().and_then(|t| t.edge_data().map(|d| d.curves.clone())).unwrap_or_default()
}

/// Puts back one of the curves of the edge.
fn set_curve_of(e: &Edge, i: usize, cr: CurveRepresentation) {
    if let Some(mut d) = e.tshape().and_then(|t| t.edge_data_mut()) {
        if let Some(x) = d.curves.get_mut(i) {
            *x = cr;
        }
    }
}

/// `BRepOffset_Inter2d::ExtentEdge`: a copy of the edge without vertices, longer at both ends by twice the offset or as
/// far as its surfaces reach. False when it could not be made longer; the new edge is there in both cases.
pub fn extent_edge(e: &Edge, the_offset: f64) -> Result<(bool, Edge)> {
    const NAME: &str = "BRepOffset_Inter2d::ExtentEdge";
    let ne = e.empty_copied();
    let a2_offset = 2.0 * the_offset.abs();
    let (an_ef, an_el) = bt::range(e);

    // The pcurve that ends first, on both sides.
    let mut nb_pcurves = 0;
    let (mut first_par_on_pc, mut last_par_on_pc) = (f64::MIN, f64::MAX);
    let mut min: Option<(HCurve2d, HSurface, Location)> = None;
    for (i, mut cr) in curves_of(&ne).into_iter().enumerate() {
        if !cr.is_curve_on_surface() {
            continue;
        }
        nb_pcurves += 1;
        let the_curve = cr.pcurve().ok_or(Error::NullObject(NAME))?.clone();
        let mut first_par = the_curve.first_parameter();
        let mut last_par = the_curve.last_parameter();
        if is_bounded_2d(&the_curve) && (first_par > an_ef - a2_offset || last_par < an_el + a2_offset) {
            if let Some(new_pcurve) = extend_pcurve(&the_curve, an_ef, an_el, a2_offset)? {
                first_par = new_pcurve.first_parameter();
                last_par = new_pcurve.last_parameter();
                set_pcurve(&mut cr, 0, new_pcurve);
                if let Some(pcurve2) = cr.pcurve2().cloned() {
                    if let Some(new_pcurve) = extend_pcurve(&pcurve2, an_ef, an_el, a2_offset)? {
                        set_pcurve(&mut cr, 1, new_pcurve);
                    }
                }
            }
        } else if the_curve.is_periodic() {
            let mut delta = (the_curve.period()? - (an_el - an_ef)) * 0.5;
            delta *= 0.95;
            first_par = an_ef - delta;
            last_par = an_el + delta;
        } else if the_curve.is_closed() {
            last_par -= 0.05 * (last_par - first_par);
        }

        let the_curve = cr.pcurve().ok_or(Error::NullObject(NAME))?.clone();
        let the_surf = cr.surface().ok_or(Error::NullObject(NAME))?.clone();
        range_in_surface(&the_curve, &the_surf, &mut first_par, &mut last_par)?;
        cr.set_range(first_par, last_par);

        if first_par > first_par_on_pc {
            first_par_on_pc = first_par;
            min = Some((the_curve.clone(), the_surf.clone(), cr.location().clone()));
        }
        if last_par < last_par_on_pc {
            last_par_on_pc = last_par;
            min = Some((the_curve, the_surf, cr.location().clone()));
        }
        set_curve_of(&ne, i, cr);
    }

    let (c3d, mut f, mut l) = bt::curve_transformed(&ne)?;
    if nb_pcurves == 0 {
        let c3d = c3d.ok_or(Error::NullObject(NAME))?;
        extent_edge_without_pcurves(&ne, &c3d, an_ef, an_el, a2_offset)?;
        return Ok((true, ne));
    }
    let (min_pc, min_surf, min_loc) = min.ok_or(Error::NullObject(NAME))?;
    let min_loc = e.location().multiplied(&min_loc);
    if let Some(c3d) = c3d {
        if min_pc.is_closed() {
            f = first_par_on_pc;
            l = last_par_on_pc;
        } else if c3d.is_periodic() {
            let mut delta = (c3d.period()? - (l - f)) * 0.5;
            delta *= 0.95;
            f -= delta;
            l += delta;
        } else if c3d.is_closed() {
            l -= 0.05 * (l - f);
        } else {
            let on_curve = |par: f64| -> Result<f64> {
                if !precision::is_infinite(par) {
                    let p2d = min_pc.value(par)?;
                    let p = min_surf.value(p2d.x(), p2d.y())?.transformed(min_loc.transformation());
                    let projector = ProjectPointOnCurve::new(&p, &c3d)?;
                    if projector.nb_points() > 0 {
                        return Ok(projector.lower_distance_parameter()?);
                    }
                }
                Ok(par)
            };
            f = on_curve(first_par_on_pc)?;
            l = on_curve(last_par_on_pc)?;
        }
        Builder.range(&ne, f, l, false)?;
        if !precision::is_infinite(f) && !precision::is_infinite(l) {
            same_parameter_shape(&ne, precision::confusion(), true)?;
        }
        return Ok((true, ne));
    }
    if bt::degenerated(e) {
        return Ok((true, ne));
    }

    // There is no 3D curve: make one.
    let min_surf: HSurface = Arc::new(min_surf.transformed(min_loc.transformation())?);
    let mut c3d: Option<HCurve> = None;
    let mut max_deviation = 0.0;
    if precision::is_infinite(first_par_on_pc) || precision::is_infinite(last_par_on_pc) {
        if let Curve2d::Line(the_line) = min_pc.as_ref() {
            let is_line = match min_surf.as_ref() {
                Surface::Plane(_) => true,
                Surface::Cylinder(_) | Surface::Cone(_) => {
                    the_line.direction().is_parallel(&Dir2d::new(0.0, 1.0)?, precision::angular())
                }
                _ => false,
            };
            if is_line {
                let (p2d1, p2d2) = (min_pc.value(0.0)?, min_pc.value(1.0)?);
                let p1 = min_surf.value(p2d1.x(), p2d1.y())?;
                let p2 = min_surf.value(p2d2.x(), p2d2.y())?;
                let dir = Dir::from_vec(Vec3::from_points(&p1, &p2))?;
                c3d = Some(Arc::new(Curve::Line(Line::new(Ax1::new(p1, dir)))));
            }
        }
    } else {
        let ac2d = Geom2dAdaptorCurve::with_bounds(&min_pc, first_par_on_pc, last_par_on_pc)?;
        let ga_surf = GeomAdaptorSurface::new(&min_surf)?;
        let con_s = CurveOnSurface::new(Curve2dAdaptor::Geom(ac2d), SurfaceAdaptor::Geom(ga_surf))?;
        let max_segment = evaluate_max_segment(0, &con_s)?;
        let r = occt_approx2::geomlib::build_curve3d(
            precision::confusion(),
            &con_s,
            first_par_on_pc,
            last_par_on_pc,
            Cont::C1,
            14,
            max_segment,
        )?;
        c3d = r.curve;
        max_deviation = r.max_deviation;
    }
    Builder.update_edge_curve(&ne, c3d.clone(), &Location::default(), max_deviation)?;

    // Pcurves with another range are made anew from the 3D curve. C++ leaves out the pcurve that ends first, but
    // compares its surface with a copy, so it never does; its range is the right one in general.
    let mut projection_success = true;
    if nb_pcurves > 1 {
        for (i, mut cr) in curves_of(&ne).into_iter().enumerate() {
            if !cr.is_curve_on_surface() {
                continue;
            }
            let the_curve = cr.pcurve().ok_or(Error::NullObject(NAME))?.clone();
            let the_surf = cr.surface().ok_or(Error::NullObject(NAME))?.clone();
            let (first_par, last_par) = cr.range();
            if (first_par - first_par_on_pc).abs() <= precision::p_confusion()
                && (last_par - last_par_on_pc).abs() <= precision::p_confusion()
            {
                continue;
            }
            let the_loc = e.location().multiplied(cr.location());
            let the_surf: HSurface = Arc::new(the_surf.transformed(the_loc.transformation())?);
            if is_on_bound(&the_curve, &the_surf)? {
                same_parameter_shape(&ne, precision::confusion(), true)?;
                break;
            }
            let Some(c3d) = c3d.as_ref().filter(|_| first_par_on_pc < last_par_on_pc) else {
                return Ok((false, ne));
            };
            match occt_projapprox::geom_proj_lib::curve2d_fl(c3d, first_par_on_pc, last_par_on_pc, &the_surf)? {
                None => projection_success = false,
                Some(proj_pcurve) => {
                    set_pcurve(&mut cr, 0, proj_pcurve);
                    set_curve_of(&ne, i, cr);
                }
            }
        }
    }
    Builder.range(&ne, first_par_on_pc, last_par_on_pc, !projection_success)?;
    if !projection_success {
        same_parameter_shape(&ne, precision::confusion(), true)?;
    }
    Ok((true, ne))
}

/// Is the pcurve a line on one of the bounds of a bounded surface?
fn is_on_bound(the_curve: &Curve2d, the_surf: &Surface) -> Result<bool> {
    let Curve2d::Line(the_line) = the_curve else {
        return Ok(false);
    };
    if !matches!(the_surf, Surface::Bezier(_) | Surface::BSpline(_) | Surface::RectangularTrimmed(_)) {
        return Ok(false);
    }
    let the_dir = the_line.direction();
    if !the_dir.is_parallel(&Dir2d::new(1.0, 0.0)?, precision::angular())
        && !the_dir.is_parallel(&Dir2d::new(0.0, 1.0)?, precision::angular())
    {
        return Ok(false);
    }
    let (u1, u2, v1, v2) = the_surf.bounds();
    let origin = the_line.location();
    let conf = precision::confusion();
    Ok((origin.x() - u1).abs() <= conf
        || (origin.x() - u2).abs() <= conf
        || (origin.y() - v1).abs() <= conf
        || (origin.y() - v2).abs() <= conf)
}

/// The part of `extent_edge` for an edge that has a 3D curve only.
fn extent_edge_without_pcurves(ne: &Edge, c3d: &HCurve, an_ef: f64, an_el: f64, a2_offset: f64) -> Result<()> {
    let mut first_par = c3d.first_parameter();
    let mut last_par = c3d.last_parameter();
    let is_bounded = matches!(c3d.as_ref(), Curve::Bezier(_) | Curve::BSpline(_) | Curve::Trimmed(_));
    if is_bounded && (first_par > an_ef - a2_offset || last_par < an_el + a2_offset) {
        let a_tr_curve = Curve::Trimmed(TrimmedCurve::new(c3d.clone(), first_par, last_par, true, true)?);
        let mut a_comp_curve = CompCurveToBSplineCurve::with_curve(&a_tr_curve, ParameterisationType::RationalC1)?;
        let a_delta = a2_offset.max(1.0);
        let segment = |p: Pnt, d: Dir| -> Result<Curve> {
            let a_lin = Arc::new(Curve::Line(Line::new(Ax1::new(p, d))));
            Ok(Curve::Trimmed(TrimmedCurve::new(a_lin, 0.0, a_delta, true, true)?))
        };
        // When a piece cannot be added, the range stays as it is.
        if first_par > an_ef - a2_offset {
            let d = c3d.d1(first_par)?;
            let a_dbnd = Dir::from_vec(d.d1)?;
            let a_pbeg = d.p.translated(&Vec3::from_dir(&a_dbnd).multiplied(-a_delta));
            if !a_comp_curve.add(&segment(a_pbeg, a_dbnd)?, precision::confusion(), false, true, 0)? {
                return Ok(());
            }
        }
        if last_par < an_el + a2_offset {
            let d = c3d.d1(last_par)?;
            if !a_comp_curve.add(&segment(d.p, Dir::from_vec(d.d1)?)?, precision::confusion(), false, true, 0)? {
                return Ok(());
            }
        }
        let c = a_comp_curve.bspline_curve().ok_or(Error::NullObject("BRepOffset_Inter2d::ExtentEdge"))?;
        let c: HCurve = Arc::new(Curve::BSpline(c.clone()));
        first_par = c.first_parameter();
        last_par = c.last_parameter();
        Builder.update_edge_curve(ne, Some(c), &Location::default(), precision::confusion())?;
    } else if c3d.is_periodic() {
        let mut delta = (c3d.period()? - (an_el - an_ef)) * 0.5;
        delta *= 0.95;
        first_par = an_ef - delta;
        last_par = an_el + delta;
    } else if c3d.is_closed() {
        last_par -= 0.05 * (last_par - first_par);
    }
    Builder.range(ne, first_par, last_par, false)?;
    Ok(())
}

/// `UpdateVertex`: when the vertex is an end of the edge `oe` and lies at the same parameter on the longer edge `ne`,
/// it gets that parameter there.
pub fn update_vertex(v: &Vertex, oe: &Edge, ne: &Edge, tol_conf: f64) -> Result<bool> {
    let oc = BRepAdaptorCurve::new(oe)?;
    let nc = BRepAdaptorCurve::new(ne)?;
    let par_tol = precision::p_confusion();
    let (nf, nl) = (nc.first_parameter(), nc.last_parameter());
    let p = bt::try_pnt(v)?;
    let mut u = None;
    for par in [oc.first_parameter(), oc.last_parameter()] {
        if p.distance(&oc.d0(par)?) < tol_conf
            && par >= nf + par_tol
            && par <= nl + par_tol
            && p.distance(&nc.d0(par)?) < tol_conf
        {
            u = Some(par);
        }
    }
    if let Some(u) = u {
        Builder.update_vertex_on_edge(&v.oriented(Orientation::Internal), u, ne, bt::tolerance_edge(ne))?;
    }
    Ok(u.is_some())
}

/// `BRepOffset_Inter2d::Compute`: intersects the edges of the face `f` in the AsDes with each other, when one of them is
/// in `new_edges` and one not an edge of the face now. `the_edge_int_edges`: pairs that were intersected before.
pub fn compute(
    as_des: &HAsDes,
    f: &Face,
    new_edges: &IndexedMapOfShape,
    tol: f64,
    the_edge_int_edges: &DataMapOfShapeListOfShape,
    the_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<()> {
    let mut edges_of_face = MapOfShape::new();
    for e in Explorer::find(f, ShapeEnum::Edge) {
        edges_of_face.add(&e);
    }
    let le = as_des.descendant(f);
    let ba_surf = BRepAdaptorSurface::new(f, true)?;
    let f_forward = f.oriented(Orientation::Forward);
    for (i, x1) in le.iter().enumerate() {
        let e1 = topods::edge(x1)?;
        // The edges that were intersected with e1, and with one of those.
        let done = the_edge_int_edges.seek(&e1).map(Vec::as_slice).unwrap_or_default();
        for x2 in &le[..i] {
            let e2 = topods::edge(x2)?;
            let to_intersect = !done.iter().any(|x| {
                e2.is_same(x) || the_edge_int_edges.seek(x).is_some_and(|l| l.iter().any(|x| e2.is_same(x)))
            });
            if to_intersect
                && (!edges_of_face.contains(&e1) || !edges_of_face.contains(&e2))
                && (new_edges.contains(&e1) || new_edges.contains(&e2))
            {
                edge_inter(&f_forward, &ba_surf, &e1, &e2, as_des, tol, true, the_dmvv)?;
            }
        }
    }
    Ok(())
}

/// The face made from `ofi`, or what it was enlarged to.
fn enlarged_face(ofi: &Offset, mes: &DataMapOfShapeShape) -> Result<Face> {
    match mes.seek(ofi.face()) {
        Some(f) => Ok(topods::face(f)?),
        None => Ok(ofi.face().clone()),
    }
}

/// Calls `visit` with each edge of the wire `w` and the next one, round the wire. An edge that follows itself is left
/// out.
fn for_each_corner(w: &Shape, fi: &Face, mut visit: impl FnMut(&Edge, &Edge) -> Result<()>) -> Result<()> {
    let a_local_wire = topods::wire(&w.oriented(Orientation::Forward))?;
    let mut wexp = WireExplorer::with_face(&a_local_wire, &fi.oriented(Orientation::Forward))?;
    if !wexp.more() {
        return Ok(());
    }
    let first_e = wexp.current().clone();
    let mut cur_e = first_e.clone();
    let mut end = false;
    while !end {
        occt_parallel::tick();
        wexp.next()?;
        let next_e = if wexp.more() {
            wexp.current().clone()
        } else {
            end = true;
            first_e.clone()
        };
        if cur_e.is_same(&next_e) {
            continue;
        }
        visit(&cur_e, &next_e)?;
        cur_e = next_e;
    }
    Ok(())
}

/// `BRepOffset_Inter2d::ConnexIntByInt`: at each corner of the face `fi`, intersects the edges that take the place of
/// the two edges there in the offset face `ofi`. An edge whose offset is not cut by another face is made longer first
/// (`mes`). `build`: edges and vertices, and the edges at their place. The vertices go into `as_des2d`. False when an
/// edge could not be made longer.
pub fn connex_int_by_int(
    fi: &Face,
    ofi: &mut Offset,
    mes: &mut DataMapOfShapeShape,
    build: &DataMapOfShapeShape,
    the_as_des: &HAsDes,
    as_des2d: &HAsDes,
    offset: f64,
    tol: f64,
    analyse: &Analyse,
    faces_with_verts: &mut IndexedMapOfShape,
    the_image_vv: &mut Image,
    the_edge_int_edges: &mut DataMapOfShapeListOfShape,
    the_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<bool> {
    // Make edges longer beside those that are built.
    let mut mve = DataMapOfShapeListOfShape::new();
    tool::map_vertex_edges(fi, &mut mve)?;
    for (_, l) in mve.iter() {
        if !l.iter().any(|e| build.is_bound(e)) {
            continue;
        }
        for x in l {
            let ei = topods::edge(x)?;
            if !matches!(ei.orientation(), Orientation::Forward | Orientation::Reversed) {
                continue;
            }
            let oe = topods::edge(&ofi.generated(&ei)?)?;
            if !mes.is_bound(&oe) && !build.is_bound(&ei) {
                let (done, ne) = extent_edge(&oe, offset)?;
                if !done {
                    return Ok(false);
                }
                mes.bind(&oe, ne.into_shape());
            }
        }
    }

    let fio = enlarged_face(ofi, mes)?;
    let ba_surf = BRepAdaptorSurface::new(&fio, true)?;
    let built = |e: &Shape| -> Result<Option<Vec<Shape>>> {
        let Some(ne) = build.seek(e) else {
            return Ok(None);
        };
        let mut seq = Vec::new();
        get_edges_oriented_in_face(ne, &fio, the_as_des, &mut seq)?;
        Ok(Some(seq))
    };
    for w in Explorer::find(&fi.oriented(Orientation::Forward), ShapeEnum::Wire) {
        for_each_corner(&w, fi, |cur_e, next_e| {
            let vref = common_vertex(cur_e, next_e);
            let cur_e = analyse.edge_replacement(fi, cur_e)?;
            let next_e = analyse.edge_replacement(fi, next_e)?;
            let ceo = topods::edge(&ofi.generated(&cur_e)?)?;
            let neo = topods::edge(&ofi.generated(&next_e)?)?;

            // The two edges to intersect, and the orientations of the common vertex in them.
            use Orientation::{Forward, Reversed};
            const NAME: &str = "BRepOffset_Inter2d::ConnexIntByInt";
            let first = |l: &[Shape]| l.first().cloned().ok_or(Error::NoSuchObject(NAME));
            let last = |l: &[Shape]| l.last().cloned().ok_or(Error::NoSuchObject(NAME));
            let both = if build.is_bound(&cur_e) && build.is_bound(&next_e) {
                match (built(&cur_e)?, built(&next_e)?) {
                    (Some(ne1), Some(ne2)) => Some((last(&ne1)?, first(&ne2)?, Reversed, Forward)),
                    _ => None,
                }
            } else if let (true, Some(ne2)) = (build.is_bound(&cur_e), mes.seek(&neo)) {
                let ne1 = built(&cur_e)?.unwrap_or_default();
                Some((last(&ne1)?, ne2.oriented(next_e.orientation()), Reversed, Forward))
            } else if let (true, Some(ne2)) = (build.is_bound(&next_e), mes.seek(&ceo)) {
                let ne1 = built(&next_e)?.unwrap_or_default();
                Some((first(&ne1)?, ne2.oriented(cur_e.orientation()), Forward, Reversed))
            } else {
                None
            };
            if let Some((a_e1, a_e2, mut an_or1, mut an_or2)) = both {
                let (a_e1, a_e2) = (topods::edge(&a_e1)?, topods::edge(&a_e2)?);
                if a_e1.orientation() == Reversed {
                    an_or1 = an_or1.reverse();
                }
                if a_e2.orientation() == Reversed {
                    an_or2 = an_or2.reverse();
                }
                ref_edge_inter(
                    &fio,
                    &ba_surf,
                    &a_e1,
                    &a_e2,
                    an_or1,
                    an_or2,
                    as_des2d,
                    tol,
                    true,
                    &vref,
                    the_image_vv,
                    the_dmvv,
                )?;
                the_edge_int_edges.bound_or_default(&a_e1).push(a_e2.as_shape().clone());
                the_edge_int_edges.bound_or_default(&a_e2).push(a_e1.as_shape().clone());
                // Edges were built from the common vertex too.
                if build.is_bound(&vref) {
                    faces_with_verts.add(fi);
                }
            } else {
                let v = common_vertex(&ceo, &neo);
                if !v.is_null() {
                    for oe in [&ceo, &neo] {
                        if let Some(ne) = mes.seek(oe) {
                            update_vertex(&v, oe, &topods::edge(ne)?, tol)?;
                            as_des2d.add(ne, &v);
                        }
                    }
                }
            }
            Ok(())
        })?;
    }
    Ok(true)
}

/// `BRepOffset_Inter2d::ConnexIntByIntInVert`: intersects the edges built from the vertices of the face `fi` with those
/// at the corner, and with each other. The arguments are those of `connex_int_by_int`.
pub fn connex_int_by_int_in_vert(
    fi: &Face,
    ofi: &mut Offset,
    mes: &mut DataMapOfShapeShape,
    build: &DataMapOfShapeShape,
    as_des: &HAsDes,
    as_des2d: &HAsDes,
    tol: f64,
    analyse: &Analyse,
    the_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<()> {
    let fio = enlarged_face(ofi, mes)?;
    let mut a_me = MapOfShape::new();
    for e in as_des.descendant(&fio) {
        a_me.add(&e);
    }
    let ba_surf = BRepAdaptorSurface::new(&fio, true)?;
    for w in Explorer::find(&fi.oriented(Orientation::Forward), ShapeEnum::Wire) {
        for_each_corner(&w, fi, |cur_e, next_e| {
            let vref = common_vertex(cur_e, next_e);
            let Some(ne3) = build.seek(&vref) else {
                return Ok(());
            };
            let cur_e = analyse.edge_replacement(fi, cur_e)?;
            let next_e = analyse.edge_replacement(fi, next_e)?;
            let ceo = ofi.generated(&cur_e)?;
            let neo = ofi.generated(&next_e)?;
            let (ne1, ne2) = match (build.seek(&cur_e), build.seek(&next_e)) {
                (Some(ne1), Some(ne2)) => (ne1, ne2),
                (Some(ne1), None) => match mes.seek(&neo) {
                    Some(ne2) => (ne1, ne2),
                    None => return Ok(()),
                },
                (None, Some(ne1)) => match mes.seek(&ceo) {
                    Some(ne2) => (ne1, ne2),
                    None => return Ok(()),
                },
                (None, None) => return Ok(()),
            };
            let inter = |e: &Shape, a_e3: &Edge, the_dmvv: &mut _| {
                ref_edge_inter(
                    &fio,
                    &ba_surf,
                    &topods::edge(e)?,
                    a_e3,
                    Orientation::External,
                    Orientation::External,
                    as_des2d,
                    tol,
                    true,
                    &vref,
                    &mut Image::new(),
                    the_dmvv,
                )
            };
            let at_vertex: Vec<Shape> = Explorer::find(ne3, ShapeEnum::Edge).collect();
            for x in &at_vertex {
                if !a_me.contains(x) {
                    continue;
                }
                let a_e3 = topods::edge(x)?;
                for ne in [ne1, ne2] {
                    for a_e in Explorer::find(ne, ShapeEnum::Edge) {
                        if inter(&a_e, &a_e3, the_dmvv)? {
                            // The edges coincide: cut this one at the same vertices.
                            store_vertices(&a_e3, &as_des2d.descendant(&a_e), tol, true, as_des2d, the_dmvv)?;
                        }
                    }
                }
                let from = at_vertex.iter().position(|y| a_e3.is_same(y)).map_or(at_vertex.len(), |i| i + 1);
                for a_e3_next in &at_vertex[from..] {
                    if a_me.contains(a_e3_next) {
                        inter(a_e3_next, &a_e3, the_dmvv)?;
                    }
                }
            }
            Ok(())
        })?;
    }
    Ok(())
}

/// `MakeChain`: the vertices that hang together with `the_v`, those that are not in `the_m_done` yet. C++ calls itself
/// for each vertex; here a list of open vertices gives the same order.
pub fn make_chain(
    the_v: &Shape,
    the_dmvv: &IndexedDataMapOfShapeListOfShape,
    the_m_done: &mut MapOfShape,
    the_chain: &mut Vec<Shape>,
) {
    let mut open = vec![the_v];
    while let Some(v) = open.pop() {
        occt_parallel::tick();
        if the_m_done.add(v) {
            the_chain.push(v.clone());
            if let Some(l) = the_dmvv.seek(v) {
                open.extend(l.iter().rev());
            }
        }
    }
}

/// `BRepOffset_Inter2d::FuseVertices`: makes one vertex of those that lie on each other. False when one has no parameter
/// on its edge.
pub fn fuse_vertices(
    the_dmvv: &IndexedDataMapOfShapeListOfShape,
    the_as_des: &HAsDes,
    the_image_vv: &mut Image,
) -> Result<bool> {
    let mut a_mv_done = MapOfShape::new();
    for a_v in the_dmvv.keys() {
        let mut a_lv_chain = Vec::new();
        make_chain(a_v, the_dmvv, &mut a_mv_done, &mut a_lv_chain);
        if a_lv_chain.len() < 2 {
            continue;
        }
        let vertices = a_lv_chain.iter().map(topods::vertex).collect::<occt_topo::Result<Vec<_>>>()?;
        let a_v_new = AlgoTools::make_vertex(&vertices).ok_or(Error::NullObject("BOPTools_AlgoTools::MakeVertex"))?;
        let a_v_new_int = a_v_new.oriented(Orientation::Internal);
        for a_v_old in &vertices {
            let a_v_old_int = a_v_old.oriented(Orientation::Internal);
            for a_e in the_as_des.ascendant(a_v_old) {
                let a_e = topods::edge(&a_e)?;
                let a_tol_e = bt::tolerance_edge(&a_e);
                let Some(a_t) = bt::parameter_opt(&a_v_old_int, &a_e) else {
                    return Ok(false);
                };
                Builder.update_vertex_on_edge(&a_v_new_int, a_t, &a_e, a_tol_e)?;
            }
            the_as_des.replace(a_v_old, &a_v_new);
            if the_image_vv.is_image(a_v_old) {
                let a_pro_vertex = the_image_vv.image_from(a_v_old)?.clone();
                the_image_vv.add(&a_pro_vertex, &a_v_new.oriented(Orientation::Forward))?;
            }
        }
    }
    Ok(true)
}
