// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepFill_TrimShellCorner`: two pieces of a pipe that meet at a corner of the path are cut against each other.

use std::f64::consts::PI;

use occt_bopds::bopalgo::pave_filler::PaveFiller;
use occt_bopds::bopds::ds::DS;
use occt_bopds::bopds::pave::Pave;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, SurfaceAdaptor};
use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder2::gcpnts::uniform_abscissa::UniformAbscissa;
use occt_brepbuilder2::reshape::ReShape;
use occt_brepextrema::ExtCC;
use occt_geomfill::geomlib::axe_of_inertia;
use occt_gp::precision::{confusion, square_confusion};
use occt_gp::{Ax1, Ax2, Ax3, Dir, Pln, Pnt, Pnt2d, Vec3};
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_inttools::tools::Tools as IntTools;
use occt_shapefix::edge::ShapeFixEdge;
use occt_topo::brep::tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::top_tools::{IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, MapOfShape};
use occt_topo::topods::{self, Builder, Edge, Face, Shape, Vertex, Wire};

use crate::enums::TransitionStyle;
use crate::helpers::{GcBRepCurve, bound, children, point, vertex_tolerance};
use crate::sweep::ShapeGrid;
use crate::{Error, Result};

type Hist = IndexedDataMapOfShape<Vec<Shape>>;

fn compound(edges: &[Shape]) -> Result<Shape> {
    let c = Builder.make_compound();
    for e in edges {
        Builder.add(c.as_shape(), e)?;
    }
    Ok(c.into_shape())
}

fn edges_at_vertices(edges: &[Shape]) -> Result<IndexedDataMapOfShapeListOfShape> {
    let mut m = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(&compound(edges)?, ShapeEnum::Vertex, ShapeEnum::Edge, &mut m);
    Ok(m)
}

fn edges_of(s: &Shape) -> Vec<Shape> {
    let mut v = Vec::new();
    let mut exp = Explorer::new(s, ShapeEnum::Edge, ShapeEnum::Shape);
    while exp.more() {
        occt_parallel::tick();
        v.push(exp.current().clone());
        exp.next();
    }
    v
}

/// `BRep_Builder::Remove`: the first that is the same with the same orientation.
fn remove(from: &mut Vec<Shape>, e: &Shape) {
    if let Some(i) = from.iter().position(|x| x.is_equal(e)) {
        from.remove(i);
    }
}

/// `RemoveEdges`
fn without(edges: &[Shape], but: &[Shape]) -> Vec<Shape> {
    edges.iter().filter(|e| !but.iter().any(|b| e.is_same(b))).cloned().collect()
}

fn pcurve(e: &Edge, f: &Face) -> Result<(HCurve2d, f64, f64)> {
    let (c, first, last, _) = tool::curve_on_surface(e, f);
    Ok((c.ok_or(Error::NullObject("BRepFill_TrimShellCorner: an edge without a 2D curve"))?, first, last))
}

/// What a tolerance is in the parameters of the surface, the larger of both ways.
fn resolution(s: &SurfaceAdaptor, tol: f64) -> Result<f64> {
    let u = s.u_resolution(tol)?;
    let v = s.v_resolution(tol)?;
    Ok(if u > v { u } else { v })
}

/// `BOPDS_DS::Shape`. OCCT reads before its array when the booleans do not know a shape, whose index is -1 then.
fn shape_at(ds: &DS, index: i32) -> Result<&Shape> {
    if !(0..ds.nb_shapes() as i32).contains(&index) {
        return Err(Error::OutOfRange("BRepFill_TrimShellCorner: a shape that the booleans do not know"));
    }
    Ok(ds.shape(index))
}

fn first_of(hist: &Hist, s: &Shape) -> Option<Shape> {
    hist.seek(s).and_then(|l| l.first()).cloned()
}

pub struct TrimShellCorner {
    my_transition: TransitionStyle,
    my_axe_of_bis_plane: Ax2,
    my_int_point_cross_dir: Vec3,
    my_faces: ShapeGrid,
    my_bounds: ShapeGrid,
    my_u_edges: ShapeGrid,
    my_v_edges: Vec<Shape>,
    my_done: bool,
    my_hist_map: Hist,
}

/// A vertex where two edges cross, and the parameters there.
#[derive(Default)]
struct Common {
    found: bool,
    vertex: Vertex,
    param1: f64,
    param2: f64,
}

impl TrimShellCorner {
    /// `faces` and `u_edges` hold the piece before the corner in column 1 and the one after it in column 2, `bounds` the
    /// edges of the section there, `v_edges` the edges that the history knows them by.
    pub fn new(
        faces: ShapeGrid,
        transition: TransitionStyle,
        axe_of_bis_plane: Ax2,
        int_point_cross_dir: Vec3,
        bounds: ShapeGrid,
        u_edges: ShapeGrid,
        v_edges: Vec<Shape>,
    ) -> Self {
        Self {
            my_transition: transition,
            my_axe_of_bis_plane: axe_of_bis_plane,
            my_int_point_cross_dir: int_point_cross_dir,
            my_faces: faces,
            my_bounds: bounds,
            my_u_edges: u_edges,
            my_v_edges: v_edges,
            my_done: false,
            my_hist_map: Hist::new(),
        }
    }

    pub fn is_done(&self) -> bool {
        self.my_done
    }

    pub fn modified(&self, s: &Shape) -> &[Shape] {
        self.my_hist_map.seek(s).map_or(&[], Vec::as_slice)
    }

    pub fn perform(&mut self) -> Result<()> {
        self.my_done = false;
        self.my_hist_map.clear();
        if self.my_faces.nb_cols() != 2 {
            return Ok(());
        }
        let mut shells = Vec::new();
        let mut max_tol: f64 = 0.0;
        for jj in 1..=2 {
            let shell = Builder.make_shell();
            for ii in 1..=self.my_faces.nb_rows() {
                Builder.add(shell.as_shape(), self.my_faces.get(ii, jj))?;
            }
            shell.set_closed(tool::is_closed(shell.as_shape()));
            let mut exp = Explorer::new(shell.as_shape(), ShapeEnum::Vertex, ShapeEnum::Shape);
            while exp.more() {
                occt_parallel::tick();
                max_tol = max_tol.max(vertex_tolerance(&topods::vertex(exp.current())?)?);
                exp.next();
            }
            shells.push(shell.into_shape());
        }

        let mut pf = PaveFiller::as_occt();
        pf.set_arguments(shells);
        if max_tol < 1.005 * confusion() {
            pf.set_fuzzy_value(pf.fuzzy_value().max(4.0 * confusion()));
        }
        pf.perform();
        if pf.has_errors() {
            return Ok(());
        }
        let ds = pf.ds();
        self.split_u_edges(ds)?;

        for ii in 1..=self.my_faces.nb_rows() {
            let index1 = ds.index(self.my_faces.get(ii, 1));
            let index2 = ds.index(self.my_faces.get(ii, 2));
            if index1 == -1 || index2 == -1 {
                continue;
            }
            for (i, ff) in ds.interf_ff().iter().enumerate() {
                let (n1, n2) = ff.indices();
                if ff.points().is_empty() && ff.curves().is_empty() && !ds.has_interf_sub_shapes(n1, n2) {
                    continue;
                }
                if n1 == index1 && n2 == index2 {
                    let has_sec = ff.curves().iter().any(|c| !c.pave_blocks().is_empty());
                    let ok = if has_sec {
                        self.make_faces_sec(ii, ds, index1, index2, i)?
                    } else {
                        self.make_faces_non_sec(ii, ds, index1, index2)?
                    };
                    if !ok {
                        self.my_hist_map.clear();
                        return Ok(());
                    }
                    break;
                }
            }
        }
        self.my_done = true;
        Ok(())
    }

    /// Cuts the edges along the path where the two pieces' edges cross.
    fn split_u_edges(&mut self, ds: &DS) -> Result<()> {
        let bb = Builder;
        for row in 1..=self.my_u_edges.nb_rows() {
            let s1 = self.my_u_edges.get(row, 1).clone();
            let s2 = self.my_u_edges.get(row, 2).clone();
            if self.my_hist_map.contains(&s1) || self.my_hist_map.contains(&s2) {
                continue;
            }
            let (e1, e2) = (topods::edge(&s1)?, topods::edge(&s2)?);
            let mut c = find_common_vertex(ds, ds.index(&s1), ds.index(&s2), &self.my_int_point_cross_dir)?;
            if !c.found {
                // Perhaps their ends became one vertex.
                let v1 = top_exp::last_vertex(&e1, false);
                let v2 = top_exp::first_vertex(&e2, false);
                let i1 = ds.index(v1.as_shape());
                let i2 = ds.index(v2.as_shape());
                for vv in ds.interf_vv() {
                    let same = (i1 == vv.index1() && i2 == vv.index2()) || (i1 == vv.index2() && i2 == vv.index1());
                    if same && vv.has_index_new() {
                        c.vertex = topods::vertex(shape_at(ds, vv.index_new())?)?;
                        c.found = true;
                        c.param1 = tool::parameter(&v1, &e1)?;
                        c.param2 = tool::parameter(&v2, &e2)?;
                        break;
                    }
                }
            }
            if !c.found {
                continue;
            }
            let new_e1 = e1.empty_copied().oriented(Orientation::Forward);
            let (v1, _) = top_exp::vertices(&e1, false);
            bb.add(new_e1.as_shape(), v1.oriented(Orientation::Forward).as_shape())?;
            bb.add(new_e1.as_shape(), c.vertex.oriented(Orientation::Reversed).as_shape())?;
            bb.range(&new_e1, tool::range(&e1).0, c.param1, false)?;

            let new_e2 = e2.empty_copied().oriented(Orientation::Forward);
            let (_, v2) = top_exp::vertices(&e2, false);
            bb.add(new_e2.as_shape(), c.vertex.oriented(Orientation::Forward).as_shape())?;
            bb.add(new_e2.as_shape(), v2.as_shape())?;
            bb.range(&new_e2, c.param2, tool::range(&e2).1, false)?;

            bound(&mut self.my_hist_map, &s1).push(new_e1.into_shape());
            bound(&mut self.my_hist_map, &s2).push(new_e2.into_shape());
        }
        Ok(())
    }

    /// Writes down what became of the face and of its edges.
    fn store(&mut self, sub: &ReShape, face: &Shape, orientation: Orientation) -> Result<()> {
        let new_face = sub.value(face).oriented(orientation);
        bound(&mut self.my_hist_map, face).push(new_face);
        for e in edges_of(face) {
            let v = sub.value(&e);
            if v.is_null() || v.is_same(&e) || self.my_hist_map.contains(&e) {
                continue;
            }
            *bound(&mut self.my_hist_map, &e) = edges_of(&v);
        }
        Ok(())
    }

    /// The faces do not cross.
    fn make_faces_non_sec(&mut self, index: usize, ds: &DS, face_index1: i32, face_index2: i32) -> Result<bool> {
        let bb = Builder;
        let bounds = [topods::edge(self.my_bounds.get(index, 1))?, topods::edge(self.my_bounds.get(index, 2))?];
        let bound_index = [ds.index(bounds[0].as_shape()), ds.index(bounds[1].as_shape())];
        let common = find_common_vertex(ds, bound_index[0], bound_index[1], &self.my_int_point_cross_dir)?;
        let mut sub = ReShape::new();

        // The vertices that the edges along the path share now.
        let mut common_vertices: Vec<Vertex> = Vec::new();
        let mut common_flag = 0;
        for ueit in 1..=2 {
            let row = index + ueit - 1;
            let s1 = self.my_u_edges.get(row, 1);
            let s2 = self.my_u_edges.get(row, 2);
            let ue1 = first_of(&self.my_hist_map, s1).unwrap_or_else(|| s1.clone());
            let ue2 = first_of(&self.my_hist_map, s2).unwrap_or_else(|| s2.clone());
            for (s, ue) in [(s1, &ue1), (s2, &ue2)] {
                if !s.is_same(ue) {
                    sub.replace(&s.oriented(Orientation::Forward), &ue.oriented(Orientation::Forward));
                }
            }
            let v1 = top_exp::last_vertex(&topods::edge(&ue1)?, false);
            let v2 = top_exp::first_vertex(&topods::edge(&ue2)?, false);
            if v1.is_same(v2.as_shape()) {
                common_flag = if common_flag == 0 { ueit } else { 3 };
                common_vertices.push(v1);
            }
        }

        let mut new_edge: Option<Edge> = None;
        if common.found {
            if common_vertices.len() != 1 {
                return Ok(false);
            }
            let (a, b) = if common_flag == 1 { (&common_vertices[0], &common.vertex) } else { (&common.vertex, &common_vertices[0]) };
            new_edge = Some(MakeEdge::from_vertices(a, b)?.edge()?.clone());
        }
        if common_vertices.len() == 2 {
            new_edge = Some(MakeEdge::from_vertices(&common_vertices[0], &common_vertices[1])?.edge()?.clone());
        }

        for fit in 0..2 {
            let mut parts = Vec::new();
            let mut avoid = MapOfShape::new();
            for row in [index, index + 1] {
                let s = self.my_u_edges.get(row, fit + 1);
                let ue = topods::edge(&first_of(&self.my_hist_map, s).unwrap_or_else(|| s.clone()))?;
                let v = if fit == 0 { top_exp::first_vertex(&ue, false) } else { top_exp::last_vertex(&ue, false) };
                avoid.add(v.as_shape());
                parts.push(ue.into_shape());
            }
            if let Some(e) = &new_edge {
                parts.push(e.as_shape().clone());
                bound(&mut self.my_hist_map, &self.my_v_edges[index - 1]).push(e.as_shape().clone());
            }
            let alone: Vec<Shape> = edges_at_vertices(&parts)?
                .iter()
                .filter(|(v, l)| !avoid.contains(v) && l.len() < 2)
                .map(|(v, _)| v.clone())
                .collect();
            if !alone.is_empty() && alone.len() != 2 {
                return Ok(false);
            }

            let face = shape_at(ds, if fit == 0 { face_index1 } else { face_index2 })?.clone();
            let face_ori = face.orientation();
            let face = face.oriented(Orientation::Forward);
            if let Some(e) = &mut new_edge {
                // The new edge runs as the edge of the section does.
                *e = e.oriented(Orientation::Forward);
                let p1 = point(&top_exp::first_vertex(e, false))?;
                let p2 = point(&top_exp::last_vertex(e, false))?;
                let r1 = point(&top_exp::first_vertex(&bounds[fit], false))?;
                let r2 = point(&top_exp::last_vertex(&bounds[fit], false))?;
                if p1.distance(&r1) > p1.distance(&r2) && p2.distance(&r2) > p2.distance(&r1) {
                    *e = e.reversed();
                }
                ShapeFixEdge::new().fix_add_pcurve_face(e, &topods::face(&face)?, false, 0.0)?;
            }

            let mut ordered: Vec<Shape> = Vec::new();
            if !alone.is_empty() {
                let mut paves = Vec::new();
                ds.paves(bound_index[fit], &mut paves);
                let param = |v: &Shape| paves.iter().find(|p| shape_at(ds, p.index()).is_ok_and(|s| s.is_same(v))).map(Pave::parameter);
                let (Some(mut param1), Some(mut param2)) = (param(&alone[0]), param(&alone[1])) else { return Ok(false) };
                let (mut v1, mut v2) = (&alone[0], &alone[1]);
                if !(param1 < param2) {
                    std::mem::swap(&mut v1, &mut v2);
                    std::mem::swap(&mut param1, &mut param2);
                }
                let new_bound = bounds[fit].empty_copied();
                bb.add(new_bound.as_shape(), &v1.oriented(Orientation::Forward))?;
                bb.add(new_bound.as_shape(), &v2.oriented(Orientation::Reversed))?;
                bb.range(&new_bound, param1, param2, false)?;
                ordered.push(new_bound.oriented(Orientation::Forward).into_shape());
                if let Some(e) = &new_edge {
                    if children(e.as_shape()).iter().any(|v| v2.is_same(v)) {
                        ordered.push(e.as_shape().clone());
                    } else {
                        ordered.insert(0, e.as_shape().clone());
                    }
                }
            } else if let Some(e) = &new_edge {
                ordered.push(e.as_shape().clone());
            }
            if !ordered.is_empty() {
                let w = Builder.make_wire();
                for e in &ordered {
                    bb.add(w.as_shape(), e)?;
                }
                sub.replace(bounds[fit].oriented(Orientation::Forward).as_shape(), w.as_shape());
            }
            sub.apply(&face, ShapeEnum::Shape)?;
            self.store(&sub, &face, face_ori)?;
        }
        Ok(true)
    }

    /// The faces cross: their section takes the place of the edges at the corner.
    fn make_faces_sec(&mut self, index: usize, ds: &DS, face_index1: i32, face_index2: i32, ff_index: usize) -> Result<bool> {
        let mut sec_edges: Vec<Shape> = Vec::new();
        for c in ds.interf_ff()[ff_index].curves() {
            for pb in c.pave_blocks() {
                sec_edges.push(shape_at(ds, pb.borrow().edge())?.clone());
            }
        }
        let u = |row: usize, col: usize| ds.index(self.my_u_edges.get(row, col));
        let first = find_common_vertex(ds, u(index, 1), u(index, 2), &self.my_int_point_cross_dir)?;
        let last = find_common_vertex(ds, u(index + 1, 1), u(index + 1, 2), &self.my_int_point_cross_dir)?;
        if let Some(w) = self.choose_section(&sec_edges, &first.vertex, &last.vertex)? {
            sec_edges = edges_of(&w);
            bound(&mut self.my_hist_map, &self.my_v_edges[index - 1]).push(w);
        }

        let mut sub = ReShape::new();
        for fit in 0..2 {
            let face = topods::face(shape_at(ds, if fit == 0 { face_index1 } else { face_index2 })?)?;
            let bound_edge = topods::edge(self.my_bounds.get(index, fit + 1))?;
            let bound_index = ds.index(bound_edge.as_shape());
            shape_at(ds, bound_index)?;
            let b = BoundOnFace { ds, face: face.oriented(Orientation::Forward), rank: fit, index: bound_index, edge: bound_edge };
            let Some([ue1_old, ue2_old]) = self.get_u_edges(index, fit, &b)? else { return Ok(false) };
            let mut ue_new = Vec::new();
            for ue in [&ue1_old, &ue2_old] {
                let e = first_of(&self.my_hist_map, ue.as_shape()).map_or_else(|| ue.as_shape().clone(), |e| e.oriented(ue.orientation()));
                if !ue.is_same(&e) {
                    sub.replace(ue.oriented(Orientation::Forward).as_shape(), &e.oriented(Orientation::Forward));
                }
                ue_new.push(topods::edge(&e)?);
            }

            let Some(start) = b.find_from_u_edge(&ue1_old, &ue2_old, &ue_new[0], &ue_new[1], &sec_edges, &self.my_hist_map)? else {
                return Ok(false);
            };
            let Some((more, is_section_found)) = b.find_from_v_edge(&start, &ue2_old, &self.my_hist_map)? else { return Ok(false) };
            let mut wire_edges = start.wire_edges;
            if !is_section_found && wire_edges.is_empty() {
                return Ok(false);
            }
            wire_edges.extend(more);
            if !wire_edges.is_empty() {
                let w = Builder.make_wire();
                for e in wire_edges.iter().filter(|e| !b.edge.is_same(e)) {
                    Builder.add(w.as_shape(), e)?;
                }
                sub.replace(b.edge.oriented(Orientation::Forward).as_shape(), w.as_shape());
            }
            sub.apply(face.as_shape(), ShapeEnum::Shape)?;
            self.store(&sub, face.as_shape(), face.orientation())?;
        }
        Ok(true)
    }

    /// The two edges along the path at the ends of a face, the one first that the edge of the section starts from.
    fn get_u_edges(&self, index: usize, rank: usize, b: &BoundOnFace) -> Result<Option<[Edge; 2]>> {
        let ue1 = self.my_u_edges.get(index, rank + 1);
        let ue2 = self.my_u_edges.get(index + 1, rank + 1);
        let mut e1 = Edge::default();
        let mut e2 = Edge::default();
        for e in edges_of(b.face.as_shape()) {
            if e1.is_null() && ue1.is_same(&e) {
                e1 = topods::edge(&e)?;
            } else if e2.is_null() && ue2.is_same(&e) {
                e2 = topods::edge(&e)?;
            }
        }
        if e1.is_null() || e2.is_null() {
            return Ok(None);
        }
        let (Some(c1), f, l, _) = tool::curve_on_surface(&e1, &b.face) else { return Ok(None) };
        let pu1 = c1.value(if rank == 0 { l } else { f })?;
        let (Some(c2), _, _, _) = tool::curve_on_surface(&b.edge, &b.face) else { return Ok(None) };
        let pf = c2.value(tool::range(&b.edge).0)?;
        let v = if rank == 0 { top_exp::last_vertex(&e1, false) } else { top_exp::first_vertex(&e1, false) };
        let s = BRepAdaptorSurface::new(&b.face, false)?.to_surface();
        if pf.distance(&pu1) > s.u_resolution(vertex_tolerance(&v)?)? {
            std::mem::swap(&mut e1, &mut e2);
        }
        Ok(Some([e1, e2]))
    }

    /// The part of the section that belongs to the corner, as a wire.
    fn choose_section(&self, comp: &[Shape], first_vertex: &Vertex, last_vertex: &Vertex) -> Result<Option<Shape>> {
        let bb = Builder;
        let axis = self.my_axe_of_bis_plane.axis();
        let mut old = comp.to_vec();
        if self.my_transition == TransitionStyle::Right && !first_vertex.is_null() && !last_vertex.is_null() {
            // It goes from one known vertex to the other.
            let new_wire = bb.make_wire();
            let Some(first_edge) = find_edge_close_to_bisector_plane(first_vertex, &mut old, axis)? else { return Ok(None) };
            if old.is_empty() {
                old.extend(comp.first().cloned());
            }
            let Some(last_edge) = find_edge_close_to_bisector_plane(last_vertex, &mut old, axis)? else { return Ok(None) };
            bb.add(new_wire.as_shape(), first_edge.as_shape())?;
            if first_edge.is_same(last_edge.as_shape()) {
                return Ok(Some(new_wire.into_shape()));
            }
            if have_common_vertex(&first_edge, &last_edge, first_vertex, last_vertex) {
                bb.add(new_wire.as_shape(), last_edge.as_shape())?;
                return Ok(Some(new_wire.into_shape()));
            }
            let other_end = |e: &Edge, v: &Vertex| {
                let (v1, v2) = top_exp::vertices(e, false);
                if v.is_same(v1.as_shape()) { v2 } else { v1 }
            };
            let v1 = other_end(&first_edge, first_vertex);
            let v2 = other_end(&last_edge, last_vertex);
            if let Some(middle) = find_middle_edges(&v1, &v2, axis, &mut old)? {
                for e in &middle {
                    bb.add(new_wire.as_shape(), e.as_shape())?;
                }
                bb.add(new_wire.as_shape(), last_edge.as_shape())?;
                return Ok(Some(new_wire.into_shape()));
            }
            // Both edges end where they come nearest to each other, in one new vertex.
            let ext = ExtCC::new(&first_edge, &last_edge)?;
            if ext.is_done() && ext.nb_ext()? > 0 {
                let mut imin = 1;
                for i in 2..=ext.nb_ext()? {
                    if ext.square_distance(i)? < ext.square_distance(imin)? {
                        imin = i;
                    }
                }
                let min_dist = ext.square_distance(imin)?.sqrt();
                let mid = (ext.point_on_e1(imin)?.xyz() + ext.point_on_e2(imin)?.xyz()).divided(2.0);
                let v = bb.make_vertex(&Pnt::from_xyz(mid), confusion());
                bb.update_vertex_tol(&v, 1.001 * min_dist / 2.0)?;
                update_section_edge(&first_edge, first_vertex, &v, ext.parameter_on_e1(imin)?)?;
                update_section_edge(&last_edge, last_vertex, &v, ext.parameter_on_e2(imin)?)?;
                bb.add(new_wire.as_shape(), last_edge.as_shape())?;
            }
            return Ok(Some(new_wire.into_shape()));
        }

        // Join the edges to wires and take the one whose plane is nearest to the bisector plane.
        let grown = |w: &Wire, e: &Edge| -> Result<Wire> {
            let mut mw = MakeWire::new();
            mw.add_wire(w)?;
            mw.add_edge(e)?;
            Ok(mw.wire()?.clone())
        };
        let mut wires: Vec<Wire> = Vec::new();
        let mut an_error = false;
        while let Some(first_edge) = old.first().cloned() {
            occt_parallel::tick();
            let mut new_wire = MakeWire::from_edges(&[topods::edge(&first_edge)?])?.wire()?.clone();
            remove(&mut old, &first_edge);
            while !new_wire.closed() {
                occt_parallel::tick();
                let (v1, v2) = top_exp::wire_vertices(&new_wire);
                if v1.is_null() || v2.is_null() {
                    an_error = true;
                    break;
                }
                let ve = edges_at_vertices(&old)?;
                let at = [&v1, &v2].map(|v| ve.seek(v.as_shape()).cloned().unwrap_or_default());
                if at[0].is_empty() && at[1].is_empty() {
                    break;
                }
                let mut modified = false;
                for l in &at {
                    if l.len() == 1 {
                        new_wire = grown(&new_wire, &topods::edge(&l[0])?)?;
                        remove(&mut old, &l[0]);
                        modified = true;
                    }
                }
                if !modified {
                    let l = if at[0].is_empty() { &at[1] } else { &at[0] };
                    let mut best = &l[0];
                    let mut min_deviation = f64::MAX;
                    for e in l.iter() {
                        let (_, deviation) = average_plane(&grown(&new_wire, &topods::edge(e)?)?)?;
                        if deviation < min_deviation {
                            min_deviation = deviation;
                            best = e;
                        }
                    }
                    new_wire = grown(&new_wire, &topods::edge(best)?)?;
                    remove(&mut old, best);
                }
            }
            wires.push(new_wire);
            if an_error {
                break;
            }
        }
        if an_error || !old.is_empty() {
            return Ok(None);
        }
        if wires.len() == 1 {
            return Ok(Some(wires.remove(0).into_shape()));
        }
        let mut min_angle = f64::MAX;
        let mut res = Shape::default();
        for w in &wires {
            let (Some(pln), _) = average_plane(w)? else { continue };
            let mut angle = pln.axis().angle(axis);
            if angle > PI / 2.0 {
                angle = PI - angle;
            }
            if angle < min_angle {
                min_angle = angle;
                res = w.as_shape().clone();
            }
        }
        Ok(Some(res))
    }
}

/// `FindCommonVertex`: where two edges cross in the direction of the corner. The vertex is there too when the direction
/// is the other one.
fn find_common_vertex(ds: &DS, index1: i32, index2: i32, cross_direction: &Vec3) -> Result<Common> {
    let mut c = Common::default();
    let bc1 = BRepAdaptorCurve::new(&topods::edge(shape_at(ds, index1)?)?)?;
    let bc2 = BRepAdaptorCurve::new(&topods::edge(shape_at(ds, index2)?)?)?;
    for ee in ds.interf_ee() {
        let straight = index1 == ee.index1() && index2 == ee.index2();
        if !(straight || (index1 == ee.index2() && index2 == ee.index1())) || !ee.has_index_new() {
            continue;
        }
        let cp = ee.common_part();
        if cp.shape_type() != ShapeEnum::Vertex {
            continue;
        }
        c.vertex = topods::vertex(shape_at(ds, ee.index_new())?)?;
        let (p1, p2) = IntTools::vertex_parameters(cp);
        (c.param1, c.param2) = if index1 == ee.index1() { (p1, p2) } else { (p2, p1) };
        let d1 = bc1.d1(c.param1)?.d1;
        let d2 = bc2.d1(c.param2)?.d1;
        if Dir::from_vec(d1.crossed(&d2))?.dot(&Dir::from_vec(*cross_direction)?) > square_confusion() {
            c.found = true;
            break;
        }
    }
    Ok(c)
}

/// The plane of a wire, unless it runs along one line, and how far it leaves that plane.
fn average_plane(w: &Wire) -> Result<(Option<Pln>, f64)> {
    const N: i32 = 40;
    let mut pnts = Vec::new();
    for e in children(w.as_shape()) {
        let c = GcBRepCurve(BRepAdaptorCurve::new(&topods::edge(&e)?)?);
        let d = UniformAbscissa::with_nb_points_all(&c, N + 1, -1.0)?;
        for i in 1..=N {
            pnts.push(c.0.d0(d.parameter(i)?)?);
        }
    }
    let (axe, is_singular) = axe_of_inertia(&pnts, 1.0e-7)?;
    if is_singular {
        return Ok((None, -1.0));
    }
    let pln = Pln::new(Ax3::from_ax2(&axe));
    let max = pnts.iter().map(|p| pln.distance(p)).fold(0.0, |a, b| if b > a { b } else { a });
    Ok((Some(pln), max))
}

/// `FindEdgeCloseToBisectorPlane`: takes the edge at the vertex out of the list.
fn find_edge_close_to_bisector_plane(v: &Vertex, comp: &mut Vec<Shape>, axis: &Ax1) -> Result<Option<Edge>> {
    let map = edges_at_vertices(comp)?;
    let Some(edges) = map.seek(v.as_shape()) else { return Ok(None) };
    let mut min_edge = edges.first().cloned();
    if edges.len() != 1 {
        let mut min_angle = f64::MAX;
        min_edge = None;
        for e in edges {
            let edge = topods::edge(e)?;
            let w = Builder.make_wire();
            Builder.add(w.as_shape(), e)?;
            let angle = match average_plane(&w)?.0 {
                Some(pln) => {
                    let a = pln.axis().angle(axis);
                    if a > PI / 2.0 { PI - a } else { a }
                }
                None => {
                    // A straight edge: its angle with the plane.
                    let c = BRepAdaptorCurve::new(&edge)?;
                    let v = Vec3::from_points(&c.d0(c.first_parameter())?, &c.d0(c.last_parameter())?);
                    let a = Dir::from_vec(v)?.angle(axis.direction());
                    PI / 2.0 - if a > PI / 2.0 { PI - a } else { a }
                }
            };
            if angle < min_angle {
                min_angle = angle;
                min_edge = Some(e.clone());
            }
        }
    }
    let Some(e) = min_edge else { return Ok(None) };
    remove(comp, &e);
    Ok(Some(topods::edge(&e)?))
}

/// `FindMiddleEdges`: a way from one vertex to the other.
fn find_middle_edges(v1: &Vertex, v2: &Vertex, axis: &Ax1, comp: &mut Vec<Shape>) -> Result<Option<Vec<Edge>>> {
    let map = edges_at_vertices(comp)?;
    if !map.contains(v1.as_shape()) || !map.contains(v2.as_shape()) {
        return Ok(None);
    }
    let mut list = Vec::new();
    let mut cur = v1.clone();
    loop {
        occt_parallel::tick();
        let Some(e) = find_edge_close_to_bisector_plane(&cur, comp, axis)? else { return Ok(None) };
        let (a, b) = top_exp::vertices(&e, false);
        cur = if a.is_same(cur.as_shape()) { b } else { a };
        list.push(e);
        if cur.is_same(v2.as_shape()) {
            return Ok(Some(list));
        }
    }
}

/// Do the first and the last edge meet, elsewhere than where the section begins and ends when that is one vertex?
fn have_common_vertex(first: &Edge, last: &Edge, first_vertex: &Vertex, last_vertex: &Vertex) -> bool {
    if !first_vertex.is_same(last_vertex.as_shape()) {
        return top_exp::common_vertex(first, last).is_some();
    }
    let (v1, v2) = top_exp::vertices(first, false);
    let (v3, v4) = top_exp::vertices(last, false);
    let v = if v1.is_same(first_vertex.as_shape()) { v2 } else { v1 };
    v.is_same(v3.as_shape()) || v.is_same(v4.as_shape())
}

/// `UpdateSectionEdge`: the edge ends at `param` in `vertex`; the end in `const_vertex` stays.
fn update_section_edge(e: &Edge, const_vertex: &Vertex, vertex: &Vertex, param: f64) -> Result<()> {
    let bb = Builder;
    let e = e.oriented(Orientation::Forward);
    let (v1, v2) = top_exp::vertices(&e, false);
    let (mut fpar, mut lpar) = tool::range(&e);
    let (other, ori) = if const_vertex.is_same(v1.as_shape()) {
        lpar = param;
        (v2, Orientation::Reversed)
    } else {
        fpar = param;
        (v1, Orientation::Forward)
    };
    bb.range(&e, fpar, lpar, false)?;
    e.set_free(true);
    bb.remove(e.as_shape(), other.as_shape())?;
    bb.add(e.as_shape(), vertex.oriented(ori).as_shape())?;
    Ok(())
}

/// `FindVertex`: the end of a cut edge along the path at the corner.
fn find_vertex(e: &Edge, rank: usize, ds: &DS, hist: &Hist) -> Result<Option<(Vertex, Pave)>> {
    let Some(new_edge) = first_of(hist, e.as_shape()) else { return Ok(None) };
    let new_edge = topods::edge(&new_edge)?;
    let (f, l) = tool::range(&new_edge);
    let (v, param) =
        if rank == 0 { (top_exp::last_vertex(&new_edge, false), l) } else { (top_exp::first_vertex(&new_edge, false), f) };
    let mut index = ds.index(v.as_shape());
    if index == -1 {
        let new = ds.nb_source_shapes()..ds.nb_shapes();
        index = new.map(|i| i as i32).find(|&i| ds.shape(i).is_same(v.as_shape())).unwrap_or(-1);
    }
    Ok(Some((v, Pave::from(index, param))))
}

/// `FindNextEdge`: the edges on a way from one vertex to the other.
fn find_next_edge(first: &Vertex, last: &Vertex, map: &IndexedDataMapOfShapeListOfShape, avoid: &MapOfShape) -> Result<Option<Vec<Shape>>> {
    let mut cur = first.clone();
    let mut avoid = avoid.clone();
    let mut list = Vec::new();
    for _ in 0..map.extent() {
        let Some(edges) = map.seek(cur.as_shape()) else { break };
        let mut found = false;
        for e in edges {
            if avoid.contains(e) {
                continue;
            }
            let save = cur.clone();
            let (v1, v2) = top_exp::vertices(&topods::edge(e)?, false);
            if !cur.is_same(v1.as_shape()) {
                cur = v1;
            } else if !cur.is_same(v2.as_shape()) {
                cur = v2;
            }
            avoid.add(e);
            found = true;
            list.push(e.clone());
            if !cur.is_same(last.as_shape()) {
                match find_next_edge(&cur, last, map, &avoid)? {
                    None => {
                        list.clear();
                        cur = save;
                        continue;
                    }
                    Some(rest) => {
                        list.extend(rest);
                        return Ok(Some(list));
                    }
                }
            }
            break;
        }
        if cur.is_same(last.as_shape()) {
            break;
        }
        if !found {
            return Ok(None);
        }
    }
    Ok(cur.is_same(last.as_shape()).then_some(list))
}

/// `FillGap`: the edges of the section between two vertices, one after the other.
fn fill_gap(first: &Vertex, last: &Vertex, p1: &Pnt2d, p2: &Pnt2d, face: &Face, sec: &[Shape]) -> Result<Option<Vec<Shape>>> {
    let map = edges_at_vertices(sec)?;
    if !map.contains(first.as_shape()) || !map.contains(last.as_shape()) {
        return Ok(None);
    }
    match find_next_edge(first, last, &map, &MapOfShape::new())? {
        Some(l) if !l.is_empty() => check_and_orient_edges(&l, p1, p2, face),
        _ => Ok(None),
    }
}

/// `CheckAndOrientEdges`: the edges one after the other, if they lead from the first point to the last.
fn check_and_orient_edges(list: &[Shape], first: &Pnt2d, last: &Pnt2d, face: &Face) -> Result<Option<Vec<Shape>>> {
    let s = BRepAdaptorSurface::new(face, false)?.to_surface();
    let tol_of = |v: &Vertex| resolution(&s, if v.is_null() { confusion() } else { vertex_tolerance(v)? });
    let mut oriented: Vec<Shape> = Vec::new();
    let mut first_found = false;
    let mut last_found = false;
    for (i, e) in list.iter().enumerate() {
        let edge = topods::edge(e)?;
        let (c, f, l) = pcurve(&edge, face)?;
        let (v1, v2) = top_exp::vertices(&edge, false);
        let (tol1, tol2) = (tol_of(&v1)?, tol_of(&v2)?);
        let (pf, pl) = (c.value(f)?, c.value(l)?);
        if i == 0 {
            let mut put = |o: Orientation| {
                if oriented.is_empty() {
                    oriented.push(e.oriented(o));
                }
            };
            if pf.distance(first) < tol1 {
                put(Orientation::Forward);
                first_found = true;
            } else if pf.distance(last) < tol1 {
                put(Orientation::Reversed);
                last_found = true;
            }
            if pl.distance(last) < tol2 {
                put(Orientation::Forward);
                last_found = true;
            } else if pl.distance(first) < tol2 {
                put(Orientation::Reversed);
                first_found = true;
            }
            continue;
        }
        let prev = topods::edge(oriented.last().unwrap_or(&list[i - 1]))?;
        let (v11, v12) = top_exp::vertices(&prev, true);
        let forward = v12.is_same(v1.as_shape()) || v11.is_same(v2.as_shape());
        oriented.push(e.oriented(if forward { Orientation::Forward } else { Orientation::Reversed }));
        for (p, tol) in [(pf, tol1), (pl, tol2)] {
            if p.distance(first) < tol {
                first_found = true;
            } else if p.distance(last) < tol {
                last_found = true;
            }
        }
    }
    Ok((first_found && last_found).then_some(oriented))
}

/// The edge of the section at the end of a face, in the intersection's tables.
struct BoundOnFace<'a> {
    ds: &'a DS,
    face: Face,
    /// 0 before the corner, 1 after it.
    rank: usize,
    edge: Edge,
    index: i32,
}

/// What `FindFromUEdge` found.
struct Start {
    pave: Pave,
    is_on_u_edge: bool,
    wire_edges: Vec<Shape>,
    sec_edges: Vec<Shape>,
}

/// A stretch between two paves of the edge that a part of the section bridges.
struct Bridge {
    first: Pave,
    last: Pave,
    /// The last pave lies on the edge of the section, not on the edge along the path.
    on_bound: bool,
    edges: Vec<Shape>,
}

impl BoundOnFace<'_> {
    fn paves(&self) -> Vec<Pave> {
        let mut p = Vec::new();
        self.ds.paves(self.index, &mut p);
        p
    }

    /// `FindNextVertex`: the next pave with a new vertex.
    fn next_vertex(&self, prev: &Pave) -> Result<Option<(Vertex, Pave)>> {
        let mut take = prev.is_equal(&Pave::new());
        for p in self.paves() {
            if take {
                if self.ds.is_new_shape(p.index()) {
                    return Ok(Some((topods::vertex(shape_at(self.ds, p.index())?)?, p)));
                }
            } else if p.is_equal(prev) {
                take = true;
            }
        }
        Ok(None)
    }

    /// The piece of the edge between two paves.
    fn split(&self, p1: &Pave, p2: &Pave) -> Option<Shape> {
        self.ds
            .pave_blocks(self.index)
            .iter()
            .map(|pb| pb.borrow())
            .find(|pb| pb.original_edge() == self.index && pb.pave1().is_equal(p1) && pb.pave2().is_equal(p2) && pb.edge() > 0)
            .map(|pb| self.ds.shape(pb.edge()).clone())
    }

    /// `FindFromUEdge`: the part of the section that starts where the first edge along the path was cut.
    fn find_from_u_edge(
        &self,
        ue1_old: &Edge,
        ue2_old: &Edge,
        ue1_new: &Edge,
        ue2_new: &Edge,
        sec_edges: &[Shape],
        hist: &Hist,
    ) -> Result<Option<Start>> {
        let nothing = Start { pave: Pave::from(0, 0.0), is_on_u_edge: true, wire_edges: Vec::new(), sec_edges: sec_edges.to_vec() };
        let Some((first_v, _)) = find_vertex(ue1_old, self.rank, self.ds, hist)? else { return Ok(Some(nothing)) };
        if first_v.is_null() {
            return Ok(None);
        }
        let (c1, f, l) = pcurve(ue1_new, &self.face)?;
        let p1 = c1.value(if self.rank == 0 { l } else { f })?;
        let (c2, _, _) = pcurve(&self.edge, &self.face)?;
        let found = |pave: Pave, is_on_u_edge: bool, l: Vec<Shape>| {
            Ok(Some(Start { pave, is_on_u_edge, sec_edges: without(sec_edges, &l), wire_edges: l }))
        };
        let mut pave = Pave::new();
        for _ in 0..self.paves().len() {
            let Some((v, next)) = self.next_vertex(&pave)? else { break };
            if let Some(l) = fill_gap(&first_v, &v, &p1, &c2.value(next.parameter())?, &self.face, sec_edges)? {
                return found(next, false, l);
            }
            pave = next;
        }
        if let Some((v, next)) = find_vertex(ue2_old, self.rank, self.ds, hist)? {
            let p2 = pcurve(ue2_new, &self.face)?.0.value(next.parameter())?;
            if let Some(l) = fill_gap(&first_v, &v, &p1, &p2, &self.face, sec_edges)? {
                return found(next, true, l);
            }
        }
        Ok(Some(nothing))
    }

    /// `FindFromVEdge`: from there on along the edge of the section, its own pieces and the parts of the intersection
    /// that bridge the pieces cut away.
    fn find_from_v_edge(&self, start: &Start, ue2_old: &Edge, hist: &Hist) -> Result<Option<(Vec<Shape>, bool)>> {
        let ds = self.ds;
        if start.is_on_u_edge {
            if let Some((_, p)) = find_vertex(ue2_old, self.rank, ds, hist)? {
                if start.pave.is_equal(&p) {
                    return Ok(Some((Vec::new(), false)));
                }
            }
        }
        let (c2, _, _) = pcurve(&self.edge, &self.face)?;
        let paves = self.paves();
        let mut sec = start.sec_edges.clone();
        let mut sec_found = false;
        let begin = if start.is_on_u_edge {
            match paves.first() {
                Some(p) => *p,
                None => return Ok(None),
            }
        } else {
            start.pave
        };
        let begin_vertex = topods::vertex(shape_at(ds, begin.index())?)?;
        let begin_point = c2.value(begin.parameter())?;
        let end = find_vertex(ue2_old, self.rank, ds, hist)?;
        let end_point = |p: &Pave| -> Result<Pnt2d> { Ok(pcurve(ue2_old, &self.face)?.0.value(p.parameter())?) };

        // Bridges between paves that need not follow each other.
        let mut bridges: Vec<Bridge> = Vec::new();
        let mut first = (begin, begin_vertex.clone(), begin_point);
        for _ in 0..paves.len() {
            let mut pave1 = first.0;
            let p1 = first.2;
            let mut prev_vertex = first.1.clone();
            let mut found = false;
            for _ in 0..paves.len() {
                let Some((v, pave2)) = self.next_vertex(&pave1)? else { break };
                let p2 = c2.value(pave2.parameter())?;
                if let Some(l) = fill_gap(&prev_vertex, &v, &p1, &p2, &self.face, &sec)? {
                    sec = without(&sec, &l);
                    bridges.push(Bridge { first: first.0, last: pave2, on_bound: true, edges: l });
                    first = (pave2, v.clone(), p2);
                    prev_vertex = v;
                    sec_found = true;
                    found = true;
                }
                pave1 = pave2;
            }
            if let Some((v, pave2)) = &end {
                if let Some(l) = fill_gap(&prev_vertex, v, &p1, &end_point(pave2)?, &self.face, &sec)? {
                    sec = without(&sec, &l);
                    bridges.push(Bridge { first: first.0, last: *pave2, on_bound: false, edges: l });
                    sec_found = true;
                    break;
                }
            }
            if !found {
                let Some((v, pave2)) = self.next_vertex(&first.0)? else { break };
                first = (pave2, v, c2.value(pave2.parameter())?);
            }
        }

        // Is the stretch part of a bridge?
        let inside = |p1: &Pave, p2: &Pave, on_path: &dyn Fn(&Bridge) -> Result<bool>| -> Result<Option<usize>> {
            for (i, b) in bridges.iter().enumerate() {
                let bfin = p1.is_equal(&b.first) || p1.parameter() > b.first.parameter();
                let blin = if b.on_bound { p2.is_equal(&b.last) || p2.parameter() < b.last.parameter() } else { on_path(b)? };
                if bfin && blin {
                    return Ok(Some(i));
                }
            }
            Ok(None)
        };

        // Now the stretches one after the other.
        let mut wire_edges: Vec<Shape> = Vec::new();
        let mut taken = vec![false; bridges.len()];
        let mut take = |i: usize, wire_edges: &mut Vec<Shape>| {
            // OCCT moves the list: a bridge is there once.
            if !std::mem::replace(&mut taken[i], true) {
                wire_edges.extend(bridges[i].edges.iter().cloned());
            }
        };
        let mut pave1 = begin;
        let mut p1 = begin_point;
        let mut prev_vertex = begin_vertex;
        for _ in 0..paves.len() {
            let Some((v, pave2)) = self.next_vertex(&pave1)? else { break };
            let p2 = c2.value(pave2.parameter())?;
            let meets_path = |b: &Bridge| -> Result<bool> {
                if pave2.index() != b.last.index() || pave2.index() <= 0 {
                    return Ok(false);
                }
                let v = topods::vertex(shape_at(ds, pave2.index())?)?;
                let s = BRepAdaptorSurface::new(&self.face, false)?.to_surface();
                Ok(p2.distance(&end_point(&b.last)?) < resolution(&s, vertex_tolerance(&v)?)?)
            };
            if let Some(i) = inside(&pave1, &pave2, &meets_path)? {
                take(i, &mut wire_edges);
            } else if let Some(l) = fill_gap(&prev_vertex, &v, &p1, &p2, &self.face, &sec)? {
                sec = without(&sec, &l);
                wire_edges.extend(l);
                sec_found = true;
            } else {
                wire_edges.extend(self.split(&pave1, &pave2));
            }
            pave1 = pave2;
            prev_vertex = v;
            p1 = p2;
        }
        let last_pave = paves.last();
        if let Some((v, pave2)) = &end {
            if let Some(i) = inside(&pave1, pave2, &|_| Ok(true))? {
                take(i, &mut wire_edges);
            } else if let Some(l) = fill_gap(&prev_vertex, v, &p1, &end_point(pave2)?, &self.face, &sec)? {
                wire_edges.extend(l);
                sec_found = true;
            } else {
                let Some(p) = last_pave else { return Ok(None) };
                wire_edges.extend(self.split(&pave1, p));
            }
        } else {
            let Some(p) = last_pave else { return Ok(None) };
            wire_edges.extend(self.split(&pave1, p));
        }
        Ok(Some((wire_edges, sec_found)))
    }
}
