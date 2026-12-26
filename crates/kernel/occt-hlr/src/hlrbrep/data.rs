// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_Data` and `HLRBRep_EdgeFaceTool`: the edges and faces as the projector sees them, the walk over
//! the edges one face may hide, and their crossings with the outline of that face.
//!
//! Edges and faces are numbered from 1; entry 0 of the lists is not used, as in OCCT.

use super::edge_data::{EdgeData, FaceData, FaceIterator};
use super::intersector::Intersector;
use super::surface::HlrSurface;
use crate::brep_top_adaptor::{MapOfShapeTool, Tool};
use crate::hlralgo::{
    add_min_max, decode_min_max, encode_min_max, enlarge_min_max, init_min_max, size_box, update_min_max, Interference,
    MinMaxIndices, Projector,
};
use crate::{Error, Result};
use occt_brepadaptor::BRepAdaptorCurve2d;
use occt_classify::lprop::CLPropsBase2d;
use occt_brepextrema::ExtPF;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_extrema2::int_cs::IntersectionPoint as CSPoint;
use occt_geom::CurveType;
use occt_geom::SurfaceType;
use occt_geomint::geom_int::adjust_periodic;
use occt_gp::{elclib, gp, precision, Dir, Dir2d, Pnt2d, Vec3};
use occt_int2d::{IntersectionPoint, Position, Situation, TypeTrans};
use occt_intss::adaptor::Surface;
use occt_math::epsilon;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::{Orientation, State};
use occt_topo::IndexedMapOfShape;
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;

const CUT_LAR: f64 = 2.0e-1;
const CUT_BIG: f64 = 1.0e-1;
const DERIVEE_PREMIERE_NULLE: f64 = 0.000000000001;

/// How a ray looks for a face without a simple form, which is known to it by triangles.
#[derive(Clone, Copy, PartialEq)]
enum Rays {
    /// As OCCT does. Where the triangles are far off the face, points are missed.
    All,
    /// With many more triangles, for the points that `All` misses.
    Fine,
    /// The first point only, in much less time.
    One,
}

/// TableauRejection: which pairs of edges do not cross, and where a pair with one crossing does.
#[derive(Clone, Default)]
struct Rejection {
    /// By edge: (other edge, parameter on this one).
    uv: Vec<Vec<(usize, f64)>>,
    /// By edge, a bit for each edge of a higher number.
    none: Vec<Vec<u64>>,
}

impl Rejection {
    fn new(n: usize) -> Self {
        Rejection { uv: vec![Vec::new(); n + 1], none: vec![Vec::new(); n + 1] }
    }
    fn set_no_intersection(&mut self, i: usize, j: usize) {
        let (i, j) = (i.min(j), i.max(j));
        let row = &mut self.none[i];
        if row.len() <= j / 64 {
            row.resize(j / 64 + 1, 0);
        }
        row[j / 64] |= 1 << (j % 64);
    }
    fn no_intersection(&self, i: usize, j: usize) -> bool {
        let (i, j) = (i.min(j), i.max(j));
        self.none[i].get(j / 64).is_some_and(|w| w & (1 << (j % 64)) != 0)
    }
    fn set(&mut self, i: usize, j: usize, u: f64) {
        let row = &mut self.uv[i];
        let at = row.partition_point(|x| x.0 < j);
        row.insert(at, (j, u));
    }
    fn get(&self, i: usize, j: usize) -> Option<f64> {
        let row = &self.uv[i];
        row.binary_search_by_key(&j, |x| x.0).ok().map(|k| row[k].1)
    }
    /// SetIntersection(i0, i1, IP): kept when it is a true crossing inside both edges.
    fn set_intersection(&mut self, i: usize, j: usize, ip: &IntersectionPoint) {
        let (t1, t2) = (ip.transition_of_first(), ip.transition_of_second());
        if t1.position_on_curve() == Position::Middle
            && t2.position_on_curve() == Position::Middle
            && matches!(t1.transition_type(), TypeTrans::In | TypeTrans::Out)
        {
            self.set(i, j, ip.param_on_first());
            self.set(j, i, ip.param_on_second());
        }
    }
    /// GetSingleIntersection(i0, i1, u, v)
    fn single_intersection(&self, i: usize, j: usize) -> Option<(f64, f64)> {
        let u = self.get(i, j)?;
        Some((u, self.get(j, i).unwrap_or(f64::MAX)))
    }
}

/// AdjustParameter(E, h, p, t): the end of an edge, moved in where the edge runs along the line of sight there.
fn adjust_parameter(e: &EdgeData, h: bool) -> f64 {
    let (p1, _, p2, _) = e.status.bounds();
    if h {
        if e.ver_at_sta {
            p1 + (p2 - p1) * CUT_BIG
        } else {
            p1
        }
    } else if e.ver_at_end {
        p2 - (p2 - p1) * CUT_BIG
    } else {
        p2
    }
}

/// What was asked last of the edge `le` or `fe`: myLEOutLine and the like.
#[derive(Clone, Copy, Debug, Default)]
struct EdgeUse {
    edge: usize,
    out_line: bool,
    internal: bool,
    double: bool,
}

/// HLRBRep_Data
#[derive(Clone)]
pub struct HlrData {
    pub nb_vertices: usize,
    pub edge_map: IndexedMapOfShape,
    pub face_map: IndexedMapOfShape,
    pub edges: Vec<EdgeData>,
    /// Entry 0 is None; the others are set when the shape is loaded.
    pub faces: Vec<Option<FaceData>>,
    edge_indices: Vec<usize>,
    toler: f32,
    proj: Arc<Projector>,
    ll_props: CLPropsBase2d,
    fl_props: CLPropsBase2d,
    big_size: f64,
    face_itr1: FaceIterator,
    face_itr2: FaceIterator,
    i_face: usize,
    i_face_min_max: MinMaxIndices,
    i_face_simp: bool,
    i_face_smpl: bool,
    i_face_test: bool,
    hide_count: i32,
    deca: [f64; 16],
    sur_d: [f64; 16],
    cur_sort_ed: usize,
    le: EdgeUse,
    fe: EdgeUse,
    fe_ori: Orientation,
    intersector: Intersector,
    classifier: Option<Rc<RefCell<Tool>>>,
    same_vertex: bool,
    intersected: bool,
    passed_over: bool,
    nb_points: usize,
    nb_segments: usize,
    i_interf: usize,
    intf: Interference,
    above_intf: bool,
    reject: Rejection,
}

impl HlrData {
    /// HLRBRep_Data(NV, NE, NF)
    pub fn new(nb_vertices: usize, nb_edges: usize, nb_faces: usize) -> Self {
        HlrData {
            nb_vertices,
            edge_map: IndexedMapOfShape::new(),
            face_map: IndexedMapOfShape::new(),
            edges: vec![EdgeData::default(); nb_edges + 1],
            faces: vec![None; nb_faces + 1],
            edge_indices: Vec::new(),
            toler: 1e-5,
            proj: Arc::new(Projector::default()),
            ll_props: CLPropsBase2d::new(2, epsilon(1.0)),
            fl_props: CLPropsBase2d::new(2, epsilon(1.0)),
            big_size: 0.0,
            face_itr1: FaceIterator::default(),
            face_itr2: FaceIterator::default(),
            i_face: 0,
            i_face_min_max: MinMaxIndices::default(),
            i_face_simp: false,
            i_face_smpl: false,
            i_face_test: false,
            hide_count: 0,
            deca: [0.0; 16],
            sur_d: [0.0; 16],
            cur_sort_ed: 0,
            le: EdgeUse::default(),
            fe: EdgeUse::default(),
            fe_ori: Orientation::Forward,
            intersector: Intersector::new(),
            classifier: None,
            same_vertex: false,
            intersected: false,
            passed_over: false,
            nb_points: 0,
            nb_segments: 0,
            i_interf: 0,
            intf: Interference::default(),
            above_intf: false,
            reject: Rejection::new(nb_edges),
        }
    }

    pub fn nb_edges(&self) -> usize {
        self.edges.len() - 1
    }
    pub fn nb_faces(&self) -> usize {
        self.faces.len() - 1
    }
    pub fn projector(&self) -> &Projector {
        &self.proj
    }
    /// Projector().Scaled(On): the edges are drawn with the scale and the origin of the projector, hidden without.
    pub fn set_scaled(&mut self, on: bool) {
        let mut p = (*self.proj).clone();
        p.scaled(on);
        self.set_projector(Arc::new(p));
    }
    fn set_projector(&mut self, p: Arc<Projector>) {
        for e in &mut self.edges {
            e.geometry.set_projector(&p);
        }
        for f in self.faces.iter_mut().flatten() {
            f.geometry.set_projector(&p);
        }
        self.proj = p;
    }
    pub fn face(&self, i: usize) -> Result<&FaceData> {
        self.faces.get(i).and_then(|f| f.as_ref()).ok_or(Error::NoSuchObject("HLRBRep_Data: a face"))
    }
    fn face_mut(&mut self, i: usize) -> Result<&mut FaceData> {
        self.faces.get_mut(i).and_then(|f| f.as_mut()).ok_or(Error::NoSuchObject("HLRBRep_Data: a face"))
    }

    /// Write(DS, dv, de, df): the edges and faces of `ds` with their numbers raised by those written before.
    pub fn write(&mut self, ds: HlrData, dv: usize, de: usize, df: usize) {
        for (i, mut e) in ds.edges.into_iter().enumerate().skip(1) {
            if dv != 0 {
                e.v_sta += dv as i32;
                e.v_end += dv as i32;
            }
            self.edge_map.add(ds.edge_map.find_key(i));
            self.edges[de + i] = e;
        }
        for (i, f) in ds.faces.into_iter().enumerate().skip(1) {
            let mut f = f;
            if let Some(f) = &mut f {
                for iw in 1..=f.wires.nb_wires() {
                    let eb = f.wires.wire_mut(iw);
                    for ie in 1..=eb.nb_edges() {
                        eb.set_edge(ie, eb.edge(ie) + de as i32);
                    }
                }
            }
            self.face_map.add(ds.face_map.find_key(i));
            self.faces[df + i] = f;
        }
    }

    /// The box as numbers of 15 bits: `(int)((myDeca + Tot) * mySurD)`.
    fn to_indices(&self, tot: &[f64; 16]) -> MinMaxIndices {
        let at = |i: usize| ((self.deca[i] + tot[i]) * self.sur_d[i]) as i32;
        MinMaxIndices { min: std::array::from_fn(at), max: std::array::from_fn(|i| at(i + 8)) }
    }

    /// Update(P)
    pub fn update(&mut self, p: &Projector) -> Result<()> {
        self.set_projector(Arc::new(p.clone()));
        let t = *self.proj.transformation();
        let persp = self.proj.perspective();
        let toler = (self.toler * 10.0) as f64;
        let (mut tot_min, mut tot_max) = ([0.0; 16], [0.0; 16]);
        init_min_max(precision::infinite(), &mut tot_min, &mut tot_max);
        let mut tol_min_max = 0.0;
        for ed in &mut self.edges[1..] {
            let enl = ed.geometry.update(&mut tot_min, &mut tot_max)?;
            if enl > tol_min_max {
                tol_min_max = enl;
            }
        }
        enlarge_min_max(tol_min_max, &mut tot_min, &mut tot_max);
        let mut precad = -precision::infinite();
        let d: [f64; 16] = std::array::from_fn(|i| tot_max[i] - tot_min[i]);
        for x in d {
            if precad < x {
                precad = x;
            }
        }
        self.big_size = precad;
        precad *= 0.0005;
        self.sur_d = d.map(|x| 0x00007fff as f64 / (x + precad));
        precad *= 0.5;
        self.deca = tot_min.map(|x| -x + precad);

        for edge in 1..self.edges.len() {
            init_min_max(precision::infinite(), &mut tot_min, &mut tot_max);
            let ed = &self.edges[edge];
            let tol_min_max = ed.geometry.update_min_max(&mut tot_min, &mut tot_max)?;
            let tol = ed.tolerance as f64;
            let vertical = (0..7).all(|i| tot_max[i] - tot_min[i] < tol);
            enlarge_min_max(tol_min_max, &mut tot_min, &mut tot_max);
            let (edge_min, edge_max) = (self.to_indices(&tot_min), self.to_indices(&tot_max));
            let mut ver = [true, true];
            if vertical {
                let ed = &self.edges[edge];
                let (vsta, vend) = (ed.v_sta, ed.v_end);
                let vout = ed.out_lv_sta || ed.out_lv_end;
                let vcut = ed.cut_at_sta || ed.cut_at_end;
                // Its two ends are one point: the edges at the first now end at the second.
                for eb in &mut self.edges[1..] {
                    if vsta == eb.v_sta {
                        eb.v_sta = vend;
                        eb.out_lv_sta = vout;
                        eb.cut_at_sta = vcut;
                    } else if vsta == eb.v_end {
                        eb.v_end = vend;
                        eb.out_lv_end = vout;
                        eb.cut_at_end = vcut;
                    }
                }
            } else {
                let c = &ed.geometry;
                let flat = |x: f64, y: f64| x.abs() + y.abs() < toler;
                for (ver, p2d) in ver.iter_mut().zip([c.first_parameter_2d(), c.last_parameter_2d()]) {
                    let mut tg = c.d1_3d(c.parameter_3d(p2d))?.1;
                    tg.transform(&t);
                    *ver = flat(tg.x(), tg.y()) || {
                        let dir = Dir::from_vec(tg)?;
                        flat(dir.x(), dir.y())
                    };
                }
            }
            let ed = &mut self.edges[edge];
            ed.vertical = vertical;
            encode_min_max(&edge_min, &edge_max, &mut ed.min_max);
            ed.ver_at_sta = vertical || ver[0];
            ed.ver_at_end = vertical || ver[1];
            ed.auto_intersection_done = true;
            ed.simple = true;
        }

        for face in 1..self.faces.len() {
            let fd = self.face(face)?;
            let mut cut = false;
            let mut with_out_l = false;
            let mut it = FaceIterator::new(fd);
            while it.more_edge() {
                occt_parallel::tick();
                if it.internal(fd) {
                    with_out_l = true;
                    cut = true;
                } else if it.out_line(fd) {
                    with_out_l = true;
                    if it.double(fd) {
                        cut = true;
                    }
                }
                it.next_edge(fd);
            }
            let elementary = matches!(
                fd.geometry.get_type(),
                SurfaceType::Plane | SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::Torus
            );
            let side = fd.geometry.is_side(fd.tolerance as f64, toler)?;
            let fd = self.face_mut(face)?;
            fd.cut = cut;
            fd.with_out_l = with_out_l;
            // Simple: it does not hide itself.
            fd.simple = !with_out_l && elementary;
            fd.side = side;
            let simple = fd.simple;
            let mut inverted = false;
            if with_out_l && !side {
                inverted = self.orient_out_line(face)?;
                self.orient_oth_edge(face)?;
            }
            if side {
                let fd = self.face_mut(face)?;
                fd.hiding = false;
                fd.back = false;
            } else if !with_out_l {
                // The side the face shows, from its normal in the middle of an edge.
                let fd = self.face(face)?;
                let mut back = None;
                let mut it = FaceIterator::new(fd);
                while it.more_edge() && back.is_none() {
                    occt_parallel::tick();
                    let ec = &self.edges[it.edge(fd)].geometry;
                    if !it.double(fd) && matches!(it.orientation(fd), Orientation::Forward | Orientation::Reversed) {
                        let p = ec.parameter_3d((ec.last_parameter_2d() + ec.first_parameter_2d()) / 2.0);
                        if let Some(nm) = uv_point(p, ec, &fd.geometry)?.map(|(u, v)| fd.geometry.normal(u, v)) {
                            if let Some(nm) = nm? {
                                let pt = ec.value_3d(p)?.transformed(&t);
                                let mut nm = Vec3::from_dir(&nm);
                                nm.transform(&t);
                                let r = self.towards_the_eye(persp, &nm, &pt)?;
                                if r.abs() > toler {
                                    back = Some(r < 0.0);
                                }
                            }
                        }
                    }
                    it.next_edge(fd);
                }
                let fd = self.face_mut(face)?;
                fd.back = back.unwrap_or(false);
                match back {
                    None => {
                        fd.side = true;
                        fd.hiding = false;
                    }
                    Some(back) if fd.closed => {
                        fd.hiding = match fd.orientation {
                            Orientation::Reversed => back,
                            Orientation::Forward => !back,
                            Orientation::External => true,
                            Orientation::Internal => false,
                        }
                    }
                    Some(_) => fd.hiding = true,
                }
            } else {
                let fd = self.face_mut(face)?;
                fd.hiding = !inverted;
                fd.back = inverted;
            }

            let mut face_box: Option<(MinMaxIndices, MinMaxIndices)> = None;
            let mut wire_box = (MinMaxIndices::default(), MinMaxIndices::default());
            let HlrData { edges, faces, sur_d, .. } = self;
            let Some(fd) = &mut faces[face] else { continue };
            let mut it = FaceIterator::new(fd);
            while it.more_edge() {
                occt_parallel::tick();
                let ed = &mut edges[it.edge(fd)];
                if !simple {
                    ed.auto_intersection_done = false;
                }
                let (mut min, mut max) = (MinMaxIndices::default(), MinMaxIndices::default());
                decode_min_max(&ed.min_max, &mut min, &mut max);
                if it.beginning_of_wire() {
                    wire_box = (min, max);
                } else {
                    add_min_max(&min, &max, &mut wire_box.0, &mut wire_box.1);
                }
                if it.end_of_wire() {
                    encode_min_max(&wire_box.0, &wire_box.1, &mut fd.wires.wire_mut(it.wire_index()).min_max);
                    match &mut face_box {
                        None => face_box = Some(wire_box),
                        Some(b) => add_min_max(&wire_box.0, &wire_box.1, &mut b.0, &mut b.1),
                    }
                }
                it.next_edge(fd);
            }
            let (min, max) = face_box.unwrap_or_default();
            encode_min_max(&min, &max, &mut fd.wires.min_max);
            fd.size = size_box(&min, &max);
            let length = |i: usize| if i < 8 { max.min[i] - min.min[i] } else { max.max[i - 8] - min.max[i - 8] };
            // One more, for the boxes are whole numbers: a face that is nothing beside the drawing has no extent of 0.
            fd.extent = (0..16).map(|i| (length(i) + 1) as f64 / sur_d[i]).fold(0.0, f64::max);
        }
        Ok(())
    }

    /// How far the vector `n` at `p`, both as the projector sees them, looks towards the eye.
    fn towards_the_eye(&self, persp: bool, n: &Vec3, p: &occt_gp::Pnt) -> Result<f64> {
        Ok(if persp {
            n.z() * self.proj.focus()? - (n.x() * p.x() + n.y() * p.y() + n.z() * p.z())
        } else {
            n.z()
        })
    }

    /// The direction of sight through a point of space.
    fn sight(&self, p: &occt_gp::Pnt) -> Result<Dir> {
        let v = if self.proj.perspective() {
            let q = self.proj.project_2d(p);
            Dir::new(q.x(), q.y(), -self.proj.focus()?)?
        } else {
            Dir::new(0.0, 0.0, -1.0)?
        };
        Ok(v.transformed(self.proj.inverted_transformation()))
    }

    /// InitBoundSort(MinMaxTot, e1, e2): the edges between the two that may be hidden at all.
    pub fn init_bound_sort(&mut self, tot: &MinMaxIndices, e1: usize, e2: usize) {
        let edges = &self.edges;
        self.edge_indices = (e1..=e2).filter(|&e| !edges[e].status.all_hidden() && tot.meets(&edges[e].min_max)).collect();
    }

    /// InitEdge(FI, MST): face FI is the next to hide.
    pub fn init_edge(&mut self, fi: usize, mst: &mut MapOfShapeTool) -> Result<()> {
        self.hide_count += 2;
        self.i_face = fi;
        let fd = self.face(fi)?;
        let (simple, cut, min_max) = (fd.simple, fd.cut, fd.wires.min_max);
        let tool = mst.of_face(fd.geometry.face())?;
        let it = FaceIterator::new(fd);
        self.i_face_simp = simple;
        self.i_face_min_max = min_max;
        self.i_face_test = !simple;
        self.intersector.load();
        self.classifier = Some(tool);
        if self.i_face_test {
            self.i_face_smpl = !cut;
            self.face_itr2 = it;
        } else {
            let HlrData { edges, faces, .. } = self;
            let fd = faces[fi].as_ref().ok_or(Error::NoSuchObject("HLRBRep_Data: a face"))?;
            let mut it = it;
            while it.more_edge() {
                occt_parallel::tick();
                // Edges of a simple hiding face are passed over.
                edges[it.edge(fd)].hide_count = self.hide_count - 1;
                it.next_edge(fd);
            }
            self.cur_sort_ed = 0;
        }
        self.next_edge(false)
    }

    /// MoreEdge(). A face that may hide itself is first tested against its own edges.
    pub fn more_edge(&mut self) -> Result<bool> {
        if self.i_face_test {
            if self.face_itr2.more_edge() {
                self.load_own_edge()?;
                if !self.le.double {
                    self.edges[self.le.edge].hide_count = self.hide_count - 1;
                }
                return Ok(true);
            }
            self.i_face_test = false;
            // Now it is known whether the face is simple.
            self.i_face_simp = self.i_face_smpl;
            let simp = self.i_face_simp;
            self.face_mut(self.i_face)?.simple = simp;
            self.cur_sort_ed = 0;
            self.next_edge(false)?;
        }
        Ok(self.cur_sort_ed < self.edge_indices.len())
    }

    fn load_own_edge(&mut self) -> Result<()> {
        let fd = self.face(self.i_face)?;
        let it = &self.face_itr2;
        self.le = EdgeUse { edge: it.edge(fd), out_line: it.out_line(fd), internal: it.internal(fd), double: it.double(fd) };
        Ok(())
    }

    fn step_edge(&mut self) -> Result<()> {
        if self.i_face_test {
            let mut it = self.face_itr2;
            it.next_edge(self.face(self.i_face)?);
            self.face_itr2 = it;
        } else {
            self.cur_sort_ed += 1;
        }
        Ok(())
    }

    /// NextEdge(skip): to the next edge that is not rejected. The recursion of OCCT is a loop here.
    pub fn next_edge(&mut self, skip: bool) -> Result<()> {
        let mut skip = skip;
        // The edges of the hiding face that were passed over: OCCT marks them when the recursion returns.
        let mut own = Vec::new();
        loop {
            occt_parallel::tick();
            if skip {
                self.step_edge()?;
            }
            skip = true;
            if !self.more_edge()? {
                break;
            }
            if self.i_face_test {
                self.load_own_edge()?;
                let ed = &self.edges[self.le.edge];
                let passed = ed.vertical || (self.le.double && ed.hide_count == self.hide_count - 1);
                own.push(self.le.edge);
                if passed {
                    continue;
                }
                break;
            }
            self.le = EdgeUse { edge: self.edge(), ..EdgeUse::default() };
            let ed = &self.edges[self.le.edge];
            if ed.vertical
                || ed.hide_count > self.hide_count - 2
                || ed.status.all_hidden()
                || !self.i_face_min_max.meets(&ed.min_max)
            {
                continue;
            }
            let fd = self.face(self.i_face)?;
            if !fd.geometry.is_above(fd.back, &ed.geometry, ed.tolerance as f64)? {
                break;
            }
        }
        for _ in own {
            // OCCT marks the edge it stands at when it comes back, not the one it left.
            self.edges[self.le.edge].hide_count = self.hide_count - 1;
        }
        Ok(())
    }

    /// Edge()
    pub fn edge(&self) -> usize {
        if self.i_face_test {
            self.face(self.i_face).map_or(0, |fd| self.face_itr2.edge(fd))
        } else {
            self.edge_indices.get(self.cur_sort_ed).copied().unwrap_or(0)
        }
    }

    pub fn simple_hiding_face(&self) -> bool {
        self.i_face_simp
    }

    /// Is the edge one of the hiding face itself?
    pub fn hides_itself(&self) -> bool {
        self.i_face_test
    }

    /// May crossings be missing since `init_interference`? Edges that meet at a vertex are not asked for others, which
    /// is right for two lines but not for a circle, and the crossing of two flat ellipses is not always found.
    pub fn passed_over(&self) -> bool {
        self.passed_over
    }

    /// InitInterference()
    pub fn init_interference(&mut self) -> Result<()> {
        self.passed_over = false;
        self.face_itr1 = FaceIterator::new(self.face(self.i_face)?);
        self.nb_points = 0;
        self.nb_segments = 0;
        self.i_interf = 0;
        self.next_interference()
    }
    pub fn more_interference(&self) -> bool {
        self.i_interf <= self.nb_points + 2 * self.nb_segments
    }

    /// NextInterference(): the next crossing of the edge with the border of the face.
    pub fn next_interference(&mut self) -> Result<()> {
        self.i_interf += 1;
        while !self.more_interference() && self.face_itr1.more_edge() {
            occt_parallel::tick();
            let fd = self.face(self.i_face)?;
            let mut it = self.face_itr1;
            let le_box = self.edges[self.le.edge].min_max;
            if it.beginning_of_wire() && !it.wire(fd).min_max.meets(&le_box) {
                it.skip_wire(fd);
                self.face_itr1 = it;
                continue;
            }
            let fe = EdgeUse { edge: it.edge(fd), out_line: it.out_line(fd), internal: it.internal(fd), double: it.double(fd) };
            let fe_ori = it.orientation(fd);
            it.next_edge(fd);
            self.fe = fe;
            self.fe_ori = fe_ori;
            // The iterator moves on even when the crossing fails.
            self.face_itr1 = it;
            let ed = &self.edges[fe.edge];
            if matches!(fe_ori, Orientation::Forward | Orientation::Reversed)
                && !ed.vertical
                && (!fe.double || fe.out_line)
                && ed.min_max.meets(&le_box)
            {
                if self.reject.no_intersection(self.le.edge, fe.edge) {
                    self.passed_over |= self.are_ellipses(self.le.edge, fe.edge);
                } else {
                    self.intersect_edges()?;
                }
            }
        }
        Ok(())
    }

    fn are_ellipses(&self, a: usize, b: usize) -> bool {
        a != b && [a, b].iter().all(|e| self.edges[*e].geometry.get_type() == CurveType::Ellipse)
    }

    /// The crossings of the edges LE and FE, the part of NextInterference behind the rejections.
    fn intersect_edges(&mut self) -> Result<()> {
        let (le, fe) = (self.le.edge, self.fe.edge);
        if le == fe && self.edges[le].auto_intersection_done && self.edges[le].simple {
            return Ok(());
        }
        let (mut h1, mut e1, mut h2, mut e2) = (false, false, false, false);
        self.same_vertex = false;
        self.intersected = true;
        if le != fe {
            for (head1, head2) in [(true, true), (true, false), (false, true), (false, false)] {
                if self.is_same_vertex(head1, head2) {
                    self.same_vertex = true;
                    *(if head1 { &mut h1 } else { &mut e1 }) = true;
                    *(if head2 { &mut h2 } else { &mut e2 }) = true;
                }
            }
        } else {
            // A closed curve meets itself where it begins. OCCT takes that for a crossing with a border, and so never asks
            // whether the whole curve lies behind the face.
            self.same_vertex = self.edges[le].v_sta != 0 && self.edges[le].v_sta == self.edges[le].v_end;
        }
        self.nb_points = 0;
        self.nb_segments = 0;
        self.i_interf = 1;
        if !self.intersected {
            let line = |e: usize| self.edges[e].geometry.get_type() == CurveType::Line;
            self.passed_over |= !(line(le) && line(fe));
            return Ok(());
        }
        let cut = |b: bool| if b { CUT_LAR } else { 0.0 };
        let (da1, db1, da2, db2) = (cut(h1), cut(e1), cut(h2), cut(e2));
        let (ed1, ed2) = (&self.edges[le], &self.edges[fe]);
        if le == fe {
            self.intersector.perform_self(ed1, da1, db1)?;
        } else if let Some((su, sv)) = self.reject.single_intersection(le, fe) {
            self.intersector.simulate_one_point(ed1, su, ed2, sv)?;
        } else {
            self.intersector.perform(ed1, da1, db1, ed2, da2, db2, self.same_vertex)?;
            if self.intersector.is_done() && self.intersector.segments().is_empty() {
                if let [p] = self.intersector.points() {
                    self.reject.set_intersection(le, fe, p);
                }
            }
        }
        if self.intersector.is_done() {
            self.nb_points = self.intersector.points().len();
            self.nb_segments = self.intersector.segments().len();
            if self.nb_segments + self.nb_points == 0 {
                self.reject.set_no_intersection(le, fe);
                self.passed_over |= self.are_ellipses(le, fe);
            }
        }
        Ok(())
    }

    /// RejectedInterference()
    pub fn rejected_interference(&mut self) -> Result<bool> {
        if self.i_interf <= self.nb_points {
            let p = self.intersector.points()[self.i_interf - 1];
            return self.rejected_point(&p, Orientation::External, 0);
        }
        let n = self.i_interf - self.nb_points;
        let mut first_point = n & 1 != 0;
        let nseg = if first_point { (n >> 1) + 1 } else { n >> 1 };
        let seg = &self.intersector.segments()[nseg - 1];
        let (first, last) = (*seg.first_point()?, *seg.last_point()?);
        let c = &self.edges[self.le.edge].geometry;
        if c.parameter_3d(first.param_on_first()) > c.parameter_3d(last.param_on_first()) {
            first_point = !first_point;
        }
        if first_point {
            self.rejected_point(&first, Orientation::Forward, nseg as i32)
        } else {
            self.rejected_point(&last, Orientation::Reversed, -(nseg as i32))
        }
    }
    /// AboveInterference()
    pub fn above_interference(&self) -> bool {
        self.above_intf
    }
    /// Interference()
    pub fn interference(&self) -> &Interference {
        &self.intf
    }

    /// LocalLEGeometry2D(Param): tangent, normal and curvature of the edge that is hidden.
    pub fn local_le_geometry_2d(&mut self, param: f64) -> Result<(Dir2d, Dir2d, f64)> {
        local_geometry(&mut self.ll_props, &self.edges[self.le.edge], param)
    }
    /// LocalFEGeometry2D(FE, Param)
    pub fn local_fe_geometry_2d(&mut self, fe: usize, param: f64) -> Result<(Dir2d, Dir2d, f64)> {
        local_geometry(&mut self.fl_props, &self.edges[fe], param)
    }

    /// EdgeState(p1, p2): where the edge LE lies before and behind its point on the face, at p2 on the edge FE.
    fn edge_state(&self, p1: f64, p2: f64) -> Result<(State, State)> {
        const NOWHERE: (State, State) = (State::Out, State::Out);
        let geom = &self.face(self.i_face)?.geometry;
        let Some((pu, pv)) = uv_point(p2, &self.edges[self.fe.edge].geometry, geom)? else { return Ok(NOWHERE) };
        let Some(mut nrm) = geom.normal(pu, pv)? else { return Ok(NOWHERE) };
        let (p, tng) = self.edges[self.le.edge].geometry.d1_3d(p1)?;
        if nrm.dot(&self.sight(&p)?) > 0.0 {
            nrm.reverse();
        }
        let scal = if tng.square_magnitude() > 1.0e-10 { nrm.dot(&Dir::from_vec(tng)?) } else { 0.0 };
        let toler = (self.toler * 10.0) as f64;
        Ok(if scal > toler {
            (State::In, State::Out)
        } else if scal < -toler {
            (State::Out, State::In)
        } else {
            (State::On, State::On)
        })
    }

    /// HidingStartLevel(E, ED, IL): how many times the start of the edge is hidden. The place where a ray is asked goes to
    /// `asked`, with whether the edge is behind the face there.
    pub fn hiding_start_level(&mut self, e: usize, il: &[Interference], asked: &mut Vec<(f64, bool)>) -> Result<i32> {
        let ec = &self.edges[e].geometry;
        let mut sta = ec.parameter_3d(ec.first_parameter_2d());
        let mut end = ec.parameter_3d(ec.last_parameter_2d());
        let tolpar = (end - sta) * 0.01;
        // A place between two crossings.
        for i in il {
            let param = i.intersection.parameter;
            if param > end {
                break;
            }
            if (param - sta).abs() > (param - end).abs() {
                end = param;
            } else {
                sta = param;
            }
        }
        let param = 0.5 * (sta + end);
        let mut level = self.classify(e, Some(param))?.1;
        asked.push((param, level > 0));
        for i in il {
            let p = i.intersection.parameter;
            if p < param - tolpar {
                match i.transition {
                    Orientation::Forward => level -= i.intersection.level,
                    Orientation::Reversed => level += i.intersection.level,
                    _ => {}
                }
            } else if p > param + tolpar {
                break;
            }
        }
        Ok(level)
    }

    /// Compare(E, ED): is the whole edge, which crosses no border, behind the face?
    pub fn compare(&mut self, e: usize) -> Result<State> {
        Ok(self.classify(e, None)?.0)
    }

    /// OrientOutLine(I, FD): gives the outlines of the face the orientation that has the seen side on their left.
    fn orient_out_line(&mut self, face: usize) -> Result<bool> {
        let t = *self.proj.transformation();
        let persp = self.proj.perspective();
        let mut inverted = false;
        let mut first_inversion = true;
        let nw = self.face(face)?.wires.nb_wires();
        for iw in 1..=nw {
            for ie in 1..=self.face(face)?.wires.wire(iw).nb_edges() {
                let fd = self.face(face)?;
                let eb = fd.wires.wire(iw);
                let fe = eb.edge(ie) as usize;
                let ed = &self.edges[fe];
                let mut used = eb.is_double(ie) || eb.iso_line(ie) || ed.vertical;
                let mut turn = None;
                if (eb.out_line(ie) || eb.internal(ie)) && !ed.vertical {
                    used = true;
                    let ec = &ed.geometry;
                    let p = match (ed.v_sta, ed.v_end) {
                        (0, 0) => 0.0,
                        (0, _) => ec.parameter_3d(ec.last_parameter_2d()),
                        (_, 0) => ec.parameter_3d(ec.first_parameter_2d()),
                        _ => ec.parameter_3d((ec.last_parameter_2d() + ec.first_parameter_2d()) / 2.0),
                    };
                    if let Some((pu, pv)) = uv_point(p, ec, &fd.geometry)? {
                        let (pt, mut tg) = ec.d1_3d(p)?;
                        let v = self.sight(&pt)?;
                        if let Some(nm) = fd.geometry.normal(pu, pv)? {
                            let curv = curvature_value(fd.geometry.surface(), pu, pv, &v)?;
                            let mut nm = Vec3::from_dir(&nm);
                            if curv > 0.0 {
                                nm.reverse();
                            }
                            tg.transform(&t);
                            let pt = pt.transformed(&t);
                            nm.transform(&t);
                            let nm = nm.crossed(&tg);
                            let r = self.towards_the_eye(persp, &nm, &pt)?;
                            let ori = if r > 0.0 { Orientation::Forward } else { Orientation::Reversed };
                            if !fd.cut
                                && fd.closed
                                && first_inversion
                                && (eb.orientation(ie) == ori) != (fd.orientation == Orientation::Forward)
                            {
                                first_inversion = false;
                                inverted = true;
                            }
                            turn = Some(ori);
                        }
                    }
                }
                self.edges[fe].used = used;
                if let Some(ori) = turn {
                    self.face_mut(face)?.wires.wire_mut(iw).set_orientation(ie, ori);
                }
            }
        }
        Ok(inverted)
    }

    /// OrientOthEdge(I, FD): turns the other edges of the face where it shows its back.
    fn orient_oth_edge(&mut self, face: usize) -> Result<()> {
        let t = *self.proj.transformation();
        let persp = self.proj.perspective();
        let nw = self.face(face)?.wires.nb_wires();
        for iw in 1..=nw {
            for ie in 1..=self.face(face)?.wires.wire(iw).nb_edges() {
                let fd = self.face(face)?;
                let eb = fd.wires.wire(iw);
                let fe = eb.edge(ie) as usize;
                let ori = eb.orientation(ie);
                if self.edges[fe].used {
                    continue;
                }
                let ec = &self.edges[fe].geometry;
                let p = ec.parameter_3d((ec.last_parameter_2d() + ec.first_parameter_2d()) / 2.0);
                let mut back = false;
                if let Some((pu, pv)) = uv_point(p, ec, &fd.geometry)? {
                    let pt = ec.value_3d(p)?;
                    if let Some(nm) = fd.geometry.normal(pu, pv)? {
                        let mut nm = Vec3::from_dir(&nm);
                        nm.transform(&t);
                        back = self.towards_the_eye(persp, &nm, &pt.transformed(&t))? < 0.0;
                    }
                }
                self.edges[fe].used = true;
                if back {
                    self.face_mut(face)?.wires.wire_mut(iw).set_orientation(ie, reverse(ori));
                }
            }
        }
        Ok(())
    }

    /// Classify(E, ED, LevelFlag, Level, param): is a point of the edge behind the face, and how many times? With a
    /// parameter that point; without one the whole edge by a point in it, and the count stops at the first.
    pub fn classify(&mut self, e: usize, param: Option<f64>) -> Result<(State, i32)> {
        let (count, _) = self.before(e, param, Rays::All, 0.0, self.thickness(self.big_size))?;
        Ok((if count > 0 { State::In } else { State::Out }, count))
    }

    /// How far before the edge a point of the face has to lie to count. OCCT measures it by the size of the drawing, which
    /// is too much for the small faces of a big one.
    fn thickness(&self, size: f64) -> f64 {
        size * match (self.i_face_test, self.le.out_line || self.le.internal) {
            (false, _) => 0.000001,
            (true, false) => 0.001,
            (true, true) => 0.01,
        }
    }

    /// Is a point of the edge behind the face? None where it is not to be told. An outline is known only to about a
    /// thousandth, so the ray through a point of it may meet the fold that it belongs to; then one side of the line at
    /// least is free. An outline that lies on another face, as when two bodies are alike, meets a fold too, and is not
    /// hidden. Of other edges a hair behind a face it is left open. When `quick`, this is many times faster, but on a face
    /// without a simple form a narrow fold may be missed.
    pub fn is_behind(&mut self, e: usize, param: f64, quick: bool) -> Result<Option<bool>> {
        let size = self.face(self.i_face)?.extent;
        let (hair, thickness) = (5e-4 * size, self.thickness(size));
        // What the quick rays find is there; where they find nothing the others look.
        let ways: &[Rays] = if quick { &[Rays::One] } else { &[Rays::One, Rays::All, Rays::Fine] };
        let before = |me: &mut Self, side: f64| -> Result<f64> {
            for rays in ways {
                let (count, depth) = me.before(e, Some(param), *rays, side, thickness)?;
                if count > 0 && (depth >= hair || *rays != Rays::One || quick) {
                    return Ok(depth);
                }
            }
            Ok(0.0)
        };
        let own_outline = self.i_face_test && self.le.internal;
        let depth = before(self, 0.0)?;
        if depth == 0.0 {
            // Exactly behind the border of another part of the face only one side is covered.
            let half_covered = own_outline && !quick && (before(self, hair)? > 0.05 * size || before(self, -hair)? > 0.05 * size);
            return Ok(if half_covered { None } else { Some(false) });
        }
        let other_outline = self.edges[e].outline && !self.i_face_test;
        if depth < hair {
            return Ok(if other_outline { Some(false) } else { None });
        }
        if (own_outline || other_outline) && (before(self, hair)? == 0.0 || before(self, -hair)? == 0.0) {
            if own_outline {
                return Ok(None);
            }
            if self.lies_in_a_fold(e, param, depth)? {
                return Ok(Some(false));
            }
        }
        Ok(Some(true))
    }

    /// Does the face lie as far behind the point of the edge as before it?
    fn lies_in_a_fold(&mut self, e: usize, param: f64, depth: f64) -> Result<bool> {
        let ec = &self.edges[e].geometry;
        let page = ec.value_2d(param)?;
        let l = self.proj.shoot(page.x(), page.y())?;
        let w = elclib::parameter_lin(&l, &ec.value_3d(param)?);
        let geom = &self.faces[self.i_face].as_ref().ok_or(Error::NoSuchObject("HLRBRep_Data: a face"))?.geometry;
        let points = self.intersector.perform_ray(&l, w + 1.5 * depth, geom, false)?;
        Ok(points.iter().any(|p| (p.w - w - depth).abs() < 0.3 * depth))
    }

    /// How many points of the face lie more than `tol_z` before a point of the edge, which is chosen as for `classify`, and
    /// how far before it the first one is. The ray goes past the edge on the page, `beside` to the left of it.
    fn before(&mut self, e: usize, param: Option<f64>, rays: Rays, beside: f64, tol_z: f64) -> Result<(i32, f64)> {
        let (mut count, mut depth) = (0, 0.0f64);
        let ec = &self.edges[e].geometry;
        let tol = self.edges[e].tolerance as f64;
        let is_off = |sta: f64| -> Result<bool> {
            let (x, y, z) = self.proj.project_xyz(&ec.value_3d(sta)?);
            let (mut tot_min, mut tot_max) = ([0.0; 16], [0.0; 16]);
            init_min_max(precision::infinite(), &mut tot_min, &mut tot_max);
            update_min_max(x, y, z, &mut tot_min, &mut tot_max);
            enlarge_min_max(tol, &mut tot_min, &mut tot_max);
            let mut mm = MinMaxIndices::default();
            encode_min_max(&self.to_indices(&tot_min), &self.to_indices(&tot_max), &mut mm);
            Ok(!self.i_face_min_max.meets(&mm))
        };
        let sta = match param {
            Some(p) => p,
            None => {
                let sta = ec.parameter_3d(ec.first_parameter_2d());
                if is_off(sta)? {
                    return Ok((0, 0.0));
                }
                let end = ec.parameter_3d(ec.last_parameter_2d());
                if is_off(end)? {
                    return Ok((0, 0.0));
                }
                // Dangerous if it is the middle.
                0.4 * sta + 0.6 * end
            }
        };
        if is_off(sta)? {
            return Ok((0, 0.0));
        }
        let mut psta = ec.value_2d(sta)?;
        let plim = ec.value_3d(sta)?;
        if beside != 0.0 {
            let t = ec.d1_2d(sta)?.1;
            let k = beside / t.magnitude();
            if k.is_finite() {
                psta = Pnt2d::new(psta.x() - k * t.y(), psta.y() + k * t.x());
            }
        }
        let l = self.proj.shoot(psta.x(), psta.y())?;
        let w_point = elclib::parameter_lin(&l, &plim);
        let geom = &self.faces[self.i_face].as_ref().ok_or(Error::NoSuchObject("HLRBRep_Data: a face"))?.geometry;
        let w_lim = w_point - tol_z;
        let s = geom.surface();
        let range = |periodic: bool, period: occt_brepadaptor::Result<f64>, f: f64, l: f64| -> Result<Option<(f64, f64, f64)>> {
            Ok(if periodic { Some((f, l, period?)).filter(|r| r.2 > 0.0) } else { None })
        };
        let of_u = range(s.is_u_periodic()?, s.u_period(), s.first_u_parameter(), s.last_u_parameter())?;
        let of_v = range(s.is_v_periodic()?, s.v_period(), s.first_v_parameter(), s.last_v_parameter())?;
        let classifier = self.classifier.as_ref().ok_or(Error::NoSuchObject("HLRBRep_Data: no classifier"))?;
        let mut classifier = classifier.borrow_mut();
        // Is the point of the surface before the edge and on the face?
        let mut counts = |p: &CSPoint| -> Result<bool> {
            if p.w >= w_lim {
                return Ok(false);
            }
            let into = |x: f64, r: Option<(f64, f64, f64)>| r.map_or(x, |(f, l, period)| adjust_periodic(x, f, l, period, 0.0).1);
            let pnt2d = Pnt2d::new(into(p.u, of_u), into(p.v, of_v));
            if classifier.topol_tool.classify_point(&pnt2d, precision::p_confusion(), true)? == State::Out {
                return Ok(false);
            }
            count += 1;
            depth = depth.max(w_point - p.w);
            Ok(true)
        };
        if rays == Rays::One {
            self.intersector.any_on_ray(&l, w_point, w_lim, geom, counts)?;
            return Ok((count, depth));
        }
        for p in self.intersector.perform_ray(&l, w_point, geom, rays == Rays::Fine)? {
            if counts(&p)? && param.is_none() {
                break;
            }
        }
        Ok((count, depth))
    }

    /// RejectedPoint(PInter, BoundOri, NumSeg): makes the interference of a crossing, or rejects it.
    fn rejected_point(&mut self, pinter: &IntersectionPoint, bound_ori: Orientation, num_seg: i32) -> Result<bool> {
        let (le, fe) = (self.le.edge, self.fe.edge);
        let (lg, fg) = (&self.edges[le].geometry, &self.edges[fe].geometry);
        let tol_z = self.big_size * 0.00001;
        let mut p1 = lg.parameter_3d(pinter.param_on_first());
        let mut p2 = fg.parameter_3d(pinter.param_on_second());
        let mut dz = lg.z(p1)? - fg.z(p2)?;
        // An edge that crosses itself may do so the other way round.
        let inverted = le == fe && dz >= tol_z;
        if inverted {
            std::mem::swap(&mut p1, &mut p2);
            dz = -dz;
        }
        if dz >= tol_z {
            self.above_intf = true;
            return Ok(true);
        }
        self.above_intf = false;
        let st = if dz <= -tol_z { State::In } else { State::On };
        let (mut tr1, mut tr2) = (pinter.transition_of_first(), pinter.transition_of_second());
        if inverted {
            std::mem::swap(&mut tr1, &mut tr2);
        }
        let (pos1, pos2) = (tr1.position_on_curve(), tr2.position_on_curve());
        if self.i_face_test {
            if le == fe {
                if st == State::In {
                    self.edges[le].simple = false;
                }
            } else if self.same_vertex && (st == State::On || pos1 != Position::Middle || pos2 != Position::Middle) {
                return Ok(true);
            }
            if st == State::In {
                self.i_face_smpl = false;
            }
        }
        let turned = self.fe_ori == Orientation::Reversed;
        let pick = |yes: Orientation, no: Orientation| if turned { yes } else { no };
        let mut orie = match tr1.transition_type() {
            TypeTrans::In => pick(Orientation::Reversed, Orientation::Forward),
            TypeTrans::Out => pick(Orientation::Forward, Orientation::Reversed),
            TypeTrans::Touch => match tr1.situation()? {
                Situation::Inside => pick(Orientation::External, Orientation::Internal),
                Situation::Outside => pick(Orientation::Internal, Orientation::External),
                Situation::Unknown => return Ok(true),
            },
            TypeTrans::Undecided => return Ok(true),
        };
        if self.face(self.i_face)?.back {
            orie = complement(orie);
        }
        let ori = match pos1 {
            Position::Head => Orientation::Forward,
            Position::Middle => Orientation::Internal,
            Position::End => Orientation::Reversed,
        };
        let mut ind = 0;
        let mut or2 = Orientation::Internal;
        // At an end the crossing is moved in where the edge runs along the line of sight there; the transition turns
        // round when the edge comes back on itself on the way.
        let moved_end = |ed: &EdgeData, head: bool, p: f64, orie: &mut Orientation| -> Result<f64> {
            let p_in = adjust_parameter(ed, head);
            if if head { ed.ver_at_sta } else { ed.ver_at_end } {
                let (_, mut tgsav, nmsav) = ed.geometry.d2_2d(p)?;
                if tgsav.square_magnitude() <= DERIVEE_PREMIERE_NULLE {
                    tgsav = nmsav;
                }
                if ed.geometry.d1_2d(p_in)?.1.dot(&tgsav) < 0.0 {
                    *orie = reverse(*orie);
                }
            }
            Ok(p_in)
        };
        if pos2 != Position::Middle {
            if self.same_vertex {
                return Ok(true);
            }
            let ed = &self.edges[fe];
            let head = pos2 == Position::Head;
            (ind, or2) = if head { (ed.v_sta, Orientation::Forward) } else { (ed.v_end, Orientation::Reversed) };
            p2 = moved_end(ed, head, p2, &mut orie)?;
        }
        if ori != Orientation::Internal {
            p1 = moved_end(&self.edges[le], ori == Orientation::Forward, p1, &mut orie)?;
        }
        if st == State::On {
            let (stbef, staft) = self.edge_state(p1, p2)?;
            self.intf.boundary.set_state_3d(stbef, staft);
        }
        let decal = if self.fe.internal {
            2
        } else if st == State::In && ori == Orientation::Forward && orie == Orientation::Forward {
            0
        } else {
            1
        };
        let inter = &mut self.intf.intersection;
        inter.orientation = ori;
        inter.level = decal;
        inter.seg_index = num_seg;
        inter.index = ind;
        inter.parameter = p1;
        inter.tolerance = self.edges[le].tolerance;
        inter.state = st;
        self.intf.orientation = or2;
        self.intf.transition = orie;
        self.intf.boundary_transition = bound_ori;
        self.intf.boundary.set_2d(fe as i32, p2);
        Ok(false)
    }

    /// SameVertex(h1, h2): do LE and FE meet at these ends? Then `intersected` says whether they may cross elsewhere.
    fn is_same_vertex(&mut self, h1: bool, h2: bool) -> bool {
        let (le, fe) = (&self.edges[self.le.edge], &self.edges[self.fe.edge]);
        let v1 = if h1 { le.v_sta } else { le.v_end };
        let v2 = if h2 { fe.v_sta } else { fe.v_end };
        if v1 != v2 {
            return false;
        }
        let conic = |e: &EdgeData| matches!(e.geometry.get_type(), CurveType::Line | CurveType::Circle | CurveType::Ellipse);
        self.intersected = !(conic(le) && conic(fe));
        let out_l = if h1 { le.out_lv_sta } else { le.out_lv_end };
        let cut = if h1 { le.cut_at_sta } else { le.cut_at_end };
        let other_case = if out_l { !(self.i_face_test || self.le.internal) } else { !self.i_face_test };
        if other_case && cut {
            // Two outlines that meet do not cross.
            self.intersected = false;
        }
        true
    }

    /// IsBadFace(): a periodic surface used over more than two periods is garbage. The outline of a whole ball may lie one
    /// period beside the face, which makes two periods and in the last digit more: with OCCT such a ball hides nothing.
    pub fn is_bad_face(&self) -> Result<bool> {
        let s = self.face(self.i_face)?.geometry.surface();
        let more = |period: f64, first: f64, last: f64| period * 2.0 + precision::p_confusion() < last - first;
        Ok((s.is_u_periodic()? && more(s.u_period()?, s.first_u_parameter(), s.last_u_parameter()))
            || (s.is_v_periodic()? && more(s.v_period()?, s.first_v_parameter(), s.last_v_parameter())))
    }
}

fn local_geometry(props: &mut CLPropsBase2d, ed: &EdgeData, param: f64) -> Result<(Dir2d, Dir2d, f64)> {
    let c = &ed.geometry;
    props.set_parameter(c, param)?;
    if !props.is_tangent_defined(c)? {
        return Err(Error::DomainError("HLRBRep_Data::LocalGeometry2D"));
    }
    let tg = props.tangent(c)?;
    let cu = props.curvature(c)?;
    let nm = if cu > epsilon(1.0) && !precision::is_infinite(cu) {
        props.normal(c)?
    } else {
        Dir2d::new(-tg.y(), tg.x())?
    };
    Ok((tg, nm, cu))
}

pub(crate) fn reverse(o: Orientation) -> Orientation {
    match o {
        Orientation::Forward => Orientation::Reversed,
        Orientation::Reversed => Orientation::Forward,
        o => o,
    }
}

fn complement(o: Orientation) -> Orientation {
    match o {
        Orientation::Forward => Orientation::Reversed,
        Orientation::Reversed => Orientation::Forward,
        Orientation::Internal => Orientation::External,
        Orientation::External => Orientation::Internal,
    }
}

/// HLRBRep_EdgeFaceTool::CurvatureValue(F, U, V, Tg): the curvature of the surface along `tg`.
fn curvature_value(s: &Surface, u: f64, v: f64, tg: &Dir) -> Result<f64> {
    let d = s.d2(u, v)?;
    let tg = Vec3::from_dir(tg);
    let d1ut = d.d1u.dot(&tg);
    let d1vt = d.d1v.dot(&tg);
    let d1ud1v = d.d1u.dot(&d.d1v);
    let nmu2 = d.d1u.dot(&d.d1u);
    let nmv2 = d.d1v.dot(&d.d1v);
    let det = nmu2 * nmv2 - d1ud1v * d1ud1v;
    if det <= gp::resolution() {
        return Ok(0.0);
    }
    let alfa = (d1ut * nmv2 - d1vt * d1ud1v) / det;
    let beta = (d1vt * nmu2 - d1ut * d1ud1v) / det;
    let (alfa2, beta2, alfabeta) = (alfa * alfa, beta * beta, alfa * beta);
    let mut nm = d.d1u.crossed(&d.d1v);
    nm.divide(nm.magnitude());
    let n = nm.dot(&d.d2u) * alfa2 + 2.0 * nm.dot(&d.d2uv) * alfabeta + nm.dot(&d.d2v) * beta2;
    let den = nmu2 * alfa2 + 2.0 * d1ud1v * alfabeta + nmv2 * beta2;
    Ok(n / den)
}

/// HLRBRep_EdgeFaceTool::UVPoint(Par, E, F): the place of a point of the edge on the surface.
fn uv_point(par: f64, c: &super::curve::HlrCurve, s: &HlrSurface) -> Result<Option<(f64, f64)>> {
    let (e, f) = (c.curve().edge(), s.face());
    if brep_tool::curve_on_surface(e, f).0.is_some() {
        let p = BRepAdaptorCurve2d::new(e, f)?.adaptor().value(par)?;
        return Ok(Some((p.x(), p.y())));
    }
    let proj = ExtPF::with_point(&c.value_3d(par)?, f, ExtFlag::MinMax, ExtAlgo::Grad)?;
    let mut best: Option<(f64, i32)> = None;
    for i in 1..=proj.nb_ext() {
        let d = proj.square_distance(i)?;
        if best.is_none_or(|b| d < b.0) {
            best = Some((d, i));
        }
    }
    Ok(match best {
        Some((_, i)) => Some(proj.parameter(i)?),
        None => None,
    })
}
