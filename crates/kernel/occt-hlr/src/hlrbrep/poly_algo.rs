// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_PolyAlgo`: hidden lines of shapes that carry a mesh. The segments of the mesh along the edges and
//! along the outlines are hidden by the triangles; the outlines run through nodes that are put where the normal of the
//! surface turns away from the eye.

use crate::hlralgo::poly_data::{mask, BiPoint, FaceSide, PolyData, PolyShellData, TriangleData};
use crate::hlralgo::poly_internal::{NodeData, PolyInternalData, PolyInternalNode};
use crate::hlralgo::{self, EdgeStatus, Projector};
use crate::{Error, Result};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface};
use occt_brepbuilder::MakeEdge;
use occt_geom::{GeomSurface, Shape as Continuity};
use occt_gp::{precision, Dir, Pnt, Trsf, XYZ};
use occt_mesh::cslib;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::Orientation;
use occt_topo::{
    top_exp, Builder, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape, Shape, ShapeEnum,
};
use std::collections::VecDeque;

/// The flags of a node.
mod node {
    /// The end of an edge.
    pub const VERT: i32 = 1;
    pub const OUT_L: i32 = 2;
    pub const NORM: i32 = 4;
    /// On a degenerated edge.
    pub const DEGENERATED: i32 = 8;
    pub const EDGE: i32 = 16;
    pub const MOVE: i32 = 32;
}

/// HLRBRep_PolyAlgo
#[derive(Clone)]
pub struct PolyAlgo {
    shapes: Vec<Shape>,
    proj: Projector,
    /// How far from 0 the normal may be along the line of sight to count as an outline.
    pub tol_angular: f64,
    tol_sta: f64,
    tol_end: f64,
    algo: hlralgo::PolyAlgo,
    e_map: IndexedMapOfShape,
    f_map: IndexedMapOfShape,
}

impl Default for PolyAlgo {
    fn default() -> Self {
        PolyAlgo {
            shapes: Vec::new(),
            proj: Projector::default(),
            tol_angular: 0.001,
            tol_sta: 0.1,
            tol_end: 0.9,
            algo: hlralgo::PolyAlgo::default(),
            e_map: IndexedMapOfShape::new(),
            f_map: IndexedMapOfShape::new(),
        }
    }
}

/// A transformation as rows of numbers; `multiply` leaves the translation out for a vector.
struct Matrix {
    loc: [f64; 3],
    mat: [[f64; 3]; 3],
}

impl Matrix {
    fn new(t: &Trsf) -> Result<Matrix> {
        let (l, m) = (t.translation_part(), t.vectorial_part());
        let mut mat = [[0.0; 3]; 3];
        for (i, row) in mat.iter_mut().enumerate() {
            for (j, x) in row.iter_mut().enumerate() {
                *x = m.value(i as i32 + 1, j as i32 + 1)?;
            }
        }
        Ok(Matrix { loc: [l.x(), l.y(), l.z()], mat })
    }
    fn multiply(&self, p: &XYZ, vector: bool) -> XYZ {
        let row = |i: usize| {
            let m = &self.mat[i];
            m[0] * p.x() + m[1] * p.y() + m[2] * p.z() + if vector { 0.0 } else { self.loc[i] }
        };
        XYZ::new(row(0), row(1), row(2))
    }
}

/// An end of a segment: as the projector sees it, where it is in space, and its parameter on the edge.
#[derive(Clone, Copy)]
struct End {
    p: XYZ,
    ti: XYZ,
    u: f64,
}

/// A point of the outline between two nodes.
#[derive(Clone, Copy)]
struct Cut {
    at: End,
    coef: f64,
    /// It is nearer to the first node, which may be moved there.
    moves_first: bool,
}

fn segment(e1: &End, e2: &End, shape_index: i32, sides: &[FaceSide], flags: i32) -> BiPoint {
    let mut bp = BiPoint {
        pnt: [e1.ti, e2.ti],
        pnt_p: [e1.p, e2.p],
        shape_index,
        sides: [FaceSide::default(); 2],
        bounds: Default::default(),
        flags,
    };
    bp.sides[..sides.len()].copy_from_slice(sides);
    bp
}

/// Is a segment between two triangles an outline?
fn is_outline(t1: &TriangleData, t2: &TriangleData) -> bool {
    match (t1.is(mask::SIDE), t2.is(mask::SIDE)) {
        (false, false) => t1.is(mask::BACK) != t2.is(mask::BACK),
        (true, true) => false,
        (true, false) => !t1.is(mask::FLAT) && !t2.is(mask::BACK),
        (false, true) => !t2.is(mask::FLAT) && !t1.is(mask::BACK),
    }
}

impl PolyAlgo {
    pub fn new() -> Self {
        Self::default()
    }
    /// Load(theShape). The shape must carry a mesh.
    pub fn load(&mut self, s: &Shape) {
        self.shapes.push(s.clone());
    }
    pub fn shapes(&self) -> &[Shape] {
        &self.shapes
    }
    /// Remove(theIndex), from 1
    pub fn remove(&mut self, i: usize) -> Result<()> {
        if i == 0 || i > self.shapes.len() {
            return Err(Error::OutOfRange("HLRBRep_PolyAlgo::Remove : unknown Shape"));
        }
        self.shapes.remove(i - 1);
        self.clear();
        Ok(())
    }
    /// Index(theShape): 0 when it is not here.
    pub fn index(&self, s: &Shape) -> usize {
        self.shapes.iter().position(|x| x.is_equal(s)).map_or(0, |i| i + 1)
    }
    /// Projector(theProj)
    pub fn set_projector(&mut self, p: Projector) {
        self.proj = p;
    }
    pub fn projector(&self) -> &Projector {
        &self.proj
    }
    /// TolCoef(theTol): how near to a node, in parts of the segment, an outline takes the node with it.
    pub fn set_tol_coef(&mut self, tol: f64) {
        self.tol_sta = tol;
        self.tol_end = 1.0 - tol;
    }
    pub fn tol_coef(&self) -> f64 {
        self.tol_sta
    }

    fn clear(&mut self) {
        self.algo.shells.clear();
        self.e_map.clear();
        self.f_map.clear();
    }

    /// Update(): finds the outlines and makes the segments of all shapes.
    pub fn update(&mut self) -> Result<()> {
        self.clear();
        if self.shapes.is_empty() {
            return Ok(());
        }
        let shape = Builder.make_compound().into_shape();
        for s in &self.shapes {
            Builder.add(&shape, s)?;
        }
        top_exp::map_shapes(&shape, ShapeEnum::Edge, &mut self.e_map);
        top_exp::map_shapes(&shape, ShapeEnum::Face, &mut self.f_map);
        // The shells, then the faces outside of shells, then the edges outside of faces.
        let mut shells = Vec::new();
        let mut seen = MapOfShape::new();
        let shell_shapes = Explorer::find(&shape, ShapeEnum::Shell);
        let faces = |s: &Shape, avoid| -> Vec<Face> { Explorer::new(s, ShapeEnum::Face, avoid).map(Face::from_shape_unchecked).collect() };
        let parts = shell_shapes.map(|s| (faces(&s, ShapeEnum::Shape), s, true)).chain([(faces(&shape, ShapeEnum::Shell), shape.clone(), false)]);
        for (faces, s, is_shell) in parts {
            let faces: Vec<Face> = faces
                .into_iter()
                .filter(|f| brep_tool::triangulation(f).0.is_some() && seen.add(f.as_shape()))
                .collect();
            if !faces.is_empty() {
                let closed = is_shell && is_closed(&s);
                shells.push(Shell::new(self)?.of_faces(&s, &faces, closed, &mut seen)?);
            }
        }
        if Explorer::new(&shape, ShapeEnum::Edge, ShapeEnum::Face).more() {
            shells.push(Shell::new(self)?.of_edges(&shape, &mut seen)?);
        }
        if shells.is_empty() {
            self.e_map.clear();
            self.f_map.clear();
            return Ok(());
        }
        self.algo.shells = shells;
        self.algo.update()
    }

    /// The loop over InitShow, MoreShow and NextShow: the segments with the number of their shell, from 0.
    pub fn segments(&self) -> impl Iterator<Item = (usize, &BiPoint)> {
        self.algo.shells.iter().enumerate().flat_map(|(s, sh)| sh.edges.iter().map(move |bp| (s, bp)))
    }
    /// Hide(theStatus, ...): which parts of a segment are seen.
    pub fn hide(&self, shell: usize, bp: &BiPoint) -> EdgeStatus {
        self.algo.hide(shell, bp)
    }
    /// The edge a segment belongs to, or the face for an outline inside one.
    pub fn shape_of(&self, bp: &BiPoint) -> &Shape {
        let map = if bp.is(BiPoint::INT_LINE) { &self.f_map } else { &self.e_map };
        map.find_key(bp.shape_index as usize)
    }

    /// OutLinedShape(theShape): the shape with the outlines inside its faces as edges.
    pub fn out_lined_shape(&self, s: &Shape) -> Result<Option<Shape>> {
        if s.is_null() {
            return Ok(None);
        }
        let result = Builder.make_compound().into_shape();
        Builder.add(&result, s)?;
        let mut map = MapOfShape::new();
        for t in [ShapeEnum::Edge, ShapeEnum::Face] {
            Explorer::find(s, t).for_each(|x| {
                map.add(&x);
            });
        }
        for (_, bp) in self.segments().filter(|(_, bp)| bp.is(BiPoint::INT_LINE)) {
            if map.contains(self.f_map.find_key(bp.shape_index as usize)) {
                let [p1, p2] = bp.pnt.map(Pnt::from_xyz);
                let mk = MakeEdge::from_points(&p1, &p2)?;
                Builder.add(&result, mk.edge()?)?;
            }
        }
        Ok(Some(result))
    }
}

/// A shell is closed by its flag, or when every edge is run through as often forward as reversed.
fn is_closed(shell: &Shape) -> bool {
    if shell.closed() {
        return true;
    }
    let mut em = IndexedMapOfShape::new();
    top_exp::map_shapes(shell, ShapeEnum::Edge, &mut em);
    let mut flag = vec![0; em.extent() + 1];
    for e in Explorer::find(shell, ShapeEnum::Edge).map(Edge::from_shape_unchecked) {
        if !brep_tool::degenerated(&e) {
            match e.orientation() {
                Orientation::Forward => flag[em.find_index(&e)] += 1,
                Orientation::Reversed => flag[em.find_index(&e)] -= 1,
                _ => {}
            }
        }
    }
    flag.iter().all(|n| *n == 0)
}

/// What StoreShell(...) works on: the triangles of the faces of one shell, by the number of the face, and its segments.
struct Shell<'a> {
    a: &'a PolyAlgo,
    t: Matrix,
    ti: Matrix,
    pid: Vec<Option<PolyInternalData>>,
    list: VecDeque<BiPoint>,
}

const NO_FACE: Error = Error::NoSuchObject("HLRBRep_PolyAlgo: a face of another shell");

impl<'a> Shell<'a> {
    fn new(a: &'a PolyAlgo) -> Result<Self> {
        Ok(Shell {
            a,
            t: Matrix::new(a.proj.transformation())?,
            ti: Matrix::new(a.proj.inverted_transformation())?,
            pid: vec![None; a.f_map.extent() + 1],
            list: VecDeque::new(),
        })
    }

    fn pid(&mut self, f: i32) -> Result<&mut PolyInternalData> {
        self.pid.get_mut(f as usize).and_then(|p| p.as_mut()).ok_or(NO_FACE)
    }
    fn node(&mut self, f: i32, n: i32) -> Result<&mut PolyInternalNode> {
        self.pid(f)?.pinod.get_mut(n as usize).ok_or(Error::OutOfRange("HLRAlgo_PolyInternalData: a node"))
    }
    /// The transformation of what lies at a location, seen by the projector.
    fn located(&self, l: &occt_topo::Location) -> Result<Matrix> {
        let mut t = *l.transformation();
        t.pre_multiply(self.a.proj.transformation());
        Matrix::new(&t)
    }

    /// StoreShell(...) for the faces of a shell, or for those without one.
    fn of_faces(mut self, shape: &Shape, faces: &[Face], closed: bool, seen: &mut MapOfShape) -> Result<PolyShellData> {
        let numbers: Vec<usize> = faces.iter().map(|f| self.a.f_map.find_index(f.as_shape())).collect();
        for (f, i) in faces.iter().zip(&numbers) {
            self.load_face(*i as i32, f)?;
        }
        let mut ef = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(shape, ShapeEnum::Edge, ShapeEnum::Face, &mut ef);
        for i in 1..self.pid.len() {
            if self.pid[i].is_none() {
                continue;
            }
            for e in Explorer::find(self.a.f_map.find_key(i), ShapeEnum::Edge) {
                if seen.add(&e) {
                    let index = self.a.e_map.find_index(&e) as i32;
                    let e = Edge::from_shape_unchecked(e);
                    match ef.seek(e.as_shape()) {
                        Some(faces) => {
                            let faces: Vec<Face> = faces.iter().cloned().map(Face::from_shape_unchecked).collect();
                            self.edge_on_faces(index, e, &faces)?;
                        }
                        None => self.edge_alone(index, &e)?,
                    }
                }
            }
        }
        self.insert_on_out_line()?;
        self.check_fr_back_triangles()?;
        self.update_out_lines();
        self.update_edges_bi_points(closed)?;
        let faces = numbers.iter().map(|i| self.poly_data(*i, closed)).collect::<Result<_>>()?;
        Ok(PolyShellData { faces, edges: self.list, ..Default::default() })
    }

    /// StoreShell(...) for the edges without a face.
    fn of_edges(mut self, shape: &Shape, seen: &mut MapOfShape) -> Result<PolyShellData> {
        for e in Explorer::new(shape, ShapeEnum::Edge, ShapeEnum::Face) {
            if seen.add(&e) {
                self.edge_alone(self.a.e_map.find_index(&e) as i32, &Edge::from_shape_unchecked(e))?;
            }
        }
        Ok(PolyShellData { edges: self.list, ..Default::default() })
    }

    /// The triangles of a face, with the normals at the nodes.
    fn load_face(&mut self, i: i32, f: &Face) -> Result<()> {
        let (tr, loc) = brep_tool::triangulation(f);
        let tr = tr.ok_or(Error::NoSuchObject("HLRBRep_PolyAlgo: a triangulation"))?;
        let tr = tr.read();
        let tt = self.located(&loc)?;
        let mut pid = PolyInternalData::new(tr.nb_nodes(), tr.nb_triangles());
        for (td, t) in pid.tdata[1..].iter_mut().zip(&tr.triangles) {
            td.nodes = t.map(|n| n as i32);
            if f.orientation() == Orientation::Reversed {
                td.nodes.reverse();
            }
        }
        for (n, p) in pid.pinod[1..].iter_mut().zip(&tr.nodes) {
            n.data.point = tt.multiply(&p.xyz(), false);
        }
        if pid.tdata[1..].iter().any(|t| t.nodes.iter().any(|n| *n < 1 || *n as usize > tr.nb_nodes())) {
            return Err(Error::OutOfRange("HLRBRep_PolyAlgo: a triangle without its nodes"));
        }
        pid.update_links();
        self.pid[i as usize] = Some(pid);
        if tr.has_uv_nodes() {
            let has_surf = brep_tool::surface(f).0.is_some();
            let surf = if has_surf { Some(BRepAdaptorSurface::new(f, false)?) } else { None };
            for n in 1..=tr.nb_nodes() {
                let data = &mut self.node(i, n as i32)?.data;
                if let Some(uv) = tr.uv_node(n) {
                    data.uv = uv.xy();
                }
                if let Some([x, y, z]) = tr.normal(n) {
                    data.normal = Dir::new(x as f64, y as f64, z as f64)?.xyz();
                }
                let done = self.normal(i, n as i32, surf.as_ref())?;
                let n = self.node(i, n as i32)?;
                if done {
                    n.indices.flag |= node::NORM;
                } else {
                    n.indices.flag &= !node::NORM;
                    n.data.scal = 0.0;
                }
            }
        }
        for t in 1..=tr.nb_triangles() {
            self.orient_triangle(i, t as i32)?;
        }
        Ok(())
    }

    /// Normal(theNodeIndex, ..., theToOrient = false): the normal of the surface at a node, from the mesh or from the
    /// surface, and how far it turns to the eye. False when there is none.
    fn normal(&mut self, f: i32, n: i32, surf: Option<&BRepAdaptorSurface>) -> Result<bool> {
        let data = self.node(f, n)?.data;
        let mut normal = data.normal;
        if normal.square_modulus() < precision::confusion() {
            let Some(surf) = surf else { return Ok(false) };
            let d = surf.d1(data.uv.x(), data.uv.y())?;
            let (_, mut norm) = occt_geom::cslib::normal(&d.d1u, &d.d1v, precision::angular());
            if norm.is_none() {
                let d = surf.d2(data.uv.x(), data.uv.y())?;
                norm = match cslib::normal_d2(&d.d1u, &d.d1v, &d.d2u, &d.d2v, &d.d2uv, precision::angular()) {
                    (true, _, norm) => norm,
                    _ => return Ok(false),
                };
            }
            let Some(norm) = norm else { return Ok(false) };
            normal = norm.xyz();
        }
        let persp = self.a.proj.perspective();
        normal = self.t.multiply(&normal, persp);
        let mut scal = 0.0;
        if let Some(average) = self.average_normal(f, n)? {
            if normal.dot(average) < 0.0 {
                normal.reverse();
            }
            let mut eye_dir = XYZ::new(0.0, 0.0, -1.0);
            if persp {
                eye_dir = XYZ::new(data.point.x(), data.point.y(), data.point.z() - self.a.proj.focus()?);
                let m = eye_dir.modulus();
                if m > 0.0 {
                    eye_dir.divide(m);
                }
            }
            scal = normal.dot(eye_dir);
        } else {
            normal = XYZ::new(1.0, 0.0, 0.0);
        }
        let on_outline = if scal > 0.0 { scal < self.a.tol_angular } else { -scal < self.a.tol_angular };
        let n = self.node(f, n)?;
        if on_outline {
            scal = 0.0;
            n.indices.flag |= node::OUT_L;
        }
        n.data.normal = normal;
        n.data.scal = scal;
        Ok(true)
    }

    /// AverageNormal(iNode, ...): the sum of the normals of the triangles around a node. Around a node that a triangle
    /// without an area ties to another, those around the other one count too.
    fn average_normal(&mut self, f: i32, n: i32) -> Result<Option<XYZ>> {
        let pid = &*self.pid(f)?;
        let first = pid.pinod[n as usize].indices.nd_sg;
        let mut sum = XYZ::new(0.0, 0.0, 0.0);
        let mut ok = false;
        let mut tied = 0;
        let mut around = |center: i32, tied: &mut i32| -> Result<()> {
            let mut s = first;
            let mut left = pid.nb_piseg;
            while s != 0 && !ok {
                occt_parallel::tick();
                let seg = &pid.piseg[s as usize];
                for t in [seg.conex1, seg.conex2] {
                    if t != 0 {
                        ok |= add_normal_on_triangle(pid, t, center, tied, &mut sum);
                    }
                }
                s = seg.next_around(center);
                left = left.checked_sub(1).ok_or(ENDLESS)?;
            }
            Ok(())
        };
        around(n, &mut tied)?;
        if tied != 0 {
            around(tied, &mut 0)?;
        }
        let d = (sum.x() * sum.x() + sum.y() * sum.y() + sum.z() * sum.z()).sqrt();
        Ok((ok && d >= 1.0e-10).then_some(sum))
    }

    /// InitBiPointsWithConnexity(...) for an edge with its polygons on the meshes of one or two faces; of more faces OCCT
    /// makes nothing.
    fn edge_on_faces(&mut self, i_edge: i32, mut e: Edge, faces: &[Face]) -> Result<()> {
        if faces.is_empty() || faces.len() > 2 {
            return Ok(());
        }
        let index: Vec<i32> = faces.iter().map(|f| self.a.f_map.find_index(f.as_shape()) as i32).collect();
        let mut polygons = Vec::new();
        for (k, f) in faces.iter().enumerate() {
            if k == 1 && index[0] == index[1] {
                // The other side of a seam.
                e.reverse();
            }
            let (tr, loc) = brep_tool::triangulation(f);
            match brep_tool::polygon_on_triangulation(&e, tr.as_ref(), &loc) {
                Some(p) => polygons.push(p),
                None => return Ok(()),
            }
        }
        let mut flag = 0;
        if let [f1, f2] = faces {
            let rg = brep_tool::continuity_faces(&e, f1, f2);
            if rg >= Continuity::G1 {
                flag |= BiPoint::RG1_LINE;
            }
            if rg >= Continuity::G2 {
                flag |= BiPoint::RGN_LINE;
            }
        }
        let nb = polygons[0].nodes.len();
        if nb == 0 || polygons.iter().any(|p| p.nodes.len() < nb) || polygons[0].parameters.len() < nb {
            return Err(Error::OutOfRange("HLRBRep_PolyAlgo: the polygons of an edge"));
        }
        let nodes = |k: usize| -> Vec<(i32, i32)> { index.iter().zip(&polygons).map(|(f, p)| (*f, p.nodes[k] as i32)).collect() };
        for k in [0, nb - 1] {
            for (f, n) in nodes(k) {
                self.node(f, n)?.indices.flag |= node::VERT;
            }
        }
        for k in 0..nb {
            let par = polygons[0].parameters[k];
            for (f, n) in nodes(k) {
                let n = self.node(f, n)?;
                if n.indices.edg1 == 0 || n.indices.edg1 == i_edge {
                    n.indices.edg1 = i_edge;
                    n.data.pcu1 = par;
                } else {
                    n.indices.edg2 = i_edge;
                    n.data.pcu2 = par;
                }
            }
        }
        let first = nodes(0);
        let mut e2 = self.end_at(first[0], i_edge, 0.0)?;
        for (f, n) in &first {
            self.node(*f, *n)?.indices.flag |= node::EDGE;
        }
        if polygons[0].nodes[0] == polygons[0].nodes[nb - 1] {
            let pc = BRepAdaptorCurve2d::new(&e, &faces[0])?;
            if pc.is_periodic()? {
                e2.u -= pc.period()?;
            }
        }
        if nb == 2 && brep_tool::degenerated(&e) {
            for (f, n) in &first {
                self.check_degenerated_segment(*f, *n)?;
            }
            // OCCT walks around the last node from the first segment at the first one.
            for ((f, n1), (_, n2)) in first.iter().zip(nodes(1)) {
                let start = self.node(*f, *n1)?.indices.nd_sg;
                self.update_around(*f, *n1, start)?;
                self.update_around(*f, n2, start)?;
            }
            return Ok(());
        }
        let bcurv = BRepAdaptorCurve::new(&e)?;
        for k in 1..nb {
            let mut e1 = e2;
            let (from, to) = (nodes(k - 1), nodes(k));
            e2 = self.end_at(to[0], i_edge, e1.u)?;
            self.node(to[0].0, to[0].1)?.indices.flag |= node::EDGE;
            let sides: Vec<FaceSide> = from.iter().zip(&to).map(|((f, p1), (_, p2))| FaceSide { face: *f, p1: *p1, p2: *p2 }).collect();
            self.interpolation(i_edge, &bcurv, &mut e1, &mut e2, &sides, flag)?;
        }
        Ok(())
    }

    /// A node as an end of a segment on the edge; `u` when the edge is not one of the two the node remembers.
    fn end_at(&mut self, (f, n): (i32, i32), i_edge: i32, mut u: f64) -> Result<End> {
        let n = *self.node(f, n)?;
        if n.indices.edg1 == i_edge {
            u = n.data.pcu1;
        } else if n.indices.edg2 == i_edge {
            u = n.data.pcu2;
        }
        Ok(End { p: n.data.point, ti: self.ti.multiply(&n.data.point, false), u })
    }

    /// InitBiPointsWithConnexity(...) for an edge of its own, with a polygon in space.
    fn edge_alone(&mut self, i_edge: i32, e: &Edge) -> Result<()> {
        let (Some(polygon), loc) = brep_tool::polygon3d(e) else { return Ok(()) };
        let tt = self.located(&loc)?;
        let mut last: Option<End> = None;
        for p in &polygon.nodes {
            let p = tt.multiply(&p.xyz(), false);
            let end = End { p, ti: self.ti.multiply(&p, false), u: 0.0 };
            if let Some(last) = last {
                self.list.push_front(segment(&last, &end, i_edge, &[], 0));
            }
            last = Some(end);
        }
        Ok(())
    }

    /// Interpolation(theList, ...): the segment between two nodes of an edge, cut where the outline of one of its faces
    /// crosses it.
    fn interpolation(&mut self, i_edge: i32, c: &BRepAdaptorCurve, e1: &mut End, e2: &mut End, sides: &[FaceSide], flag: i32) -> Result<()> {
        let cuts: Vec<Option<Cut>> = sides.iter().map(|s| self.cut(c, e1, e2, s)).collect::<Result<_>>()?;
        let swapped: Vec<FaceSide> = sides.iter().rev().copied().collect();
        match (cuts[0], cuts.get(1).copied().flatten()) {
            (None, None) => self.list.push_front(segment(e1, e2, i_edge, sides, flag)),
            (Some(c3), None) => self.move_or_insert_point(i_edge, e1, e2, sides, &c3, flag)?,
            (None, Some(c4)) => self.move_or_insert_point(i_edge, e1, e2, &swapped, &c4, flag)?,
            (Some(c3), Some(c4)) if (c4.coef - c3.coef).abs() < self.a.tol_sta => {
                self.move_or_insert_point(i_edge, e1, e2, &swapped, &c4, flag)?
            }
            (Some(c3), Some(c4)) if c4.coef < c3.coef => self.move_or_insert_points(i_edge, e1, e2, &swapped, &c4, &c3, flag)?,
            (Some(c3), Some(c4)) => self.move_or_insert_points(i_edge, e1, e2, sides, &c3, &c4, flag)?,
        }
        Ok(())
    }

    /// Interpolation(theU1, theU2, ...): where the outline of a face crosses the segment.
    fn cut(&mut self, c: &BRepAdaptorCurve, e1: &End, e2: &End, s: &FaceSide) -> Result<Option<Cut>> {
        let (n1, n2) = (self.node(s.face, s.p1)?.data, self.node(s.face, s.p2)?.data);
        let Some((coef, moves_first)) = self.new_node(&n1, &n2) else { return Ok(None) };
        let u = e1.u + (e2.u - e1.u) * coef;
        let ti = c.d0(u)?.xyz();
        Ok(Some(Cut { at: End { p: self.t.multiply(&ti, false), ti, u }, coef, moves_first }))
    }

    /// NewNode(...): how far from the first node to the second the normal turns away from the eye.
    fn new_node(&self, n1: &NodeData, n2: &NodeData) -> Option<(f64, bool)> {
        let tol = self.a.tol_angular * 0.5;
        if (n1.scal >= tol && n2.scal <= -tol) || (n2.scal >= tol && n1.scal <= -tol) {
            let mut coef = n1.scal / (n2.scal - n1.scal);
            if coef < 0.0 {
                coef = -coef;
            }
            return Some((coef, coef < 0.5));
        }
        None
    }

    /// The nodes at one end of the segment go to the point of the outline near it.
    fn move_end(&mut self, i_edge: i32, sides: &[FaceSide], c: &Cut, first: bool) -> Result<()> {
        for s in sides {
            let n = if first { s.p1 } else { s.p2 };
            let nod = self.node(s.face, n)?;
            nod.data.point = c.at.p;
            if nod.indices.edg1 == i_edge {
                nod.data.pcu1 = c.at.u;
            } else if nod.indices.edg2 == i_edge {
                nod.data.pcu2 = c.at.u;
            }
            nod.data.scal = 0.0;
            nod.indices.flag |= node::OUT_L;
            self.update_around_node(s.face, n)?;
        }
        Ok(())
    }

    /// Moves the first node of the segment to the point when it is near and no end of the edge.
    fn move_first(&mut self, i_edge: i32, e1: &mut End, sides: &[FaceSide], c: &Cut) -> Result<bool> {
        if !c.moves_first || self.node(sides[0].face, sides[0].p1)?.indices.flag & node::VERT != 0 || c.coef >= self.a.tol_sta {
            return Ok(false);
        }
        for s in sides {
            self.change_node(s.face, s.p1, s.p2, c.coef, c.at.p, true)?;
        }
        *e1 = c.at;
        self.move_end(i_edge, sides, c, true)?;
        // The segment before it ends there.
        let last = self.list.front_mut().ok_or(Error::NoSuchObject("HLRBRep_PolyAlgo: a segment before the node"))?;
        last.pnt_p[1] = c.at.p;
        last.pnt[1] = c.at.ti;
        Ok(true)
    }

    fn may_move_last(&mut self, sides: &[FaceSide], c: &Cut) -> Result<bool> {
        Ok(!c.moves_first && self.node(sides[0].face, sides[0].p2)?.indices.flag & node::VERT == 0 && c.coef > self.a.tol_end)
    }

    /// MoveOrInsertPoint(...) with one point.
    fn move_or_insert_point(&mut self, i_edge: i32, e1: &mut End, e2: &mut End, sides: &[FaceSide], c: &Cut, flag: i32) -> Result<()> {
        let mut inserts = !self.move_first(i_edge, e1, sides, c)?;
        if self.may_move_last(sides, c)? {
            inserts = false;
            for s in sides {
                self.change_node(s.face, s.p1, s.p2, c.coef, c.at.p, false)?;
            }
            *e2 = c.at;
            self.move_end(i_edge, sides, c, false)?;
        }
        if !inserts {
            self.list.push_front(segment(e1, e2, i_edge, sides, flag));
            return Ok(());
        }
        let p3 = self.add_nodes(i_edge, sides, c)?;
        for (s, p3) in sides.iter().zip(&p3) {
            self.pid(s.face)?.split_edge(s.p1, s.p2, *p3);
        }
        for (s, p3) in sides.iter().zip(&p3) {
            self.update_around_node(s.face, *p3)?;
        }
        let to: Vec<FaceSide> = sides.iter().zip(&p3).map(|(s, p)| FaceSide { p2: *p, ..*s }).collect();
        let from: Vec<FaceSide> = sides.iter().zip(&p3).map(|(s, p)| FaceSide { p1: *p, ..*s }).collect();
        self.list.push_front(segment(e1, &c.at, i_edge, &to, flag));
        self.list.push_front(segment(&c.at, e2, i_edge, &from, flag));
        Ok(())
    }

    /// AddNode for the point on every face of the segment.
    fn add_nodes(&mut self, i_edge: i32, sides: &[FaceSide], c: &Cut) -> Result<Vec<i32>> {
        let mut p3 = Vec::new();
        for s in sides {
            p3.push(self.pid(s.face)?.add_node(s.p1, s.p2, c.coef, c.at.p));
        }
        for (s, n) in sides.iter().zip(&p3) {
            let n = self.node(s.face, *n)?;
            n.indices.edg1 = i_edge;
            n.data.pcu1 = c.at.u;
            n.data.scal = 0.0;
            n.indices.flag |= node::OUT_L | node::EDGE;
        }
        Ok(p3)
    }

    /// MoveOrInsertPoint(...) with two points, `c3` on the outline of the first face and `c4` on that of the second.
    #[allow(clippy::too_many_arguments)]
    fn move_or_insert_points(
        &mut self,
        i_edge: i32,
        e1: &mut End,
        e2: &mut End,
        sides: &[FaceSide],
        c3: &Cut,
        c4: &Cut,
        flag: i32,
    ) -> Result<()> {
        let swapped: Vec<FaceSide> = sides.iter().rev().copied().collect();
        let inserts3 = !self.move_first(i_edge, e1, sides, c3)?;
        let mut inserts4 = true;
        if self.may_move_last(sides, c4)? {
            inserts4 = false;
            for s in &swapped {
                self.change_node(s.face, s.p1, s.p2, c4.coef, c4.at.p, false)?;
            }
            *e2 = c4.at;
            self.move_end(i_edge, sides, c4, false)?;
        }
        match (inserts3, inserts4) {
            (false, false) => self.list.push_front(segment(e1, e2, i_edge, sides, flag)),
            (true, false) => self.move_or_insert_point(i_edge, e1, e2, sides, c3, flag)?,
            (false, true) => self.move_or_insert_point(i_edge, e1, e2, &swapped, c4, flag)?,
            (true, true) => {
                let p3 = self.add_nodes(i_edge, sides, c3)?;
                let p4 = self.add_nodes(i_edge, sides, c4)?;
                let (s1, s2) = (sides[0], sides[1]);
                self.pid(s1.face)?.split_edge(s1.p1, s1.p2, p3[0]);
                self.pid(s2.face)?.split_edge(s2.p1, s2.p2, p3[1]);
                self.pid(s2.face)?.split_edge(p3[1], s2.p2, p4[1]);
                self.pid(s1.face)?.split_edge(p3[0], s1.p2, p4[0]);
                for p in [&p3, &p4] {
                    self.update_around_node(s1.face, p[0])?;
                    self.update_around_node(s2.face, p[1])?;
                }
                let between = |a: [i32; 2], b: [i32; 2]| {
                    [FaceSide { face: s1.face, p1: a[0], p2: b[0] }, FaceSide { face: s2.face, p1: a[1], p2: b[1] }]
                };
                let (a, b) = ([s1.p1, s2.p1], [s1.p2, s2.p2]);
                let (p3, p4) = ([p3[0], p3[1]], [p4[0], p4[1]]);
                self.list.push_front(segment(e1, &c3.at, i_edge, &between(a, p3), flag));
                self.list.push_front(segment(&c3.at, &c4.at, i_edge, &between(p3, p4), flag));
                self.list.push_front(segment(&c4.at, e2, i_edge, &between(p4, b), flag));
            }
        }
        Ok(())
    }

    /// InsertOnOutLine(thePID): nodes where the outline crosses the segments inside the faces.
    fn insert_on_out_line(&mut self) -> Result<()> {
        for f in 1..self.pid.len() as i32 {
            if self.pid[f as usize].is_none() {
                continue;
            }
            let face = Face::from_shape_unchecked(self.a.f_map.find_key(f as usize).clone());
            let (surf, loc) = brep_tool::surface(&face);
            let tt = self.located(&loc)?;
            let mut outline = false;
            for s in 1..=self.pid(f)?.nb_piseg {
                let seg = self.pid(f)?.piseg[s];
                if seg.conex1 == 0 || seg.conex2 == 0 {
                    continue;
                }
                let (ip1, ip2) = (seg.lst_sg1, seg.lst_sg2);
                let (n1, n2) = (*self.node(f, ip1)?, *self.node(f, ip2)?);
                if n1.indices.flag & node::OUT_L != 0 && n2.indices.flag & node::OUT_L != 0 {
                    outline = true;
                    continue;
                }
                let (s1, s2, tol) = (n1.data.scal, n2.data.scal, self.a.tol_angular);
                if !((s1 >= tol && s2 <= -tol) || (s2 >= tol && s1 <= -tol)) {
                    continue;
                }
                outline = true;
                let Some((coef, moves_first)) = self.new_node(&n1.data, &n2.data) else { continue };
                let coef2 = 1.0 - coef;
                let p = match &surf {
                    Some(surf) => {
                        let uv = n1.data.uv * coef2 + n2.data.uv * coef;
                        surf.d0(uv.x(), uv.y())?.xyz()
                    }
                    None => n1.data.point * coef2 + n2.data.point * coef,
                };
                let p = tt.multiply(&p, false);
                let near = if moves_first { coef < self.a.tol_sta } else { coef > self.a.tol_end };
                let (moved, flags) = if moves_first { (ip1, n1.indices.flag) } else { (ip2, n2.indices.flag) };
                if near && flags & node::EDGE == 0 {
                    self.change_node(f, ip1, ip2, coef, p, moves_first)?;
                    let n = self.node(f, moved)?;
                    n.data.scal = 0.0;
                    n.indices.flag |= node::OUT_L;
                } else {
                    let ip3 = self.pid(f)?.add_node(ip1, ip2, coef, p);
                    self.pid(f)?.split_edge(ip1, ip2, ip3);
                    self.update_around_node(f, ip3)?;
                    let n = self.node(f, ip3)?;
                    n.data.scal = 0.0;
                    n.indices.flag |= node::OUT_L;
                }
            }
            if outline {
                self.pid(f)?.int_out_l = true;
            }
        }
        Ok(())
    }

    /// CheckFrBackTriangles(theList, thePID): a triangle that looks the other way than the surface at its nodes is turned
    /// by moving one of its nodes over the side opposite to it.
    fn check_fr_back_triangles(&mut self) -> Result<()> {
        let mut modified = true;
        let mut i_loop = 0;
        while modified && i_loop < 4 {
            occt_parallel::tick();
            i_loop += 1;
            modified = false;
            let mut moved = false;
            for f in 1..self.pid.len() as i32 {
                if self.pid[f as usize].is_none() {
                    continue;
                }
                for t in 1..=self.pid(f)?.nb_tdata {
                    let td = self.pid(f)?.tdata[t];
                    if td.is(mask::SIDE) || !td.is(mask::FR_BACK) {
                        continue;
                    }
                    modified = true;
                    // For each node the length of the side opposite to it and the way over it.
                    let mut ways = [(0.0, 0.0, 0.0); 3];
                    for (i, way) in ways.iter_mut().enumerate() {
                        let n = |k: usize| td.nodes[(i + k) % 3];
                        let flag = self.node(f, n(0))?.indices.flag;
                        if (flag & (node::EDGE | node::OUT_L) != 0 && i_loop == 1) || flag & node::VERT != 0 {
                            continue;
                        }
                        let (p, a, b) = (self.node(f, n(0))?.data.point, self.node(f, n(1))?.data.point, self.node(f, n(2))?.data.point);
                        let (dx, dy) = (b.x() - a.x(), b.y() - a.y());
                        let d = (dx * dx + dy * dy).sqrt();
                        let (nx, ny) = (-dy / d, dx / d);
                        let (dx, dy) = (p.x() - a.x(), p.y() - a.y());
                        let mut dd = -(dx * nx + dy * ny);
                        if dd < 0.0 {
                            dd -= d * 0.01;
                        } else {
                            dd += d * 0.01;
                        }
                        *way = (d, nx * dd, ny * dd);
                    }
                    let [d1, d2, d3] = ways.map(|w| w.0);
                    let i = if d1 > d2 && d1 > d3 {
                        0
                    } else if d2 > d3 && d2 > d1 {
                        1
                    } else if d3 > d1 && d3 > d2 {
                        2
                    } else {
                        continue;
                    };
                    let n = self.node(f, td.nodes[i])?;
                    n.data.point.set_x(n.data.point.x() + ways[i].1);
                    n.data.point.set_y(n.data.point.y() + ways[i].2);
                    n.indices.flag |= node::MOVE;
                    self.update_around_node(f, td.nodes[i])?;
                    moved = true;
                }
            }
            if !moved {
                continue;
            }
            // The segments and the nodes of the other face go with the nodes that moved.
            for k in 0..self.list.len() {
                let sides = self.list[k].sides;
                for (this, other) in [(sides[0], sides[1]), (sides[1], sides[0])] {
                    if this.face == 0 {
                        continue;
                    }
                    for end in 0..2 {
                        let at = |s: &FaceSide| if end == 0 { s.p1 } else { s.p2 };
                        let n = *self.node(this.face, at(&this))?;
                        if n.indices.flag & node::MOVE == 0 {
                            continue;
                        }
                        let p = n.data.point;
                        self.list[k].pnt_p[end] = p;
                        self.list[k].pnt[end] = self.ti.multiply(&p, false);
                        if other.face != 0 {
                            let o = self.node(other.face, at(&other))?;
                            o.data.point.set_x(p.x());
                            o.data.point.set_y(p.y());
                            self.update_around_node(other.face, at(&other))?;
                        }
                    }
                }
            }
            for pid in self.pid.iter_mut().flatten() {
                pid.pinod.iter_mut().for_each(|n| n.indices.flag &= !node::MOVE);
            }
        }
        Ok(())
    }

    /// ChangeNode(...): node `ip1`, or `ip2`, goes to `p`, with everything else from in between the two.
    fn change_node(&mut self, f: i32, ip1: i32, ip2: i32, coef: f64, p: XYZ, first: bool) -> Result<()> {
        let (n1, n2) = (self.node(f, ip1)?.data, self.node(f, ip2)?.data);
        let n = if first { ip1 } else { ip2 };
        let data = &mut self.node(f, n)?.data;
        data.point = p;
        data.between(&n1, &n2, coef);
        self.update_around_node(f, n)
    }

    /// UpdateAroundNode(theINode, ...): the triangles around a node are seen anew.
    fn update_around_node(&mut self, f: i32, n: i32) -> Result<()> {
        let start = self.node(f, n)?.indices.nd_sg;
        self.update_around(f, n, start)
    }
    fn update_around(&mut self, f: i32, n: i32, start: i32) -> Result<()> {
        let mut s = start;
        let mut left = self.pid(f)?.nb_piseg;
        while s != 0 {
            occt_parallel::tick();
            let seg = self.pid(f)?.piseg[s as usize];
            for t in [seg.conex1, seg.conex2] {
                if t != 0 {
                    self.orient_triangle(f, t)?;
                }
            }
            s = seg.next_around(n);
            left = left.checked_sub(1).ok_or(ENDLESS)?;
        }
        Ok(())
    }

    /// OrientTriangle(theITri, ...): does the surface show its back at the triangle, does the triangle itself, or is it
    /// seen from the side?
    fn orient_triangle(&mut self, f: i32, t: i32) -> Result<()> {
        let persp = if self.a.proj.perspective() { Some(self.a.proj.focus()?) } else { None };
        let pid = self.pid(f)?;
        let mut td = pid.tdata[t as usize];
        let nodes = td.nodes.map(|n| pid.pinod[n as usize]);
        td.set(mask::FLAT | mask::ON_OUT_LINE, false);
        let seen_from_the_side = |td: &mut TriangleData| {
            td.set(mask::SIDE, true);
            td.set(mask::BACK, false);
        };
        if nodes.iter().all(|n| n.indices.flag & node::OUT_L != 0) {
            seen_from_the_side(&mut td);
            td.set(mask::ON_OUT_LINE, true);
        } else {
            // The node that turns to the eye, or from it, the most.
            let (mut s, mut most) = (0.0, 0.0);
            for (i, n) in nodes.iter().enumerate().filter(|(_, n)| n.indices.flag & node::OUT_L == 0) {
                let x = n.data.scal;
                if i == 0 || most < x.abs() {
                    s = x;
                    most = x.abs();
                }
            }
            td.set(mask::SIDE, false);
            td.set(mask::BACK, s > 0.0);
            let [p1, p2, p3] = nodes.map(|n| n.data.point);
            let (mut d12, mut d23, d31) = (p2 - p1, p3 - p2, p1 - p3);
            let (l12, l23) = (d12.modulus(), d23.modulus());
            let mut flat = l12 <= 1.0e-10 || l23 < 1.0e-10 || d31.modulus() < 1.0e-10;
            if !flat {
                d12.multiply(1.0 / l12);
                d23.multiply(1.0 / l23);
                let mut d = d12.crossed(d23);
                let norm = d.modulus();
                flat = norm < 1.0e-5;
                if !flat {
                    let mut o = match persp {
                        Some(focus) => {
                            d.multiply(1.0 / norm);
                            d.z() * focus - d.dot(p1)
                        }
                        None => d.z() / norm,
                    };
                    td.set(mask::OR_BACK, o < 0.0);
                    if o < 0.0 {
                        o = -o;
                    }
                    if o < 1.0e-10 {
                        seen_from_the_side(&mut td);
                    }
                }
            }
            if flat {
                td.set(mask::FLAT, true);
                seen_from_the_side(&mut td);
            }
        }
        td.set(mask::FR_BACK, td.is(mask::BACK) != td.is(mask::OR_BACK));
        pid.tdata[t as usize] = td;
        Ok(())
    }

    /// CheckDegeneratedSegment(...): OCCT gives it the first node twice, so that the outline is never found between the
    /// two ends.
    fn check_degenerated_segment(&mut self, f: i32, n: i32) -> Result<()> {
        let tol = self.a.tol_angular;
        let n = self.node(f, n)?;
        n.indices.flag |= node::DEGENERATED;
        if n.data.scal >= tol && n.data.scal <= -tol {
            n.data.scal = 0.0;
            n.indices.flag |= node::OUT_L;
        }
        Ok(())
    }

    /// UpdateOutLines(theList, thePID): the outlines inside the faces.
    fn update_out_lines(&mut self) {
        for (f, pid) in self.pid.iter_mut().enumerate() {
            let Some(pid) = pid.as_mut().filter(|p| p.int_out_l) else { continue };
            for s in 1..=pid.nb_piseg {
                let seg = pid.piseg[s];
                let (t1, t2) = (seg.conex1 as usize, seg.conex2 as usize);
                if t1 == 0 || t2 == 0 || t1 == t2 || !is_outline(&pid.tdata[t1], &pid.tdata[t2]) {
                    continue;
                }
                let (pd, pf) = (seg.lst_sg1, seg.lst_sg2);
                for t in [t1, t2] {
                    let td = &mut pid.tdata[t];
                    let mut n = td.nodes;
                    if !td.is(mask::SIDE) && td.is(mask::OR_BACK) {
                        n.swap(0, 2);
                    }
                    let is = |i: usize| (n[i] == pd && n[(i + 1) % 3] == pf) || (n[i] == pf && n[(i + 1) % 3] == pd);
                    if let Some(i) = (0..3).find(|i| is(*i)) {
                        td.set(mask::OUT_LINE[i], true);
                    }
                }
                let end = |n: i32| {
                    let p = pid.pinod[n as usize].data.point;
                    End { p, ti: self.ti.multiply(&p, false), u: 0.0 }
                };
                let side = FaceSide { face: f as i32, p1: pd, p2: pf };
                self.list.push_back(segment(&end(pd), &end(pf), f as i32, &[side, side], BiPoint::OUT_LINE | BiPoint::INT_LINE));
            }
        }
    }

    /// Triangles(theIp1, theIp2, ...): the first triangle at a segment; 0 when there is no such segment.
    fn first_triangle(&mut self, s: &FaceSide) -> Result<i32> {
        let mut i = self.node(s.face, s.p1)?.indices.nd_sg;
        let pid = self.pid(s.face)?;
        let mut left = pid.nb_piseg;
        while i != 0 {
            occt_parallel::tick();
            let seg = &pid.piseg[i as usize];
            if (seg.lst_sg1 == s.p1 && seg.lst_sg2 == s.p2) || (seg.lst_sg1 != s.p1 && seg.lst_sg1 == s.p2) {
                return Ok(seg.conex1);
            }
            i = seg.next_around(s.p1);
            left = left.checked_sub(1).ok_or(ENDLESS)?;
        }
        Ok(0)
    }

    /// UpdateEdgesBiPoints(theList, thePID, theIsClosed): which edges are outlines, and which lie behind a closed shell.
    fn update_edges_bi_points(&mut self, closed: bool) -> Result<()> {
        for k in 0..self.list.len() {
            let [s1, s2] = self.list[k].sides;
            if s1.face == 0 || s2.face == 0 {
                continue;
            }
            let (t1, t2) = (self.first_triangle(&s1)?, self.first_triangle(&s2)?);
            if t1 == 0 || t2 == 0 || (s1.face == s2.face && t1 == t2) {
                continue;
            }
            let (t1, t2) = (self.pid(s1.face)?.tdata[t1 as usize], self.pid(s2.face)?.tdata[t2 as usize]);
            if closed && [t1, t2].iter().all(|t| t.is(mask::BACK | mask::SIDE)) {
                self.list[k].set(BiPoint::HIDDEN, true);
            }
            self.list[k].set(BiPoint::OUT_LINE, is_outline(&t1, &t2));
        }
        Ok(())
    }

    /// UpdatePolyData(thePD, thePID, theIsClosed) for one face: its triangles, turned to the eye, and which of them hide.
    fn poly_data(&mut self, f: usize, closed: bool) -> Result<PolyData> {
        let pid = self.pid[f].take().ok_or(NO_FACE)?;
        let mut triangles = pid.tdata[1..=pid.nb_tdata].to_vec();
        for t in &mut triangles {
            if !t.is(mask::SIDE) {
                if t.is(mask::OR_BACK) {
                    t.nodes.swap(0, 2);
                }
                t.set(mask::BACK, t.is(mask::OR_BACK));
            }
            t.set(mask::HIDING, !t.is(mask::SIDE) && (!t.is(mask::BACK) || !closed));
        }
        let nodes = pid.pinod[1..=pid.nb_pinod].iter().map(|n| n.data.point).collect();
        Ok(PolyData { index: f as i32, nodes, triangles, ..Default::default() })
    }
}

const ENDLESS: Error = Error::NotDone("HLRBRep_PolyAlgo: the segments around a node do not end");

/// AddNormalOnTriangle(...): adds the normal of a triangle to the sum. One without an area ties two nodes instead.
fn add_normal_on_triangle(pid: &PolyInternalData, t: i32, n: i32, tied: &mut i32, sum: &mut XYZ) -> bool {
    let nodes = pid.tdata[t as usize].nodes;
    let p = nodes.map(|n| pid.pinod[n as usize].data.point);
    let mut len = [0.0; 3];
    for i in 0..3 {
        let j = (i + 1) % 3;
        len[i] = (p[j] - p[i]).modulus();
        if len[i] < 1.0e-10 {
            if nodes[i] == n {
                *tied = nodes[j];
            } else if nodes[j] == n {
                *tied = nodes[i];
            }
            return false;
        }
    }
    let dn = (p[1] - p[0]).crossed(p[2] - p[1]) * (1.0 / (len[0] * len[1]));
    let ok = dn.modulus() > 1.0e-10;
    if ok {
        *sum += dn;
    }
    ok
}
