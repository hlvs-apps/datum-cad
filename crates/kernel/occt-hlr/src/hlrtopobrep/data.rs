// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRTopoBRep_Data`, `HLRTopoBRep_FaceData` and `HLRTopoBRep_VData`: what the outliner and the iso liner
//! found, by face and by edge.

use crate::Result;
use occt_gp::Pnt;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::Orientation;
use occt_topo::{Builder, Edge, Face, IndexedDataMapOfShape, MapOfShape, Shape, Vertex};

/// HLRTopoBRep_FaceData
#[derive(Clone, Debug, Default)]
pub struct FaceData {
    pub int_l: Vec<Edge>,
    pub out_l: Vec<Edge>,
    pub iso_l: Vec<Edge>,
}

/// HLRTopoBRep_Data
#[derive(Clone, Default)]
pub struct Data {
    old_s: IndexedDataMapOfShape<Shape>,
    spl_e: IndexedDataMapOfShape<Vec<Edge>>,
    data: IndexedDataMapOfShape<FaceData>,
    out_v: MapOfShape,
    int_v: MapOfShape,
    /// The vertices put on each edge, in the order of their parameters.
    edges_vertices: IndexedDataMapOfShape<Vec<(f64, Vertex)>>,
}

impl Data {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// EdgeSplE(E): the parts E was split into; empty if it was not split.
    pub fn edge_spl_e(&self, e: &Edge) -> &[Edge] {
        self.spl_e.seek(e.as_shape()).map_or(&[], |l| l)
    }
    pub fn edge_has_spl_e(&self, e: &Edge) -> bool {
        !self.edge_spl_e(e).is_empty()
    }
    fn face(&self, f: &Face) -> Option<&FaceData> {
        self.data.seek(f.as_shape())
    }
    /// FaceIntL(F): the outlines inside F.
    pub fn face_int_l(&self, f: &Face) -> &[Edge] {
        self.face(f).map_or(&[], |d| &d.int_l)
    }
    /// FaceOutL(F): the edges of F that belong to its outline.
    pub fn face_out_l(&self, f: &Face) -> &[Edge] {
        self.face(f).map_or(&[], |d| &d.out_l)
    }
    /// FaceIsoL(F)
    pub fn face_iso_l(&self, f: &Face) -> &[Edge] {
        self.face(f).map_or(&[], |d| &d.iso_l)
    }

    /// IsSplEEdgeEdge(E1, E2): is E2 a part of E1, or E1 itself where that is whole?
    pub fn is_spl_e_edge_edge(&self, e1: &Edge, e2: &Edge) -> bool {
        match self.edge_spl_e(e1) {
            [] => e1.as_shape().is_same(e2.as_shape()),
            parts => parts.iter().any(|p| p.as_shape().is_same(e2.as_shape())),
        }
    }
    pub fn is_int_l_face_edge(&self, f: &Face, e: &Edge) -> bool {
        self.face_int_l(f).iter().any(|l| self.is_spl_e_edge_edge(l, e))
    }
    pub fn is_out_l_face_edge(&self, f: &Face, e: &Edge) -> bool {
        self.face_out_l(f).iter().any(|l| self.is_spl_e_edge_edge(l, e))
    }
    pub fn is_iso_l_face_edge(&self, f: &Face, e: &Edge) -> bool {
        self.face_iso_l(f).iter().any(|l| self.is_spl_e_edge_edge(l, e))
    }

    /// NewSOldS(New): the shape that `new` was made from, or itself.
    pub fn new_s_old_s(&self, new: &Shape) -> Shape {
        self.old_s.seek(new).unwrap_or(new).clone()
    }
    pub fn add_old_s(&mut self, new: &Shape, old: &Shape) {
        if !self.old_s.contains(new) {
            self.old_s.add(new, old.clone());
        }
    }
    pub fn face_data(&mut self, f: &Face) -> &mut FaceData {
        let i = self.data.add(f.as_shape(), FaceData::default());
        self.data.change_from_index(i)
    }
    /// AddSplE(E) and what goes into the list.
    pub fn set_spl_e(&mut self, e: &Edge, parts: Vec<Edge>) {
        let i = self.spl_e.add(e.as_shape(), Vec::new());
        self.spl_e.change_from_index(i).extend(parts);
    }

    /// IsOutV(V): is V a vertex of an outline on an edge?
    pub fn is_out_v(&self, v: &Vertex) -> bool {
        self.out_v.contains(v.as_shape())
    }
    /// IsIntV(V): is V a vertex of an outline inside a face?
    pub fn is_int_v(&self, v: &Vertex) -> bool {
        self.int_v.contains(v.as_shape())
    }
    pub fn add_out_v(&mut self, v: &Vertex) {
        self.out_v.add(v.as_shape());
    }
    pub fn add_int_v(&mut self, v: &Vertex) {
        self.int_v.add(v.as_shape());
    }

    /// InitEdge, MoreEdge, NextEdge with InitVertex on each: the edges with vertices put on them. OCCT goes by the
    /// hash of the edges; nothing depends on that order.
    pub fn edges_with_vertices(&self) -> Vec<(Edge, Vec<(f64, Vertex)>)> {
        let all = self.edges_vertices.iter().filter(|(_, l)| !l.is_empty());
        all.map(|(e, l)| (Edge::from_shape_unchecked(e.clone()), l.clone())).collect()
    }

    /// The vertex on `e` at `p`: the one that is there already, or a new one of the given orientation, put in the
    /// order of the parameters (the InitVertex loops with InsertBefore and Append).
    pub fn vertex_on_edge(&mut self, e: &Edge, p: &Pnt, par: f64, tol: f64, orientation: Orientation) -> Result<Vertex> {
        let i = self.edges_vertices.add(e.as_shape(), Vec::new());
        let list = self.edges_vertices.change_from_index(i);
        let mut at = list.len();
        for (k, (cur_p, cur_v)) in list.iter().enumerate() {
            if p.distance(&brep_tool::pnt(cur_v)) <= brep_tool::tolerance_vertex(cur_v) {
                return Ok(cur_v.clone());
            }
            if par < *cur_p {
                at = k;
                break;
            }
        }
        let v = Builder.make_vertex(p, tol).oriented(orientation);
        list.insert(at, (par, v.clone()));
        Ok(v)
    }
}
