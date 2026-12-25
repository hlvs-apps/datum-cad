// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_Loop.{hxx,cxx}`: builds the closed wires from a set of edges on a face.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_topo::{
    DataMapOfShape, Edge, Face, IndexedDataMapOfShapeListOfShape, MapOfShape, Shape, Vertex,
};

use crate::error::{Error::NotImplemented, Result};
use crate::face_restrictor::FaceRestrictor;
use crate::image::Image;

/// `BRepAlgo_Loop`
pub struct Loop {
    face: Face,
    const_edges: Vec<Shape>,
    edges: Vec<Shape>,
    ver_on_edges: DataMapOfShape<Vec<Shape>>,
    new_wires: Vec<Shape>,
    new_faces: Vec<Shape>,
    cut_edges: DataMapOfShape<Vec<Shape>>,
    vertices_for_substitute: DataMapOfShape<Shape>,
    image_vv: Image,
    tol_conf: f64,
}

impl Default for Loop {
    fn default() -> Self {
        Self::new()
    }
}

impl Loop {
    pub fn new() -> Self {
        Self {
            face: Face::default(),
            const_edges: Vec::new(),
            edges: Vec::new(),
            ver_on_edges: DataMapOfShape::new(),
            new_wires: Vec::new(),
            new_faces: Vec::new(),
            cut_edges: DataMapOfShape::new(),
            vertices_for_substitute: DataMapOfShape::new(),
            image_vv: Image::new(),
            tol_conf: 0.001,
        }
    }

    /// The edges must have pcurves on `f`.
    pub fn init(&mut self, f: &Face) {
        self.const_edges.clear();
        self.edges.clear();
        self.ver_on_edges.clear();
        self.new_wires.clear();
        self.new_faces.clear();
        self.cut_edges.clear();
        self.face = f.clone();
    }

    /// Adds `e`, which will be copied and cut at the vertices `lv`.
    pub fn add_edge(&mut self, e: &Edge, lv: &[Shape]) {
        self.edges.push(e.as_shape().clone());
        self.ver_on_edges.bind(e, lv.to_vec());
    }

    /// Adds `e` as it is. It can be in the result.
    pub fn add_const_edge(&mut self, e: &Edge) {
        self.const_edges.push(e.as_shape().clone());
    }

    pub fn add_const_edges(&mut self, le: &[Shape]) {
        self.const_edges.extend_from_slice(le);
    }

    /// Sets the image vertex - vertex.
    pub fn set_image_vv(&mut self, the_image_vv: &Image) {
        self.image_vv = the_image_vv.clone();
    }

    /// The wires found by `perform`.
    pub fn new_wires(&self) -> &[Shape] {
        &self.new_wires
    }

    /// The faces made by `wires_to_faces`.
    pub fn new_faces(&self) -> &[Shape] {
        &self.new_faces
    }

    /// The edges made from `e`. `e` must have been cut (OCCT: Standard_NoSuchObject).
    pub fn new_edges(&self, e: &Edge) -> Result<&[Shape]> {
        Ok(self.cut_edges.find(e)?)
    }

    /// The vertices and what replaces them.
    pub fn get_vertices_for_substitute(&self) -> &DataMapOfShape<Shape> {
        &self.vertices_for_substitute
    }

    /// VerticesForSubstitute: sets the vertices and what replaces them.
    pub fn set_vertices_for_substitute(&mut self, ver_ver_map: &DataMapOfShape<Shape>) {
        self.vertices_for_substitute = ver_ver_map.clone();
    }

    /// The largest distance at which two vertices count as one.
    pub fn set_tol_conf(&mut self, the_tol_conf: f64) {
        self.tol_conf = the_tol_conf;
    }

    pub fn get_tol_conf(&self) -> f64 {
        self.tol_conf
    }

    /// Builds the faces from the wires found.
    pub fn wires_to_faces(&mut self) -> Result<()> {
        if self.new_wires.is_empty() {
            return Ok(());
        }
        let mut fr = FaceRestrictor::new();
        fr.init(&self.face.oriented(occt_topo::Orientation::Forward), false, false);
        for w in &self.new_wires {
            fr.add(&occt_topo::topods::wire(w)?);
        }
        fr.perform()?;
        if fr.is_done() {
            let ori_f = self.face.orientation();
            while fr.more() {
                self.new_faces.push(fr.current()?.oriented(ori_f).into_shape());
                fr.next();
            }
        }
        Ok(())
    }

    /// `BRepAlgo_Loop::Perform`
    pub fn perform(&mut self) -> Result<()> {
        Err(NotImplemented("BRepAlgo_Loop::Perform"))
    }

    /// `BRepAlgo_Loop::CutEdge`
    pub fn cut_edge(&self, e: &Edge, v_on_e: &[Shape], ne: &mut Vec<Shape>) -> Result<()> {
        Err(NotImplemented("BRepAlgo_Loop::CutEdge"))
    }

    /// `BRepAlgo_Loop::UpdateVEmap`
    pub fn update_ve_map(&mut self, the_ve_map: &mut IndexedDataMapOfShapeListOfShape) -> Result<()> {
        Err(NotImplemented("BRepAlgo_Loop::UpdateVEmap"))
    }
}

/// `Bubble`: orders the vertices by their parameter on `e`.
pub fn bubble(e: &Edge, seq: &mut Vec<Shape>) -> Result<()> {
    Err(NotImplemented("Bubble"))
}

/// `UpdateClosedEdge`: a null vertex when neither end of `sv` lies on the closing vertex.
pub fn update_closed_edge(e: &Edge, sv: &mut Vec<Shape>) -> Result<Vertex> {
    Err(NotImplemented("UpdateClosedEdge"))
}

/// `RemovePendingEdges`
pub fn remove_pending_edges(mve: &mut IndexedDataMapOfShapeListOfShape) -> Result<()> {
    Err(NotImplemented("RemovePendingEdges"))
}

/// `SamePnt2d`
pub fn same_pnt2d(v: &Vertex, e1: &Edge, e2: &Edge, f: &Face) -> Result<bool> {
    Err(NotImplemented("SamePnt2d"))
}

/// `SelectEdge`: `ne` stays as it was when nothing is found.
pub fn select_edge(f: &Face, ce: &Edge, cv: &Vertex, ne: &mut Edge, le: &mut Vec<Shape>) -> Result<bool> {
    Err(NotImplemented("SelectEdge"))
}

/// `PurgeNewEdges`
pub fn purge_new_edges(new_edges: &mut DataMapOfShape<Vec<Shape>>, used_edges: &MapOfShape) -> Result<()> {
    Err(NotImplemented("PurgeNewEdges"))
}

/// `StoreInMVE`: `ya_couture` is only ever set to true.
pub fn store_in_mve(
    f: &Face,
    e: &mut Edge,
    mve: &mut IndexedDataMapOfShapeListOfShape,
    ya_couture: &mut bool,
    vertices_for_substitute: &mut DataMapOfShape<Shape>,
    the_tol_conf: f64,
) -> Result<()> {
    Err(NotImplemented("StoreInMVE"))
}
