// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Inter3d.{hxx,cxx}`: intersection of offset faces with each other. The new edges go into the AsDes.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_brepalgo::{HAsDes, Image};
use occt_topo::{Edge, Face, IndexedMapOfShape, Shape, State};

use crate::analyse::Analyse;
use crate::error::{Error::NotImplemented, Result};
use crate::shape_maps::{DataMapOfShapeListOfShape, DataMapOfShapeOffset, DataMapOfShapeShape};

/// `BRepOffset_Inter3d`. `touched` and `new_edges` are open because the caller works on both at the same time
/// (`TouchedFaces()`, `NewEdges()`).
pub struct Inter3d {
    as_des: HAsDes,
    /// The faces that have been cut.
    pub touched: IndexedMapOfShape,
    done: DataMapOfShapeListOfShape,
    /// The edges found.
    pub new_edges: IndexedMapOfShape,
    side: State,
    tol: f64,
}

impl Inter3d {
    pub fn new(as_des: &HAsDes, side: State, tol: f64) -> Self {
        Self {
            as_des: as_des.clone(),
            touched: IndexedMapOfShape::new(),
            done: DataMapOfShapeListOfShape::new(),
            new_edges: IndexedMapOfShape::new(),
            side,
            tol,
        }
    }

    pub fn as_des(&self) -> &HAsDes {
        &self.as_des
    }

    /// `BRepOffset_Inter3d::SetDone`: marks the pair of faces as done.
    pub fn set_done(&mut self, f1: &Face, f2: &Face) {
        self.done.bound_or_default(f1).push(f2.as_shape().clone());
        self.done.bound_or_default(f2).push(f1.as_shape().clone());
    }

    /// `BRepOffset_Inter3d::IsDone`: whether the pair of faces is marked as done.
    pub fn is_done(&self, f1: &Face, f2: &Face) -> bool {
        self.done.seek(f1).is_some_and(|l| l.iter().any(|f| f.is_same(f2)))
    }

    /// `BRepOffset_Inter3d::CompletInt`: every pair of `set_of_faces`.
    pub fn complet_int(&mut self, set_of_faces: &[Shape], init_offset_face: &Image) -> Result<()> {
        Err(NotImplemented("BRepOffset_Inter3d::CompletInt"))
    }

    /// `BRepOffset_Inter3d::FaceInter`
    pub fn face_inter(&mut self, f1: &Face, f2: &Face, init_offset_face: &Image) -> Result<()> {
        Err(NotImplemented("BRepOffset_Inter3d::FaceInter"))
    }

    /// `BRepOffset_Inter3d::ConnexIntByArc`
    pub fn connex_int_by_arc(
        &mut self,
        _: &[Shape],
        shape_init: &Shape,
        analyse: &Analyse,
        init_offset_face: &Image,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_Inter3d::ConnexIntByArc"))
    }

    /// `BRepOffset_Inter3d::ConnexIntByInt`: C++ default: `b_is_planar` = false.
    pub fn connex_int_by_int(
        &mut self,
        si: &Shape,
        map_sf: &DataMapOfShapeOffset,
        analyse: &Analyse,
        mes: &mut DataMapOfShapeShape,
        build: &mut DataMapOfShapeShape,
        failed: &mut Vec<Shape>,
        b_is_planar: bool,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_Inter3d::ConnexIntByInt"))
    }

    /// `BRepOffset_Inter3d::ContextIntByInt`: C++ default: `b_is_planar` = false.
    pub fn context_int_by_int(
        &mut self,
        context_faces: &IndexedMapOfShape,
        extent_context: bool,
        map_sf: &DataMapOfShapeOffset,
        analyse: &Analyse,
        mes: &mut DataMapOfShapeShape,
        build: &mut DataMapOfShapeShape,
        failed: &mut Vec<Shape>,
        b_is_planar: bool,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_Inter3d::ContextIntByInt"))
    }

    /// `BRepOffset_Inter3d::ContextIntByArc`
    pub fn context_int_by_arc(
        &mut self,
        context_faces: &IndexedMapOfShape,
        in_side: bool,
        analyse: &Analyse,
        init_offset_face: &Image,
        init_offset_edge: &mut Image,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_Inter3d::ContextIntByArc"))
    }

    /// `BRepOffset_Inter3d::Store`
    pub fn store(&mut self, f1: &Face, f2: &Face, l_int1: &[Shape], l_int2: &[Shape]) -> Result<()> {
        Err(NotImplemented("BRepOffset_Inter3d::Store"))
    }
}

/// `ExtentEdge`: the edge, longer by a hundred times its length at both ends.
pub fn extent_edge(e: &Edge) -> Result<Edge> {
    Err(NotImplemented("ExtentEdge"))
}
