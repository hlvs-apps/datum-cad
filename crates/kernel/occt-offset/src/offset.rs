// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Offset.{hxx,lxx,cxx}`: the face parallel to a face, the pipe round an edge, the sphere round a vertex.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_geom::geom2d::HCurve2d;
use occt_geom::{HCurve, HSurface};
use occt_gp::Pnt;
use occt_topo::brep::Continuity;
use occt_topo::{Edge, Face, Location, Shape, Vertex, Wire};

use crate::enums::{JoinType, OffsetStatus};
use crate::error::{Error::NotImplemented, Result};
use crate::shape_maps::DataMapOfShapeShape;

/// `BRepOffset_Offset`. The constructors of C++ are `new()` and one of the `init_*`.
#[derive(Clone, Default)]
pub struct Offset {
    shape: Shape,
    status: OffsetStatus,
    face: Face,
    map: DataMapOfShapeShape,
}

impl Offset {
    pub fn new() -> Self {
        Self::default()
    }

    /// The face, edge or vertex the offset was made from.
    pub fn initial_shape(&self) -> &Shape {
        &self.shape
    }

    /// The offset face.
    pub fn face(&self) -> &Face {
        &self.face
    }

    pub fn status(&self) -> OffsetStatus {
        self.status
    }

    /// `BRepOffset_Offset::Init`: C++ defaults: `offset_outside` = true, `join_type` = Arc.
    pub fn init_face(&mut self, face: &Face, offset: f64, offset_outside: bool, join_type: JoinType) -> Result<()> {
        Err(NotImplemented("BRepOffset_Offset::Init"))
    }

    /// `BRepOffset_Offset::Init`: `created`: edges and vertices already made, and their images.
    pub fn init_face_with_created(
        &mut self,
        face: &Face,
        offset: f64,
        created: &DataMapOfShapeShape,
        offset_outside: bool,
        join_type: JoinType,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_Offset::Init"))
    }

    /// `BRepOffset_Offset::Init`: the pipe round `path` between `edge1` and `edge2`. C++ defaults: `polynomial` =
    /// false, `tol` = 1.0e-4, `conti` = C1.
    pub fn init_edge(
        &mut self,
        path: &Edge,
        edge1: &Edge,
        edge2: &Edge,
        offset: f64,
        polynomial: bool,
        tol: f64,
        conti: Continuity,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_Offset::Init"))
    }

    /// `BRepOffset_Offset::Init`: as `init_edge`, with the edges at both ends given (or null).
    pub fn init_edge_between(
        &mut self,
        path: &Edge,
        edge1: &Edge,
        edge2: &Edge,
        offset: f64,
        first_edge: &Edge,
        last_edge: &Edge,
        polynomial: bool,
        tol: f64,
        conti: Continuity,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_Offset::Init"))
    }

    /// `BRepOffset_Offset::Init`: the part of the sphere round `vertex` that the edges `l_edge` bound.
    pub fn init_vertex(
        &mut self,
        vertex: &Vertex,
        l_edge: &[Shape],
        offset: f64,
        polynomial: bool,
        tol: f64,
        conti: Continuity,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_Offset::Init"))
    }

    /// `BRepOffset_Offset::Init`: the pipe round a free edge.
    pub fn init_free_edge(&mut self, edge: &Edge, offset: f64) -> Result<()> {
        Err(NotImplemented("BRepOffset_Offset::Init"))
    }

    /// `BRepOffset_Offset::Generated`: the image of a subshape of the initial shape; null when there is none.
    pub fn generated(&self, shape: &Shape) -> Result<Shape> {
        Err(NotImplemented("BRepOffset_Offset::Generated"))
    }
}

/// `GetFarestCorner`
pub fn get_farest_corner(a_wire: &Wire) -> Result<Pnt> {
    Err(NotImplemented("GetFarestCorner"))
}

/// `UpdateEdge`: the 3D curve.
pub fn update_edge_curve(e: &Edge, c: &HCurve, l: &Location, tol: f64) -> Result<()> {
    Err(NotImplemented("UpdateEdge"))
}

/// `UpdateEdge`: one pcurve.
pub fn update_edge_pcurve(e: &Edge, c: &HCurve2d, f: &Face, tol: f64) -> Result<()> {
    Err(NotImplemented("UpdateEdge"))
}

/// `UpdateEdge`: the two pcurves of a seam.
pub fn update_edge_pcurves(e: &Edge, c1: &HCurve2d, c2: &HCurve2d, f: &Face, tol: f64) -> Result<()> {
    Err(NotImplemented("UpdateEdge"))
}

/// `ComputeCurve3d`
pub fn compute_curve3d(edge: &Edge, curve: &HCurve2d, surf: &HSurface, loc: &Location, tol: f64) -> Result<()> {
    Err(NotImplemented("ComputeCurve3d"))
}
