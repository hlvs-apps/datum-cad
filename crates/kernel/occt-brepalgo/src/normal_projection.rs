// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_NormalProjection.{hxx,cxx}`: projects edges and wires onto the faces of a shape, along the normals.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_brepadaptor::CurveAdaptor;
use occt_geom::CurveType;
use occt_topo::brep::Continuity;
use occt_topo::{Builder, DataMapOfShape, Edge, Shape};

use crate::error::{Error::NotImplemented, Result};

/// `BRepAlgo_NormalProjection`
pub struct NormalProjection {
    shape: Shape,
    is_done: bool,
    tol3d: f64,
    tol2d: f64,
    max_dist: f64,
    with3d: bool,
    continuity: Continuity,
    max_degree: i32,
    max_seg: i32,
    face_bounds: bool,
    to_proj: Shape,
    ancestor_map: DataMapOfShape<Shape>,
    corresp: DataMapOfShape<Shape>,
    descendants: DataMapOfShape<Vec<Shape>>,
    res: Shape,
}

impl Default for NormalProjection {
    fn default() -> Self {
        Self::new()
    }
}

impl NormalProjection {
    pub fn new() -> Self {
        let mut p = Self {
            shape: Shape::default(),
            is_done: false,
            tol3d: 0.0,
            tol2d: 0.0,
            max_dist: -1.0,
            with3d: true,
            continuity: Continuity::C1,
            max_degree: 0,
            max_seg: 0,
            face_bounds: true,
            to_proj: Builder.make_compound().into_shape(),
            ancestor_map: DataMapOfShape::new(),
            corresp: DataMapOfShape::new(),
            descendants: DataMapOfShape::new(),
            res: Shape::default(),
        };
        p.set_default_params();
        p
    }

    pub fn from_shape(s: &Shape) -> Self {
        let mut p = Self::new();
        p.init(s);
        p
    }

    /// The shape to project onto.
    pub fn init(&mut self, s: &Shape) {
        self.shape = s.clone();
    }

    /// Adds an edge or a wire to be projected.
    pub fn add(&mut self, to_proj: &Shape) -> Result<()> {
        Ok(Builder.add(&self.to_proj, to_proj)?)
    }

    pub fn set_params(
        &mut self,
        tol3d: f64,
        tol2d: f64,
        internal_continuity: Continuity,
        max_degree: i32,
        max_seg: i32,
    ) {
        self.tol3d = tol3d;
        self.tol2d = tol2d;
        self.continuity = internal_continuity;
        self.max_degree = max_degree;
        self.max_seg = max_seg;
    }

    pub fn set_default_params(&mut self) {
        self.tol3d = 1.0e-4;
        self.tol2d = self.tol3d.powf(2.0 / 3.0);
        self.continuity = Continuity::C1;
        self.max_degree = 14;
        self.max_seg = 16;
    }

    /// Whether the result is cut at the borders of the faces. C++ default: true.
    pub fn set_limit(&mut self, face_boundaries: bool) {
        self.face_bounds = face_boundaries;
    }

    /// Parts of the result further away than this are left out; a negative value turns that off.
    pub fn set_max_distance(&mut self, max_dist: f64) {
        self.max_dist = max_dist;
    }

    /// Whether 3D curves are computed; else the edges keep the given ones. C++ default: true.
    pub fn compute3d(&mut self, with3d: bool) {
        self.with3d = with3d;
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }

    pub fn projection(&self) -> &Shape {
        &self.res
    }

    /// The given edge that the resulting edge `e` comes from.
    pub fn ancestor(&self, e: &Edge) -> Result<&Shape> {
        Ok(self.ancestor_map.find(e)?)
    }

    /// The face the resulting edge `e` lies on.
    pub fn couple(&self, e: &Edge) -> Result<&Shape> {
        Ok(self.corresp.find(e)?)
    }

    /// The edges made from the given edge `s`.
    pub fn generated(&self, s: &Shape) -> Result<&[Shape]> {
        Ok(self.descendants.find(s)?)
    }

    pub fn is_elementary(&self, c: &CurveAdaptor) -> bool {
        matches!(
            c.get_type(),
            CurveType::Line | CurveType::Circle | CurveType::Ellipse | CurveType::Hyperbola | CurveType::Parabola
        )
    }

    /// `BRepAlgo_NormalProjection::Build`
    pub fn build(&mut self) -> Result<()> {
        Err(NotImplemented("BRepAlgo_NormalProjection::Build"))
    }

    /// `BRepAlgo_NormalProjection::BuildWire`: appends the wire when all resulting edges make one.
    pub fn build_wire(&self, list_of_wire: &mut Vec<Shape>) -> Result<bool> {
        Err(NotImplemented("BRepAlgo_NormalProjection::BuildWire"))
    }
}
