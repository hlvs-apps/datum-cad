// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Draft_EdgeInfo.{hxx,cxx}`: what the draft knows of an edge.

use occt_geom::geom2d::HCurve2d;
use occt_geom::HCurve;
use occt_gp::Pnt;
use occt_topo::brep::tool as bt;
use occt_topo::Face;

/// `Draft_EdgeInfo`. The curves are open fields: `geometry` is `Geometry` and `ChangeGeometry`, and so on.
#[derive(Clone, Default)]
pub struct EdgeInfo {
    new_geom: bool,
    /// The new curve.
    pub geometry: Option<HCurve>,
    first_f: Face,
    secon_f: Face,
    /// The pcurve on the first face.
    pub first_pc: Option<HCurve2d>,
    /// The pcurve on the second face.
    pub second_pc: Option<HCurve2d>,
    root_face: Face,
    tgt: bool,
    pt: Pnt,
    tol: f64,
}

impl EdgeInfo {
    pub fn new(has_new_geometry: bool) -> Self {
        Self { new_geom: has_new_geometry, ..Self::default() }
    }

    /// Adds a face the edge lies in. The first two different ones are kept.
    pub fn add(&mut self, f: &Face) {
        if self.first_f.is_null() {
            self.first_f = f.clone();
        } else if !self.first_f.is_same(f) && self.secon_f.is_null() {
            self.secon_f = f.clone();
        }
        let tol = bt::tolerance_face(f);
        if self.tol < tol {
            self.tol = tol;
        }
    }

    pub fn set_root_face(&mut self, f: &Face) {
        self.root_face = f.clone();
    }

    /// Marks the edge as one where the faces are tangent; `p` is a point on it.
    pub fn set_tangent(&mut self, p: &Pnt) {
        self.tgt = true;
        self.pt = *p;
    }

    /// `IsTangent`: the point given to `set_tangent`, if any.
    pub fn tangent(&self) -> Option<Pnt> {
        self.tgt.then_some(self.pt)
    }

    pub fn new_geometry(&self) -> bool {
        self.new_geom
    }

    pub fn set_new_geometry(&mut self, new_geom: bool) {
        self.new_geom = new_geom;
    }

    pub fn first_face(&self) -> &Face {
        &self.first_f
    }

    pub fn second_face(&self) -> &Face {
        &self.secon_f
    }

    pub fn root_face(&self) -> &Face {
        &self.root_face
    }

    pub fn set_tolerance(&mut self, tol: f64) {
        self.tol = tol;
    }

    pub fn tolerance(&self) -> f64 {
        self.tol
    }
}
