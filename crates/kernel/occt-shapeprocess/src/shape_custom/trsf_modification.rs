// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeCustom_TrsfModification: BRepTools_TrsfModification with tolerances that are those stored in the shape times
//! the scale, also where they are below Precision::Confusion.

use occt_brepbuilder2::modifier::{self, Modification, NewSurface};
use occt_gp::Trsf;
use occt_shapeanalysis::prelude::*;
use occt_topo::brep::Continuity;

use super::{Answer, NewCurve};

pub struct TrsfModification {
    base: modifier::TrsfModification,
    scale: f64,
}

impl TrsfModification {
    pub fn new(t: &Trsf) -> Self {
        TrsfModification { base: modifier::TrsfModification::new(t), scale: t.scale_factor().abs() }
    }

    fn edge_tolerance(&self, e: &Edge) -> f64 {
        e.tshape().and_then(|t| t.edge_data()).map_or(0., |d| d.tolerance) * self.scale
    }

    fn vertex_tolerance(&self, v: &Vertex) -> f64 {
        v.tshape().and_then(|t| t.vertex_data()).map_or(0., |d| d.tolerance) * self.scale
    }
}

impl Modification for TrsfModification {
    fn new_surface(&self, f: &Face) -> Answer<NewSurface> {
        let tol = f.tshape().and_then(|t| t.face_data()).map_or(0., |d| d.tolerance) * self.scale;
        Ok(self.base.new_surface(f)?.map(|n| NewSurface { tol, ..n }))
    }

    fn new_curve(&self, e: &Edge) -> Answer<NewCurve> {
        Ok(self.base.new_curve(e)?.map(|(c, l, _)| (c, l, self.edge_tolerance(e))))
    }

    fn new_point(&self, v: &Vertex) -> Answer<(Pnt, f64)> {
        Ok(self.base.new_point(v)?.map(|(p, _)| (p, self.vertex_tolerance(v))))
    }

    fn new_curve2d(&self, e: &Edge, f: &Face, new_e: &Edge, new_f: Option<&Face>) -> Answer<(Option<HCurve2d>, f64)> {
        Ok(self.base.new_curve2d(e, f, new_e, new_f)?.map(|(c, _)| (c, self.edge_tolerance(e))))
    }

    fn new_parameter(&self, v: &Vertex, e: &Edge) -> Answer<(f64, f64)> {
        Ok(self.base.new_parameter(v, e)?.map(|(p, _)| (p, self.vertex_tolerance(v))))
    }

    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, new_e: &Edge, new_f1: &Face, new_f2: &Face) -> occt_brepbuilder2::Result<Continuity> {
        self.base.continuity(e, f1, f2, new_e, new_f1, new_f2)
    }
}
