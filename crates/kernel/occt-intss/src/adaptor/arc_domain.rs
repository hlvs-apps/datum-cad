// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the templates of IntStart ask of a surface's domain: `TheTopolTool` with its vertices (`TheVertex`) and the
//! two questions of `TheSOBTool` about a vertex. Adaptor3d_TopolTool answers for the natural bounds of a surface,
//! BRepTopAdaptor_TopolTool for the edges of a face.

use super::topol_tool::TopolTool;
use super::{HCurve2d, HVertexHandle};
use crate::Result;
use occt_gp::{Pnt, Pnt2d};
use occt_topo::top_abs::{Orientation, State};

pub trait ArcDomain {
    type Vertex: Clone + std::fmt::Debug;
    fn init(&mut self);
    fn more(&self) -> bool;
    fn value(&self) -> Result<HCurve2d>;
    fn next(&mut self);
    /// Initialize(Curve): the arc whose vertices are asked for.
    fn initialize_arc(&mut self, a: &HCurve2d) -> Result<()>;
    fn init_vertex_iterator(&mut self);
    fn more_vertex(&self) -> bool;
    fn vertex(&self) -> Result<Self::Vertex>;
    fn next_vertex(&mut self);
    fn identical(&self, v1: &Self::Vertex, v2: &Self::Vertex) -> bool;
    /// Parameter(V, C) of the SOB tool.
    fn vertex_parameter(&self, v: &Self::Vertex, a: &HCurve2d) -> Result<f64>;
    /// Tolerance(V, C) of the SOB tool.
    fn vertex_tolerance(&self, v: &Self::Vertex, a: &HCurve2d) -> Result<f64>;
    fn orientation_arc(&self, a: &HCurve2d) -> Orientation;
    fn orientation_vertex(&self, v: &Self::Vertex) -> Orientation;
    fn classify(&mut self, p: &Pnt2d, tol: f64, recadre_on_periodic: bool) -> Result<State>;
    fn nb_samples_u(&mut self) -> Result<i32>;
    fn nb_samples_v(&mut self) -> Result<i32>;
    fn nb_samples(&mut self) -> Result<i32>;
    fn sample_point(&mut self, i: i32) -> Result<(Pnt2d, Pnt)>;
    /// Edge(): the edge behind the current arc, if the domain has edges.
    fn edge(&self) -> Option<&occt_topo::Edge>;
}

impl ArcDomain for TopolTool<'_> {
    type Vertex = HVertexHandle;
    fn init(&mut self) {
        TopolTool::init(self)
    }
    fn more(&self) -> bool {
        TopolTool::more(self)
    }
    fn value(&self) -> Result<HCurve2d> {
        TopolTool::value(self)
    }
    fn next(&mut self) {
        TopolTool::next(self)
    }
    fn initialize_arc(&mut self, a: &HCurve2d) -> Result<()> {
        TopolTool::initialize_arc(self, a)
    }
    fn init_vertex_iterator(&mut self) {
        TopolTool::init_vertex_iterator(self)
    }
    fn more_vertex(&self) -> bool {
        TopolTool::more_vertex(self)
    }
    fn vertex(&self) -> Result<HVertexHandle> {
        TopolTool::vertex(self)
    }
    fn next_vertex(&mut self) {
        TopolTool::next_vertex(self)
    }
    fn identical(&self, v1: &HVertexHandle, v2: &HVertexHandle) -> bool {
        TopolTool::identical(self, v1, v2)
    }
    fn vertex_parameter(&self, v: &HVertexHandle, a: &HCurve2d) -> Result<f64> {
        crate::intpatch::hinter_tool::parameter(v, a)
    }
    fn vertex_tolerance(&self, v: &HVertexHandle, a: &HCurve2d) -> Result<f64> {
        Ok(crate::intpatch::hinter_tool::tolerance(v, a))
    }
    fn orientation_arc(&self, a: &HCurve2d) -> Orientation {
        TopolTool::orientation_arc(self, a)
    }
    fn orientation_vertex(&self, v: &HVertexHandle) -> Orientation {
        TopolTool::orientation_vertex(self, v)
    }
    fn classify(&mut self, p: &Pnt2d, tol: f64, recadre_on_periodic: bool) -> Result<State> {
        Ok(TopolTool::classify(self, p, tol, recadre_on_periodic))
    }
    fn nb_samples_u(&mut self) -> Result<i32> {
        TopolTool::nb_samples_u(self)
    }
    fn nb_samples_v(&mut self) -> Result<i32> {
        TopolTool::nb_samples_v(self)
    }
    fn nb_samples(&mut self) -> Result<i32> {
        TopolTool::nb_samples(self)
    }
    fn sample_point(&mut self, i: i32) -> Result<(Pnt2d, Pnt)> {
        TopolTool::sample_point(self, i)
    }
    fn edge(&self) -> Option<&occt_topo::Edge> {
        TopolTool::edge(self)
    }
}
