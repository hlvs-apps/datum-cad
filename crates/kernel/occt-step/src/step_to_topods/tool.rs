// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_Tool` and `StepToTopoDS_PointPair`: which shapes were made of the topology and the points of a file.

use std::collections::HashMap;

use crate::entities::step_geom::CartesianPoint;
use crate::entities::step_shape::TopologicalRepresentationItem;
use crate::entities::Ref;
use crate::error::Result;
use crate::transfer::TransientProcess;
use occt_geom::Shape as Continuity;
use occt_topo::{Edge, Shape, Vertex};

/// Two points in any order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PointPair(Ref<CartesianPoint>, Ref<CartesianPoint>);

impl PointPair {
    pub fn new(a: Ref<CartesianPoint>, b: Ref<CartesianPoint>) -> Self {
        Self(a.min(b), a.max(b))
    }
}

/// How many surfaces or curves are only continuous, once or at least twice differentiable (`AddContinuity`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ContinuityCounts {
    pub c0: i32,
    pub c1: i32,
    pub c2: i32,
}

impl ContinuityCounts {
    pub fn add(&mut self, continuity: Continuity) {
        match continuity {
            Continuity::C0 => self.c0 += 1,
            Continuity::C1 => self.c1 += 1,
            _ => self.c2 += 1,
        }
    }
}

/// The C++ class also holds the process, which is a parameter of its own here.
#[derive(Default)]
pub struct Tool {
    /// `Bind`, `Find`: by the vertex, edge, loop or face of the file.
    pub shapes: HashMap<Ref<TopologicalRepresentationItem>, Shape>,
    /// `BindVertex`: the vertices of faceted solids.
    pub vertices: HashMap<Ref<CartesianPoint>, Vertex>,
    /// `BindEdge`: their edges.
    pub edges: HashMap<PointPair, Edge>,
    /// Whether curves on surfaces are computed instead of read.
    pub compute_pcurve: bool,
    pub surfaces: ContinuityCounts,
    pub curves2d: ContinuityCounts,
    pub curves3d: ContinuityCounts,
}

impl Tool {
    /// `Bind`: keeps a shape for an item, here and as its result in the process.
    pub fn bind<T: Into<TopologicalRef>>(&mut self, item: T, shape: &Shape, tp: &mut TransientProcess) -> Result<()> {
        let item = item.into();
        self.shapes.insert(item, shape.clone());
        tp.set_shape_result(item, shape)
    }

    /// `Find`, `IsBound`.
    pub fn find(&self, item: impl Into<TopologicalRef>) -> Option<&Shape> {
        self.shapes.get(&item.into())
    }
}

pub type TopologicalRef = Ref<TopologicalRepresentationItem>;
