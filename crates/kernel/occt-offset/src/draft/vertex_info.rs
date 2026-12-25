// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Draft_VertexInfo.{hxx,cxx}`: what the draft knows of a vertex.

use occt_gp::Pnt;
use occt_topo::Edge;

use crate::error::{Error, Result};

/// `Draft_VertexInfo`. `InitEdgeIterator`, `MoreEdge`, `Edge` and `NextEdge` are `edges()`.
#[derive(Clone, Default)]
pub struct VertexInfo {
    /// The new point (`Geometry`, `ChangeGeometry`).
    pub geometry: Pnt,
    edges: Vec<Edge>,
    params: Vec<f64>,
}

impl VertexInfo {
    /// Adds an edge the vertex lies on, with an unknown parameter.
    pub fn add(&mut self, e: &Edge) {
        if !self.edges.iter().any(|x| e.is_same(x)) {
            self.edges.push(e.clone());
            self.params.push(f64::MAX);
        }
    }

    pub fn edges(&self) -> &[Edge] {
        &self.edges
    }

    fn index(&self, e: &Edge) -> Result<usize> {
        self.edges.iter().position(|x| x.is_same(e)).ok_or(Error::Domain("Draft_VertexInfo::Parameter"))
    }

    /// The parameter of the vertex on the edge.
    pub fn parameter(&self, e: &Edge) -> Result<f64> {
        Ok(self.params[self.index(e)?])
    }

    pub fn change_parameter(&mut self, e: &Edge) -> Result<&mut f64> {
        let i = self.index(e)?;
        Ok(&mut self.params[i])
    }
}
