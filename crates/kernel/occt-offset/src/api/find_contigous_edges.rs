// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_FindContigousEdges.{hxx,cxx}`: finds edges of different faces that lie on each other, by sewing.

use occt_sewing::Sewing;
use occt_topo::{Edge, Shape};

use crate::error::Result;

/// `BRepOffsetAPI_FindContigousEdges`
pub struct FindContigousEdges {
    sewing: Sewing,
}

impl FindContigousEdges {
    /// `option`: whether the edges are sewn too. C++ defaults: `tolerance` = 1.0e-6, `option` = true.
    pub fn new(tolerance: f64, option: bool) -> Self {
        Self { sewing: Sewing::new(tolerance, option, false, true, false) }
    }

    pub fn init(&mut self, tolerance: f64, option: bool) {
        *self = Self::new(tolerance, option);
    }

    /// Adds faces or shells.
    pub fn add(&mut self, a_shape: &Shape) -> Result<()> {
        Ok(self.sewing.add(a_shape)?)
    }

    pub fn perform(&mut self) -> Result<()> {
        Ok(self.sewing.perform()?)
    }

    /// The number of edges that lie on others, each group once.
    pub fn nb_contigous_edges(&self) -> i32 {
        self.sewing.nb_contigous_edges()
    }

    /// The edge of the group `index`, from 1.
    pub fn contigous_edge(&self, index: i32) -> Result<Edge> {
        Ok(self.sewing.contigous_edge(index)?)
    }

    /// The edges or sections of the group `index`, from 1.
    pub fn contigous_edge_couple(&self, index: i32) -> Result<&[Shape]> {
        Ok(self.sewing.contigous_edge_couple(index)?)
    }

    /// The edge the section was cut from.
    pub fn section_to_boundary(&self, section: &Edge) -> Result<Edge> {
        Ok(self.sewing.section_to_boundary(section)?)
    }

    pub fn nb_degenerated_shapes(&self) -> i32 {
        self.sewing.nb_degenerated_shapes()
    }

    pub fn degenerated_shape(&self, index: i32) -> Result<Shape> {
        Ok(self.sewing.degenerated_shape(index)?)
    }

    pub fn is_degenerated(&mut self, a_shape: &Shape) -> Result<bool> {
        Ok(self.sewing.is_degenerated(a_shape)?)
    }

    pub fn is_modified(&self, a_shape: &Shape) -> bool {
        self.sewing.is_modified(a_shape)
    }

    pub fn modified(&self, a_shape: &Shape) -> Shape {
        self.sewing.modified(a_shape)
    }
}
