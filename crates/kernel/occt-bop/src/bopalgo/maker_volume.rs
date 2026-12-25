// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_MakerVolume.{hxx,lxx,cxx}`: builds solids from a set of faces.
//!
//! Only the options and the results are here. `perform` and the steps it is made of return `NotImplemented`.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

// The steps that are not ported do not read their arguments, and nobody calls them.
#![allow(unused_variables, dead_code)]

use occt_bnd::BndBox;
use occt_bopds::PaveFiller;
use occt_topo::{MapOfShape, Shape, Solid};

use crate::bopalgo::builder::Builder;
use crate::error::{Error, Result};

/// `BOPAlgo_MakerVolume`. The base class `BOPAlgo_Builder` is the member `builder`: arguments, images, origins, the
/// data structure, the report and the result are read and set there.
pub struct MakerVolume {
    pub builder: Builder,
    intersect: bool,
    bbox: BndBox,
    sbox: Solid,
    faces: Vec<Shape>,
    avoid_internal_shapes: bool,
}

impl Default for MakerVolume {
    fn default() -> Self {
        Self::new()
    }
}

impl MakerVolume {
    pub fn new() -> Self {
        Self {
            builder: Builder::new(),
            intersect: true,
            bbox: BndBox::default(),
            sbox: Solid::default(),
            faces: Vec::new(),
            avoid_internal_shapes: false,
        }
    }

    pub fn clear(&mut self) {
        self.builder.clear();
        self.intersect = true;
        self.bbox = BndBox::default();
        self.sbox = Solid::default();
        self.faces.clear();
        self.avoid_internal_shapes = false;
    }

    /// Whether the arguments are intersected with each other first (default: yes).
    pub fn set_intersect(&mut self, intersect: bool) {
        self.intersect = intersect;
    }

    pub fn is_intersect(&self) -> bool {
        self.intersect
    }

    /// The box around all arguments, whose faces bound the outer space.
    pub fn sbox(&self) -> &Solid {
        &self.sbox
    }

    /// The faces the solids are built from.
    pub fn faces(&self) -> &[Shape] {
        &self.faces
    }

    pub fn set_avoid_internal_shapes(&mut self, avoid: bool) {
        self.avoid_internal_shapes = avoid;
    }

    pub fn is_avoid_internal_shapes(&self) -> bool {
        self.avoid_internal_shapes
    }

    pub fn perform(&mut self) -> Result<()> {
        Err(Error::NotImplemented("BOPAlgo_MakerVolume::Perform"))
    }

    fn check_data(&mut self) -> Result<()> {
        Err(Error::NotImplemented("BOPAlgo_MakerVolume::CheckData"))
    }

    fn perform_internal1(&mut self, pf: PaveFiller) -> Result<()> {
        Err(Error::NotImplemented("BOPAlgo_MakerVolume::PerformInternal1"))
    }

    fn collect_faces(&mut self) -> Result<()> {
        Err(Error::NotImplemented("BOPAlgo_MakerVolume::CollectFaces"))
    }

    fn make_box(&mut self, the_box_faces: &mut MapOfShape) -> Result<()> {
        Err(Error::NotImplemented("BOPAlgo_MakerVolume::MakeBox"))
    }

    fn build_solids(&mut self, the_lsr: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("BOPAlgo_MakerVolume::BuildSolids"))
    }

    fn remove_box(&mut self, the_lsr: &mut Vec<Shape>, the_box_faces: &MapOfShape) -> Result<()> {
        Err(Error::NotImplemented("BOPAlgo_MakerVolume::RemoveBox"))
    }

    fn fill_internal_shapes(&mut self, the_lsr: &[Shape]) -> Result<()> {
        Err(Error::NotImplemented("BOPAlgo_MakerVolume::FillInternalShapes"))
    }

    fn build_shape(&mut self, the_lsr: &[Shape]) -> Result<()> {
        Err(Error::NotImplemented("BOPAlgo_MakerVolume::BuildShape"))
    }
}
