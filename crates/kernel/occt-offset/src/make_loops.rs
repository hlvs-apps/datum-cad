// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_MakeLoops.{hxx,cxx}`: cuts the offset faces along the edges in the AsDes and keeps what became of them.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_brepalgo::{HAsDes, Image};
use occt_topo::Shape;

use crate::analyse::Analyse;
use crate::error::{Error::NotImplemented, Result};
use crate::shape_maps::DataMapOfShapeShape;

/// `BRepOffset_MakeLoops`
#[derive(Clone, Default)]
pub struct MakeLoops {
    ver_ver_map: DataMapOfShapeShape,
}

impl MakeLoops {
    pub fn new() -> Self {
        Self::default()
    }

    /// `BRepOffset_MakeLoops::Build`
    pub fn build(
        &mut self,
        lf: &[Shape],
        as_des: &HAsDes,
        image: &mut Image,
        the_image_vv: &mut Image,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeLoops::Build"))
    }

    /// `BRepOffset_MakeLoops::BuildOnContext`
    pub fn build_on_context(
        &mut self,
        l_context: &[Shape],
        analyse: &Analyse,
        as_des: &HAsDes,
        image: &mut Image,
        in_side: bool,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeLoops::BuildOnContext"))
    }

    /// `BRepOffset_MakeLoops::BuildFaces`
    pub fn build_faces(&mut self, lf: &[Shape], as_des: &HAsDes, image: &mut Image) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeLoops::BuildFaces"))
    }
}

/// `IsBetweenCorks`
pub fn is_between_corks(e: &Shape, as_des: &HAsDes, l_context: &[Shape]) -> Result<bool> {
    Err(NotImplemented("IsBetweenCorks"))
}
