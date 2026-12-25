// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder.{hxx,cxx}`: the class, its construction, and `Compute`.

use std::rc::Rc;

use occt_blend::blend_func::SectionShape;
use occt_blend::chfids::{ChFiDSMap, ChFiDSRegul, ChFiDSStripeMap, ChamfMode, HStripe};
use occt_geom::Shape as GeomAbsShape;
use occt_topo::{IndexedDataMapOfShape, Shape};
use occt_topopebrep::ds::{DataStructure, HDataStructure};
use occt_topopebrep::HBuilder;

use crate::error::{Error, Result};

/// What the classes below `ChFi3d_Builder` add to it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BuilderKind {
    /// `ChFi3d_FilBuilder`, with its `myShape`.
    Fil(SectionShape),
    /// `FilletSurf_InternalBuilder`, a `ChFi3d_FilBuilder` that overrides `PerformSurf`.
    FilletSurf(SectionShape),
    /// `ChFi3d_ChBuilder`, with its `myMode`.
    Ch(ChamfMode),
}

/// `ChFi3d_Builder`: makes the surfaces of fillets or chamfers along the edges of a shape and puts the shape together
/// anew.
///
/// The C++ has an abstract class with `ChFi3d_FilBuilder`, `ChFi3d_ChBuilder` and `FilletSurf_InternalBuilder` below it.
/// Here one struct holds the members of all, and `kind` says which it is. Its functions are spread over one file for
/// each C++ file. A virtual function is dispatched in `builder_not_imp.rs`; the versions of the classes are functions of
/// this struct too, and start with `fil_`, `ch_` and `fillet_surf_`. The other functions of the classes are those of
/// [`super::FilBuilder`], [`super::ChBuilder`] and `fillet_surf::InternalBuilder`, which wrap this struct.
///
/// A function often reads the data structure and calls others that change `self`. Take the handle first:
/// `let hds = self.hds(); let dstr = hds.ds();`. `DStr` of the C++ is this `dstr`.
pub struct Builder {
    pub(crate) kind: BuilderKind,
    pub(crate) tolappangle: f64,
    pub(crate) tolesp: f64,
    pub(crate) tol2d: f64,
    pub(crate) tolapp3d: f64,
    pub(crate) tolapp2d: f64,
    pub(crate) fleche: f64,
    pub(crate) my_conti: GeomAbsShape,
    /// Faces at an edge.
    pub(crate) my_ef_map: ChFiDSMap,
    /// Solids at an edge.
    pub(crate) my_eso_map: ChFiDSMap,
    /// Shells at an edge.
    pub(crate) my_esh_map: ChFiDSMap,
    /// Faces at a vertex.
    pub(crate) my_vf_map: ChFiDSMap,
    /// Edges at a vertex.
    pub(crate) my_ve_map: ChFiDSMap,
    pub(crate) my_ds: Rc<HDataStructure>,
    pub(crate) my_coup: HBuilder,
    pub(crate) my_list_stripe: Vec<HStripe>,
    pub(crate) my_v_data_map: ChFiDSStripeMap,
    pub(crate) my_regul: Vec<ChFiDSRegul>,
    pub(crate) badstripes: Vec<HStripe>,
    pub(crate) badvertices: Vec<Shape>,
    /// The indices of the surfaces made for an edge or a vertex, for `Generated`.
    pub(crate) my_evi_map: IndexedDataMapOfShape<Vec<i32>>,
    pub(crate) my_edge_first_face: IndexedDataMapOfShape<Shape>,
    pub(crate) done: bool,
    pub(crate) hasresult: bool,
    pub(crate) my_shape: Shape,
    pub(crate) angular: f64,
    pub(crate) my_generated: Vec<Shape>,
    pub(crate) my_shape_result: Shape,
    pub(crate) bad_shape: Shape,
}

/// `CompleteDS`, ChFi3d_Builder.cxx line 80.
pub(crate) fn complete_ds(dstr: &DataStructure, s: &Shape) -> Result<()> {
    Err(Error::NotImplemented("CompleteDS"))
}

impl Builder {
    /// `ChFi3d_Builder::ExtentAnalyse`, ChFi3d_Builder.cxx line 144.
    pub fn extent_analyse(&mut self) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::ExtentAnalyse"))
    }

    /// `ChFi3d_Builder::Compute`, ChFi3d_Builder.cxx line 178.
    pub fn compute(&mut self) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::Compute"))
    }

    /// `ChFi3d_Builder::PerformSingularCorner`, ChFi3d_Builder.cxx line 682.
    pub fn perform_singular_corner(&mut self, index: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformSingularCorner"))
    }

    /// `ChFi3d_Builder::PerformFilletOnVertex`, ChFi3d_Builder.cxx line 759.
    pub fn perform_fillet_on_vertex(&mut self, index: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformFilletOnVertex"))
    }

    /// `ChFi3d_Builder::Reset`, ChFi3d_Builder.cxx line 924.
    pub fn reset(&mut self) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::Reset"))
    }

    /// `ChFi3d_Builder::Generated`, ChFi3d_Builder.cxx line 950.
    pub fn generated(&mut self, eou_v: &Shape) -> Result<Vec<Shape>> {
        Err(Error::NotImplemented("ChFi3d_Builder::Generated"))
    }
}
