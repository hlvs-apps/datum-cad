// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_CORRISO.{hxx,cxx}`.

use occt_geom::GeomAdaptorSurface;
use occt_topo::{Face, IndexedDataMapOfShape, Shape};

use crate::error::{Error, Result};
use crate::tool::C2DF;

/// The edges of a wire or face on a reference face, to correct those that lie on the wrong side of a closed surface.
#[derive(Clone)]
pub struct Corriso {
    fref: Face,
    gas: GeomAdaptorSurface,
    u_closed: bool,
    v_closed: bool,
    u_per: f64,
    v_per: f64,
    s: Shape,
    eds: Vec<Shape>,
    /// Keyed by `IsEqual`.
    e_rep2d: Vec<(Shape, C2DF)>,
    v_eds: IndexedDataMapOfShape<Vec<Shape>>,
}

impl Corriso {
    /// `TopOpeBRepTool_CORRISO::TopOpeBRepTool_CORRISO`, TopOpeBRepTool_CORRISO.cxx line 85.
    pub fn new(fref: &Face) -> Result<Self> {
        Err(Error::NotImplemented("TopOpeBRepTool_CORRISO::TopOpeBRepTool_CORRISO"))
    }

    /// `TopOpeBRepTool_CORRISO::Refclosed`, TopOpeBRepTool_CORRISO.cxx line 111.
    pub fn refclosed(&self, x: i32, xperiod: &mut f64) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepTool_CORRISO::Refclosed"))
    }

    /// `TopOpeBRepTool_CORRISO::Init`, TopOpeBRepTool_CORRISO.cxx line 128.
    pub fn init(&mut self, s: &Shape) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepTool_CORRISO::Init"))
    }

    /// `TopOpeBRepTool_CORRISO::Tol`, TopOpeBRepTool_CORRISO.cxx line 285.
    pub fn tol(&self, i: i32, tol3d: f64) -> Result<f64> {
        Err(Error::NotImplemented("TopOpeBRepTool_CORRISO::Tol"))
    }
}
