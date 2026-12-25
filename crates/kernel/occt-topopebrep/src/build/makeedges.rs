// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_makeedges.cxx`: the function of the file that `HBuilder` reaches

use occt_topo::Shape;

use crate::build::{Builder, EdgeBuilder};
use crate::error::{Error, Result};

impl Builder {
    /// `TopOpeBRepBuild_Builder::GEDBUMakeEdges`, TopOpeBRepBuild_makeedges.cxx line 79.
    pub fn gedbu_make_edges(&self, ef: &Shape, edbu: &mut EdgeBuilder, loe: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::GEDBUMakeEdges"))
    }
}
