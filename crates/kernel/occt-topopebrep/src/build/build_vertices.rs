// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_BuildVertices.cxx`.

use std::rc::Rc;

use occt_topo::Shape;

use crate::build::Builder;
use crate::ds::HDataStructure;
use crate::error::Result;

impl Builder {
    /// `BuildVertices(HDS)`: a vertex for each point.
    pub fn build_vertices(&mut self, hds: &Rc<HDataStructure>) -> Result<()> {
        self.new_vertices.clear();
        for i_p in 1..=hds.nb_points() {
            let mut v = Shape::default();
            self.build_tool.make_vertex(&mut v, &hds.point(i_p)?)?;
            self.new_vertices.push(v);
        }
        Ok(())
    }
}
