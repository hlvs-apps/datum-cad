// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1996-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_WireToFace.{hxx,cxx}`.

use occt_topo::{Shape, Wire};

use crate::build::{Builder, FaceBuilder, ShapeSetClass, WireEdgeSet};
use crate::ds::BuildTool;
use crate::error::Result;
use crate::tool::{GeomTool, OutCurveType};

/// Builds the faces that closed wires bound on the surface of a face.
#[derive(Clone, Debug, Default)]
pub struct WireToFace {
    lw: Vec<Shape>,
}

impl WireToFace {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn init(&mut self) {
        self.lw.clear();
    }

    /// Every edge of the wire needs a pcurve on the surface.
    pub fn add_wire(&mut self, w: &Wire) {
        self.lw.push(w.as_shape().clone());
    }

    /// The faces go into `lf`, which is emptied first.
    pub fn make_faces(&self, f: &Shape, lf: &mut Vec<Shape>) -> Result<()> {
        lf.clear();
        let mut wes = WireEdgeSet::new(f)?;
        for w in &self.lw {
            wes.add_shape(w)?;
        }
        let mut fb = FaceBuilder::new();
        fb.init_face_builder(&mut wes, f, true)?;
        let bt = BuildTool::new(&GeomTool::new(OutCurveType::Approx, true, true, true));
        Builder::new(&bt).make_faces(f, &mut fb, lf)
    }
}
