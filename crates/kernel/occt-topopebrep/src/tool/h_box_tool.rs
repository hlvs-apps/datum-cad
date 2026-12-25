// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_HBoxTool.{hxx,cxx}`.

use occt_bnd::BndBox;
use occt_topo::Shape;

use crate::error::{Error, Result};
use crate::maps::IndexedMapOfOrientedShape;

/// The boxes of shapes, computed when they are asked for. The C++ keeps one object of this class for the whole process
/// (`FBOX_GetHBoxTool`, `TopOpeBRepTool_box.cxx`); here the caller makes one.
#[derive(Clone, Debug, Default)]
pub struct HBoxTool {
    /// Keyed by `IsEqual`.
    keys: IndexedMapOfOrientedShape,
    boxes: Vec<BndBox>,
}

impl HBoxTool {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.keys.clear();
        self.boxes.clear();
    }

    /// `HasBox(S)`.
    pub fn has_box(&self, s: &Shape) -> bool {
        self.keys.contains(s)
    }

    /// `AddBox(S)`.
    pub fn add_box(&mut self, s: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_HBoxTool::AddBox"))
    }

    /// `ComputeBox(S, B)`.
    pub fn compute_box(s: &Shape) -> Result<BndBox> {
        Err(Error::NotImplemented("TopOpeBRepTool_HBoxTool::ComputeBox"))
    }

    /// `Box(S)`: computes the box when it is not there.
    pub fn box_of(&mut self, s: &Shape) -> Result<BndBox> {
        if !self.has_box(s) {
            self.add_box(s)?;
        }
        let i = usize::try_from(self.keys.find_index(s)).ok().and_then(|i| i.checked_sub(1));
        i.and_then(|i| self.boxes.get(i)).cloned().ok_or(Error::Program("HBT::Box2"))
    }
}
