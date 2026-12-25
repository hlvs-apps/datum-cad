// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Classes of `BRepFill` that are not ported: every call says so.
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

use occt_topo::Shape;

use crate::{Error, Result};

/// Deferred port of `BRepFill_Filling` (depends on `GeomPlate`).
#[derive(Debug, Default)]
pub struct Filling;

impl Filling {
    pub fn new() -> Self {
        Self
    }
    pub fn build(&mut self) -> Result<()> {
        Err(Error::NotImplemented(
            "BRepFill_Filling (deferred: depends on GeomPlate)",
        ))
    }
    pub fn face(&self) -> Result<Shape> {
        Err(Error::NotImplemented(
            "BRepFill_Filling (deferred: depends on GeomPlate)",
        ))
    }
}
