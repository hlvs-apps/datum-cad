// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_1.cxx`: is a shape valid?

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_topo::Shape;

use crate::error::{Error::NotImplemented, Result};

/// `BRepAlgo::IsValid`
pub fn is_valid(s: &Shape) -> Result<bool> {
    Err(NotImplemented("BRepAlgo::IsValid"))
}

/// `BRepAlgo::IsValid`: C++ defaults: `closed_solid` = false, `geom_ctrl` = true.
pub fn is_valid_result(the_args: &[Shape], the_result: &Shape, closed_solid: bool, geom_ctrl: bool) -> Result<bool> {
    Err(NotImplemented("BRepAlgo::IsValid"))
}

/// `BRepAlgo::IsTopologicallyValid`
pub fn is_topologically_valid(s: &Shape) -> Result<bool> {
    Err(NotImplemented("BRepAlgo::IsTopologicallyValid"))
}
