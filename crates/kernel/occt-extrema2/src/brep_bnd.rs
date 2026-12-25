// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBndLib::Add with its triangulation flag set, as the algorithms above call it.

use crate::Result;
use occt_bnd::BndBox;
use occt_topo::Shape;

/// BRepBndLib::Add(S, B).
pub fn add(s: &Shape, b: &mut BndBox) -> Result<()> {
    Ok(occt_bnd::brep_bnd_lib::add(s, b, true)?)
}
