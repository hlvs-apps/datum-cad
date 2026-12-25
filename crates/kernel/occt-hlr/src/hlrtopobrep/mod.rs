// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of TKHLR/HLRTopoBRep: the outlines and iso lines of a shape as edges, and the shape with those edges in it.

pub mod data;
pub mod ds_filler;
pub mod face_iso_liner;
pub mod outliner;

pub use data::Data;
pub use outliner::OutLiner;

use crate::{Error, Result};
use occt_gp::Pnt;
use occt_topo::brep::tool as brep_tool;
use occt_topo::Vertex;

/// P.IsEqual(BRep_Tool::Pnt(V), BRep_Tool::Tolerance(V)). An edge without ends has no vertex to ask.
fn is_at(p: &Pnt, v: &Vertex) -> Result<bool> {
    if v.is_null() {
        return Err(Error::NullObject("BRep_Tool:: TopoDS_Vertex hasn't gp_Pnt"));
    }
    Ok(p.distance(&brep_tool::pnt(v)) <= brep_tool::tolerance_vertex(v))
}
