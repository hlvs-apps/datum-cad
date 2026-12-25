// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 ModelingAlgorithms/TKFillet/ChFi2d and BRepFilletAPI_MakeFillet2d: rounded and cut corners of
//! plane outlines.
//!
//! - [`MakeFillet2d`] (BRepFilletAPI_MakeFillet2d) on [`Builder`] (ChFi2d_Builder): corners of a plane face between
//!   lines and circular arcs, with the history of the edges.

mod builder;
mod chfi2d;
mod error;
mod make_fillet2d;

pub use builder::Builder;
pub use chfi2d::{common_vertex, find_connected_edges, ConstructionError};
pub use error::{Error, Result};
pub use make_fillet2d::MakeFillet2d;
