// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 ModelingAlgorithms/TKFillet/ChFi2d and BRepFilletAPI_MakeFillet2d: rounded and cut corners of
//! plane outlines.
//!
//! - [`MakeFillet2d`] (BRepFilletAPI_MakeFillet2d) on [`Builder`] (ChFi2d_Builder): corners of a plane face between
//!   lines and circular arcs, with the history of the edges.
//! - [`FilletAPI`] (ChFi2d_FilletAPI): the fillet between two edges, by [`AnaFilletAlgo`] for lines and arcs and by
//!   [`FilletAlgo`] for curves of any kind.
//! - [`ChamferAPI`] (ChFi2d_ChamferAPI): the chamfer between two edges.

mod ana_fillet;
mod api;
mod builder;
mod chfi2d;
mod error;
mod fillet_algo;
mod make_fillet2d;

pub use ana_fillet::AnaFilletAlgo;
pub use api::{ChamferAPI, FilletAPI};
pub use builder::Builder;
pub use chfi2d::{common_vertex, find_connected_edges, ConstructionError};
pub use error::{Error, Result};
pub use fillet_algo::FilletAlgo;
pub use make_fillet2d::MakeFillet2d;
