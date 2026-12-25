// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep`: which parts of the edges of shapes a projector sees.

mod algo;
mod curve;
mod data;
mod edge_builder;
mod edge_data;
mod hider;
mod hlr_to_shape;
mod intersector;
mod make_edge;
mod poly_algo;
mod poly_hlr_to_shape;
mod shape_to_hlr;
mod surface;

pub use algo::{Algo, ShapeBounds};
pub use curve::HlrCurve;
pub use data::HlrData;
pub use edge_data::{EdgeData, FaceData, FaceIterator};
pub use hlr_to_shape::{compound_of_edges, TypeOfResultingEdge};
pub use make_edge::{make_edge, make_edge_3d, poly_hlr_angle_and_deflection};
pub use poly_algo::PolyAlgo;
pub use poly_hlr_to_shape::PolyHlrToShape;
pub use surface::HlrSurface;
