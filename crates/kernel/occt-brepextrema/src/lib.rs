// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 BRepExtrema (ModelingAlgorithms/TKTopAlgo/BRepExtrema): the minimum distance between two shapes,
//! BRepExtrema_DistShapeShape and what it is made of.
//!
//! BRepExtrema_Poly, the proximity and self-intersection tools and the triangle sets are not ported: the shapes of
//! this port carry no triangulation.

// OCCT's negated comparisons are kept for their NaN behaviour; loops mirror OCCT's 1-based ones.
#![allow(clippy::neg_cmp_op_on_partial_ord, clippy::needless_range_loop, clippy::too_many_arguments)]

mod dist_shape_shape;
pub mod nearest;

pub use dist_shape_shape::*;
pub use occt_extrema2::{Error, Result};
