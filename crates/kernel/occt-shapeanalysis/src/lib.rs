// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The lower half of TKShHealing: ShapeExtend, ShapeBuild, ShapeAnalysis and ShapeConstruct, and what ShapeCustom does with
//! single curves and surfaces.

#![allow(
    clippy::needless_range_loop,
    clippy::neg_cmp_op_on_partial_ord,
    clippy::too_many_arguments,
    clippy::int_plus_one,
    clippy::manual_clamp,
    clippy::collapsible_match,
    clippy::collapsible_else_if
)]

pub mod error;
pub mod prelude;
pub mod shape_analysis;
pub mod shape_build;
pub mod shape_construct;
pub mod shape_custom;
pub mod shape_extend;

pub use error::{Error, Result};
