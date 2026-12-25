// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKGeomAlgo/{Law, AppBlend, GeomFill}`.
//!
//! Keeps OCCT's operation order, branches, tolerances, and iteration limits for
//! bit-for-bit agreement with OCCT 8.0.2.

#![allow(
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::many_single_char_names,
    clippy::explicit_counter_loop,
    clippy::manual_memcpy,
    clippy::type_complexity,
    clippy::needless_late_init,
    clippy::collapsible_else_if,
    clippy::neg_cmp_op_on_partial_ord
)]

pub mod app_blend;
pub mod bezier_curves;
pub mod bspline_curves;
pub mod circular_blend_func;
pub mod coons;
pub mod error;
pub mod filling;
pub mod geom_convert_approx {
    pub use occt_convert::approx_curve::GeomConvertApproxCurve;
}
pub mod geom_fill_circle;
pub mod geomlib;
pub mod geomlib_extend;
pub mod gordon;
pub mod law;
pub mod location;
pub mod pipe;
pub(crate) mod plib;
pub mod profiler;
pub mod section;
pub mod section_placement;
pub mod sweep;
pub mod sweep_section_generator;
pub(crate) mod sweep_approx;
pub mod trihedron;

pub use error::{Error, Result};
