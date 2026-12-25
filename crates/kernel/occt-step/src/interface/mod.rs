// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What is needed of the package `Interface`, the frame that OCCT shares between STEP and IGES.

mod check;
mod float_writer;
mod graph;
mod line_buffer;

pub use check::{Check, ReportEntity};
pub(crate) use float_writer::write_real;
pub use graph::Graph;
pub(crate) use line_buffer::LineBuffer;
