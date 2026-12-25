// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS`: the topology of a file as shapes.
//!
//! A class with `Init`, `IsDone`, `Value` and `Error` is one function here. The enumerations of errors only say whether it
//! went well, so the result is an `Option`: `None` is `IsDone() == false`. What went wrong stands in the messages of the
//! [`TransientProcess`](crate::transfer::TransientProcess).

pub mod builder;
pub mod geometric_tool;
pub mod make_transformed;
mod nm_tool;
mod tool;
mod turned_conic;
pub mod translate_composite_curve;
pub mod translate_curve_bounded_surface;
pub mod translate_edge;
pub mod translate_edge_loop;
pub mod translate_face;
pub mod translate_poly_loop;
pub mod translate_shell;
pub mod translate_solid;
pub mod translate_vertex;
pub mod translate_vertex_loop;

pub use nm_tool::NmTool;
pub use tool::{ContinuityCounts, PointPair, Tool, TopologicalRef};
