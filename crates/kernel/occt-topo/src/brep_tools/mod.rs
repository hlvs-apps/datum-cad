// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepTools::Read and BRepTools::Write: the text `.brep` format.

pub mod fmt;
mod read;
mod write;

pub use crate::brep_tools_mesh::{clean, triangulation};
pub use read::{read, ReadResult};
pub use write::write;
