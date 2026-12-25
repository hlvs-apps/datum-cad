// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepTools::Read and BRepTools::Write: the text `.brep` format. BRepTools::Clean and Triangulation.

pub mod fmt;
mod mesh;
mod read;
mod write;

pub use mesh::{clean, triangulation};
pub use read::{read, ReadResult};
pub use write::{write, write_with};
