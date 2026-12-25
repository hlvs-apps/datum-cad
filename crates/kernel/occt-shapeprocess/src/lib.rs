// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeCustom, ShapeProcess, ShapeProcessAPI and ShapeAlgo of TKShHealing.

pub mod error;
pub mod shape_algo;
pub mod shape_custom;
pub mod shape_process;

pub use error::{Error, Result};
