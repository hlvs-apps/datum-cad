// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of TKHLR/HLRTopoBRep: the outlines and iso lines of a shape as edges, and the shape with those edges in it.

pub mod data;
pub mod ds_filler;
pub mod face_iso_liner;
pub mod outliner;

pub use data::Data;
pub use outliner::OutLiner;
