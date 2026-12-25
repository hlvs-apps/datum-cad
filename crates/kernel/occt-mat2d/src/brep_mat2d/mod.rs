// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! TKTopAlgo/BRepMAT2d: the bisecting locus of the wires of a planar face. [`Explorer`] reads the wires,
//! [`BisectingLocus`] computes the map, [`LinkTopoBilo`] tells which edge or vertex each element of the map is.

pub mod bisecting_locus;
pub mod explorer;
pub mod link_topo_bilo;

pub use bisecting_locus::BisectingLocus;
pub use explorer::Explorer;
pub use link_topo_bilo::LinkTopoBilo;
