// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 TKGeomAlgo/Plate and TKGeomAlgo/GeomPlate: surfaces that go through points and curves, with given
//! tangent planes or curvatures there, and bend as little as possible in between.

pub mod error;
pub mod plate;

pub use error::{Error, Result};
