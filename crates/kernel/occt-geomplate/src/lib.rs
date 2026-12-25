// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 TKGeomAlgo/Plate and TKGeomAlgo/GeomPlate: surfaces that go through points and curves, with given
//! tangent planes or curvatures there, and bend as little as possible in between.

pub mod average_plane;
mod build_plate_surface;
mod constraint;
mod continuity;
pub mod error;
mod make_approx;
pub mod plate;
mod surface;
mod vec;

pub use average_plane::BuildAveragePlane;
pub use build_plate_surface::{BuildPlateSurface, Settings};
pub use constraint::{CurveConstraint, PointConstraint};
pub use error::{Error, Result};
pub use make_approx::{MakeApprox, PlateG0Criterion, PlateG1Criterion};
pub use surface::PlateSurface;
