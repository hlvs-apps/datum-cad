// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 ModelingData/TKGeomBase: gce and GC, which make simple curves, surfaces and transformations from
//! points, axes and radii.
//!
//! - [`gce`] gives gp's shapes (gce_MakeCirc is [`gce::MakeCirc`]).
//! - [`gc`] gives Geom's and Geom2d's (GC_MakeArcOfCircle is [`gc::MakeArcOfCircle`]; GCE2d is another name for its 2D
//!   classes).
//!
//! Each constructor of a C++ class is a function that is named after its arguments, and the class's status is the
//! `Err`. OCCT leaves out gp's checks inside its library, so some degenerate arguments give it numbers that are none;
//! here they are [`Error::Gp`].

mod error;
pub mod gc;
pub mod gce;

pub use error::{Error, Result};
