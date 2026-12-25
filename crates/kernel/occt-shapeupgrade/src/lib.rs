// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! TKShHealing/ShapeUpgrade: tools that cut shapes (at angles, areas, seams, breaks of continuity, into Bezier pieces),
//! join faces and edges, and take out small wires and locations.
//!
//! A family of C++ classes that differ in one virtual method is one type here, with an enum for the class.

pub mod convert_curve;
pub mod convert_surface;
pub mod edge_divide;
pub mod error;
pub mod face_divide;
pub mod fix_small_curves;
pub mod remove_internal_wires;
pub mod remove_locations;
pub mod shape_convert_to_bezier;
pub mod shape_divide;
pub mod shape_upgrade;
pub mod shell_sewing;
pub mod split_curve;
pub mod split_surface;
pub mod tool;
pub mod unify_same_domain;
pub mod wire_divide;

pub use error::{Error, Result};
pub use face_divide::{AreaOptions, FaceDivide, FaceDivideKind};
pub use remove_internal_wires::RemoveInternalWires;
pub use remove_locations::RemoveLocations;
pub use shape_convert_to_bezier::BezierModes;
pub use shape_divide::{ContinuityOptions, DivideKind, ShapeDivide};
pub use shape_upgrade::{c0_bspline_to_sequence_of_c1_bspline_curve_2d, c0_bspline_to_sequence_of_c1_bspline_curve_3d};
pub use tool::ShapeUpgradeTool;
pub use unify_same_domain::UnifySameDomain;
