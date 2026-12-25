// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 ModelingAlgorithms/TKGeomAlgo: GccEnt, GccInt, GccAna and Geom2dGcc, the circles and lines in
//! the plane that touch given lines, circles, curves or points, have a given radius or a centre on a given curve.
//!
//! - [`QualifiedLin`], [`QualifiedCirc`], [`Position`] (GccEnt): an argument and the side the solution lies on.
//! - [`Bisec`] (GccInt): a line, conic or point as a bisecting curve.
//! - [`ana`] (GccAna): lines, circles and points in closed form.
//! - [`geom2d`] (Geom2dGcc): any plane curves.
//!
//! Each constructor of a C++ class is a function that is named after its arguments (`circ_lin`, `curve_pnt`).

pub mod ana;
mod bisec;
mod ent;
mod error;
pub mod geom2d;
mod util;

pub use bisec::{Bisec, IType};
pub use ent::{Position, QualifiedCirc, QualifiedLin};
pub use error::{Error, Result};
