// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomLib (TKGeomBase/GeomLib).

pub mod is_closed;
pub mod make_curve_from_approx;
pub mod tools;

pub use is_closed::is_closed;
pub use make_curve_from_approx::MakeCurveFromApprox;
pub use tools::*;
