// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomLib (TKGeomBase/GeomLib).

pub mod adjust;
pub mod extend;
pub mod is_closed;
pub mod iso;
pub mod make_curve_from_approx;
pub mod tools;

pub use adjust::adjust_extremity;
pub use extend::{extend_curve_to_point, extend_surf_by_length};
pub use is_closed::is_closed;
pub use iso::{u_iso, v_iso};
pub use make_curve_from_approx::MakeCurveFromApprox;
pub use tools::*;
