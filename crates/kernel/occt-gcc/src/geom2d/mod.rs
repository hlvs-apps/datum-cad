// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc: lines and circles under constraints on any plane curves.
//!
//! The classes without a suffix take curves of any kind and choose: lines and circles go to [`crate::ana`], the rest
//! to the classes `...Geo`, which intersect parallels and bisecting curves, or `...Iter`, which solve equations from
//! a start the caller gives.

mod circ2d2_tan_on;
mod circ2d2_tan_on_geo;
mod circ2d2_tan_on_iter;
mod circ2d2_tan_rad;
mod circ2d2_tan_rad_geo;
mod circ2d3_tan;
mod circ2d3_tan_iter;
mod circ2d_tan_cen;
mod circ2d_tan_cen_geo;
mod circ2d_tan_on_rad;
mod circ2d_tan_on_rad_geo;
mod curve_tool;
mod functions;
mod lin2d2_tan;
mod lin2d2_tan_iter;
mod lin2d_tan_obl;
mod lin2d_tan_obl_iter;

pub use circ2d2_tan_on::Circ2d2TanOn;
pub use circ2d2_tan_on_geo::Circ2d2TanOnGeo;
pub use circ2d2_tan_on_iter::Circ2d2TanOnIter;
pub use circ2d2_tan_rad::Circ2d2TanRad;
pub use circ2d2_tan_rad_geo::Circ2d2TanRadGeo;
pub use circ2d3_tan::Circ2d3Tan;
pub use circ2d3_tan_iter::Circ2d3TanIter;
pub use circ2d_tan_cen::Circ2dTanCen;
pub use circ2d_tan_cen_geo::Circ2dTanCenGeo;
pub use circ2d_tan_on_rad::Circ2dTanOnRad;
pub use circ2d_tan_on_rad_geo::Circ2dTanOnRadGeo;
pub use curve_tool::QualifiedCurve;
pub use lin2d2_tan::Lin2d2Tan;
pub use lin2d2_tan_iter::Lin2d2TanIter;
pub use lin2d_tan_obl::Lin2dTanObl;
pub use lin2d_tan_obl_iter::Lin2dTanOblIter;
