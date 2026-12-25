// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 Convert (FoundationClasses/TKMath/Convert), GeomConvert and Geom2dConvert
//! (ModelingData/TKGeomBase): exact B-spline forms of conics and elementary surfaces, composite Bezier and
//! polynomial curves to B-splines, and the Geom-level conversion, splitting and concatenation tools; AdvApprox
//! (TKG3d) and AdvApp2Var (TKGeomBase) and the approximation of curves and surfaces by them.
//!
//! Arithmetic follows OCCT's operation order, and libm calls follow what OCCT's binary calls (glibc `sincos`
//! where GCC merged `sin` and `cos` of one argument, lone `sin`/`cos` otherwise, compile-time folded constants
//! where GCC folded them), so results are bit-identical with OCCT 8.0.2 (docs/occt-convert.md).
//!
//! Errors are `occt_geom::Error` (OCCT's exception kinds), raised under OCCT's conditions.

#![allow(clippy::needless_range_loop, clippy::too_many_arguments, clippy::explicit_counter_loop, clippy::manual_memcpy)]

pub mod concat;
pub mod conic;
pub mod elementary;
pub mod comp_bezier;
pub mod comp_polynomial;
pub mod hermit;
pub mod geom_convert;
pub mod geom2d_convert;
pub mod comp_bezier_surfaces;
pub mod units;
pub mod adv_approx;
pub mod advapp2var;
pub mod approx_curve;
pub mod approx_surface;
pub mod plib_jacobi;
mod plib_jacobi_data;
mod trig;

pub use conic::{ConicToBSplineCurve, ParameterisationType};
pub use elementary::ElementarySurfaceToBSplineSurface;
pub use occt_geom::{grid_polynomial, Error, Result};
