// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 approximation and interpolation (TKGeomBase AppParCurves, AppDef, Approx, GeomLib; TKG3d
//! AdvApprox; TKGeomAlgo GeomAPI/Geom2dAPI interpolation and points-to-B-spline). See docs/occt-approx.md.
//!
//! Every routine keeps OCCT's operation order, branches and iteration tests, so results (and iteration counts)
//! match OCCT bit for bit. OCCT exceptions become `Err(Error)` under the same conditions.

#![allow(
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::many_single_char_names,
    clippy::explicit_counter_loop,
    clippy::manual_memcpy,
    clippy::int_plus_one
)]

pub mod app_cont;
pub mod compute_cline;
pub mod error;
pub mod fit_on_plane;
pub mod gradient;
pub mod app_par_curves;
pub mod bspl_compute_line;
pub mod compute_line;
pub mod interpolate;
pub mod least_square;
pub mod line_tool;
pub mod points_to_bspline;
pub mod points_to_bspline_surface;
pub(crate) mod plib_ext;

pub use error::{Error, Result};
pub use interpolate::{Geom2dApiInterpolate, GeomApiInterpolate, Interpolator};
