// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `gp` (FoundationClasses/TKMath/gp): points, vectors, directions, axes, transformations,
//! conics and elementary surfaces; plus `Precision` (TKernel) and `ElCLib`/`ElSLib` (TKMath).
//!
//! Every method keeps OCCT's arithmetic order so results match OCCT bit for bit (see docs/occt-gp.md for the
//! measured agreement). OCCT exceptions become `Err(gp::Error)` under the same conditions. Mutating methods keep
//! OCCT's names (`rotate`, `transform`); the copying ones end in `-ed` (`rotated`, `transformed`). Overloads get a
//! suffix naming the argument (`mirror` for a point, `mirror_ax1`, `mirror_ax2`).

#[macro_use]
mod macros;
pub mod error;
pub mod precision;
pub mod gp;
pub mod xyz;
pub mod mat;
pub mod pnt;
pub mod vec;
pub mod dir;
pub mod ax1;
pub mod ax2;
pub mod ax3;
pub mod trsf;
pub mod gtrsf;
pub mod quaternion;
pub mod lin;
pub mod pln;
pub mod circ;
pub mod elips;
pub mod hypr;
pub mod parab;
pub mod cylinder;
pub mod cone;
pub mod sphere;
pub mod torus;
pub mod gp2d;
pub mod elclib;
pub mod elslib;

pub use ax1::Ax1;
pub use ax2::Ax2;
pub use ax3::Ax3;
pub use dir::D;
pub use error::{Error, Result};
pub use mat::Mat;
pub use trsf::{Trsf, TrsfForm};
pub use xyz::{Dir, Pnt, Vec3, XYZ};
pub use circ::Circ;
pub use cone::Cone;
pub use cylinder::Cylinder;
pub use elips::Elips;
pub use hypr::Hypr;
pub use lin::Lin;
pub use parab::Parab;
pub use pln::Pln;
pub use sphere::Sphere;
pub use torus::Torus;
pub use gtrsf::GTrsf;
pub use quaternion::{EulerSequence, Quaternion, QuaternionNLerp, QuaternionSLerp, TrsfNLerp};
pub use gp2d::*;
pub use elclib::{few_turns, sin_cos};

/// `std::max(a, b)`: with a NaN in either place it gives `a`, unlike `f64::max`.
#[inline]
pub fn cmax(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// The order of `operator<`, for sorting. Numbers that are none stand at the ends: for `operator<` they are equal to every
/// other one, which is no order, and a sort may then end the program.
#[inline]
pub fn ccmp(a: f64, b: f64) -> std::cmp::Ordering {
    a.partial_cmp(&b).unwrap_or_else(|| a.total_cmp(&b))
}

/// `std::min(a, b)`: with a NaN in either place it gives `a`, unlike `f64::min`.
#[inline]
pub fn cmin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
