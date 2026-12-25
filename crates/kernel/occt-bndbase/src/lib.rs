// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the curve and surface adaptors need of bounding boxes, and what needs no adaptor: Bnd (TKMath), BndLib,
//! GeomBndLib of 2D curves (TKGeomBase) and BRepTools::UVBounds (TKBRep). `occt-bnd` has the rest and gives
//! everything out under one name; other crates than `occt-brepadaptor` use that one.
//!
//! Boxes are plain `Copy` values; every computation keeps OCCT's operation order so that results (including the
//! enlargement by tolerances) are bit-identical with OCCT 8.0.2.
// Kept as OCCT writes them: constants with OCCT's digits, index loops over parallel arrays, OCCT's argument lists.
#![allow(clippy::excessive_precision, clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod bnd_b2;
pub mod bnd_b3;
pub mod bnd_box;
pub mod bnd_box2d;
pub mod bnd_obb;
pub mod bnd_range;
pub mod bnd_sphere;
pub mod bndlib;
pub mod bvh;
pub mod error;
pub mod geom_bnd_lib2d;
pub mod optimal;
pub mod real;
pub mod util;
pub mod uv_bounds;

pub use bnd_b2::{BndB2, BndB2d, BndB2f};
pub use bnd_b3::{BndB3, BndB3d, BndB3f};
pub use bnd_box::BndBox;
pub use bnd_box2d::BndBox2d;
pub use bnd_obb::BndObb;
pub use bnd_range::BndRange;
pub use bnd_sphere::BndSphere;
pub use error::{Error, Result};
