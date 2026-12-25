// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 bounding volumes: Bnd (TKMath), BndLib / GeomBndLib (TKGeomBase) and BRepBndLib::Add
//! (TKTopAlgo). Bnd, BndLib and the 2D curves are in `occt-bndbase`, which the adaptors need; they are given out here
//! too. BRepBndLib::AddOptimal and AddOBB are in `occt-brepbnd`: they classify points and measure bodies.
//!
//! Boxes are plain `Copy` values; every computation keeps OCCT's operation order so that results (including the
//! enlargement by tolerances) are bit-identical with OCCT 8.0.2. See docs/occt-bnd.md.
// Kept as OCCT writes them: constants with OCCT's digits, index loops over parallel arrays, OCCT's argument lists.
#![allow(clippy::excessive_precision, clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod brep_bnd_lib;
pub mod geom_bnd_lib;
pub mod geom_bnd_surface;

pub use occt_bndbase::{
    bnd_b2, bnd_b3, bnd_box, bnd_box2d, bnd_obb, bnd_range, bnd_sphere, bndlib, bvh, error, geom_bnd_lib2d, optimal, real, util,
};
pub use occt_bndbase::{
    BndB2, BndB2d, BndB2f, BndB3, BndB3d, BndB3f, BndBox, BndBox2d, BndObb, BndRange, BndSphere, Error, Result,
};
