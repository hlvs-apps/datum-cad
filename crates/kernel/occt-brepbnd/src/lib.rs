// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBndLib (ModelingAlgorithms/TKTopAlgo/BRepBndLib): the boxes round a shape. [`add`] and [`add_close`] are in
//! `occt-bnd`, which the classifiers below need; here are [`add_optimal`] and [`add_obb`], which need the classifiers.

mod error;
mod obb;
mod optimal;
mod snug;

pub use error::{Error, Result};
pub use obb::add_obb;
pub use occt_bnd::brep_bnd_lib::{add, add_close};
pub use optimal::add_optimal;
pub use snug::{add_snug, add_tight};
