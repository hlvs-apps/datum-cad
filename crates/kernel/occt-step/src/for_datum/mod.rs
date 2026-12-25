// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What datum asks of STEP files, with the names and results of its C++ shim (`crates/datum-occt/src/shim.cpp`,
//! `step_file.cpp` and `step_solids.cpp`), on top of the classes of OCCT in this crate.
//!
//! Files are read from bytes and written to bytes, and shapes come in and go out as they are: paths, handles and the cache
//! belong to datum. So does what it makes of a body that a file holds as triangles only (`facets.cpp`), and `survey`, which
//! measures a shape wherever it comes from.

mod copies;
mod read;
mod splines;
mod unread;
mod write;

pub use copies::instance_rigid_copies;
pub use read::{
    check_step_instance_tree, import_assembly, import_step, import_step_bodies, import_step_product, products_of,
    products_with_surfaces, Facets, StepRead, StepTree,
};
pub use splines::{spline_of, step_contents, Splined, StepShapes};
pub use unread::Unread;
pub use write::{pin_step_header, write_step, write_step_assembly, write_step_named, AssemblyItem};
