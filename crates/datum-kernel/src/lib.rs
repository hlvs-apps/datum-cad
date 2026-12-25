//! What datum asks of the geometry kernel in `crates/kernel`.
//!
//! `datum-occt` talks to its kernel through one flat bridge: a context that owns shapes, named by
//! handles, and some 160 functions. With the C++ kernel that bridge is `src/shim.h`; with the cargo
//! feature `rust-kernel` of `datum-occt` it is this crate, with the same names and signatures.
//! `docs/design/rust-backend.md` lists every function: where it is, how it is made and what it
//! still needs of the kernel.
//!
//! What every part of the crate keeps to:
//!
//! * The kernel does the geometry. A function here checks its input, calls the kernel and checks that
//!   there is a result. Where the kernel is wrong, the kernel is repaired: nothing here goes round one
//!   of its faults.
//! * No code of the kernel is copied here. The kernel is LGPL, this crate is MIT.
//! * Every function of the bridge runs in [`error::called`], the one place where a panic of the kernel
//!   becomes an error. What a function has to say is a [`error::Failure`].
//! * Results depend neither on threads nor on the order of a hash map: batches go through
//!   [`batch::side_by_side`], and what is iterated is a `Vec` or a `BTreeMap`.
//! * Shapes of the arena stay as they are. The kernel writes into the shapes it is given (tolerances,
//!   curves on faces, triangles), and an arena shape may be part of several others. So booleans run
//!   non-destructively, and whatever changes its input gets a [`context::private_copy`].
//!
//! What the C++ side has and this one does not need:
//!
//! * The locks around STEP, hidden lines and fillets: the kernel has no process-wide state.
//! * `settle_splines`: a spline here computes its cached value once, behind a `OnceLock`.
//! * The handlers of signals: a fault of the kernel is a panic, not a signal.
#![cfg(feature = "kernel")]
// The signatures are those of the C++ bridge, which takes its numbers one by one.
#![allow(clippy::too_many_arguments)]

mod batch;
mod blends;
mod booleans;
mod bounds;
mod boxes;
mod brep;
mod contacts;
mod context;
mod describe;
mod doubts;
mod drawings;
mod error;
mod facets;
mod groups;
mod history;
mod import;
mod integral;
mod mesh_bounds;
mod mesh_samples;
mod meshed;
mod meshes;
mod nested;
mod operands;
mod pairs;
mod primitives;
mod profiles;
mod regions;
mod skins;
mod step;
mod stl;
mod surfaces;
mod sweeps;
mod test_hooks;
mod transforms;
mod types;
pub mod viewer;
mod volumes;

pub use bounds::{measure_bbox, measure_bbox_tight};
pub use context::{new_ctx, occt_version, Digests, OcctCtx, ShapeBundle, UniquePtr};
pub use error::{Exception, Result};
pub use import::{import_step_product, import_step_product_with, import_stl, xcaf_open_documents};
pub use meshes::{all_solid, mesh_triangles, missing_without_small_faces};
pub use pairs::{least_shared, new_solid_facts, SolidFacts};
pub use test_hooks::*;
pub use types::*;
pub use volumes::{centroid, measure_mate};
