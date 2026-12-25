// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0
//! STL files, binary and ASCII: triangles of a shape written, read, and sewn to a shape again ([`stl_to_shape`]). STEP files
//! are in `occt-step`.

pub mod error;
pub mod stl;

pub use error::{IoError, Result};
pub use stl::{read_stl, stl_to_shape, write_stl_ascii, write_stl_binary, StlMesh, StlTriangle};
