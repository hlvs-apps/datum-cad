//! The datum viewer.
//!
//! ```text
//! app/       window layout, tree, inspector, measuring, parameters, message bar, connection
//!   │ set_scene · Look            ▲ ViewportOutput (hover, click, camera moved)
//!   ▼                             │
//! viewport/  camera, picking (BVH), wgpu renderer (faces, edges, highlight, cut view)
//! ```
//!
//! [`palette`] gives both the same colours.
//!
//! `viewport/` knows geometry and nothing of the session; `app/` knows the session and
//! draws no triangles. [`viewport::Look`] and [`viewport::ViewportOutput`] are all they
//! share.

pub mod app;
pub mod palette;
pub mod viewport;
#[cfg(target_arch = "wasm32")]
mod web;
