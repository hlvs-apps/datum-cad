//! The datum viewer.
//!
//! ```text
//! app/       window layout, tree, inspector, measuring, parameters, messages, connection
//!   │ set_scene · Look            ▲ ViewportOutput (hover, click, arrow, camera moved)
//!   ▼                             │
//! viewport/  camera, picking (BVH), wgpu renderer (faces, edges, highlight, cut view)
//! scroll.rs  what scrolling means: two fingers on a touchpad or the wheel of a mouse
//! buttons.rs the releases of buttons that a browser does not report
//! keyboard.rs what the keyboard of a phone leaves of the page
//! ```
//!
//! `viewport/` knows geometry and nothing of the session; `app/` knows the session and
//! draws no triangles. [`viewport::Look`] and [`viewport::ViewportOutput`] are all they
//! share.

pub mod app;
pub mod buttons;
pub mod keyboard;
pub mod scroll;
pub mod viewport;
#[cfg(target_arch = "wasm32")]
mod web;
