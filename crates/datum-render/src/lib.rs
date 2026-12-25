//! The renderer behind everything datum shows.
//!
//! ```text
//! scene (datum-view-proto) ──► model ──► section, marks ──► render ──► a texture
//! ```
//!
//! The browser viewer (`datum-view`) shows that texture as an image of its window. Nothing here
//! knows of a window, of what the pointer does or of the session.

mod bvh;
pub mod camera;
pub mod exact;
pub mod marks;
pub mod math;
pub mod model;
pub mod palette;
pub mod plane;
pub mod render;
pub mod section;

/// Small solids to test with, shared with the viewer.
#[cfg(test)]
#[path = "../../datum-view/examples/viewport/demo.rs"]
mod demo;
#[cfg(test)]
mod model_tests;
