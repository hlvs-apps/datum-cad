//! The renderer behind everything datum shows.
//!
//! ```text
//! scene (datum-view-proto) ──► model ──► section, marks ──► render ──► a texture
//! ```
//!
//! The browser viewer (`datum-view`) shows that texture as an image of its window. The command
//! line has none: `offscreen` opens a graphics device without one and reads the texture back, and
//! `pictures` draws the shapes of a geometry backend with it. Nothing here knows of a window, of
//! what the pointer does or of the session.
//!
//! Two features, for native programs only: `offscreen`, and `pictures`, which needs `datum-core`.

mod bvh;
pub mod camera;
pub mod exact;
#[cfg(feature = "pictures")]
pub mod kernel;
pub mod marks;
pub mod math;
pub mod model;
#[cfg(feature = "offscreen")]
pub mod offscreen;
pub mod palette;
#[cfg(feature = "pictures")]
pub mod pictures;
pub mod plane;
pub mod render;
pub mod section;

/// Small solids to test with, shared with the viewer.
#[cfg(test)]
#[path = "../../datum-view/examples/viewport/demo.rs"]
mod demo;
#[cfg(test)]
mod model_tests;
