// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `ShapeBuild.{hxx,cxx}`, `ShapeBuild_Vertex`, `ShapeBuild_Edge`, and `ShapeBuild_ReShape`.

use std::sync::Arc;

use occt_geom::{Plane, Surface};
use occt_gp::Ax3;

pub mod edge;
pub mod handle;
pub mod reshape;
pub mod vertex;

pub use edge::ShapeBuildEdge;
pub use handle::HReShape;
pub use reshape::ShapeBuildReShape;
pub use vertex::ShapeBuildVertex;

/// `ShapeBuild::PlaneXOY`: returns the standard XY plane (`z = 0`).
pub fn plane_xoy() -> Arc<Surface> {
    Arc::new(Surface::Plane(Plane::new(Ax3::default())))
}
