// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix (TKShHealing): repairs edges, wires, faces, shells and solids.
//!
//! The tools share a `HReShape`, as the C++ classes share a handle to a ShapeBuild_ReShape. What is an exception in
//! C++ is an `Err`.

// Index loops mirror OCCT's 1-based loops; OCCT's negated comparisons are kept for their NaN behaviour.
#![allow(
    clippy::needless_range_loop,
    clippy::neg_cmp_op_on_partial_ord,
    clippy::too_many_arguments,
    clippy::int_plus_one,
    clippy::manual_clamp,
    clippy::collapsible_match,
    clippy::collapsible_else_if,
    clippy::type_complexity
)]

pub mod compose_shell;
pub mod edge;
pub mod edge_connect;
pub mod edge_proj_aux;
pub mod error;
pub mod face;
pub mod face_connect;
pub mod fix_small_face;
pub mod fix_small_solid;
pub mod free_bounds;
pub mod intersection_tool;
mod poles;
mod root;
pub mod shape;
pub mod shape_tolerance;
pub mod shapefix;
pub mod shell;
pub mod solid;
pub mod split_common_vertex;
pub mod split_tool;
pub mod wire;
pub mod wire_gaps;
pub mod wire_segment;
pub mod wire_steps;
pub mod wire_vertex;
pub mod wireframe;

pub use compose_shell::ShapeFixComposeShell;
pub use edge::ShapeFixEdge;
pub use edge_connect::ShapeFixEdgeConnect;
pub use edge_proj_aux::ShapeFixEdgeProjAux;
pub use error::{is_not_ported, Error, Result};
pub use face::ShapeFixFace;
pub use face_connect::ShapeFixFaceConnect;
pub use fix_small_face::ShapeFixFixSmallFace;
pub use fix_small_solid::ShapeFixFixSmallSolid;
pub use free_bounds::ShapeFixFreeBounds;
pub use intersection_tool::ShapeFixIntersectionTool;
pub use poles::has_poles;
pub use root::ShapeFixRoot;
pub use shape::ShapeFixShape;
pub use shape_tolerance::ShapeFixShapeTolerance;
pub use shell::ShapeFixShell;
pub use solid::ShapeFixSolid;
pub use split_common_vertex::ShapeFixSplitCommonVertex;
pub use split_tool::ShapeFixSplitTool;
pub use wire::ShapeFixWire;
pub use wire_segment::ShapeFixWireSegment;
pub use wire_vertex::ShapeFixWireVertex;
pub use wireframe::ShapeFixWireframe;
