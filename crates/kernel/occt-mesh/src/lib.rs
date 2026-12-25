// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ModelingAlgorithms/TKMesh: meshes of shapes.
//!
//! [`IncrementalMesh`] makes the triangulations of all faces of a shape and puts them on the shape, as
//! BRepMesh_IncrementalMesh does: `occt_topo::brep::tool::triangulation` finds them there. The steps can also be run on
//! their own on a model that the caller makes: [`model_builder::ShapeVisitor`], [`edge_discret::discretize_edges`],
//! [`model_healer::heal_model`], [`model_pre_processor::pre_process_model`], [`mesh_algo::MeshAlgo`].

mod cells;
pub mod circle_tool;
pub mod classifier;
pub mod containers;
pub mod crossings;
pub mod cslib;
pub mod data;
pub mod delabella;
pub mod delaun;
pub mod ds;
pub mod edge_discret;
pub mod error;
pub mod extended;
pub mod face_discret;
pub mod geom_tool;
pub mod incremental_mesh;
pub mod mesh_algo;
pub mod mesh_tool;
pub mod model_builder;
pub mod model_healer;
pub mod model_post_processor;
pub mod model_pre_processor;
pub mod range_splitter;
pub mod shape_tool;
pub mod triangulator;
pub mod vertex_tool;

pub use circle_tool::{Circle, CircleTool};
pub use classifier::Classifier;
pub use data::{
    CurveData, EdgeData, FaceData, MeshAlgoType, MeshResult, ModelData, PCurveData, Parameters, Polygon3D,
    PolygonOnTriangulation, Triangulation, WireData, STATUS_FAILURE, STATUS_NO_ERROR, STATUS_OPEN_WIRE, STATUS_OUTDATED,
    STATUS_REUSED, STATUS_RE_MESH, STATUS_SELF_INTERSECTING_WIRE, STATUS_TOO_FEW_POINTS, STATUS_UNORIENTED_WIRE,
    STATUS_USER_BREAK,
};
pub use delaun::Delaun;
pub use ds::{DataStructureOfDelaun, MeshEdge, MeshTriangle, OrientedEdge, PairOfIndex, Selector};
pub use error::{Error, Result};
pub use geom_tool::{cells_count, int_lin_lin, int_seg_seg, normal, square_deflection_of_segment, IntFlag};
pub use incremental_mesh::{IncrementalMesh, MeshContext};
pub use mesh_algo::{MeshAlgo, Meshed};
pub use range_splitter::{RangeSplitter, SplitterKind};
pub use triangulator::Triangulator;
pub use vertex_tool::{DegreeOfFreedom, MeshVertex, VertexTool};

/// Leaves out the changes that DEPARTURES.md lists, for the comparison with OCCT.
#[doc(hidden)]
pub static AS_OCCT: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

pub(crate) fn as_occt() -> bool {
    AS_OCCT.load(std::sync::atomic::Ordering::Relaxed)
}
