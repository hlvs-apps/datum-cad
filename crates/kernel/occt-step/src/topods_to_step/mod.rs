// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep`: shapes as the topology of a file.
//!
//! A class with `Init` or constructors, `IsDone`, `Value` and `Error` is one function for each kind of shape it takes.

pub mod builder;
pub mod faceted_tool;
pub mod make_brep_with_voids;
pub mod make_faceted_brep;
pub mod make_faceted_brep_and_brep_with_voids;
pub mod make_geometric_curve_set;
pub mod make_manifold_solid_brep;
pub mod make_shell_based_surface_model;
pub mod make_step_edge;
pub mod make_step_face;
pub mod make_step_vertex;
pub mod make_step_wire;
pub mod make_tessellated_item;
mod tool;
pub mod wireframe_builder;

use crate::entities::{Any, Ref};
use crate::transfer::{Binder, FinderProcess};
use occt_topo::Shape;

pub use tool::Tool;

/// `TopoDSToStep_BuilderError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BuilderError {
    NoFaceMapped,
    Other,
}

/// `TopoDSToStep_MakeFaceError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MakeFaceError {
    InfiniteFace,
    NonManifoldFace,
    NoWireMapped,
    Other,
}

/// `TopoDSToStep_MakeWireError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MakeWireError {
    NonManifoldWire,
    Other,
}

/// `TopoDSToStep_MakeEdgeError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MakeEdgeError {
    NonManifoldEdge,
    Other,
}

/// `TopoDSToStep_MakeVertexError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MakeVertexError {
    Other,
}

/// `TopoDSToStep_FacetedError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FacetedError {
    SurfaceNotPlane,
    PCurveNotLinear,
}

/// `TopoDSToStep::AddResult`: notes an entity that a shape became, beside those that are there.
pub fn add_result(fp: &mut FinderProcess, shape: &Shape, entity: Ref<Any>) {
    fp.process.find_else_bind(shape).add_result(Binder::transient(entity));
}

/// `AddResult` for all shapes of a tool.
pub fn add_results(fp: &mut FinderProcess, tool: &Tool) {
    for (shape, entity) in tool.shapes() {
        add_result(fp, shape, entity.any());
    }
}
