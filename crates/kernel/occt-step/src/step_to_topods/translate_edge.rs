// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateEdge`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{NmTool, Tool};
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_brepbuilder::MakeEdge;
use occt_geom::geom2d::HCurve2d;
use occt_geom::{Curve, HCurve, Surface};
use occt_gp::Pnt;
use occt_topo::Shape;
use occt_topo::{Edge, Vertex};

/// `StepToTopoDS_TranslateEdge::Init`.
pub fn translate_edge(
    model: &StepModel,
    edge: Ref<ss::Edge>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateEdge::Init"))
}

/// The vertices may be made anew.
/// `StepToTopoDS_TranslateEdge::MakeFromCurve3D`.
pub fn make_from_curve3d(
    model: &StepModel,
    curve: Ref<sg::Curve>,
    edge_curve: Ref<ss::EdgeCurve>,
    end: Ref<ss::Vertex>,
    preci: f64,
    v1: &mut Vertex,
    v2: &mut Vertex,
    tool: &mut Tool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Edge> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateEdge::MakeFromCurve3D"))
}

/// `StepToTopoDS_TranslateEdge::MakePCurve`.
pub fn make_pcurve(
    model: &StepModel,
    pcurve: Ref<sg::Pcurve>,
    surface: &Surface,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<HCurve2d>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateEdge::MakePCurve"))
}

/// `StepToTopoDS_TranslateEdge.cxx DecodeMakeEdgeError`.
fn decode_make_edge_error(
    made: &MakeEdge,
    orig: Ref<ss::TopologicalRepresentationItem>,
    curve: &Curve,
    v1: &Vertex,
    v2: &Vertex,
    u1: f64,
    u2: f64,
    tp: &mut TransientProcess,
) -> Result<()> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateEdge.cxx DecodeMakeEdgeError"))
}

/// `StepToTopoDS_TranslateEdge.cxx MakeEdge`.
fn make_edge(curve: &HCurve, v1: &Vertex, v2: &Vertex, u1: f64, u2: f64) -> Result<Edge> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateEdge.cxx MakeEdge"))
}

/// `StepToTopoDS_TranslateEdge.cxx GetCartesianPoints`.
fn get_cartesian_points(model: &StepModel, edge_curve: Ref<ss::EdgeCurve>, factors: &StepFactors) -> Result<(Pnt, Pnt)> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateEdge.cxx GetCartesianPoints"))
}
