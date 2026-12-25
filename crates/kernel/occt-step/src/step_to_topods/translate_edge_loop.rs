// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateEdgeLoop`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{NmTool, Tool};
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_geom::HSurface;
use occt_topo::Shape;
use occt_topo::{Edge, Face, Wire};

/// `StepToTopoDS_TranslateEdgeLoop::Init`.
pub fn translate_edge_loop(
    model: &StepModel,
    bound: Ref<ss::FaceBound>,
    face: &Face,
    geom_surface: &HSurface,
    step_surface: Ref<sg::Surface>,
    same_sense: bool,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateEdgeLoop::Init"))
}

/// `StepToTopoDS_TranslateEdgeLoop.cxx RemoveSinglePCurve`.
fn remove_single_pcurve(edge: &Edge, face: &Face) -> Result<()> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateEdgeLoop.cxx RemoveSinglePCurve"))
}

/// `StepToTopoDS_TranslateEdgeLoop.cxx RemovePCurves`.
fn remove_pcurves(wire: &Wire, face: &Face) -> Result<()> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateEdgeLoop.cxx RemovePCurves"))
}

/// `StepToTopoDS_TranslateEdgeLoop.cxx CheckPCurves`.
fn check_pcurves(wire: &mut Wire, face: &Face, is_plane: bool, preci: f64) -> Result<()> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateEdgeLoop.cxx CheckPCurves"))
}
