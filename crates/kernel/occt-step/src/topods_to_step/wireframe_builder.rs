// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_WireframeBuilder`: the edges of a shape as trimmed curves.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{BuilderError, Tool};
use crate::entities::{Any, Ref};
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_topo::{Edge, Face, Shape};

/// `TopoDSToStep_WireframeBuilder::Init`.
pub fn build_wireframe(
    model: &mut StepModel,
    shape: &Shape,
    tool: &mut Tool,
    factors: &StepFactors,
) -> Result<std::result::Result<Vec<Ref<Any>>, BuilderError>> {
    Err(StepError::NotImplemented("TopoDSToStep_WireframeBuilder::Init"))
}

/// These three add what they make to `tool` and `list`, and say whether they made anything.
/// `TopoDSToStep_WireframeBuilder::GetTrimmedCurveFromEdge`.
pub fn get_trimmed_curve_from_edge(
    model: &mut StepModel,
    edge: &Edge,
    face: &Face,
    tool: &mut Tool,
    list: &mut Vec<Ref<Any>>,
    factors: &StepFactors,
) -> Result<bool> {
    Err(StepError::NotImplemented("TopoDSToStep_WireframeBuilder::GetTrimmedCurveFromEdge"))
}

/// `TopoDSToStep_WireframeBuilder::GetTrimmedCurveFromFace`.
pub fn get_trimmed_curve_from_face(
    model: &mut StepModel,
    face: &Face,
    tool: &mut Tool,
    list: &mut Vec<Ref<Any>>,
    factors: &StepFactors,
) -> Result<bool> {
    Err(StepError::NotImplemented("TopoDSToStep_WireframeBuilder::GetTrimmedCurveFromFace"))
}

/// `TopoDSToStep_WireframeBuilder::GetTrimmedCurveFromShape`.
pub fn get_trimmed_curve_from_shape(
    model: &mut StepModel,
    shape: &Shape,
    tool: &mut Tool,
    list: &mut Vec<Ref<Any>>,
    factors: &StepFactors,
) -> Result<bool> {
    Err(StepError::NotImplemented("TopoDSToStep_WireframeBuilder::GetTrimmedCurveFromShape"))
}
