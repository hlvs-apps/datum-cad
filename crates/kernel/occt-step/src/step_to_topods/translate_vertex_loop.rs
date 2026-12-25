// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateVertexLoop`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{NmTool, Tool};
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_topo::Shape;

/// `StepToTopoDS_TranslateVertexLoop::Init`.
pub fn translate_vertex_loop(
    model: &StepModel,
    vertex_loop: Ref<ss::VertexLoop>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateVertexLoop::Init"))
}
