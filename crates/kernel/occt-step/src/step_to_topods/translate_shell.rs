// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateShell`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{NmTool, Tool};
use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_topo::Shape;

/// `StepToTopoDS_TranslateShell::Init(StepShape_ConnectedFaceSet)`.
pub fn translate_shell(
    model: &StepModel,
    faces: Ref<ss::ConnectedFaceSet>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateShell::Init(StepShape_ConnectedFaceSet)"))
}

/// `StepToTopoDS_TranslateShell::Init(StepVisual_TessellatedShell)`.
pub fn translate_tessellated_shell(
    model: &StepModel,
    shell: Ref<sv::TessellatedShell>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateShell::Init(StepVisual_TessellatedShell)"))
}
