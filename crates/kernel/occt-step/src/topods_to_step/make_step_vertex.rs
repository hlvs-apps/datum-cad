// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeStepVertex`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{MakeVertexError, Tool};
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::Vertex;

/// `TopoDSToStep_MakeStepVertex::Init`.
pub fn make_step_vertex(
    model: &mut StepModel,
    v: &Vertex,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<std::result::Result<Ref<ss::TopologicalRepresentationItem>, MakeVertexError>> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeStepVertex::Init"))
}
