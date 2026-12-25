// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeStepEdge`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{MakeEdgeError, Tool};
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::Edge;

/// `TopoDSToStep_MakeStepEdge::Init`.
pub fn make_step_edge(
    model: &mut StepModel,
    e: &Edge,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<std::result::Result<Ref<ss::TopologicalRepresentationItem>, MakeEdgeError>> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeStepEdge::Init"))
}
