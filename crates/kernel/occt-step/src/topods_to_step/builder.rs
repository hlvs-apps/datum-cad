// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_Builder`: a shell or a face with all that is in it.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{BuilderError, Tool};
use crate::destep::Tessellated;
use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::Shape;

/// `TopoDSToStep_Builder::Init`.
pub fn build(
    model: &mut StepModel,
    shape: &Shape,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    tessellated: Tessellated,
    factors: &StepFactors,
) -> Result<(std::result::Result<Ref<ss::TopologicalRepresentationItem>, BuilderError>, Option<Ref<sv::TessellatedItem>>)> {
    Err(StepError::NotImplemented("TopoDSToStep_Builder::Init"))
}
