// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeStepFace`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{MakeFaceError, Tool};
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::Face;

/// `TopoDSToStep_MakeStepFace::Init`.
pub fn make_step_face(
    model: &mut StepModel,
    f: &Face,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<std::result::Result<Ref<ss::TopologicalRepresentationItem>, MakeFaceError>> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeStepFace::Init"))
}
