// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeBrepWithVoids`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::Solid;

/// The tessellated item is there if the parameters of the model ask for one.
/// `TopoDSToStep_MakeBrepWithVoids(TopoDS_Solid)`.
pub fn make_brep_with_voids(
    model: &mut StepModel,
    s: &Solid,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<(Option<Ref<ss::BrepWithVoids>>, Option<Ref<sv::TessellatedItem>>)> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeBrepWithVoids(TopoDS_Solid)"))
}
