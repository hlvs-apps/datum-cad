// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeManifoldSolidBrep`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::{Shell, Solid};

/// The tessellated item is there if the parameters of the model ask for one.
/// `TopoDSToStep_MakeManifoldSolidBrep(TopoDS_Solid)`.
pub fn make_manifold_solid_brep(
    model: &mut StepModel,
    s: &Solid,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<(Option<Ref<ss::ManifoldSolidBrep>>, Option<Ref<sv::TessellatedItem>>)> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeManifoldSolidBrep(TopoDS_Solid)"))
}

/// `TopoDSToStep_MakeManifoldSolidBrep(TopoDS_Shell)`.
pub fn make_manifold_solid_brep_of_shell(
    model: &mut StepModel,
    s: &Shell,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<(Option<Ref<ss::ManifoldSolidBrep>>, Option<Ref<sv::TessellatedItem>>)> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeManifoldSolidBrep(TopoDS_Shell)"))
}
