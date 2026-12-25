// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeShellBasedSurfaceModel`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::{Face, Shell, Solid};

/// The tessellated item is there if the parameters of the model ask for one.
/// `TopoDSToStep_MakeShellBasedSurfaceModel(TopoDS_Solid)`.
pub fn make_shell_based_surface_model(
    model: &mut StepModel,
    s: &Solid,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<(Option<Ref<ss::ShellBasedSurfaceModel>>, Option<Ref<sv::TessellatedItem>>)> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeShellBasedSurfaceModel(TopoDS_Solid)"))
}

/// `TopoDSToStep_MakeShellBasedSurfaceModel(TopoDS_Shell)`.
pub fn make_shell_based_surface_model_of_shell(
    model: &mut StepModel,
    s: &Shell,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<(Option<Ref<ss::ShellBasedSurfaceModel>>, Option<Ref<sv::TessellatedItem>>)> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeShellBasedSurfaceModel(TopoDS_Shell)"))
}

/// `TopoDSToStep_MakeShellBasedSurfaceModel(TopoDS_Face)`.
pub fn make_shell_based_surface_model_of_face(
    model: &mut StepModel,
    s: &Face,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<(Option<Ref<ss::ShellBasedSurfaceModel>>, Option<Ref<sv::TessellatedItem>>)> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeShellBasedSurfaceModel(TopoDS_Face)"))
}
