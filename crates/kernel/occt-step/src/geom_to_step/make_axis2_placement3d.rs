// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeAxis2Placement3d`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Ax2, Ax3, Trsf};

/// The placement at the origin.
/// `GeomToStep_MakeAxis2Placement3d()`.
pub fn make_axis2_placement3d_at_origin(model: &mut StepModel, factors: &StepFactors) -> Result<Ref<sg::Axis2Placement3d>> {
    Err(StepError::NotImplemented("GeomToStep_MakeAxis2Placement3d()"))
}

/// `GeomToStep_MakeAxis2Placement3d(gp_Ax2)`.
pub fn make_axis2_placement3d(model: &mut StepModel, a: &Ax2, factors: &StepFactors) -> Result<Ref<sg::Axis2Placement3d>> {
    Err(StepError::NotImplemented("GeomToStep_MakeAxis2Placement3d(gp_Ax2)"))
}

/// `GeomToStep_MakeAxis2Placement3d(gp_Ax3)`.
pub fn make_axis2_placement3d_of_ax3(model: &mut StepModel, a: &Ax3, factors: &StepFactors) -> Result<Ref<sg::Axis2Placement3d>> {
    Err(StepError::NotImplemented("GeomToStep_MakeAxis2Placement3d(gp_Ax3)"))
}

/// `GeomToStep_MakeAxis2Placement3d(gp_Trsf)`.
pub fn make_axis2_placement3d_of_trsf(
    model: &mut StepModel,
    t: &Trsf,
    factors: &StepFactors,
) -> Result<Ref<sg::Axis2Placement3d>> {
    Err(StepError::NotImplemented("GeomToStep_MakeAxis2Placement3d(gp_Trsf)"))
}
