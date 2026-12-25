// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeAxis2Placement2d`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Ax2, Ax22d};

/// `GeomToStep_MakeAxis2Placement2d(gp_Ax2)`.
pub fn make_axis2_placement2d_of_space(
    model: &mut StepModel,
    a: &Ax2,
    factors: &StepFactors,
) -> Result<Ref<sg::Axis2Placement2d>> {
    Err(StepError::NotImplemented("GeomToStep_MakeAxis2Placement2d(gp_Ax2)"))
}

/// `GeomToStep_MakeAxis2Placement2d(gp_Ax22d)`.
pub fn make_axis2_placement2d(model: &mut StepModel, a: &Ax22d, factors: &StepFactors) -> Result<Ref<sg::Axis2Placement2d>> {
    Err(StepError::NotImplemented("GeomToStep_MakeAxis2Placement2d(gp_Ax22d)"))
}
