// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeAxis1Placement`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Ax1, Ax2d};

/// `GeomToStep_MakeAxis1Placement(gp_Ax1)`.
pub fn make_axis1_placement(model: &mut StepModel, a: &Ax1, factors: &StepFactors) -> Result<Ref<sg::Axis1Placement>> {
    Err(StepError::NotImplemented("GeomToStep_MakeAxis1Placement(gp_Ax1)"))
}

/// `GeomToStep_MakeAxis1Placement(gp_Ax2d)`.
pub fn make_axis1_placement2d(model: &mut StepModel, a: &Ax2d, factors: &StepFactors) -> Result<Ref<sg::Axis1Placement>> {
    Err(StepError::NotImplemented("GeomToStep_MakeAxis1Placement(gp_Ax2d)"))
}
