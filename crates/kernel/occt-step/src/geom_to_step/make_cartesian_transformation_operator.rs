// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeCartesianTransformationOperator`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_gp::Trsf;

/// `GeomToStep_MakeCartesianTransformationOperator`.
pub fn make_cartesian_transformation_operator(
    model: &mut StepModel,
    t: &Trsf,
    factors: &StepFactors,
) -> Result<Ref<sg::CartesianTransformationOperator3d>> {
    Err(StepError::NotImplemented("GeomToStep_MakeCartesianTransformationOperator"))
}
