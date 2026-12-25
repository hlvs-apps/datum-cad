// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeVector`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Vec2d, Vec3};

/// `GeomToStep_MakeVector(gp_Vec)`.
pub fn make_vector(model: &mut StepModel, v: &Vec3, factors: &StepFactors) -> Result<Ref<sg::Vector>> {
    Err(StepError::NotImplemented("GeomToStep_MakeVector(gp_Vec)"))
}

/// `GeomToStep_MakeVector(gp_Vec2d)`.
pub fn make_vector2d(model: &mut StepModel, v: &Vec2d, factors: &StepFactors) -> Result<Ref<sg::Vector>> {
    Err(StepError::NotImplemented("GeomToStep_MakeVector(gp_Vec2d)"))
}
