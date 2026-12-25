// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeCircle`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Circle2d;
use occt_geom::Circle;

/// `GeomToStep_MakeCircle(Geom_Circle)`.
pub fn make_circle(model: &mut StepModel, c: &Circle, factors: &StepFactors) -> Result<Ref<sg::Circle>> {
    Err(StepError::NotImplemented("GeomToStep_MakeCircle(Geom_Circle)"))
}

/// `GeomToStep_MakeCircle(Geom2d_Circle)`.
pub fn make_circle2d(model: &mut StepModel, c: &Circle2d, factors: &StepFactors) -> Result<Ref<sg::Circle>> {
    Err(StepError::NotImplemented("GeomToStep_MakeCircle(Geom2d_Circle)"))
}
