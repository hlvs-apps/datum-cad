// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakePlane`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_gp::Pln;

/// `GeomToStep_MakePlane`.
pub fn make_plane(model: &mut StepModel, p: &Pln, factors: &StepFactors) -> Result<Ref<sg::Plane>> {
    Err(StepError::NotImplemented("GeomToStep_MakePlane"))
}
