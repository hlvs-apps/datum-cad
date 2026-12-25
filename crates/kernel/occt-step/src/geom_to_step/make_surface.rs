// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeSurface`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::Surface;

/// `GeomToStep_MakeSurface`.
pub fn make_surface(model: &mut StepModel, s: &Surface, factors: &StepFactors) -> Result<Option<Ref<sg::Surface>>> {
    Err(StepError::NotImplemented("GeomToStep_MakeSurface"))
}
