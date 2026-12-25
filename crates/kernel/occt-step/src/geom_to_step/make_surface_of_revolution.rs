// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeSurfaceOfRevolution`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::SurfaceOfRevolution;

/// `GeomToStep_MakeSurfaceOfRevolution`.
pub fn make_surface_of_revolution(
    model: &mut StepModel,
    s: &SurfaceOfRevolution,
    factors: &StepFactors,
) -> Result<Option<Ref<sg::SurfaceOfRevolution>>> {
    Err(StepError::NotImplemented("GeomToStep_MakeSurfaceOfRevolution"))
}
