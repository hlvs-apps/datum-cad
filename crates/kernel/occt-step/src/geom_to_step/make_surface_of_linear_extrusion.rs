// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeSurfaceOfLinearExtrusion`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::SurfaceOfLinearExtrusion;

/// `GeomToStep_MakeSurfaceOfLinearExtrusion`.
pub fn make_surface_of_linear_extrusion(
    model: &mut StepModel,
    s: &SurfaceOfLinearExtrusion,
    factors: &StepFactors,
) -> Result<Option<Ref<sg::SurfaceOfLinearExtrusion>>> {
    Err(StepError::NotImplemented("GeomToStep_MakeSurfaceOfLinearExtrusion"))
}
