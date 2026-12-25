// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeSphericalSurface`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::SphericalSurface;

/// `GeomToStep_MakeSphericalSurface`.
pub fn make_spherical_surface(
    model: &mut StepModel,
    s: &SphericalSurface,
    factors: &StepFactors,
) -> Result<Ref<sg::SphericalSurface>> {
    Err(StepError::NotImplemented("GeomToStep_MakeSphericalSurface"))
}
