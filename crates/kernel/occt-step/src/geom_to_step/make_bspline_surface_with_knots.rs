// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeBSplineSurfaceWithKnots`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::BSplineSurface;

/// `GeomToStep_MakeBSplineSurfaceWithKnots`.
pub fn make_bspline_surface_with_knots(
    model: &mut StepModel,
    s: &BSplineSurface,
    factors: &StepFactors,
) -> Result<Ref<sg::BSplineSurfaceWithKnots>> {
    Err(StepError::NotImplemented("GeomToStep_MakeBSplineSurfaceWithKnots"))
}
