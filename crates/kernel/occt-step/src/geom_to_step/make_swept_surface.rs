// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeSweptSurface`.

use super::make_surface_of_linear_extrusion::make_surface_of_linear_extrusion;
use super::make_surface_of_revolution::make_surface_of_revolution;
use crate::entities::step_geom::SweptSurface;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_geom::Surface;

/// `None`: the surface is of another kind.
pub fn make_swept_surface(model: &mut StepModel, s: &Surface, factors: &StepFactors) -> Result<Option<Ref<SweptSurface>>> {
    Ok(match s {
        Surface::LinearExtrusion(s) => Some(make_surface_of_linear_extrusion(model, s, factors)?.into()),
        Surface::Revolution(s) => Some(make_surface_of_revolution(model, s, factors)?.into()),
        _ => None,
    })
}
