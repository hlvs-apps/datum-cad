// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeSurfaceOfRevolution`.

use super::make_axis1_placement::make_axis1_placement;
use super::make_curve::make_curve;
use super::surface;
use crate::entities::step_geom::{SurfaceOfRevolution, SweptSurface};
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};

/// A curve that cannot be written is missing in the entity.
pub fn make_surface_of_revolution(
    model: &mut StepModel,
    s: &occt_geom::SurfaceOfRevolution,
    factors: &StepFactors,
) -> Result<Ref<SurfaceOfRevolution>> {
    let swept_curve = make_curve(model, s.basis_curve(), factors)?;
    let axis = make_axis1_placement(model, &s.axis(), factors);
    let base = SweptSurface { base: surface(), swept_curve };
    Ok(model.make(SurfaceOfRevolution { base, axis_position: Some(axis) }))
}
