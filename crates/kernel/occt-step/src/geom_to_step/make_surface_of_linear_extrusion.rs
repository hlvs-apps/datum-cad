// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeSurfaceOfLinearExtrusion`.

use super::make_curve::make_curve;
use super::make_vector::make_vector;
use super::surface;
use crate::entities::step_geom::{SurfaceOfLinearExtrusion, SweptSurface};
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_gp::Vec3;

/// A curve that cannot be written is missing in the entity.
pub fn make_surface_of_linear_extrusion(
    model: &mut StepModel,
    s: &occt_geom::SurfaceOfLinearExtrusion,
    factors: &StepFactors,
) -> Result<Ref<SurfaceOfLinearExtrusion>> {
    let swept_curve = make_curve(model, s.basis_curve(), factors)?;
    let axis = make_vector(model, &Vec3::from_dir(s.direction()), factors)?;
    let base = SweptSurface { base: surface(), swept_curve };
    Ok(model.make(SurfaceOfLinearExtrusion { base, extrusion_axis: Some(axis) }))
}
