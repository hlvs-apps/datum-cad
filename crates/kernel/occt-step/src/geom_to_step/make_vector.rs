// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeVector`.

use super::item;
use super::make_direction::{make_direction, make_direction2d};
use crate::entities::step_geom::Vector;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Dir, Dir2d, Vec2d, Vec3};

/// A vector without length has no direction: an error.
pub fn make_vector(model: &mut StepModel, v: &Vec3, factors: &StepFactors) -> Result<Ref<Vector>> {
    let orientation = make_direction(model, &Dir::from_vec(*v)?);
    let magnitude = v.magnitude() / factors.length_factor;
    Ok(model.make(Vector { base: item(), orientation: Some(orientation), magnitude }))
}

pub fn make_vector2d(model: &mut StepModel, v: &Vec2d) -> Result<Ref<Vector>> {
    let orientation = make_direction2d(model, &Dir2d::from_vec(v)?);
    Ok(model.make(Vector { base: item(), orientation: Some(orientation), magnitude: v.magnitude() }))
}
