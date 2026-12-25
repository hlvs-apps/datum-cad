// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeLine`.

use super::curve;
use super::make_cartesian_point::{make_cartesian_point, make_cartesian_point2d};
use super::make_vector::{make_vector, make_vector2d};
use crate::entities::step_geom::Line;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Lin, Lin2d, Vec2d, Vec3};

pub fn make_line(model: &mut StepModel, c: &Lin, factors: &StepFactors) -> Result<Ref<Line>> {
    let pnt = make_cartesian_point(model, c.location(), factors.length_factor);
    let dir = make_vector(model, &Vec3::from_dir(c.direction()), factors)?;
    Ok(model.make(Line { base: curve(), pnt: Some(pnt), dir: Some(dir) }))
}

pub fn make_line2d(model: &mut StepModel, c: &Lin2d) -> Result<Ref<Line>> {
    let pnt = make_cartesian_point2d(model, c.location());
    let dir = make_vector2d(model, &Vec2d::from_dir(c.direction()))?;
    Ok(model.make(Line { base: curve(), pnt: Some(pnt), dir: Some(dir) }))
}
