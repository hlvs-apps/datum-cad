// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeAxis1Placement`.

use super::make_cartesian_point::{make_cartesian_point, make_cartesian_point2d};
use super::make_direction::{make_direction, make_direction2d};
use super::placement;
use crate::entities::step_geom::Axis1Placement;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Ax1, Ax2d};

pub fn make_axis1_placement(model: &mut StepModel, a: &Ax1, factors: &StepFactors) -> Ref<Axis1Placement> {
    let location = make_cartesian_point(model, a.location(), factors.length_factor);
    let axis = make_direction(model, a.direction());
    model.make(Axis1Placement { base: placement(location), axis: Some(axis) })
}

pub fn make_axis1_placement2d(model: &mut StepModel, a: &Ax2d) -> Ref<Axis1Placement> {
    let location = make_cartesian_point2d(model, a.location());
    let axis = make_direction2d(model, a.direction());
    model.make(Axis1Placement { base: placement(location), axis: Some(axis) })
}
