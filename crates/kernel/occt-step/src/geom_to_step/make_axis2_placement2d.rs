// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeAxis2Placement2d`.

use super::make_cartesian_point::{make_cartesian_point, make_cartesian_point2d};
use super::make_direction::{make_direction, make_direction2d};
use super::placement;
use crate::entities::step_geom::Axis2Placement2d;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Ax2, Ax22d};

/// Of an axis in space: its location and its main direction, with three numbers each.
pub fn make_axis2_placement2d_of_space(model: &mut StepModel, a: &Ax2, factors: &StepFactors) -> Ref<Axis2Placement2d> {
    let location = make_cartesian_point(model, a.location(), factors.length_factor);
    let direction = make_direction(model, a.direction());
    model.make(Axis2Placement2d { base: placement(location), ref_direction: Some(direction) })
}

pub fn make_axis2_placement2d(model: &mut StepModel, a: &Ax22d) -> Ref<Axis2Placement2d> {
    let location = make_cartesian_point2d(model, a.location());
    let direction = make_direction2d(model, a.x_direction());
    model.make(Axis2Placement2d { base: placement(location), ref_direction: Some(direction) })
}
