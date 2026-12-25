// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeCircle`.

use super::make_axis2_placement2d::make_axis2_placement2d;
use super::make_axis2_placement3d::make_axis2_placement3d;
use super::make_conic::conic;
use crate::entities::step_geom::Circle;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Circle2d;

pub fn make_circle(model: &mut StepModel, c: &occt_geom::Circle, factors: &StepFactors) -> Ref<Circle> {
    let position = make_axis2_placement3d(model, c.position(), factors);
    model.make(Circle { base: conic(position), radius: c.radius() / factors.length_factor })
}

pub fn make_circle2d(model: &mut StepModel, c: &Circle2d) -> Ref<Circle> {
    let position = make_axis2_placement2d(model, c.position());
    model.make(Circle { base: conic(position), radius: c.radius() })
}
