// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeParabola`.

use super::make_axis2_placement2d::make_axis2_placement2d;
use super::make_axis2_placement3d::make_axis2_placement3d;
use super::make_conic::conic;
use crate::entities::step_geom::Parabola;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Parabola2d;

pub fn make_parabola(model: &mut StepModel, c: &occt_geom::Parabola, factors: &StepFactors) -> Ref<Parabola> {
    let position = make_axis2_placement3d(model, c.position(), factors);
    model.make(Parabola { base: conic(position), focal_dist: c.focal() / factors.length_factor })
}

pub fn make_parabola2d(model: &mut StepModel, c: &Parabola2d) -> Ref<Parabola> {
    let position = make_axis2_placement2d(model, c.position());
    model.make(Parabola { base: conic(position), focal_dist: c.focal() })
}
