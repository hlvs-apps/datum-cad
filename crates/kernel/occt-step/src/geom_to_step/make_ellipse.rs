// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeEllipse`.

use super::make_axis2_placement2d::make_axis2_placement2d;
use super::make_axis2_placement3d::make_axis2_placement3d;
use super::make_conic::conic;
use crate::entities::step_geom::Ellipse;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Ellipse2d;

pub fn make_ellipse(model: &mut StepModel, c: &occt_geom::Ellipse, factors: &StepFactors) -> Ref<Ellipse> {
    let position = make_axis2_placement3d(model, c.position(), factors);
    let fact = factors.length_factor;
    model.make(Ellipse { base: conic(position), semi_axis1: c.major_radius() / fact, semi_axis2: c.minor_radius() / fact })
}

pub fn make_ellipse2d(model: &mut StepModel, c: &Ellipse2d) -> Ref<Ellipse> {
    let position = make_axis2_placement2d(model, c.position());
    model.make(Ellipse { base: conic(position), semi_axis1: c.major_radius(), semi_axis2: c.minor_radius() })
}
