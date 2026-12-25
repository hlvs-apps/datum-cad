// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeHyperbola`.

use super::make_axis2_placement2d::make_axis2_placement2d;
use super::make_axis2_placement3d::make_axis2_placement3d;
use super::make_conic::conic;
use crate::entities::step_geom::Hyperbola;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Hyperbola2d;

pub fn make_hyperbola(model: &mut StepModel, c: &occt_geom::Hyperbola, factors: &StepFactors) -> Ref<Hyperbola> {
    let position = make_axis2_placement3d(model, c.position(), factors);
    let fact = factors.length_factor;
    model.make(Hyperbola { base: conic(position), semi_axis: c.major_radius() / fact, semi_imag_axis: c.minor_radius() / fact })
}

pub fn make_hyperbola2d(model: &mut StepModel, c: &Hyperbola2d) -> Ref<Hyperbola> {
    let position = make_axis2_placement2d(model, c.position());
    model.make(Hyperbola { base: conic(position), semi_axis: c.major_radius(), semi_imag_axis: c.minor_radius() })
}
