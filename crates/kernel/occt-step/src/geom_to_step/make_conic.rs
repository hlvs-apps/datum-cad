// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeConic`.

use super::make_circle::{make_circle, make_circle2d};
use super::make_ellipse::{make_ellipse, make_ellipse2d};
use super::make_hyperbola::{make_hyperbola, make_hyperbola2d};
use super::make_parabola::{make_parabola, make_parabola2d};
use super::curve;
use crate::entities::step_geom::{Axis2Placement, Conic};
use crate::entities::{Any, Ref};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Curve2d;
use occt_geom::Curve;

pub(super) fn conic(position: impl Into<Ref<Any>>) -> Conic {
    Conic { base: curve(), position: Axis2Placement(Some(position.into())) }
}

/// `None`: the curve is no conic.
pub fn make_conic(model: &mut StepModel, c: &Curve, factors: &StepFactors) -> Option<Ref<Conic>> {
    Some(match c {
        Curve::Circle(c) => make_circle(model, c, factors).into(),
        Curve::Ellipse(c) => make_ellipse(model, c, factors).into(),
        Curve::Hyperbola(c) => make_hyperbola(model, c, factors).into(),
        Curve::Parabola(c) => make_parabola(model, c, factors).into(),
        _ => return None,
    })
}

pub fn make_conic2d(model: &mut StepModel, c: &Curve2d) -> Option<Ref<Conic>> {
    Some(match c {
        Curve2d::Circle(c) => make_circle2d(model, c).into(),
        Curve2d::Ellipse(c) => make_ellipse2d(model, c).into(),
        Curve2d::Hyperbola(c) => make_hyperbola2d(model, c).into(),
        Curve2d::Parabola(c) => make_parabola2d(model, c).into(),
        _ => return None,
    })
}
