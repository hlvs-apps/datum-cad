// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeBSplineCurveWithKnots`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::BSplineCurve2d;
use occt_geom::BSplineCurve;

/// `GeomToStep_MakeBSplineCurveWithKnots(Geom_BSplineCurve)`.
pub fn make_bspline_curve_with_knots(
    model: &mut StepModel,
    c: &BSplineCurve,
    factors: &StepFactors,
) -> Result<Ref<sg::BSplineCurveWithKnots>> {
    Err(StepError::NotImplemented("GeomToStep_MakeBSplineCurveWithKnots(Geom_BSplineCurve)"))
}

/// `GeomToStep_MakeBSplineCurveWithKnots(Geom2d_BSplineCurve)`.
pub fn make_bspline_curve_with_knots2d(
    model: &mut StepModel,
    c: &BSplineCurve2d,
    factors: &StepFactors,
) -> Result<Ref<sg::BSplineCurveWithKnots>> {
    Err(StepError::NotImplemented("GeomToStep_MakeBSplineCurveWithKnots(Geom2d_BSplineCurve)"))
}
