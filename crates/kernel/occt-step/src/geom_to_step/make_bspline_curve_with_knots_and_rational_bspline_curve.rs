// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeBSplineCurveWithKnotsAndRationalBSplineCurve`.

use super::knot_type;
use super::make_bspline_curve_with_knots::{poles, poles2d};
use crate::entities::step_geom::BSplineCurveWithKnotsAndRationalBSplineCurve;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::BSplineCurve2d;
use occt_geom::BSplineCurve;

pub fn make_bspline_curve_with_knots_and_rational_bspline_curve(
    model: &mut StepModel,
    c: &BSplineCurve,
    factors: &StepFactors,
) -> Ref<BSplineCurveWithKnotsAndRationalBSplineCurve> {
    let base = poles(model, c, factors);
    model.make(BSplineCurveWithKnotsAndRationalBSplineCurve {
        base,
        knot_multiplicities: c.multiplicities().to_vec(),
        knots: c.knots().to_vec(),
        knot_spec: knot_type(c.knot_distribution()),
        weights_data: c.weights(),
    })
}

pub fn make_bspline_curve_with_knots_and_rational_bspline_curve2d(
    model: &mut StepModel,
    c: &BSplineCurve2d,
) -> Ref<BSplineCurveWithKnotsAndRationalBSplineCurve> {
    let base = poles2d(model, c);
    model.make(BSplineCurveWithKnotsAndRationalBSplineCurve {
        base,
        knot_multiplicities: c.multiplicities().to_vec(),
        knots: c.knots().to_vec(),
        knot_spec: knot_type(c.knot_distribution()),
        weights_data: c.weights(),
    })
}
