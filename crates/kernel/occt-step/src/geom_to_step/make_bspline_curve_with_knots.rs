// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeBSplineCurveWithKnots`.

use super::{bounded_curve, knot_type};
use crate::entities::step_geom::{BSplineCurve, BSplineCurveForm, BSplineCurveWithKnots, CartesianPoint};
use crate::entities::{Handle, Logical, Ref};
use crate::geom_to_step::make_cartesian_point::{make_cartesian_point, make_cartesian_point2d};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::{BSplineCurve2d, GeomCurve2d};
use occt_geom::GeomCurve;

/// What a curve with and one without weights have in common.
fn base(degree: i32, points: Vec<Handle<CartesianPoint>>, closed: bool) -> BSplineCurve {
    BSplineCurve {
        base: bounded_curve(),
        degree,
        control_points_list: points,
        curve_form: BSplineCurveForm::Unspecified,
        closed_curve: closed.into(),
        self_intersect: Logical::False,
    }
}

pub(super) fn poles(model: &mut StepModel, c: &occt_geom::BSplineCurve, factors: &StepFactors) -> BSplineCurve {
    let points = c.poles().iter().map(|p| Some(make_cartesian_point(model, p, factors.length_factor))).collect();
    base(c.degree(), points, c.is_closed())
}

pub(super) fn poles2d(model: &mut StepModel, c: &BSplineCurve2d) -> BSplineCurve {
    let points = c.poles().iter().map(|p| Some(make_cartesian_point2d(model, p))).collect();
    base(c.degree(), points, c.is_closed())
}

pub fn make_bspline_curve_with_knots(
    model: &mut StepModel,
    c: &occt_geom::BSplineCurve,
    factors: &StepFactors,
) -> Ref<BSplineCurveWithKnots> {
    let base = poles(model, c, factors);
    model.make(BSplineCurveWithKnots {
        base,
        knot_multiplicities: c.multiplicities().to_vec(),
        knots: c.knots().to_vec(),
        knot_spec: knot_type(c.knot_distribution()),
    })
}

pub fn make_bspline_curve_with_knots2d(model: &mut StepModel, c: &BSplineCurve2d) -> Ref<BSplineCurveWithKnots> {
    let base = poles2d(model, c);
    model.make(BSplineCurveWithKnots {
        base,
        knot_multiplicities: c.multiplicities().to_vec(),
        knots: c.knots().to_vec(),
        knot_spec: knot_type(c.knot_distribution()),
    })
}
