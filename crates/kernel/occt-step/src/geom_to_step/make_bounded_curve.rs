// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeBoundedCurve`.

use super::make_bspline_curve_with_knots::{make_bspline_curve_with_knots, make_bspline_curve_with_knots2d};
use super::make_bspline_curve_with_knots_and_rational_bspline_curve::{
    make_bspline_curve_with_knots_and_rational_bspline_curve, make_bspline_curve_with_knots_and_rational_bspline_curve2d,
};
use crate::entities::step_geom::BoundedCurve;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_convert::ParameterisationType::TgtThetaOver2;
use occt_convert::{geom2d_convert, geom_convert};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d};
use occt_geom::{BSplineCurve, Curve, GeomCurve};

/// `None`: the curve is neither a B-spline nor a Bezier curve.
pub fn make_bounded_curve(model: &mut StepModel, c: &Curve, factors: &StepFactors) -> Result<Option<Ref<BoundedCurve>>> {
    let any = |model: &mut StepModel, c: &BSplineCurve| {
        if c.is_rational() {
            make_bspline_curve_with_knots_and_rational_bspline_curve(model, c, factors).into()
        } else {
            make_bspline_curve_with_knots(model, c, factors).into()
        }
    };
    Ok(match c {
        Curve::BSpline(c) if c.is_periodic() => {
            let mut c = c.clone();
            c.set_not_periodic();
            Some(any(model, &c))
        }
        Curve::BSpline(c) => Some(any(model, c)),
        Curve::Bezier(_) => Some(any(model, &geom_convert::curve_to_bspline_curve(c, TgtThetaOver2)?)),
        _ => None,
    })
}

/// The same in the plane. The weights of a Bezier curve are lost, as in OCCT.
pub fn make_bounded_curve2d(model: &mut StepModel, c: &Curve2d) -> Result<Option<Ref<BoundedCurve>>> {
    let any = |model: &mut StepModel, c: &BSplineCurve2d| {
        if c.is_rational() {
            make_bspline_curve_with_knots_and_rational_bspline_curve2d(model, c).into()
        } else {
            make_bspline_curve_with_knots2d(model, c).into()
        }
    };
    Ok(match c {
        Curve2d::BSpline(c) if c.is_periodic() => {
            let mut c = c.clone();
            c.set_not_periodic();
            Some(any(model, &c))
        }
        Curve2d::BSpline(c) => Some(any(model, c)),
        Curve2d::Bezier(_) => {
            let c = geom2d_convert::curve_to_bspline_curve(c, TgtThetaOver2)?;
            Some(make_bspline_curve_with_knots2d(model, &c).into())
        }
        _ => None,
    })
}
