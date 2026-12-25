// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeCurve`.

use super::make_bounded_curve::{make_bounded_curve, make_bounded_curve2d};
use super::make_conic::{make_conic, make_conic2d};
use super::make_line::{make_line, make_line2d};
use crate::entities::step_geom;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_convert::geom2d_convert::curve_to_bspline_curve;
use occt_convert::ParameterisationType::TgtThetaOver2;
use occt_geom::geom2d::Curve2d;
use occt_geom::{Curve, GeomCurve};
use occt_gp::precision;

/// `None`: an offset curve, which OCCT does not write. A trimmed curve is written without its ends; only a spline is cut.
pub fn make_curve(model: &mut StepModel, c: &Curve, factors: &StepFactors) -> Result<Option<Ref<step_geom::Curve>>> {
    Ok(match c {
        Curve::Line(c) => Some(make_line(model, &c.lin(), factors)?.into()),
        Curve::Trimmed(t) => {
            let (first, last) = (t.first_parameter(), t.last_parameter());
            match &**t.basis_curve() {
                Curve::BSpline(c) => {
                    let mut c = c.clone();
                    c.segment(first, last, precision::p_confusion())?;
                    make_curve(model, &Curve::BSpline(c), factors)?
                }
                Curve::Bezier(c) => {
                    let mut c = c.clone();
                    c.segment(first, last)?;
                    make_curve(model, &Curve::Bezier(c), factors)?
                }
                c => make_curve(model, c, factors)?,
            }
        }
        Curve::Circle(_) | Curve::Ellipse(_) | Curve::Hyperbola(_) | Curve::Parabola(_) => {
            make_conic(model, c, factors).map(Into::into)
        }
        Curve::BSpline(_) | Curve::Bezier(_) => make_bounded_curve(model, c, factors)?.map(Into::into),
        Curve::Offset(_) => None,
    })
}

/// `None`: an offset curve, or one of a class that has no entity. A circle or an ellipse that runs clockwise becomes a
/// spline, since a placement in the plane has no direction of rotation in a file.
pub fn make_curve2d(model: &mut StepModel, c: &Curve2d) -> Result<Option<Ref<step_geom::Curve>>> {
    let clockwise = match c {
        Curve2d::Circle(c) => !c.circ2d().is_direct(),
        Curve2d::Ellipse(c) => !c.elips2d().is_direct(),
        _ => false,
    };
    Ok(match c {
        Curve2d::Line(c) => Some(make_line2d(model, &c.lin2d())?.into()),
        _ if clockwise => {
            let spline = curve_to_bspline_curve(c, TgtThetaOver2)?;
            make_bounded_curve2d(model, &Curve2d::BSpline(spline))?.map(Into::into)
        }
        Curve2d::Circle(_) | Curve2d::Ellipse(_) | Curve2d::Hyperbola(_) | Curve2d::Parabola(_) => {
            make_conic2d(model, c).map(Into::into)
        }
        Curve2d::BSpline(_) | Curve2d::Bezier(_) | Curve2d::Trimmed(_) => make_bounded_curve2d(model, c)?.map(Into::into),
        Curve2d::Offset(_) | Curve2d::Other(_) => None,
    })
}
