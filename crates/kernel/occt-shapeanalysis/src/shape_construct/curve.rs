// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeConstruct_Curve: ends of a curve moved, and a curve as a B-spline.

use std::sync::Arc;

use occt_approx2::approx_curve::{ApproxCurve2d, ApproxCurve3d};
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor};
use occt_convert::ParameterisationType;
use occt_geom::geom2d::{BSplineCurve2d, TrimmedCurve2d};
use occt_geom::{BSplineCurve, Geom2dAdaptorCurve, GeomAdaptorCurve, TrimmedCurve};
use occt_gp::{elclib, Dir, Dir2d, Lin, Lin2d};

use super::{curve_to_bspline, curve_to_bspline_2d};
use crate::prelude::*;
use crate::Result;

/// The line through two points, with its origin where the origin of the old line falls on it.
fn line_through(old: &Pnt, p1: &Pnt, p2: &Pnt) -> Result<Lin> {
    let mut lin = Lin::from_pnt_dir(*p1, Dir::from_vec(Vec3::from_points(p1, p2))?);
    let param = elclib::parameter_lin(&lin, old);
    let at = elclib::line_value(param, lin.position());
    lin.set_location(at);
    Ok(lin)
}

/// AdjustCurve: moves the ends of a B-spline or a line; false for other curves.
pub fn adjust_curve(c3d: &mut HCurve, p1: &Pnt, p2: &Pnt, take1: bool, take2: bool) -> Result<bool> {
    if !take1 && !take2 {
        return Ok(true);
    }
    match Arc::make_mut(c3d) {
        Curve::BSpline(b) => {
            if take1 {
                b.set_pole(1, *p1)?;
            }
            if take2 {
                b.set_pole(b.nb_poles(), *p2)?;
            }
        }
        Curve::Line(l) => {
            let lin = line_through(l.position().location(), p1, p2)?;
            l.set_lin(&lin);
        }
        _ => return Ok(false),
    }
    Ok(true)
}

/// AdjustCurveSegment: a B-spline is cut to the range before its ends are moved.
pub fn adjust_curve_segment(c3d: &mut HCurve, p1: &Pnt, p2: &Pnt, u1: f64, u2: f64) -> Result<bool> {
    match Arc::make_mut(c3d) {
        Curve::BSpline(b) => {
            if u1 >= u2 {
                return Ok(false);
            }
            let (f, l) = (b.first_parameter(), b.last_parameter());
            b.segment(if u1 < f { f } else { u1 }, if l < u2 { l } else { u2 }, P_CONFUSION)?;
            b.set_pole(1, *p1)?;
            b.set_pole(b.nb_poles(), *p2)?;
        }
        Curve::Line(l) => {
            let lin = line_through(l.position().location(), p1, p2)?;
            l.set_lin(&lin);
        }
        _ => return Ok(false),
    }
    Ok(true)
}

/// AdjustCurve2d.
pub fn adjust_curve_2d(c2d: &mut HCurve2d, p1: &Pnt2d, p2: &Pnt2d, take1: bool, take2: bool) -> Result<bool> {
    if !take1 && !take2 {
        return Ok(true);
    }
    match Arc::make_mut(c2d) {
        Curve2d::BSpline(b) => {
            if take1 {
                b.set_pole(1, *p1)?;
            }
            if take2 {
                b.set_pole(b.nb_poles(), *p2)?;
            }
        }
        Curve2d::Line(l) => {
            let mut lin = Lin2d::new(*p1, Dir2d::from_vec(&Vec2d::from_points(p1, p2))?);
            let param = elclib::parameter_lin2d(&lin, l.location());
            let at = elclib::line_value_2d(param, lin.position());
            lin.set_location(at);
            l.set_lin2d(&lin);
        }
        _ => return Ok(false),
    }
    Ok(true)
}

/// The part of the range that a spline has too much, or None when it fits.
fn cut(first: f64, last: f64, f: f64, l: f64) -> Option<(f64, f64)> {
    let (mut fbsp, mut lbsp) = (f, l);
    let mut segment = false;
    if first > fbsp + P_CONFUSION {
        fbsp = first;
        segment = true;
    }
    if last < lbsp - P_CONFUSION {
        lbsp = last;
        segment = true;
    }
    segment.then_some((fbsp, lbsp))
}

/// ConvertToBSpline: without approximation where it can.
pub fn convert_to_bspline(c: &HCurve, first: f64, last: f64, prec: f64) -> Option<BSplineCurve> {
    let mut bspl = match &**c {
        Curve::BSpline(b) => Some(b.clone()),
        Curve::Bezier(_) | Curve::Line(_) => TrimmedCurve::new(c.clone(), first, last, true, true)
            .ok()
            .and_then(|t| curve_to_bspline(&Arc::new(Curve::Trimmed(t)), ParameterisationType::TgtThetaOver2).ok()),
        _ => None,
    };
    if let Some(b) = &mut bspl {
        let Some((f, l)) = cut(first, last, b.first_parameter(), b.last_parameter()) else { return bspl };
        let mut part = b.clone();
        if part.segment(f, l, P_CONFUSION).is_ok() {
            return Some(part);
        }
    }
    let newc = bspl.map_or_else(|| c.clone(), |b| Arc::new(Curve::BSpline(b)));
    let adaptor = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&newc, first, last).ok()?);
    let conv = ApproxCurve3d::new(&adaptor, prec, occt_geom::Shape::C1, 9, 1000).ok()?;
    if conv.is_done() || conv.has_result() {
        conv.curve().cloned()
    } else {
        None
    }
}

/// ConvertToBSpline of a 2D curve.
pub fn convert_to_bspline_2d(c: &HCurve2d, first: f64, last: f64, prec: f64) -> Option<BSplineCurve2d> {
    let mut bspl = match &**c {
        Curve2d::BSpline(b) => Some(b.clone()),
        Curve2d::Bezier(_) | Curve2d::Line(_) => TrimmedCurve2d::new(c.clone(), first, last, true, true)
            .ok()
            .and_then(|t| curve_to_bspline_2d(&Arc::new(Curve2d::Trimmed(t)), ParameterisationType::TgtThetaOver2).ok()),
        _ => None,
    };
    if let Some(b) = &mut bspl {
        let Some((f, l)) = cut(first, last, b.first_parameter(), b.last_parameter()) else { return bspl };
        let mut part = b.clone();
        if part.segment(f, l, P_CONFUSION).is_ok() {
            return Some(part);
        }
    }
    let newc = bspl.map_or_else(|| c.clone(), |b| Arc::new(Curve2d::BSpline(b)));
    let adaptor = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(&newc, first, last).ok()?);
    let conv = ApproxCurve2d::new(&adaptor, first, last, prec, prec, occt_geom::Shape::C1, 9, 1000).ok()?;
    if conv.is_done() || conv.has_result() {
        conv.curve().cloned()
    } else {
        None
    }
}

/// FixKnots: knots that do not rise are moved up by two units in the last place.
pub fn fix_knots(knots: &mut [f64]) -> bool {
    let mut fixed = false;
    for i in 1..knots.len() {
        let eps = occt_math::epsilon(knots[i - 1]);
        if knots[i] - knots[i - 1] <= eps {
            knots[i] = knots[i - 1] + 2. * eps;
            fixed = true;
        }
    }
    fixed
}
