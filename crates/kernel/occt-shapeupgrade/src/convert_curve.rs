// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_ConvertCurve3dToBezier and ShapeUpgrade_ConvertCurve2dToBezier.

use std::sync::Arc;

use occt_approx2::approx_curve::ApproxCurve3d;
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor};
use occt_convert::conic::ParameterisationType;
use occt_convert::{geom2d_convert, geom_convert};
use occt_geom::geom2d::{BSplineCurve2d, BezierCurve2d};
use occt_geom::{BSplineCurve, BezierCurve, Geom2dAdaptorCurve, GeomAdaptorCurve, Shape as Continuity};
use occt_projapprox::geom2d_convert_approx::ApproxCurve2dConvert;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_custom;

use crate::split_curve::{insert_knots, trimmed, trimmed2d, Split2d, Split3d, SplitCurve2d, SplitCurve3d};
use crate::{Error, Result};

const APPROXIMATION: f64 = precision::approximation();

/// The range of the values moved into the domain of the spline that is cut.
struct Domain {
    first: f64,
    last: f64,
    shift: f64,
}

impl Domain {
    fn clamp(&mut self, bf: f64, bl: f64, values: &mut [f64]) {
        if (self.first - bf).abs() < P_CONFUSION {
            self.first = bf;
        }
        if (self.last - bl).abs() < P_CONFUSION {
            self.last = bl;
        }
        if self.first < bf {
            self.first = bf;
            values[0] = bf;
        }
        if self.last > bl {
            self.last = bl;
            values[values.len() - 1] = bl;
        }
    }

    /// The knots between the arcs go into the values.
    fn insert(&self, values: &mut Vec<f64>, knots: &[f64]) {
        insert_knots(values, knots.iter().skip(1).map(|k| k + self.shift), |k, first| k <= first + P_CONFUSION, |k, last| k >= last - P_CONFUSION);
    }
}

/// For the piece between two values: the segment it lies on and the range on it. `from` and `j` go along with the pieces.
fn place(params: &[f64], values: &[f64], i: usize, j: &mut usize, from: &mut f64) -> Result<(usize, f64)> {
    let par = values[i];
    while *j < params.len() {
        if params[*j] + P_CONFUSION > par {
            break;
        }
        *from = 0.;
        *j += 1;
    }
    let (Some(a), Some(b)) = (params.get(*j - 1), params.get(*j)) else {
        return Err(Error::InvalidInput("ShapeUpgrade_ConvertCurveToBezier::Build behind the last segment"));
    };
    Ok((*j - 1, (par - values[i - 1]) / (b - a)))
}

impl SplitCurve3d {
    pub(crate) fn compute_bezier(&mut self, line_mode: bool, circle_mode: bool, conic_mode: bool) -> Result<()> {
        self.segments.clear();
        self.split_params.clear();
        let (c, first, last) = self.loaded()?;
        if let Curve::Trimmed(t) = &*c {
            // The modes of the tool for the basis are the ones of a new tool.
            let mut spc = self.for_basis(Split3d::Bezier { line_mode: true, circle_mode: true, conic_mode: true }, t.basis_curve(), first, last);
            spc.compute()?;
            self.values = spc.values;
            self.status |= spc.status;
            self.segments = spc.segments;
            self.split_params = spc.split_params;
            return Ok(());
        }
        let is_circle = matches!(&*c, Curve::Circle(_));
        let is_conic = is_circle || matches!(&*c, Curve::Ellipse(_) | Curve::Hyperbola(_) | Curve::Parabola(_));
        let whole = match &*c {
            Curve::Bezier(b) if first < P_CONFUSION && last > 1. - P_CONFUSION => Some((Curve::Bezier(b.clone()), Status::Ok)),
            Curve::Bezier(b) => {
                let mut b = b.clone();
                b.segment(first, last)?;
                Some((Curve::Bezier(b), Status::Done2))
            }
            Curve::Line(_) if line_mode => Some((Curve::Bezier(BezierCurve::new(vec![c.value(first)?, c.value(last)?])?), Status::Done1)),
            Curve::Line(_) => Some(((*c).clone(), Status::Ok)),
            _ if (is_conic && !conic_mode) || (is_circle && !circle_mode) => Some(((*c).clone(), Status::Ok)),
            _ => None,
        };
        if let Some((segment, status)) = whole {
            self.segments.push(Arc::new(segment));
            self.split_params = vec![first, last];
            self.status = encode_status(status);
            return Ok(());
        }
        let mut d = Domain { first, last, shift: 0. };
        let spline: BSplineCurve = match &*c {
            Curve::BSpline(b) => b.clone(),
            _ if is_conic => {
                let t = trimmed(&c, first, last)?;
                let approx = ApproxCurve3d::new(&CurveAdaptor::Geom(GeomAdaptorCurve::new(&t)?), APPROXIMATION, Continuity::C1, 100, 6)?;
                let b = match approx.curve() {
                    Some(b) => b.clone(),
                    None => geom_convert::curve_to_bspline_curve(&t, ParameterisationType::QuasiAngular)?,
                };
                d = Domain { first: b.first_parameter(), last: b.last_parameter(), shift: first - b.first_parameter() };
                b
            }
            _ => geom_convert::curve_to_bspline_curve(&c, ParameterisationType::QuasiAngular)?,
        };
        d.clamp(spline.first_parameter(), spline.last_parameter(), &mut self.values);
        let tool = geom_convert::BSplineCurveToBezierCurve::with_range(&spline, d.first, d.last, P_CONFUSION)?;
        let mut end = d.first + d.shift;
        self.split_params.push(end);
        for (j, k) in (1..=tool.nb_arcs()).zip(&tool.knots()[1..]) {
            if k + d.shift - end > P_CONFUSION {
                self.segments.push(Arc::new(Curve::Bezier(tool.arc(j)?)));
                end = k + d.shift;
                self.split_params.push(end);
            }
        }
        d.insert(&mut self.values, tool.knots());
        self.status = encode_status(Status::Done1);
        Ok(())
    }

    pub(crate) fn build_bezier(&mut self) -> Result<()> {
        self.result.clear();
        let (mut j, mut from) = (1, 0.);
        for i in 1..self.values.len() {
            let (k, length) = place(&self.split_params, &self.values, i, &mut j, &mut from)?;
            let segment = &self.segments[k];
            self.result.push(match &**segment {
                Curve::Bezier(b) => {
                    let mut b = b.clone();
                    b.segment(from, from + length)?;
                    from += length;
                    Arc::new(Curve::Bezier(b))
                }
                _ => segment.clone(),
            });
        }
        Ok(())
    }
}

fn straight(c: &Curve2d, a: f64, b: f64) -> Result<HCurve2d> {
    Ok(Arc::new(Curve2d::Bezier(BezierCurve2d::new(vec![c.value(a)?, c.value(b)?])?)))
}

impl SplitCurve2d {
    pub(crate) fn compute_bezier(&mut self) -> Result<()> {
        self.segments.clear();
        self.split_params.clear();
        let (c, first, last) = self.loaded()?;
        if matches!(&*c, Curve2d::BSpline(_) | Curve2d::Bezier(_)) {
            if let Some(l) = shape_custom::convert_to_line2d(&c, first, last, APPROXIMATION)?.filter(|l| l.deviation <= APPROXIMATION) {
                self.segments.push(straight(&Curve2d::Line(l.line), l.first, l.last)?);
                self.split_params = vec![first, last];
                self.status = encode_status(Status::Done1);
                return Ok(());
            }
        }
        if let Curve2d::Trimmed(t) = &*c {
            let mut spc = self.for_basis(Split2d::Bezier, t.basis_curve(), first, last);
            spc.compute()?;
            self.values = spc.values;
            self.status |= spc.status;
            self.segments = spc.segments;
            self.split_params = spc.split_params;
            return Ok(());
        }
        let whole = match &*c {
            Curve2d::Bezier(_) if first < P_CONFUSION && last > 1. - P_CONFUSION => Some((c.clone(), Status::Ok)),
            Curve2d::Bezier(b) => {
                let mut b = b.clone();
                b.segment(first, last)?;
                Some((Arc::new(Curve2d::Bezier(b)), Status::Done2))
            }
            Curve2d::Line(_) => Some((straight(&c, first, last)?, Status::Done1)),
            _ => None,
        };
        if let Some((segment, status)) = whole {
            self.segments.push(segment);
            self.split_params = vec![first, last];
            self.status = encode_status(status);
            return Ok(());
        }
        let mut d = Domain { first, last, shift: 0. };
        let mut spline: BSplineCurve2d = match &*c {
            Curve2d::BSpline(b) => b.clone(),
            Curve2d::Circle(_) | Curve2d::Ellipse(_) | Curve2d::Hyperbola(_) | Curve2d::Parabola(_) => {
                let t = trimmed2d(&c, first, last)?;
                let approx = ApproxCurve2dConvert::new(&Curve2dAdaptor::Geom(Geom2dAdaptorCurve::new(&t)?), APPROXIMATION, Continuity::C1, 100, 6)?;
                let b = match approx.curve() {
                    Some(b) => b.clone(),
                    None => geom2d_convert::curve_to_bspline_curve(&t, ParameterisationType::QuasiAngular)?,
                };
                d = Domain { first: b.first_parameter(), last: b.last_parameter(), shift: first - b.first_parameter() };
                b
            }
            _ => geom2d_convert::curve_to_bspline_curve(&c, ParameterisationType::QuasiAngular)?,
        };
        d.clamp(spline.first_parameter(), spline.last_parameter(), &mut self.values);
        shape_custom::simplify_bspline2d(&mut spline, APPROXIMATION)?;
        // The simplification reaches the curve of the tool itself.
        if matches!(&*c, Curve2d::BSpline(_)) {
            self.curve = Some(Arc::new(Curve2d::BSpline(spline.clone())));
        }
        let tool = geom2d_convert::BSplineCurveToBezierCurve2d::with_range(&spline, d.first, d.last, P_CONFUSION)?;
        let mut end = d.first + d.shift;
        self.split_params.push(end);
        let mut new_last = end;
        for (j, k) in (1..=tool.nb_arcs()).zip(&tool.knots()[1..]) {
            let next = k + d.shift;
            if next - end > P_CONFUSION {
                let arc = Curve2d::Bezier(tool.arc(j)?);
                let new_first = new_last;
                new_last = next;
                let line = shape_custom::convert_to_line2d(&arc, new_first, new_last, APPROXIMATION)?.filter(|l| l.deviation <= APPROXIMATION);
                self.segments.push(match line {
                    Some(_) => straight(&Curve2d::BSpline(spline.clone()), new_first, new_last)?,
                    None => Arc::new(arc),
                });
                end = next;
                self.split_params.push(end);
            }
        }
        d.insert(&mut self.values, tool.knots());
        self.status = encode_status(Status::Done1);
        Ok(())
    }

    pub(crate) fn build_bezier(&mut self) -> Result<()> {
        self.result.clear();
        let (mut j, mut from) = (1, 0.);
        for i in 1..self.values.len() {
            let (k, length) = place(&self.split_params, &self.values, i, &mut j, &mut from)?;
            let Curve2d::Bezier(b) = &*self.segments[k] else { return Err(Error::InvalidInput("ShapeUpgrade_ConvertCurve2dToBezier: no Bezier curve")) };
            let mut b = b.clone();
            b.segment(from, from + length)?;
            from += length;
            self.result.push(Arc::new(Curve2d::Bezier(b)));
        }
        Ok(())
    }
}
