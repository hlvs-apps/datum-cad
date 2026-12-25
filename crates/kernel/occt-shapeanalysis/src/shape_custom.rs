// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeCustom_Curve2d::IsLinear and ConvertToLine2d (TKShHealing/ShapeCustom/ShapeCustom_Curve2d.cxx).

use occt_geom::geom2d::{Curve2d, GeomCurve2d, Line2d};
use occt_gp::{elclib, precision, Dir2d, Lin2d, Pnt2d, Vec2d};

use crate::error::Result;

/// ShapeCustom_Curve2d::IsLinear: the largest distance of the poles from the line through the two that lie farthest
/// apart, when no pole lies farther from it than `tolerance`.
pub fn is_linear(poles: &[Pnt2d], tolerance: f64) -> Result<Option<f64>> {
    if poles.len() < 2 {
        return Ok(None);
    }
    let mut d_max = 0.;
    let mut ends = (poles[0], poles[0]);
    for (i, a) in poles.iter().enumerate() {
        for b in &poles[i + 1..] {
            let dist = a.square_distance(b);
            if dist > d_max {
                d_max = dist;
                ends = (*a, *b);
            }
        }
    }
    if d_max < precision::p_confusion() * precision::p_confusion() {
        return Ok(None);
    }
    let tol2 = tolerance * tolerance;
    let line = Lin2d::new(ends.0, Dir2d::from_vec(&Vec2d::from_points(&ends.0, &ends.1))?);
    let mut a_max: f64 = 0.;
    for p in poles {
        let dist = line.square_distance(p);
        if dist > tol2 {
            return Ok(None);
        }
        if dist > a_max {
            a_max = dist;
        }
    }
    Ok(Some(a_max.sqrt()))
}

/// What ShapeCustom_Curve2d::ConvertToLine2d gives: the line, the parameters of the ends on it, the deviation.
#[derive(Clone, Debug)]
pub struct Line2dOfCurve {
    pub line: Line2d,
    pub first: f64,
    pub last: f64,
    pub deviation: f64,
}

/// ShapeCustom_Curve2d::ConvertToLine2d: the line for a B-spline or a Bezier curve that is straight within the
/// tolerance between `c1` and `c2`.
pub fn convert_to_line2d(curve: &Curve2d, c1: f64, c2: f64, tolerance: f64) -> Result<Option<Line2dOfCurve>> {
    let p1 = curve.value(c1)?;
    let p2 = curve.value(c2)?;
    if p1.square_distance(&p2) < tolerance * tolerance {
        return Ok(None);
    }
    let deviation = match curve {
        Curve2d::BSpline(b) => is_linear(&b.poles(), tolerance)?,
        Curve2d::Bezier(b) => is_linear(&b.poles(), tolerance)?,
        _ => None,
    };
    let Some(deviation) = deviation else { return Ok(None) };
    // GetLine
    let mut line = Lin2d::new(p1, Dir2d::from_vec(&Vec2d::from_points(&p1, &p2))?);
    line.set_location(elclib::value_lin2d(c1, &line));
    let first = elclib::parameter_lin2d(&line, &p1);
    let last = elclib::parameter_lin2d(&line, &p2);
    Ok(Some(Line2dOfCurve { line: Line2d::from_lin2d(&line), first, last, deviation }))
}
