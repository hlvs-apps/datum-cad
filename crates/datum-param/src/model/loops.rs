//! The closed loops of a profile sketch as numbers at one parameter point, and the rule its
//! filled areas keep there.

use datum_core::areas::check_areas;
use datum_core::geom::{circle_outline, OutlinePoint};
use datum_core::param::ExprEval;

use super::eval::num;
use super::*;

/// One closed loop of a profile sketch, in some plane's 2D coordinates (mm).
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Loop {
    /// A closed polyline (the first point not repeated).
    Poly(Vec<(f64, f64)>),
    /// A closed chain of lines and exact arcs (the first vertex not repeated).
    Outline(Vec<OutlinePoint>),
    /// An exact circle.
    Circle { c: (f64, f64), r: f64 },
    /// Exact ellipse. Its first semi-axis makes angle `angle` with local +X.
    Ellipse {
        c: (f64, f64),
        rx: f64,
        ry: f64,
        angle: f64,
    },
}

impl Loop {
    /// The loop as a chain of lines and exact arcs; `None` for an ellipse, which is none.
    fn outline(&self) -> Option<Vec<OutlinePoint>> {
        match self {
            Loop::Poly(p) => Some(
                p.iter()
                    .map(|&at| OutlinePoint {
                        at,
                        arc_through: None,
                    })
                    .collect(),
            ),
            Loop::Outline(o) => Some(o.clone()),
            Loop::Circle { c, r } => Some(circle_outline(*c, *r).to_vec()),
            Loop::Ellipse { .. } => None,
        }
    }
}

fn p2(ev: &mut ExprEval<'_>, p: P2) -> Result<(f64, f64), String> {
    Ok((num(ev, p.u)?, num(ev, p.v)?))
}

/// A closed chain as a [`Loop`].
fn chained(points: Vec<OutlinePoint>) -> Loop {
    if points.iter().all(|p| p.arc_through.is_none()) {
        Loop::Poly(points.iter().map(|p| p.at).collect())
    } else {
        Loop::Outline(points)
    }
}

/// The closed loops of profile sketch `s`, one per curve, in its plane's `(u, v)` coordinates.
pub(crate) fn sketch_loops(ev: &mut ExprEval<'_>, s: &Sketch) -> Result<Vec<Loop>, String> {
    let mut out = Vec::with_capacity(s.curves.len());
    for (i, c) in s.curves.iter().enumerate() {
        let lp = match c {
            Curve::Ellipse {
                center,
                width,
                height,
            } => Loop::Ellipse {
                c: p2(ev, *center)?,
                rx: num(ev, *width)? / 2.0,
                ry: num(ev, *height)? / 2.0,
                angle: 0.0,
            },
            Curve::Circle { center, diameter } => Loop::Circle {
                c: p2(ev, *center)?,
                r: num(ev, *diameter)? / 2.0,
            },
            Curve::Rect {
                corner,
                width,
                height,
            } => {
                let (u, v) = p2(ev, *corner)?;
                let (w, h) = (num(ev, *width)?, num(ev, *height)?);
                Loop::Poly(vec![(u, v), (u + w, v), (u + w, v + h), (u, v + h)])
            }
            Curve::Polygon { vertices } => Loop::Poly(
                vertices
                    .iter()
                    .map(|v| p2(ev, *v))
                    .collect::<Result<Vec<_>, _>>()?,
            ),
            Curve::Outline { start, segments } => {
                let s0 = p2(ev, *start)?;
                let mut cur = s0;
                let mut pts = Vec::with_capacity(segments.len());
                for seg in segments {
                    let (mid, to) = match *seg {
                        Segment::Line { to } => (None, to),
                        Segment::Arc { mid, to, .. } => (Some(mid), to),
                    };
                    pts.push(OutlinePoint {
                        at: cur,
                        arc_through: mid.map(|m| p2(ev, m)).transpose()?,
                    });
                    cur = p2(ev, to)?;
                }
                let gap = (cur.0 - s0.0).hypot(cur.1 - s0.1);
                if gap > 1e-9 * (1.0 + s0.0.hypot(s0.1)) {
                    return Err(format!(
                        "curve {i}: the outline does not close at this point (gap {gap} mm)"
                    ));
                }
                chained(pts)
            }
            Curve::Chain { .. } | Curve::Spline { .. } | Curve::Helix { .. } => {
                return Err(format!("curve {i} of the profile is open"));
            }
        };
        out.push(lp);
    }
    if out.is_empty() {
        return Err("the profile sketch holds no curve".to_string());
    }
    Ok(out)
}

/// The filled areas of every letter of `text`.
fn letter_areas(text: &TextProfile) -> Result<Vec<Vec<Loop>>, String> {
    let mut out = Vec::new();
    for (i, letter) in text.letters.iter().enumerate() {
        let shape = text
            .shape_of(letter)
            .ok_or_else(|| format!("letter {i} has no shape"))?;
        for area in &shape.areas {
            let loops = area.loops().map(|l| l.moved(letter.at).outline());
            let loops: Option<Vec<_>> = loops.collect();
            let loops = loops.ok_or_else(|| {
                format!("letter {i} has a curve that is neither a line nor an arc")
            })?;
            out.push(loops.into_iter().map(chained).collect());
        }
    }
    if out.is_empty() {
        return Err("the sketch holds no letter".to_string());
    }
    Ok(out)
}

/// The filled areas of profile sketch `s` at the point of `ev`, each its outer loop and the holes
/// in it.
pub(crate) fn sketch_areas(ev: &mut ExprEval<'_>, s: &Sketch) -> Result<Vec<Vec<Loop>>, String> {
    if let Some(text) = &s.letters {
        return letter_areas(text);
    }
    let loops = sketch_loops(ev, s)?;
    Ok(s.by_area(&loops).into_iter().map(<[_]>::to_vec).collect())
}

/// Whether the areas of a sketch of several are apart from each other or nested in holes at the
/// point of `ev` ([`check_areas`]): a target makes other areas of loops that touch.
pub(super) fn check_sketch_areas(ev: &mut ExprEval<'_>, s: &Sketch) -> Result<(), String> {
    let mut areas = Vec::new();
    for area in sketch_areas(ev, s)? {
        let outlines: Option<Vec<_>> = area.iter().map(Loop::outline).collect();
        areas.push(outlines.ok_or("a sketch of several areas holds no ellipse")?);
    }
    check_areas(&areas)
}

/// Every sketch of `model` whose areas touch or overlap at the point of `ev`. Letters are where
/// they were when the model was validated.
pub(crate) fn area_issues(model: &ParamModel, ev: &mut ExprEval<'_>) -> Vec<EvalIssue> {
    let mut out = Vec::new();
    for c in &model.components {
        for f in &c.features {
            let FeatureKind::Sketch(s) = &f.kind else {
                continue;
            };
            if s.area_starts.is_empty() {
                continue;
            }
            if let Err(error) = check_sketch_areas(ev, s) {
                let site = format!("{}/{}", c.name, f.name);
                out.push(EvalIssue { site, error });
            }
        }
    }
    out
}
