//! Closed line/arc sketches. Keep each coordinate with its expression until
//! its final place in the outline, including the arc across the closing edge.

use super::{Abort, EvalOut, Evaluator, Value};
use crate::diag::Diagnostic;
use crate::geom;
use crate::ir::OutlineVertex;
use crate::param::slots::IrObject;
use crate::param::{ExprId, Func, Op, Sym};
use crate::span::Span;
use crate::units::{Dimension, Quantity};
use std::f64::consts::TAU;

type Number = (Quantity, Sym<ExprId>);
type Point = [Number; 2];

struct Segment {
    through: Option<Point>,
    end: Point,
}

fn point(v: &Value) -> Option<Point> {
    let Value::Tuple(coords) = v else { return None };
    let [Value::Number(x, sx), Value::Number(y, sy)] = coords.as_slice() else {
        return None;
    };
    (x.dim == Dimension::Length && y.dim == Dimension::Length).then_some([(*x, *sx), (*y, *sy)])
}

fn segment(v: &Value) -> Option<Segment> {
    let Value::List(points) = v else { return None };
    match points.as_slice() {
        [end] => Some(Segment {
            through: None,
            end: point(end)?,
        }),
        [mid, end] => Some(Segment {
            through: Some(point(mid)?),
            end: point(end)?,
        }),
        _ => None,
    }
}

impl Evaluator<'_> {
    pub(super) fn eval_outline(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        span: Span,
    ) -> EvalOut<Value> {
        let segments = if name == "sector_profile" {
            self.sector(argv, span)?
        } else {
            let Some((Value::List(items), _)) = argv.first() else {
                self.fatal("outline_profile needs a list of segments", span, "E0486");
                return Err(Abort);
            };
            if items.len() > geom::MAX_POLYGON_POINTS {
                self.fatal(
                    format!(
                        "outline_profile exceeds {} segments",
                        geom::MAX_POLYGON_POINTS
                    ),
                    span,
                    "E0486",
                );
                return Err(Abort);
            }
            self.spend_n(items.len() as u64, span)?;
            let mut segments = Vec::with_capacity(items.len());
            for (i, item) in items.iter().enumerate() {
                let Some(s) = segment(item) else {
                    self.fatal(format!("outline_profile segment {i} must be line_to(end) or arc_through(through, end)"), span, "E0486");
                    return Err(Abort);
                };
                segments.push(s);
            }
            segments
        };

        // The source names incoming edges. The IR stores outgoing ones.
        // Keep the first endpoint first and bind in param::slots visit order.
        let mut vertices = Vec::with_capacity(segments.len());
        let mut bindings = Vec::new();
        let mut samples = 0;
        for (i, s) in segments.iter().enumerate() {
            let through = segments[(i + 1) % segments.len()].through;
            samples += if through.is_some() {
                geom::PROFILE_ARC_SEGMENTS as u64
            } else {
                1
            };
            if self.param.is_some() {
                bindings.extend(
                    s.end
                        .into_iter()
                        .chain(through.into_iter().flatten())
                        .map(Some),
                );
            }
            vertices.push(OutlineVertex {
                at: (s.end[0].0, s.end[1].0),
                arc_through: through.map(|p| (p[0].0, p[1].0)),
            });
        }

        // Charge an upper bound before sampling, then the actual quadratic
        // simplicity check. Only the exact vertices enter the design.
        self.spend_n(samples, span)?;
        let poly = geom::outline_polygon(&geom::outline_points(&vertices)).map_err(|why| {
            self.fatal(format!("invalid {name}: {why}"), span, "E0486");
            Abort
        })?;
        let n = poly.len().min(geom::MAX_POLYGON_POINTS) as u64;
        self.spend_n(1 + n * n / 256, span)?;
        if let Err(why) = geom::landmark_polygon(&poly, name) {
            self.fatal(format!("invalid {name}: {why}"), span, "E0486");
            return Err(Abort);
        }
        let id = crate::geom_stub::outline_profile(&mut self.design, vertices);
        self.bind_obj(IrObject::Profile(id), &bindings, span);
        Ok(Value::Profile(id))
    }

    /// The two arcs run in opposite directions, each through its angular
    /// midpoint so that a sweep greater than half a turn keeps the long arc.
    fn sector(&mut self, argv: &[(Value, Span)], span: Span) -> EvalOut<Vec<Segment>> {
        let number = |arg: &(Value, Span)| match arg.0 {
            Value::Number(q, sym) => Some((q, sym)),
            _ => None,
        };
        let [Some(inner), Some(outer), Some(start), Some(end)] =
            std::array::from_fn(|i| argv.get(i).and_then(number))
        else {
            self.fatal(
                "sector_profile needs two radii and two angles",
                span,
                "E0328",
            );
            return Err(Abort);
        };
        let sweep = end.0.value - start.0.value;
        if !(0.0 < inner.0.value && inner.0.value < outer.0.value && sweep > 0.0 && sweep < TAU) {
            self.fatal("sector_profile requires 0 < inner radius < outer radius and 0deg < end - start < 360deg", span, "E0486");
            return Err(Abort);
        }
        self.spend_n(6, span)?;
        let sum = Quantity::rad(start.0.value + end.0.value);
        let sum_sym = self.track(Op::Add, &[start, end], sum, span)?;
        let mid = Quantity::rad(sum.value * 0.5);
        let mid_sym = self.track(
            Op::Mul,
            &[(sum, sum_sym), (Quantity::ratio(0.5), Sym::Const)],
            mid,
            span,
        )?;
        let mid = (mid, mid_sym);
        let mut polar = |r: Number, a: Number| -> EvalOut<Point> {
            let mut coord = |func, value| -> EvalOut<Number> {
                let factor = Quantity::ratio(value);
                let sym = self.track(Op::Call(func), &[a], factor, span)?;
                let q = Quantity::mm(r.0.value * value);
                Ok((q, self.track(Op::Mul, &[r, (factor, sym)], q, span)?))
            };
            Ok([
                coord(Func::Cos, a.0.value.cos())?,
                coord(Func::Sin, a.0.value.sin())?,
            ])
        };
        Ok(vec![
            Segment {
                through: None,
                end: polar(outer, start)?,
            },
            Segment {
                through: Some(polar(outer, mid)?),
                end: polar(outer, end)?,
            },
            Segment {
                through: None,
                end: polar(inner, end)?,
            },
            Segment {
                through: Some(polar(inner, mid)?),
                end: polar(inner, start)?,
            },
        ])
    }
}

/// Report one run, including across the closing edge. Four co-circular
/// corners alone would flag every rectangle and isosceles trapezoid. Look
/// for short chords turning the same way, and spare small regular polygons.
pub(super) fn circle_warning(points: &[(f64, f64)], span: Span) -> Option<Diagnostic> {
    let n = points.len();
    if n < 4 {
        return None;
    }
    let at = |i: usize| points[i % n];
    for start in 0..n {
        let Some(((x, y), r)) = geom::circle_through(at(start), at(start + 1), at(start + 2))
        else {
            continue;
        };
        let radial = |i| {
            let p = at(i);
            ((p.0 - x) / r, (p.1 - y) / r)
        };
        // One step of at most 60 degrees. A relative radial tolerance
        // keeps the test independent of the model's units and translation.
        let step = |i| {
            let (a, b) = radial(i);
            let (c, d) = radial(i + 1);
            let dot = a * c + b * d;
            let cross = a * d - b * c;
            if dot >= 0.5 - 1e-10 && (c.hypot(d) - 1.0).abs() <= 1e-8 {
                cross.atan2(dot)
            } else {
                0.0
            }
        };
        let mut angle = step(start);
        let mut count = 2;
        while count < n {
            let next = step(start + count - 1);
            if angle * next <= 0.0 {
                break;
            }
            angle += next;
            count += 1;
        }
        if count < 4 {
            continue;
        }
        // The first match may be the tail of a run straddling point 0.
        let mut first = start + n;
        while count < n {
            let (a, b) = radial(first - 1);
            let prev = step(first - 1);
            if angle * prev <= 0.0 || (a.hypot(b) - 1.0).abs() > 1e-8 {
                break;
            }
            first -= 1;
            angle += prev;
            count += 1;
        }
        let closed = count == n && angle * step(first + n - 1) > 0.0;
        if closed && n < 8 {
            return None;
        }
        let degrees = if closed {
            360.0
        } else {
            angle.abs().to_degrees()
        };
        let clean = |v: f64| if v.abs() < 0.0000005 { 0.0 } else { v };
        let (x, y) = (clean(x), clean(y));
        let builder = if closed && x == 0.0 && y == 0.0 {
            "circle_profile(diameter)"
        } else {
            "outline_profile with arc_through"
        };
        return Some(Diagnostic::warning(format!(
            "polygon_profile has {count} consecutive vertices on a circle (centre ({x:.6}, {y:.6}) mm, radius {r:.6} mm, span {degrees:.3}deg). Use {builder} for an exact curve"
        ), span).with_code("W0486"));
    }
    None
}
