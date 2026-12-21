//! Open upright paths, composed in arc length. A turn changes the heading
//! on level ground. A bend changes the grade in a vertical plane. The result
//! is one ordinary point path, shared by sweep, placement and motion checks.

use super::{Abort, EvalOut, Evaluator, Value};
use crate::geom::MAX_POINT_PATH_POINTS;
use crate::ir::{Path, PointPathUp};
use crate::param::Sym;
use crate::span::Span;
use crate::units::{Dimension as D, Quantity};

impl Evaluator<'_> {
    pub(super) fn eval_segment(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        span: Span,
    ) -> EvalOut<Value> {
        self.spend_n(4, span)?;
        let zero = |dim| Value::Number(Quantity::new(0.0, dim), Sym::Const);
        let mut fields = vec![
            zero(D::Length),
            zero(D::Angle),
            zero(D::Angle),
            zero(D::Length),
        ];
        for (i, (v, at)) in argv.iter().enumerate() {
            let field = match i {
                0 => 0,
                1 if name == "path_turn" => 1,
                1 if name == "path_bend" => 2,
                2 if name != "path_line" => 3,
                _ => return self.bad_arg(name, i, "no further arguments", v.kind_name(), *at),
            };
            let q = self.arg_number(name, argv, i, span)?;
            if !q.value.is_finite() || (i == 1 && q.value == 0.0) {
                self.fatal(
                    format!("'{name}' requires finite arguments and a nonzero angle"),
                    *at,
                    "E0528",
                );
                return Err(Abort);
            }
            fields[field] = v.clone();
        }
        Ok(Value::Tuple(fields))
    }

    pub(super) fn eval_segment_path(
        &mut self,
        argv: &[(Value, Span)],
        span: Span,
    ) -> EvalOut<Value> {
        let start = self.arg_length3("segment_path", argv, 0, span)?;
        let heading = self.arg_number("segment_path", argv, 1, span)?.value;
        let Some((Value::List(items), at)) = argv.get(2) else {
            self.fatal("segment_path needs a list of path segments", span, "E0528");
            return Err(Abort);
        };
        let mut path = Builder {
            points: vec![start],
            heading,
            grade: 0.0,
        };
        self.spend_n(2 + items.len() as u64, span)?;
        if items.is_empty() || !heading.is_finite() {
            self.fatal(
                "segment_path needs a finite heading and at least one segment",
                span,
                "E0528",
            );
            return Err(Abort);
        }
        for (i, item) in items.iter().enumerate() {
            let before = path.points.len();
            if let Err(message) = path.append(item) {
                self.fatal(format!("segment_path segment {i}: {message}"), *at, "E0528");
                return Err(Abort);
            }
            self.spend_n((path.points.len() - before) as u64, span)?;
        }
        let length = |n| Quantity::new(n, D::Length);
        let unit = |n| Quantity::new(n, D::Dimensionless);
        let points: Vec<_> = path
            .points
            .into_iter()
            .map(|[x, y, z]| (length(x), length(y), length(z)))
            .collect();
        let up = PointPathUp::Fixed((unit(0.), unit(0.), unit(1.)));
        let spec = crate::modeling::point_path_spec(&points, false, &up);
        if let Err(d) = crate::modeling::check_point_path("segment_path", &spec, span) {
            self.diagnostics.push(d);
            self.aborted = true;
            return Err(Abort);
        }
        let mark = self.ir_mark();
        let id = self.design.add_path(Path::Points {
            points,
            closed: false,
            up,
        });
        self.bind_since(mark, Sym::Untracked, span);
        Ok(Value::Path(id))
    }
}

struct Builder {
    points: Vec<[f64; 3]>,
    heading: f64,
    grade: f64,
}

impl Builder {
    fn append(&mut self, item: &Value) -> Result<(), &'static str> {
        const INVALID: &str = "expected path_line, path_turn or path_bend";
        let Value::Tuple(fields) = item else {
            return Err(INVALID);
        };
        let [Value::Number(r, _), Value::Number(turn, _), Value::Number(bend, _), Value::Number(t, _)] =
            fields.as_slice()
        else {
            return Err(INVALID);
        };
        if [r.dim, turn.dim, bend.dim, t.dim] != [D::Length, D::Angle, D::Angle, D::Length]
            || ![r, turn, bend, t].iter().all(|q| q.value.is_finite())
        {
            return Err(INVALID);
        }
        let (r, turn, bend, t) = (r.value, turn.value, bend.value, t.value);
        if r <= 0.0 {
            return Err("length or radius must be positive");
        }
        if turn != 0.0 && (self.grade != 0.0 || bend != 0.0) {
            return Err(
                "turns require level ground; return the grade to zero with path_bend first",
            );
        }
        let grade = self.grade + bend;
        if grade.abs() >= 89.0_f64.to_radians() {
            return Err("grade must stay strictly between -89 and 89 degrees for upright frames");
        }
        let angle = turn + bend;
        let arc = r * angle.abs();
        if angle.abs() > std::f64::consts::TAU || !arc.is_finite() {
            return Err("use a finite arc of at most 360 degrees");
        }
        if t < 0.0 || t > arc {
            return Err("transition length must lie between 0 and radius times the absolute angle in radians");
        }
        let (s, c) = self.heading.sin_cos();
        // In the bend plane measure direction from horizontal. The integral
        // of its unit tangent gives the horizontal advance and the rise.
        let (u, v, initial) = if turn == 0.0 {
            ([c, s, 0.], [0., 0., 1.], self.grade)
        } else {
            ([c, s, 0.], [-s, c, 0.], 0.)
        };
        let mut p = *self.points.last().expect("starts at the given origin");
        let mut direction = initial;
        let peak = angle.signum() / r;
        // A symmetric pair of clothoids adds t to the overall run, displacing
        // t of constant curvature while preserving the requested change of angle.
        let mut run = |length: f64, k0: f64, k1: f64| -> Result<(), &'static str> {
            if length == 0. {
                return Ok(());
            }
            let step = if k0 == 0. && k1 == 0. { 10. } else { 0.06 * r };
            let intervals = (length / step).ceil().clamp(4., 128.) as usize;
            // Keep the interpolation close to both tangents at an abrupt
            // curvature change by progressively shortening the end chords.
            let refine = t == 0. && length / intervals as f64 > 0.4;
            let n = intervals + if refine { 8 } else { 0 };
            if self.points.len() + n > MAX_POINT_PATH_POINTS {
                return Err("path exceeds 10000 interpolation points; use fewer segments");
            }
            let h = length / intervals as f64;
            let mut last = 0.;
            for i in 1..=n {
                let end = if !refine {
                    i as f64 * h
                } else if i <= 4 {
                    h / (1 << (5 - i)) as f64
                } else if i >= n - 4 && i < n {
                    length - h / (1 << (5 - (n - i))) as f64
                } else if i == n {
                    length
                } else {
                    (i - 4) as f64 * h
                };
                let tangent = |d: f64| direction + d * (k0 + 0.5 * (k1 - k0) * (d / length));
                let (dx, dy) = integrate(last, end, tangent);
                for j in 0..3 {
                    p[j] += u[j] * dx + v[j] * dy;
                }
                self.points.push(p);
                last = end;
            }
            direction += length * 0.5 * (k0 + k1);
            Ok(())
        };
        if angle == 0. {
            run(r, 0., 0.)?;
        } else {
            run(t, 0., peak)?;
            run(arc - t, peak, peak)?;
            run(t, peak, 0.)?;
        }
        self.heading += turn;
        self.grade = if grade.abs() < 1e-12 { 0. } else { grade };
        Ok(())
    }
}

/// Four-point Gauss-Legendre on one short span (at most 0.06 rad
/// of turning, including on the linear curvature ramps).
fn integrate(a: f64, b: f64, direction: impl Fn(f64) -> f64) -> (f64, f64) {
    let h = (b - a) * 0.5;
    let m = a + h;
    let (mut x, mut y) = (0., 0.);
    for (node, weight) in [
        (0.3399810435848563, 0.6521451548625461),
        (0.8611363115940526, 0.34785484513745385),
    ] {
        for d in [m - h * node, m + h * node] {
            let (s, c) = direction(d).sin_cos();
            x += weight * c;
            y += weight * s;
        }
    }
    (h * x, h * y)
}
