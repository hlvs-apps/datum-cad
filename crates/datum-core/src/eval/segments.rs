//! Open upright paths, composed in arc length. A turn changes the heading
//! on level ground. A bend changes the grade in a vertical plane. The result
//! keeps the segments as authored ([`crate::ir::Path::Segments`]); its exact spine
//! ([`crate::segment_path::SegmentPath`]) is shared by sweep, placement and motion checks.

use super::{Abort, EvalOut, Evaluator, Value};
use crate::ir::{Path, PathSegment, SegmentShape};
use crate::param::slots::IrObject;
use crate::param::{GuardKind, Sym};
use crate::segment_path::{SegmentError, SegmentPath};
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
        self.arg_length3("segment_path", argv, 0, span)?;
        let heading = self.arg_number("segment_path", argv, 1, span)?;
        let Some((Value::List(items), at)) = argv.get(2) else {
            self.fatal("segment_path needs a list of path segments", span, "E0528");
            return Err(Abort);
        };
        self.spend_n(2 + items.len() as u64, span)?;
        if items.is_empty() || !heading.value.is_finite() {
            self.fatal(
                "segment_path needs a finite heading and at least one segment",
                span,
                "E0528",
            );
            return Err(Abort);
        }
        // Every number the path stores, with where it came from.
        let mut numbers = super::arg_nums(argv, &[0, 1]);
        let [Some((x, _)), Some((y, _)), Some((z, _)), _] = numbers[..] else {
            return self.bad_arg(
                "segment_path",
                0,
                "a point (Length, Length, Length)",
                "another value",
                span,
            );
        };
        for item in items {
            self.pin_shape(item, *at)?;
        }
        let mut segments = Vec::with_capacity(items.len());
        let built = items.iter().enumerate().try_for_each(|(segment, item)| {
            let (read, from) = read_segment(item).map_err(|why| SegmentError {
                segment,
                why: why.into(),
            })?;
            segments.push(read);
            numbers.extend(from.into_iter().map(Some));
            Ok(())
        });
        let built = built.and_then(|()| SegmentPath::new(&(x, y, z), &heading, &segments));
        let spine = match built {
            Ok(spine) => spine,
            Err(e) => {
                self.fatal(format!("segment_path {e}"), *at, "E0528");
                return Err(Abort);
            }
        };
        self.spend_n(spine.size() as u64, span)?;
        let id = self.design.add_path(Path::Segments {
            start: (x, y, z),
            heading,
            segments,
        });
        self.bind_obj(IrObject::Path(id), &numbers, span);
        // Its frames are at hand now: no query builds the spine again.
        let rail = crate::path_frame::Rail::segments(std::sync::Arc::new(spine));
        self.rails.insert(id, std::sync::Arc::new(rail));
        Ok(Value::Path(id))
    }
}

impl Evaluator<'_> {
    /// A segment's zeros say what it is: one that follows a parameter fixes the shape.
    fn pin_shape(&mut self, item: &Value, at: Span) -> EvalOut<()> {
        let Value::Tuple(fields) = item else {
            return Ok(());
        };
        // (The transition of a curve may be any length: only a line has to have none.)
        let shape = fields.get(1..3).unwrap_or_default();
        let line = shape
            .iter()
            .all(|v| matches!(v, Value::Number(q, _) if q.value == 0.0));
        for v in shape.iter().chain(fields.get(3).filter(|_| line)) {
            if let Value::Number(q, sym) = v {
                if q.value == 0.0 {
                    self.pin(GuardKind::SegmentShape, *q, *sym, at)?;
                }
            }
        }
        Ok(())
    }
}

type Tracked = (Quantity, Sym<crate::param::ExprId>);

/// One item of the list — `(length or radius, turn angle, bend angle, transition)` — and the
/// numbers its segment stores, in the order of their slots.
fn read_segment(item: &Value) -> Result<(PathSegment, Vec<Tracked>), &'static str> {
    const INVALID: &str = "expected path_line, path_turn or path_bend";
    let Value::Tuple(fields) = item else {
        return Err(INVALID);
    };
    let [Value::Number(size, a), Value::Number(turn, b), Value::Number(bend, c), Value::Number(transition, d)] =
        fields.as_slice()
    else {
        return Err(INVALID);
    };
    if [size.dim, turn.dim, bend.dim, transition.dim] != [D::Length, D::Angle, D::Angle, D::Length]
        || ![size, turn, bend, transition]
            .iter()
            .all(|q| q.value.is_finite())
    {
        return Err(INVALID);
    }
    let (transition, d) = (*transition, *d);
    let (shape, rest) = match (turn.value != 0.0, bend.value != 0.0) {
        (false, false) if transition.value == 0.0 => (SegmentShape::Line, vec![]),
        (false, false) => return Err("a transition needs a turn or a bend"),
        (true, false) => (
            SegmentShape::Turn {
                angle: *turn,
                transition,
            },
            vec![(*turn, *b), (transition, d)],
        ),
        (false, true) => (
            SegmentShape::Bend {
                angle: *bend,
                transition,
            },
            vec![(*bend, *c), (transition, d)],
        ),
        (true, true) => return Err("a segment either turns or bends, not both"),
    };
    let mut from = vec![(*size, *a)];
    from.extend(rest);
    Ok((PathSegment { size: *size, shape }, from))
}
