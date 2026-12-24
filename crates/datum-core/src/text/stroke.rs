//! The outline of a pen stroke: a round pen moved along straight lines and circular arcs.
//!
//! A centre line is given as the corners and circles it goes round, like a string round pins. The
//! straight lines between them touch the circles, so it is smooth everywhere but at the corners.

use super::{Area, Edge, Loop, LoopVertex};

type Point = (f64, f64);

/// Directions this close (the sine of the angle between them) are one: no corner.
const SMOOTH: f64 = 1e-9;

/// A corner of a centre line, or a circle it goes round.
#[derive(Clone, Copy, Debug)]
pub(super) struct Turn {
    centre: Point,
    /// 0 for a corner, negative where the line goes round clockwise.
    radius: f64,
    /// Where on the circle a centre line starts, if it is the first, and where it ends, if it is the
    /// last: angles in degrees.
    ends: [f64; 2],
}

/// A corner, or an end of a centre line.
pub(super) fn at(x: f64, y: f64) -> Turn {
    Turn {
        centre: (x, y),
        radius: 0.0,
        ends: [0.0; 2],
    }
}

/// Counterclockwise round the circle about (x, y).
pub(super) fn left(x: f64, y: f64, radius: f64) -> Turn {
    Turn {
        centre: (x, y),
        radius,
        ends: [0.0; 2],
    }
}

/// Clockwise round the circle about (x, y).
pub(super) fn right(x: f64, y: f64, radius: f64) -> Turn {
    left(x, y, -radius)
}

impl Turn {
    /// The centre line starts on this circle, at this angle (degrees).
    pub(super) fn from(mut self, angle: f64) -> Turn {
        self.ends[0] = angle;
        self
    }

    /// The centre line ends on this circle, at this angle (degrees).
    pub(super) fn to(mut self, angle: f64) -> Turn {
        self.ends[1] = angle;
        self
    }
}

/// How a centre line ends.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Cap {
    /// As the pen leaves it: half a circle.
    Round,
    /// Cut off square, for an end inside another stroke.
    Flush,
}

/// A centre line without a break.
#[derive(Clone, Debug)]
pub(super) struct Stroke {
    turns: Vec<Turn>,
    closed: bool,
    caps: [Cap; 2],
}

/// From the first turn to the last, with round ends. A single corner is a dot.
pub(super) fn open(turns: &[Turn]) -> Stroke {
    Stroke {
        turns: turns.to_vec(),
        closed: false,
        caps: [Cap::Round; 2],
    }
}

/// Round and back to the first turn, counterclockwise. A single circle is a ring.
pub(super) fn closed(turns: &[Turn]) -> Stroke {
    Stroke {
        closed: true,
        ..open(turns)
    }
}

impl Stroke {
    /// The start lies on the centre line of another stroke: it is cut off square.
    pub(super) fn starts_inside(mut self) -> Stroke {
        self.caps[0] = Cap::Flush;
        self
    }

    /// The end lies on the centre line of another stroke: it is cut off square.
    pub(super) fn ends_inside(mut self) -> Stroke {
        self.caps[1] = Cap::Flush;
        self
    }

    /// The same stroke `x` further to the right.
    pub(super) fn moved(mut self, x: f64) -> Stroke {
        for turn in &mut self.turns {
            turn.centre.0 += x;
        }
        self
    }

    /// The same stroke in a mirror at `x`.
    pub(super) fn mirrored(mut self, x: f64) -> Stroke {
        for turn in &mut self.turns {
            turn.centre.0 = 2.0 * x - turn.centre.0;
            turn.radius = -turn.radius;
            turn.ends = turn.ends.map(|a| 180.0 - a);
        }
        self
    }

    /// The same stroke turned by 180° about `c`.
    pub(super) fn half_turned(mut self, c: Point) -> Stroke {
        for turn in &mut self.turns {
            turn.centre = (2.0 * c.0 - turn.centre.0, 2.0 * c.1 - turn.centre.1);
            turn.ends = turn.ends.map(|a| a + 180.0);
        }
        self
    }

    /// The same stroke `f` times as large.
    pub(super) fn scaled(mut self, f: f64) -> Stroke {
        for turn in &mut self.turns {
            turn.centre = (f * turn.centre.0, f * turn.centre.1);
            turn.radius *= f;
        }
        self
    }

    /// The outline of a pen of radius `pen`, which is smaller than every circle of the centre line.
    /// It may cross itself: what it winds about is the stroke.
    pub(super) fn outline(&self, pen: f64) -> Area {
        debug_assert!(
            self.turns
                .iter()
                .all(|t| t.radius == 0.0 || t.radius.abs() > pen),
            "a circle of {self:?} is too small for the pen"
        );
        let pieces = self.pieces();
        let back: Vec<Piece> = pieces.iter().rev().map(Piece::reversed).collect();
        let (outer, holes) = match (pieces.first(), pieces.last()) {
            (Some(_), Some(_)) if self.closed => {
                let mut sides = [&pieces, &back].map(|pieces| {
                    let mut side = right_side(pieces, pen);
                    let ends = (&pieces[pieces.len() - 1], &pieces[0]);
                    side.extend(join(ends.0, ends.1, pen));
                    side
                });
                let inner = std::mem::take(&mut sides[1]);
                (
                    std::mem::take(&mut sides[0]),
                    vec![Loop { vertices: inner }],
                )
            }
            (Some(first), Some(last)) => {
                let mut outer = right_side(&pieces, pen);
                outer.push(cap(last, self.caps[1], pen));
                outer.extend(right_side(&back, pen));
                outer.push(cap(&first.reversed(), self.caps[0], pen));
                (outer, Vec::new())
            }
            _ => {
                let (x, y) = self.turns.first().map_or((0.0, 0.0), |t| t.centre);
                let half = |pen: f64| LoopVertex {
                    at: (x + pen, y),
                    edge: Edge::Arc {
                        through: (x, y + pen),
                    },
                };
                (vec![half(pen), half(-pen)], Vec::new())
            }
        };
        Area {
            outer: Loop { vertices: outer },
            holes,
        }
    }

    /// The centre line itself; a dot is a line without length.
    #[cfg(test)]
    pub(super) fn centre_line(&self) -> Vec<(Point, Edge, Point)> {
        let pieces = self.pieces();
        if pieces.is_empty() {
            let dot = |t: &Turn| (t.centre, Edge::Line, t.centre);
            return self.turns.iter().map(dot).collect();
        }
        let edge = |arc: Arc| Edge::Arc {
            through: arc.middle(0.0),
        };
        pieces
            .iter()
            .map(|p| (p.from, p.arc.map_or(Edge::Line, edge), p.to))
            .collect()
    }

    /// The lines and arcs of the centre line.
    fn pieces(&self) -> Vec<Piece> {
        let n = self.turns.len();
        let mut pieces = Vec::new();
        if let ([ring], true) = (&self.turns[..], self.closed) {
            let c = ring.centre;
            let half = |e: Point| Piece::arc(c, ring.radius, e, (-e.0, -e.1));
            pieces.extend([half((1.0, 0.0)), half((-1.0, 0.0))]);
            return pieces;
        }
        // The straight line from every turn to the next.
        let lines: Vec<(Point, Point, Point)> = (0..if self.closed { n } else { n.max(1) - 1 })
            .map(|i| touching(&self.turns[i], &self.turns[(i + 1) % n]))
            .collect();
        for (i, turn) in self.turns.iter().enumerate() {
            let before = match i {
                0 if self.closed => lines.last(),
                0 => None,
                _ => lines.get(i - 1),
            };
            let after = lines.get(i);
            if turn.radius != 0.0 {
                // From the centre to where a line touches the circle.
                let out = |line: Option<&(Point, Point, Point)>, end: f64| match line {
                    Some(&(_, _, u)) if turn.radius > 0.0 => (u.1, -u.0),
                    Some(&(_, _, u)) => (-u.1, u.0),
                    None => {
                        let (sin, cos) = end.to_radians().sin_cos();
                        (cos, sin)
                    }
                };
                pieces.push(Piece::arc(
                    turn.centre,
                    turn.radius,
                    out(before, turn.ends[0]),
                    out(after, turn.ends[1]),
                ));
            }
            if let Some(&(from, to, along)) = after {
                if distance(from, to) > SMOOTH {
                    pieces.push(Piece {
                        from,
                        to,
                        way: (along, along),
                        arc: None,
                    });
                }
            }
        }
        pieces
    }
}

/// The line from one turn to the next that touches both circles: its ends and its direction.
fn touching(a: &Turn, b: &Turn) -> (Point, Point, Point) {
    let (dx, dy) = (b.centre.0 - a.centre.0, b.centre.1 - a.centre.1);
    let d = dx.hypot(dy);
    let (ex, ey) = (dx / d, dy / d);
    let sin = (b.radius - a.radius) / d;
    debug_assert!(sin.abs() < 1.0 + SMOOTH, "no line touches {a:?} and {b:?}");
    // Circles that touch each other have the line across their centres, exactly.
    let (sin, cos) = if sin.abs() > 1.0 - SMOOTH {
        (sin.signum(), 0.0)
    } else {
        (sin, (1.0 - sin * sin).sqrt())
    };
    let u = (ex * cos + ey * sin, ey * cos - ex * sin);
    let touch = |t: &Turn| (t.centre.0 + u.1 * t.radius, t.centre.1 - u.0 * t.radius);
    (touch(a), touch(b), u)
}

/// A line or an arc of a centre line.
#[derive(Clone, Copy, Debug)]
struct Piece {
    from: Point,
    to: Point,
    /// The unit directions at its start and end.
    way: (Point, Point),
    arc: Option<Arc>,
}

#[derive(Clone, Copy, Debug)]
struct Arc {
    centre: Point,
    /// Negative for a clockwise arc.
    radius: f64,
    /// From the centre to the middle of the arc, of length 1.
    way: Point,
}

impl Arc {
    /// The middle of the arc as far to the right of the centre line as `pen`.
    fn middle(&self, pen: f64) -> Point {
        let r = self.radius.abs() + pen * self.radius.signum();
        (
            self.centre.0 + r * self.way.0,
            self.centre.1 + r * self.way.1,
        )
    }
}

impl Piece {
    /// Round the centre from direction `a` to direction `b`.
    fn arc(centre: Point, radius: f64, a: Point, b: Point) -> Piece {
        let turn = radius.signum();
        let sweep = (turn * (a.0 * b.1 - a.1 * b.0))
            .atan2(a.0 * b.0 + a.1 * b.1)
            .rem_euclid(std::f64::consts::TAU);
        let (sin, cos) = (0.5 * turn * sweep).sin_cos();
        let on = |e: Point| {
            let r = radius.abs();
            (centre.0 + r * e.0, centre.1 + r * e.1)
        };
        Piece {
            from: on(a),
            to: on(b),
            way: ((-turn * a.1, turn * a.0), (-turn * b.1, turn * b.0)),
            arc: Some(Arc {
                centre,
                radius,
                way: (a.0 * cos - a.1 * sin, a.0 * sin + a.1 * cos),
            }),
        }
    }

    fn reversed(&self) -> Piece {
        let back = |(x, y): Point| (-x, -y);
        Piece {
            from: self.to,
            to: self.from,
            way: (back(self.way.1), back(self.way.0)),
            arc: self.arc.map(|arc| Arc {
                radius: -arc.radius,
                ..arc
            }),
        }
    }
}

/// `p` moved by `pen` to the right of the direction `u`.
fn beside(p: Point, u: Point, pen: f64) -> Point {
    (p.0 + pen * u.1, p.1 - pen * u.0)
}

/// The outline to the right of the centre line, from its start up to (not with) its last point.
fn right_side(pieces: &[Piece], pen: f64) -> Vec<LoopVertex> {
    let mut side = Vec::new();
    for (i, piece) in pieces.iter().enumerate() {
        if i > 0 {
            side.extend(join(&pieces[i - 1], piece, pen));
        }
        let edge = piece.arc.map_or(Edge::Line, |arc| Edge::Arc {
            through: arc.middle(pen),
        });
        side.push(LoopVertex {
            at: beside(piece.from, piece.way.0, pen),
            edge,
        });
    }
    side
}

/// What the right side has at the corner between two pieces: the pen's arc on the outer side, the
/// way over the corner itself on the inner side.
fn join(before: &Piece, after: &Piece, pen: f64) -> Vec<LoopVertex> {
    let (u, v) = (before.way.1, after.way.0);
    let turn = u.0 * v.1 - u.1 * v.0;
    if turn.abs() < SMOOTH && u.0 * v.0 + u.1 * v.1 > 0.0 {
        return Vec::new();
    }
    let corner = before.to;
    let end = beside(corner, u, pen);
    if turn > -SMOOTH {
        let out = (u.0 - v.0, u.1 - v.1);
        let f = pen / out.0.hypot(out.1);
        let through = (corner.0 + f * out.0, corner.1 + f * out.1);
        vec![LoopVertex {
            at: end,
            edge: Edge::Arc { through },
        }]
    } else {
        [end, corner]
            .map(|at| LoopVertex {
                at,
                edge: Edge::Line,
            })
            .to_vec()
    }
}

/// The end of the stroke after its last piece.
fn cap(last: &Piece, cap: Cap, pen: f64) -> LoopVertex {
    let (p, u) = (last.to, last.way.1);
    LoopVertex {
        at: beside(p, u, pen),
        edge: match cap {
            Cap::Round => Edge::Arc {
                through: (p.0 + pen * u.0, p.1 + pen * u.1),
            },
            Cap::Flush => Edge::Line,
        },
    }
}

fn distance(a: Point, b: Point) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}
