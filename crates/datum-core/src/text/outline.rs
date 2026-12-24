//! Closed loops of lines, circular arcs and Bézier curves, and the areas they bound.

use std::f64::consts::FRAC_PI_2;

use crate::geom::OutlinePoint;

/// The edge that leaves a [`LoopVertex`], to the next vertex (the last one's to the first).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Edge {
    /// A straight line.
    Line,
    /// The circular arc through this point.
    Arc { through: (f64, f64) },
    /// A quadratic Bézier curve.
    Quad { control: (f64, f64) },
    /// A cubic Bézier curve.
    Cubic {
        first: (f64, f64),
        second: (f64, f64),
    },
}

/// A corner of a [`Loop`] and the edge that leaves it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopVertex {
    /// The point (mm).
    pub at: (f64, f64),
    /// The edge to the next vertex.
    pub edge: Edge,
}

/// A closed loop of at least two edges; the first vertex is not repeated at the end.
#[derive(Clone, Debug, PartialEq)]
pub struct Loop {
    /// The vertices in order.
    pub vertices: Vec<LoopVertex>,
}

/// A filled area: a counterclockwise outer loop and its clockwise holes.
#[derive(Clone, Debug, PartialEq)]
pub struct Area {
    /// The outer boundary.
    pub outer: Loop,
    /// The holes, inside the outer boundary and apart from each other.
    pub holes: Vec<Loop>,
}

/// An axis-parallel box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    /// The lower left corner.
    pub min: (f64, f64),
    /// The upper right corner.
    pub max: (f64, f64),
}

impl Bounds {
    /// The box around both.
    pub fn union(self, other: Bounds) -> Bounds {
        Bounds {
            min: (self.min.0.min(other.min.0), self.min.1.min(other.min.1)),
            max: (self.max.0.max(other.max.0), self.max.1.max(other.max.1)),
        }
    }

    /// The box moved by `d`.
    pub fn moved(self, d: (f64, f64)) -> Bounds {
        Bounds {
            min: (self.min.0 + d.0, self.min.1 + d.1),
            max: (self.max.0 + d.0, self.max.1 + d.1),
        }
    }

    /// Whether the two boxes share a point, with `gap` of room added between them.
    pub fn meets(&self, other: &Bounds, gap: f64) -> bool {
        self.min.0 <= other.max.0 + gap
            && other.min.0 <= self.max.0 + gap
            && self.min.1 <= other.max.1 + gap
            && other.min.1 <= self.max.1 + gap
    }

    /// The box of one point.
    pub(super) fn of(p: (f64, f64)) -> Bounds {
        Bounds { min: p, max: p }
    }
}

impl Area {
    /// The outer loop, then the holes.
    pub fn loops(&self) -> impl Iterator<Item = &Loop> {
        std::iter::once(&self.outer).chain(&self.holes)
    }

    /// The exact area (mm²): the outer loop without the holes, which run the other way round.
    pub fn area(&self) -> f64 {
        self.loops().map(Loop::area).sum()
    }

    /// The area moved by `d`.
    pub fn moved(&self, d: (f64, f64)) -> Area {
        self.mapped(|p| (p.0 + d.0, p.1 + d.1))
    }

    /// The area `f` times as large, seen from the origin.
    pub fn scaled(&self, f: f64) -> Area {
        self.mapped(|p| (f * p.0, f * p.1))
    }

    pub(super) fn mapped(&self, to: impl Fn((f64, f64)) -> (f64, f64) + Copy) -> Area {
        Area {
            outer: self.outer.mapped(to),
            holes: self.holes.iter().map(|h| h.mapped(to)).collect(),
        }
    }
}

impl Loop {
    /// Every edge with the points it runs between.
    pub fn edges(&self) -> impl Iterator<Item = ((f64, f64), Edge, (f64, f64))> + '_ {
        let n = self.vertices.len();
        self.vertices
            .iter()
            .enumerate()
            .map(move |(i, v)| (v.at, v.edge, self.vertices[(i + 1) % n].at))
    }

    /// The loop as a closed chain of lines and arcs, `None` with a Bézier curve in it.
    pub fn outline(&self) -> Option<Vec<OutlinePoint>> {
        let point = |v: &LoopVertex| {
            let arc_through = match v.edge {
                Edge::Line => None,
                Edge::Arc { through } => Some(through),
                Edge::Quad { .. } | Edge::Cubic { .. } => return None,
            };
            Some(OutlinePoint {
                at: v.at,
                arc_through,
            })
        };
        self.vertices.iter().map(point).collect()
    }

    /// The loop moved by `d`.
    pub fn moved(&self, d: (f64, f64)) -> Loop {
        self.mapped(|p| (p.0 + d.0, p.1 + d.1))
    }

    /// The loop with every point put through `to`, which moves or scales.
    fn mapped(&self, to: impl Fn((f64, f64)) -> (f64, f64) + Copy) -> Loop {
        Loop {
            vertices: self
                .vertices
                .iter()
                .map(|v| LoopVertex {
                    at: to(v.at),
                    edge: v.edge.map(to),
                })
                .collect(),
        }
    }

    /// The exact area the loop encloses (mm²), negative for a clockwise loop.
    pub fn area(&self) -> f64 {
        // From the first vertex, so that a loop far from the origin loses no digits.
        let o = self.vertices.first().map_or((0.0, 0.0), |v| v.at);
        let from_o = |p: (f64, f64)| (p.0 - o.0, p.1 - o.1);
        self.edges()
            .map(|(from, edge, to)| edge_area(from_o(from), edge.map(from_o), from_o(to)))
            .sum()
    }

    /// The exact box around the loop.
    pub fn bounds(&self) -> Bounds {
        let mut all = Bounds::of(self.vertices.first().map_or((0.0, 0.0), |v| v.at));
        for (from, edge, to) in self.edges() {
            all = all.union(edge_bounds(from, edge, to));
        }
        all
    }
}

impl Edge {
    /// The same edge with every point it holds put through `f`.
    fn map(self, f: impl Fn((f64, f64)) -> (f64, f64)) -> Edge {
        match self {
            Edge::Line => Edge::Line,
            Edge::Arc { through } => Edge::Arc {
                through: f(through),
            },
            Edge::Quad { control } => Edge::Quad {
                control: f(control),
            },
            Edge::Cubic { first, second } => Edge::Cubic {
                first: f(first),
                second: f(second),
            },
        }
    }
}

/// What an edge adds to the area of its loop, ½∮(x dy − y dx): the area between the edge and the
/// two rays from the origin to its ends.
fn edge_area(from: (f64, f64), edge: Edge, to: (f64, f64)) -> f64 {
    let cross = |a: (f64, f64), b: (f64, f64)| a.0 * b.1 - a.1 * b.0;
    match edge {
        Edge::Line => 0.5 * cross(from, to),
        // The chord and the circle's segment beyond it.
        Edge::Arc { through } => {
            let beyond = crate::geom::arc_through(from, through, to)
                .map_or(0.0, |(_, r, _, sweep)| r * r * (sweep - sweep.sin()));
            0.5 * (cross(from, to) + beyond)
        }
        Edge::Quad { control } => {
            (2.0 * (cross(from, control) + cross(control, to)) + cross(from, to)) / 6.0
        }
        Edge::Cubic { first, second } => {
            (6.0 * (cross(from, first) + cross(second, to))
                + 3.0 * (cross(from, second) + cross(first, second) + cross(first, to))
                + cross(from, to))
                / 20.0
        }
    }
}

fn edge_bounds(from: (f64, f64), edge: Edge, to: (f64, f64)) -> Bounds {
    let curve = Curve::new(from, edge, to);
    curve
        .turns()
        .into_iter()
        .map(|t| Bounds::of(curve.at(t)))
        .fold(Bounds::of(from).union(Bounds::of(to)), Bounds::union)
}

/// An edge between its two ends, as a curve over t from 0 to 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Curve {
    pub from: (f64, f64),
    pub edge: Edge,
    pub to: (f64, f64),
    /// Centre, radius, start angle and signed sweep of an arc.
    circle: Option<((f64, f64), f64, f64, f64)>,
}

impl Curve {
    /// An arc through three points in a line is that line.
    pub fn new(from: (f64, f64), edge: Edge, to: (f64, f64)) -> Curve {
        let circle = match edge {
            Edge::Arc { through } => crate::geom::arc_through(from, through, to),
            _ => None,
        };
        Curve {
            from,
            edge,
            to,
            circle,
        }
    }

    /// The same curve from its other end.
    pub fn turned(&self) -> Curve {
        let edge = match self.edge {
            Edge::Cubic { first, second } => Edge::Cubic {
                first: second,
                second: first,
            },
            same => same,
        };
        Curve::new(self.to, edge, self.from)
    }

    /// The curve as a cubic Bézier curve; not for an arc.
    fn poles(&self) -> [(f64, f64); 4] {
        let (p, q) = (self.from, self.to);
        match self.edge {
            Edge::Line | Edge::Arc { .. } => {
                [p, between(p, q, 1.0 / 3.0), between(q, p, 1.0 / 3.0), q]
            }
            Edge::Quad { control } => [
                p,
                between(p, control, 2.0 / 3.0),
                between(q, control, 2.0 / 3.0),
                q,
            ],
            Edge::Cubic { first, second } => [p, first, second, q],
        }
    }

    /// The point at `t`.
    pub fn at(&self, t: f64) -> (f64, f64) {
        if let Some((c, r, start, sweep)) = self.circle {
            let (sin, cos) = (start + sweep * t).sin_cos();
            return (c.0 + r * cos, c.1 + r * sin);
        }
        blossom(self.poles(), [t, t, t])
    }

    /// The direction of the curve at `t`, with the length of the derivative.
    pub fn slope(&self, t: f64) -> (f64, f64) {
        if let Some((_, r, start, sweep)) = self.circle {
            let (sin, cos) = (start + sweep * t).sin_cos();
            return (-r * sweep * sin, r * sweep * cos);
        }
        let k = self.poles();
        let step = |i: usize| (3.0 * (k[i + 1].0 - k[i].0), 3.0 * (k[i + 1].1 - k[i].1));
        let (a, b) = (between(step(0), step(1), t), between(step(1), step(2), t));
        between(a, b, t)
    }

    /// Where between the ends the curve turns between left and right or up and down, in order.
    pub fn turns(&self) -> Vec<f64> {
        let mut found: Vec<f64> = match (self.circle, self.edge) {
            // The quarter points of the circle.
            (Some((_, _, start, sweep)), _) => (-8..=8)
                .map(|k| (f64::from(k) * FRAC_PI_2 - start) / sweep)
                .collect(),
            (None, Edge::Line | Edge::Arc { .. }) => Vec::new(),
            (None, _) => {
                let k = self.poles();
                [k.map(|p| p.0), k.map(|p| p.1)]
                    .into_iter()
                    .flat_map(|[p, q, r, s]| {
                        // The zeros of the derivative, a quadratic a·t² + b·t + c.
                        let a = s - p + 3.0 * (q - r);
                        let b = 2.0 * (p - 2.0 * q + r);
                        let c = q - p;
                        let root = (b * b - 4.0 * a * c).max(0.0).sqrt();
                        let k = -0.5 * (b + root.copysign(b));
                        [k / a, c / k]
                    })
                    .collect()
            }
        };
        found.retain(|t| *t > 0.0 && *t < 1.0);
        found.sort_by(f64::total_cmp);
        found
    }

    /// The edge along the curve from `a` to `b`, exact.
    pub fn part(&self, a: f64, b: f64) -> Edge {
        match self.edge {
            Edge::Line => Edge::Line,
            Edge::Arc { .. } if self.circle.is_none() => Edge::Line,
            Edge::Arc { .. } => Edge::Arc {
                through: self.at(0.5 * (a + b)),
            },
            Edge::Quad { control } => Edge::Quad {
                control: between(
                    between(self.from, control, a),
                    between(control, self.to, a),
                    b,
                ),
            },
            Edge::Cubic { .. } => Edge::Cubic {
                first: blossom(self.poles(), [a, a, b]),
                second: blossom(self.poles(), [a, b, b]),
            },
        }
    }
}

/// The point `t` of the way from `a` to `b`.
fn between(a: (f64, f64), b: (f64, f64), t: f64) -> (f64, f64) {
    let u = 1.0 - t;
    (u * a.0 + t * b.0, u * a.1 + t * b.1)
}

/// De Casteljau's steps on four poles, each with a parameter of its own.
fn blossom(poles: [(f64, f64); 4], t: [f64; 3]) -> (f64, f64) {
    let [p, q, r, s] = poles;
    let [a, b, c] = [
        between(p, q, t[0]),
        between(q, r, t[0]),
        between(r, s, t[0]),
    ];
    between(between(a, b, t[1]), between(b, c, t[1]), t[2])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bounds(from: (f64, f64), edge: Edge, to: (f64, f64)) -> [f64; 4] {
        let b = edge_bounds(from, edge, to);
        [b.min.0, b.min.1, b.max.0, b.max.1]
    }

    fn near(a: [f64; 4], b: [f64; 4]) {
        assert!(
            a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12),
            "{a:?} {b:?}"
        );
    }

    #[test]
    fn the_box_of_an_arc_holds_the_quarter_points_it_passes_and_no_other() {
        let s = 0.5_f64.sqrt();
        let up = Edge::Arc {
            through: (0.0, 1.0),
        };
        near(bounds((s, s), up, (-s, s)), [-s, s, s, 1.0]);
        // The long way round, and the same clockwise.
        let down = Edge::Arc {
            through: (0.0, -1.0),
        };
        near(bounds((s, s), down, (-s, s)), [-1.0, -1.0, 1.0, s]);
        near(bounds((-s, s), down, (s, s)), [-1.0, -1.0, 1.0, s]);
    }

    /// Sampled densely, every curve fills its box and stays in it.
    #[test]
    fn the_box_of_a_bezier_is_tight() {
        let mut seed = 7_u64;
        let mut next = || {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            (seed >> 40) as f64 / 1e6 - 8.0
        };
        for round in 0..200 {
            let [p, q, r, s] = std::array::from_fn(|_| (next(), next()));
            let (edge, points): (Edge, Vec<(f64, f64)>) = if round % 2 == 0 {
                (Edge::Quad { control: q }, vec![p, q, s])
            } else {
                (
                    Edge::Cubic {
                        first: q,
                        second: r,
                    },
                    vec![p, q, r, s],
                )
            };
            let mut seen = Bounds::of(p);
            for k in 0..=20_000 {
                let t = f64::from(k) / 20_000.0;
                let mut c = points.clone();
                while c.len() > 1 {
                    c = c
                        .windows(2)
                        .map(|w| {
                            (
                                w[0].0 + t * (w[1].0 - w[0].0),
                                w[0].1 + t * (w[1].1 - w[0].1),
                            )
                        })
                        .collect();
                }
                seen = seen.union(Bounds::of(c[0]));
            }
            let [a, b, c, d] = bounds(p, edge, s);
            for (got, want) in [
                (a, seen.min.0),
                (b, seen.min.1),
                (c, seen.max.0),
                (d, seen.max.1),
            ] {
                assert!((got - want).abs() < 1e-6, "{edge:?}: {got} {want}");
            }
        }
    }

    /// Against closed forms, near the origin and far from it.
    // Value: protects=the exact area of every kind of edge, holes included; fails_when=a Green's
    // formula has a wrong factor or an arc's bulge a wrong sign, or digits are lost far out;
    // why_new=the kernel's volume of every letter is compared with it; no_claim=self-crossing loops
    #[test]
    fn the_area_of_every_edge_is_exact() {
        let area = |vertices: &[((f64, f64), Edge)]| {
            let vertices = vertices
                .iter()
                .map(|&(at, edge)| LoopVertex { at, edge })
                .collect();
            let here = Loop { vertices };
            let far = here.moved((4000.0, -3000.0));
            assert!((far.area() - here.area()).abs() < 1e-9);
            here
        };
        let through = |x, y| Edge::Arc { through: (x, y) };
        let circle = area(&[
            ((2.0, 0.0), through(0.0, 2.0)),
            ((-2.0, 0.0), through(0.0, -2.0)),
        ]);
        assert!((circle.area() - 4.0 * std::f64::consts::PI).abs() < 1e-12);
        // y = 4x(1 − x) over the unit base encloses 2/3, run clockwise.
        let control = (0.5, 2.0);
        let arch = area(&[
            ((0.0, 0.0), Edge::Quad { control }),
            ((1.0, 0.0), Edge::Line),
        ]);
        assert!((arch.area() + 2.0 / 3.0).abs() < 1e-12);
        // The same parabola as a cubic curve.
        let cubic = Edge::Cubic {
            first: (1.0 / 3.0, 4.0 / 3.0),
            second: (2.0 / 3.0, 4.0 / 3.0),
        };
        let same = area(&[((0.0, 0.0), cubic), ((1.0, 0.0), Edge::Line)]);
        assert!((same.area() + 2.0 / 3.0).abs() < 1e-12);
        let ring = Area {
            outer: area(&[
                ((3.0, 0.0), through(0.0, 3.0)),
                ((-3.0, 0.0), through(0.0, -3.0)),
            ]),
            holes: vec![area(&[
                ((2.0, 0.0), through(0.0, -2.0)),
                ((-2.0, 0.0), through(0.0, 2.0)),
            ])],
        };
        assert!((ring.area() - 5.0 * std::f64::consts::PI).abs() < 1e-12);
    }

    /// A part of a curve is the same curve: it passes the same points, forwards and backwards.
    // Value: protects=the edges datum cuts out of a letter's outline lie on it exactly; fails_when=
    // a control point of a part is wrong, or a part against the direction is turned round; why_new=
    // no other code cuts curves; no_claim=where the cuts belong (union.rs)
    #[test]
    fn a_part_of_a_curve_lies_on_it() {
        let (from, to) = ((0.0, 0.0), (3.0, 1.0));
        for edge in [
            Edge::Line,
            Edge::Arc {
                through: (1.0, 2.0),
            },
            Edge::Quad {
                control: (2.0, 4.0),
            },
            Edge::Cubic {
                first: (-1.0, 3.0),
                second: (5.0, 2.0),
            },
        ] {
            let whole = Curve::new(from, edge, to);
            for (a, b) in [(0.2, 0.7), (0.7, 0.2), (0.0, 1.0), (1.0, 0.0)] {
                let part = Curve::new(whole.at(a), whole.part(a, b), whole.at(b));
                for k in 0..=10 {
                    let t = f64::from(k) / 10.0;
                    let (p, q) = (part.at(t), whole.at(a + t * (b - a)));
                    assert!((p.0 - q.0).hypot(p.1 - q.1) < 1e-12, "{edge:?} {a} {b}");
                }
            }
        }
    }
}
