//! Closed loops of lines, circular arcs and Bézier curves, and the areas they bound.

use std::f64::consts::{FRAC_PI_2, TAU};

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

    fn of(p: (f64, f64)) -> Bounds {
        Bounds { min: p, max: p }
    }
}

impl Area {
    /// The outer loop, then the holes.
    pub fn loops(&self) -> impl Iterator<Item = &Loop> {
        std::iter::once(&self.outer).chain(&self.holes)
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

    /// The exact box around the loop.
    pub fn bounds(&self) -> Bounds {
        let mut all = Bounds::of(self.vertices.first().map_or((0.0, 0.0), |v| v.at));
        for (from, edge, to) in self.edges() {
            all = all.union(edge_bounds(from, edge, to));
        }
        all
    }
}

fn edge_bounds(from: (f64, f64), edge: Edge, to: (f64, f64)) -> Bounds {
    let mut b = Bounds::of(from).union(Bounds::of(to));
    let mut add = |p: (f64, f64)| b = b.union(Bounds::of(p));
    match edge {
        Edge::Line => {}
        Edge::Arc { through } => {
            add(through);
            let Some((c, r, start, sweep)) = crate::geom::arc_through(from, through, to) else {
                return b;
            };
            // A quarter point of the circle counts where the arc passes it.
            for (quarter, (dx, dy)) in [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)]
                .into_iter()
                .enumerate()
            {
                let turned = (quarter as f64 * FRAC_PI_2 - start) * sweep.signum();
                if turned.rem_euclid(TAU) <= sweep.abs() {
                    add((c.0 + r * dx, c.1 + r * dy));
                }
            }
        }
        Edge::Quad { control } => {
            let at = |p: f64, q: f64, s: f64, t: f64| {
                let u = 1.0 - t;
                u * u * p + 2.0 * u * t * q + t * t * s
            };
            let ends = |p: f64, q: f64, s: f64| (p - q) / (p - 2.0 * q + s);
            for t in [ends(from.0, control.0, to.0), ends(from.1, control.1, to.1)] {
                if t > 0.0 && t < 1.0 {
                    add((
                        at(from.0, control.0, to.0, t),
                        at(from.1, control.1, to.1, t),
                    ));
                }
            }
        }
        Edge::Cubic { first, second } => {
            let at = |p: f64, q: f64, r: f64, s: f64, t: f64| {
                let u = 1.0 - t;
                u * u * u * p + 3.0 * u * u * t * q + 3.0 * u * t * t * r + t * t * t * s
            };
            let ends = |p: f64, q: f64, r: f64, s: f64| {
                // The zeros of the derivative, a quadratic a·t² + b·t + c.
                let a = s - p + 3.0 * (q - r);
                let b = 2.0 * (p - 2.0 * q + r);
                let c = q - p;
                let root = (b * b - 4.0 * a * c).max(0.0).sqrt();
                let k = -0.5 * (b + if b < 0.0 { -root } else { root });
                [k / a, c / k]
            };
            for t in ends(from.0, first.0, second.0, to.0)
                .into_iter()
                .chain(ends(from.1, first.1, second.1, to.1))
            {
                if t > 0.0 && t < 1.0 {
                    add((
                        at(from.0, first.0, second.0, to.0, t),
                        at(from.1, first.1, second.1, to.1, t),
                    ));
                }
            }
        }
    }
    b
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
}
