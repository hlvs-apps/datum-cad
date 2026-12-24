//! Letter outlines for tests, and the area of a union of them, measured without the kernel.

use datum_core::geom::arc_through;
use datum_core::ir::{Design, Profile, Quantity};
use datum_core::text::{
    Area, Edge, Font, FontLetters, LetterShape, LetterSource, Loop, LoopVertex, PlacedLetter,
    TextProfile,
};
use datum_core::{geom_stub, Span};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

pub type Point = (f64, f64);

/// A deterministic random source (splitmix64).
pub struct Rng(pub u64);

impl Rng {
    pub fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }
    pub fn below(&mut self, n: usize) -> usize {
        ((self.unit() * n as f64) as usize).min(n - 1)
    }
}

/// A closed loop from its vertices and the edges that leave them.
pub fn outline(vertices: &[(Point, Edge)]) -> Loop {
    Loop {
        vertices: vertices
            .iter()
            .map(|&(at, edge)| LoopVertex { at, edge })
            .collect(),
    }
}

pub fn polygon(points: &[Point]) -> Loop {
    let vertices: Vec<_> = points.iter().map(|&p| (p, Edge::Line)).collect();
    outline(&vertices)
}

/// A circle as two arcs, counterclockwise.
pub fn circle(c: Point, r: f64) -> Loop {
    let half = |y: f64| Edge::Arc { through: (c.0, y) };
    outline(&[
        ((c.0 + r, c.1), half(c.1 + r)),
        ((c.0 - r, c.1), half(c.1 - r)),
    ])
}

/// The loop run the other way round.
pub fn reversed(l: &Loop) -> Loop {
    let edges: Vec<_> = l.edges().collect();
    Loop {
        vertices: edges
            .iter()
            .rev()
            .map(|&(_, edge, to)| LoopVertex {
                at: to,
                edge: match edge {
                    Edge::Cubic { first, second } => Edge::Cubic {
                        first: second,
                        second: first,
                    },
                    other => other,
                },
            })
            .collect(),
    }
}

/// The loop with every point put through `f`.
pub fn mapped(l: &Loop, f: impl Fn(Point) -> Point) -> Loop {
    let vertex = |v: &LoopVertex| LoopVertex {
        at: f(v.at),
        edge: match v.edge {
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
        },
    };
    Loop {
        vertices: l.vertices.iter().map(vertex).collect(),
    }
}

/// An area without holes.
pub fn solid(outer: Loop) -> Area {
    Area {
        outer,
        holes: Vec::new(),
    }
}

/// A text of one letter per entry: its character, its areas, where it stands. Equal areas share
/// one shape.
pub fn text(letters: &[(char, Vec<Area>, Point)]) -> TextProfile {
    let mut shapes: Vec<LetterShape> = Vec::new();
    let placed = letters
        .iter()
        .map(|(ch, areas, at)| {
            let known = shapes.iter().position(|s| s.areas == *areas);
            let shape = known.unwrap_or_else(|| {
                shapes.push(LetterShape {
                    areas: areas.clone(),
                });
                shapes.len() - 1
            });
            PlacedLetter {
                ch: *ch,
                shape,
                at: *at,
            }
        })
        .collect();
    TextProfile {
        content: letters.iter().map(|l| l.0).collect(),
        shapes,
        letters: placed,
    }
}

/// `content` in a font file of the fixtures, its capitals `height` mm high.
pub fn font_text(file: &str, height: f64, content: &str) -> TextProfile {
    let fonts =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../datum-core/tests/fixtures/fonts");
    let bytes = std::fs::read(fonts.join(file)).expect("a font");
    let source = FontLetters::new(Font::new(file, bytes).expect("a font"), height);
    let run = source.run(content).expect("in the font");
    let placed: Vec<_> = run
        .letters
        .iter()
        .map(|l| (l.ch, source.shape(l.key).areas, l.at))
        .filter(|l| !l.1.is_empty())
        .collect();
    text(&placed)
}

/// The design of a text raised by `height` mm.
pub fn raised(text: TextProfile, height: f64) -> Design {
    let mut d = Design::default();
    let span = Span::new(0, 0);
    let z = geom_stub::datum_z(&mut d, span);
    let profile = d.add_profile(Profile::Text(Box::new(text)));
    geom_stub::extrude(&mut d, profile, Quantity::mm(height), z, span);
    d
}

/// Every area of a text where it stands.
pub fn placed_areas(t: &TextProfile) -> Vec<Area> {
    t.letters
        .iter()
        .flat_map(|l| {
            t.shapes[l.shape]
                .areas
                .iter()
                .map(|a| a.moved(l.at))
                .collect::<Vec<_>>()
        })
        .collect()
}

#[derive(Clone, Copy)]
enum Curve {
    Arc {
        c: Point,
        r: f64,
        start: f64,
        sweep: f64,
    },
    /// The four coefficients of a polynomial in t.
    Poly([Point; 4]),
}

impl Curve {
    fn new(from: Point, edge: Edge, to: Point) -> Curve {
        let poly = |a: Point, b: Point, c: Point, d: Point| {
            let of = |a: f64, b: f64, c: f64, d: f64| {
                [
                    a,
                    3.0 * (b - a),
                    3.0 * (a - 2.0 * b + c),
                    d - a + 3.0 * (b - c),
                ]
            };
            let (x, y) = (of(a.0, b.0, c.0, d.0), of(a.1, b.1, c.1, d.1));
            Curve::Poly(std::array::from_fn(|k| (x[k], y[k])))
        };
        let mix = |a: Point, b: Point, t: f64| (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
        match edge {
            Edge::Line => poly(from, mix(from, to, 1.0 / 3.0), mix(from, to, 2.0 / 3.0), to),
            Edge::Quad { control } => poly(
                from,
                mix(from, control, 2.0 / 3.0),
                mix(to, control, 2.0 / 3.0),
                to,
            ),
            Edge::Cubic { first, second } => poly(from, first, second, to),
            Edge::Arc { through } => {
                let (c, r, start, sweep) = arc_through(from, through, to).expect("an arc");
                Curve::Arc { c, r, start, sweep }
            }
        }
    }

    fn at(&self, t: f64) -> Point {
        match self {
            Curve::Arc { c, r, start, sweep } => {
                let a = start + sweep * t;
                (c.0 + r * a.cos(), c.1 + r * a.sin())
            }
            Curve::Poly(k) => {
                let of = |k: [f64; 4]| k[0] + t * (k[1] + t * (k[2] + t * k[3]));
                (of(k.map(|p| p.0)), of(k.map(|p| p.1)))
            }
        }
    }

    fn slope(&self, t: f64) -> Point {
        match self {
            Curve::Arc {
                r, start, sweep, ..
            } => {
                let a = start + sweep * t;
                (-r * sweep * a.sin(), r * sweep * a.cos())
            }
            Curve::Poly(k) => {
                let of = |k: [f64; 4]| k[1] + t * (2.0 * k[2] + t * 3.0 * k[3]);
                (of(k.map(|p| p.0)), of(k.map(|p| p.1)))
            }
        }
    }

    /// Where the curve turns between up and down.
    fn turns(&self) -> Vec<f64> {
        let mut found: Vec<f64> = match self {
            Curve::Arc { start, sweep, .. } => (-4..=4)
                .map(|k| (f64::from(k) * PI + FRAC_PI_2 - start) / sweep)
                .collect(),
            Curve::Poly(k) => {
                let (a, b, c) = (3.0 * k[3].1, 2.0 * k[2].1, k[1].1);
                let root = (b * b - 4.0 * a * c).max(0.0).sqrt();
                let q = -0.5 * (b + root.copysign(b));
                vec![q / a, c / q]
            }
        };
        found.retain(|t| *t > 0.0 && *t < 1.0);
        found.sort_by(f64::total_cmp);
        found
    }
}

/// A stretch of an outline that only rises or only falls.
struct Stretch {
    curve: Curve,
    /// Its ends: the parameter and the point.
    from: (f64, Point),
    to: (f64, Point),
}

impl Stretch {
    /// How far right the stretch is at the height `y`, if it reaches it.
    fn at_height(&self, y: f64) -> Option<f64> {
        let rises = self.from.1 .1 < self.to.1 .1;
        if (self.from.1 .1 <= y) == (self.to.1 .1 <= y) {
            return None;
        }
        let (mut lo, mut hi) = (self.from.0, self.to.0);
        let mut t = 0.5 * (lo + hi);
        for _ in 0..60 {
            let off = self.curve.at(t).1 - y;
            if (off <= 0.0) == rises {
                lo = t;
            } else {
                hi = t;
            }
            // Newton's step where it stays between the bounds, half of the way otherwise.
            let step = t - off / self.curve.slope(t).1;
            let next = if step > lo && step < hi {
                step
            } else {
                0.5 * (lo + hi)
            };
            if (next - t).abs() < 1e-15 {
                break;
            }
            t = next;
        }
        Some(self.curve.at(t).0)
    }
}

/// The area of the union of `areas`, summed up in level slices: at each height, how much of the
/// line lies in at least one of them. It knows nothing of outlines that cross, so it checks both
/// datum's union and the kernel's solid. Good to about 1e-6 mm² for a letter: the slices are made
/// thinner where the sum still moves by 1e-9 mm².
pub fn union_area(areas: &[Area]) -> f64 {
    let mut heights = Vec::new();
    let regions: Vec<Vec<Stretch>> = areas
        .iter()
        .map(|area| {
            let mut stretches = Vec::new();
            for (p, edge, q) in area.loops().flat_map(|l| l.edges().collect::<Vec<_>>()) {
                let curve = Curve::new(p, edge, q);
                let mut from = (0.0, p);
                let turns = curve.turns().into_iter().map(|t| (t, curve.at(t)));
                for to in turns.chain([(1.0, q)]) {
                    heights.push(to.1 .1);
                    stretches.push(Stretch { curve, from, to });
                    from = to;
                }
            }
            stretches
        })
        .collect();
    let covered = |y: f64| {
        let mut runs: Vec<(f64, f64)> = Vec::new();
        for region in &regions {
            let mut crossings: Vec<(f64, i32)> = region
                .iter()
                .filter_map(|s| {
                    let turn = if s.from.1 .1 < s.to.1 .1 { -1 } else { 1 };
                    s.at_height(y).map(|x| (x, turn))
                })
                .collect();
            crossings.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut winding = 0;
            for pair in crossings.windows(2) {
                winding += pair[0].1;
                if winding != 0 {
                    runs.push((pair[0].0, pair[1].0));
                }
            }
        }
        runs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut end = f64::NEG_INFINITY;
        let mut length = 0.0;
        for (a, b) in runs {
            length += (b - a.max(end)).max(0.0);
            end = end.max(b);
        }
        length
    };
    heights.sort_by(f64::total_cmp);
    heights
        .windows(2)
        .filter(|h| h[1] - h[0] > 1e-12)
        .map(|h| {
            let (mid, half) = (0.5 * (h[0] + h[1]), 0.5 * (h[1] - h[0]));
            // Over an angle, so that the ends, where a curve may run level, do no harm.
            let slice = |a: f64| (a, covered(mid - half * a.cos()) * half * a.sin());
            let ends: Vec<(f64, f64)> = (0..=8).map(|k| slice(PI * f64::from(k) / 8.0)).collect();
            ends.windows(2)
                .map(|e| simpson(&slice, e[0], slice(0.5 * (e[0].0 + e[1].0)), e[1], 24))
                .sum::<f64>()
        })
        .sum()
}

/// The integral between two places by Simpson's rule, in halves until they agree.
fn simpson(
    f: &impl Fn(f64) -> (f64, f64),
    a: (f64, f64),
    m: (f64, f64),
    b: (f64, f64),
    halvings: u32,
) -> f64 {
    let rule =
        |a: (f64, f64), m: (f64, f64), b: (f64, f64)| (b.0 - a.0) / 6.0 * (a.1 + 4.0 * m.1 + b.1);
    let (low, high) = (f(0.5 * (a.0 + m.0)), f(0.5 * (m.0 + b.0)));
    let (whole, halves) = (rule(a, m, b), rule(a, low, m) + rule(m, high, b));
    if halvings == 0 || (halves - whole).abs() < 1e-9 {
        return halves + (halves - whole) / 15.0;
    }
    simpson(f, a, low, m, halvings - 1) + simpson(f, m, high, b, halvings - 1)
}

/// A closed curve about `c` that runs round it once and never crosses itself: `n` corners at
/// random distances, edges of every kind between them.
pub fn blob(rng: &mut Rng, c: Point, radius: f64, n: usize, kinds: &[u8]) -> Loop {
    let turn = rng.range(0.0, TAU);
    let step = TAU / n as f64;
    let polar = |a: f64, r: f64| (c.0 + r * a.cos(), c.1 + r * a.sin());
    let corners: Vec<(f64, Point)> = (0..n)
        .map(|k| {
            let a = turn + step * (k as f64 + rng.range(-0.25, 0.25));
            (a, polar(a, radius * rng.range(0.55, 1.0)))
        })
        .collect();
    let vertices: Vec<(Point, Edge)> = (0..n)
        .map(|k| {
            let (a, p) = corners[k];
            let (next, q) = corners[(k + 1) % n];
            let b = if k + 1 == n { next + TAU } else { next };
            // Control points at growing angles: the curve's own angle grows too.
            let mut control = |f: f64| polar(a + f * (b - a), radius * rng.range(0.5, 1.3));
            let edge = match kinds[k % kinds.len()] {
                0 => Edge::Line,
                1 => {
                    let mid = (0.5 * (p.0 + q.0), 0.5 * (p.1 + q.1));
                    let out = 1.0 + 0.1 * (control(0.5).0 - c.0) / radius;
                    let through = (c.0 + (mid.0 - c.0) * out, c.1 + (mid.1 - c.1) * out);
                    Edge::Arc { through }
                }
                2 => Edge::Quad {
                    control: control(0.5),
                },
                _ => Edge::Cubic {
                    first: control(0.33),
                    second: control(0.66),
                },
            };
            (p, edge)
        })
        .collect();
    outline(&vertices)
}
