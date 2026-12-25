// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The parallel with round corners as the border of a region, without a kernel: outside, the region is what is not
//! farther than the distance from the contour or lies in it; inside, what lies in it and is not nearer. Points of the
//! result have to have the distance, and points all over the plane have to lie on the right side of the result.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_geom::CurveType;
use occt_gp::Ax3;
use occt_topo::{topods, Explorer, Shape, ShapeEnum};

pub type P = [f64; 2];

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}
fn norm(a: P) -> f64 {
    a[0].hypot(a[1])
}

/// An edge as points on its curve, in the coordinates of the plane.
struct Piece {
    curve: BRepAdaptorCurve,
    first: f64,
    last: f64,
    straight: bool,
    circle: Option<Circle>,
    points: Vec<P>,
}

/// Centre, radius, and the points at the parameters 0 and a quarter turn from the centre.
struct Circle {
    c: P,
    r: f64,
    x: P,
    y: P,
}

fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// The edges of a contour.
pub struct Contour {
    plane: Ax3,
    pieces: Vec<Piece>,
    pub size: f64,
}

/// Turned by an odd angle, so that no side of a design runs along the rays of `contains`.
fn project(plane: &Ax3, p: &occt_gp::Pnt) -> P {
    let v = p.xyz() - plane.location().xyz();
    let (x, y) = (v.dot(plane.x_direction().xyz()), v.dot(plane.y_direction().xyz()));
    let (s, c) = 0.3217f64.sin_cos();
    [c * x - s * y, s * x + c * y]
}

/// The point as the drawing has it.
fn show(p: P) -> String {
    let (s, c) = 0.3217f64.sin_cos();
    format!("({:.5}, {:.5})", c * p[0] + s * p[1], c * p[1] - s * p[0])
}

/// The plane of a face.
pub fn plane_of(f: &Shape) -> Ax3 {
    let s = BRepAdaptorSurface::new(&topods::face(f).unwrap(), false).unwrap();
    s.plane().unwrap().position().clone()
}

impl Contour {
    pub fn new(shape: &Shape, plane: &Ax3) -> Contour {
        let mut pieces = Vec::new();
        for e in Explorer::find(shape, ShapeEnum::Edge) {
            let curve = BRepAdaptorCurve::new(&topods::edge(&e).unwrap()).unwrap();
            let (first, last) = (curve.first_parameter(), curve.last_parameter());
            let kind = curve.get_type();
            let n = match kind {
                CurveType::Line => 1,
                CurveType::Circle => 8 + (90. * (last - first)) as usize,
                _ => 120,
            };
            let points = (0..=n)
                .map(|i| project(plane, &curve.d0(first + (last - first) * i as f64 / n as f64).unwrap()))
                .collect();
            let circle = (kind == CurveType::Circle).then(|| {
                let k = curve.circle().unwrap();
                let c = project(plane, k.location());
                let at = |u: f64| sub(project(plane, &curve.d0(u).unwrap()), c);
                Circle { c, r: k.radius(), x: at(0.), y: at(std::f64::consts::FRAC_PI_2) }
            });
            pieces.push(Piece { curve, first, last, straight: kind == CurveType::Line, circle, points });
        }
        let mut c = Contour { plane: plane.clone(), pieces, size: 0. };
        let (lo, hi) = c.bounds();
        c.size = norm(sub(hi, lo)).max(0.);
        c
    }

    fn bounds(&self) -> (P, P) {
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for p in self.pieces.iter().flat_map(|p| &p.points) {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        (lo, hi)
    }

    /// The distance of a point: from lines and circles by formula, from other curves beside the nearest chord.
    pub fn distance(&self, p: P) -> f64 {
        let mut best = f64::MAX;
        for piece in &self.pieces {
            let ends = [piece.points[0], piece.points[piece.points.len() - 1]];
            best = best.min(norm(sub(p, ends[0]))).min(norm(sub(p, ends[1])));
            if let Some(k) = &piece.circle {
                let v = sub(p, k.c);
                let turn = std::f64::consts::TAU;
                let u = piece.first + (dot(v, k.y).atan2(dot(v, k.x)) - piece.first).rem_euclid(turn);
                if u <= piece.last {
                    best = best.min((norm(v) - k.r).abs());
                }
                continue;
            }
            let chords: Vec<f64> = piece
                .points
                .windows(2)
                .map(|w| {
                    let (ab, ap) = (sub(w[1], w[0]), sub(p, w[0]));
                    let l2 = dot(ab, ab);
                    let t = if l2 > 0. { (dot(ap, ab) / l2).clamp(0., 1.) } else { 0. };
                    norm(sub(ap, [ab[0] * t, ab[1] * t]))
                })
                .collect();
            if piece.straight {
                best = best.min(chords[0]);
                continue;
            }
            let n = chords.len();
            let at = |x: f64| {
                let u = piece.first + (piece.last - piece.first) * x / n as f64;
                norm(sub(p, project(&self.plane, &piece.curve.d0(u).unwrap())))
            };
            // Beside every chord that is nearer than its neighbours, unless it is too far to count.
            for i in 0..n {
                let is_nearest = (i == 0 || chords[i] <= chords[i - 1]) && (i + 1 == n || chords[i] <= chords[i + 1]);
                if !is_nearest || chords[i] > best + norm(sub(piece.points[i + 1], piece.points[i])) {
                    continue;
                }
                let (mut a, mut b) = ((i as f64 - 1.).max(0.), (i as f64 + 2.).min(n as f64));
                for _ in 0..30 {
                    let (x, y) = (a + (b - a) / 3., b - (b - a) / 3.);
                    if at(x) < at(y) {
                        b = y;
                    } else {
                        a = x;
                    }
                }
                best = best.min(at((a + b) / 2.));
            }
        }
        best
    }

    /// Whether the contours go round the point.
    pub fn contains(&self, p: P) -> bool {
        let mut inside = false;
        for w in self.pieces.iter().flat_map(|p| p.points.windows(2)) {
            let (a, b) = (w[0], w[1]);
            if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) {
                inside = !inside;
            }
        }
        inside
    }

    /// Whether the edges go round anything.
    pub fn has_area(&self) -> bool {
        let h = 1e-3 * self.size;
        self.beside().iter().any(|(p, n)| [h, -h].iter().any(|h| self.contains([p[0] + h * n[0], p[1] + h * n[1]])))
    }

    /// Whether all edges are segments and arcs.
    pub fn is_simple(&self) -> bool {
        self.pieces.iter().all(|p| p.straight || p.circle.is_some())
    }

    /// The distances of a point from the whole lines and circles that the edges lie on.
    fn carriers(&self, p: P) -> Vec<f64> {
        let mut r = Vec::new();
        for piece in &self.pieces {
            if let Some(k) = &piece.circle {
                r.push((norm(sub(p, k.c)) - k.r).abs());
            } else {
                let (a, b) = (piece.points[0], piece.points[1]);
                let t = sub(b, a);
                let v = sub(p, a);
                r.push((t[0] * v[1] - t[1] * v[0]).abs() / norm(t));
            }
        }
        r
    }

    /// Points beside the edges with their normals.
    fn beside(&self) -> Vec<(P, P)> {
        let mut r = Vec::new();
        for piece in self.pieces.iter().step_by(1 + self.pieces.len() / 30) {
            let n = piece.points.len() - 1;
            for f in [0.03, 0.5, 0.9] {
                let x = f * n as f64;
                let k = x as usize;
                let (a, b) = (piece.points[k], piece.points[k + 1]);
                let t = sub(b, a);
                let l = norm(t);
                if l > 0. {
                    let f = x - k as f64;
                    r.push(([a[0] + t[0] * f, a[1] + t[1] * f], [t[1] / l, -t[0] / l]));
                }
            }
        }
        r
    }
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// How far the result is from the parallel of the contour at the distance `d`: the largest deviation of a point of the
/// result from its distance, or the largest distance from the true border of a point on the wrong side of the result.
/// `open`: the contour is open and the parallel goes round it. `sharp`: the corners are sharp, so a point may be
/// farther from the contour, but not from the line or circle that an edge lies on. Second value: where.
pub fn deviation(contour: &Contour, result: &Contour, d: f64, open: bool, sharp: bool) -> (f64, String) {
    let mut worst = (0., String::new());
    let mut note = |e: f64, what: String| {
        if e > worst.0 {
            worst = (e, what);
        }
    };
    for piece in &result.pieces {
        let n = piece.points.len() - 1;
        for i in 0..=16 {
            let u = piece.first + (piece.last - piece.first) * i as f64 / 16.;
            let p = project(&contour.plane, &piece.curve.d0(u).unwrap());
            if !(p[0].is_finite() && p[1].is_finite()) {
                note(f64::MAX, "a point at infinity".into());
                continue;
            }
            let mut e = (contour.distance(p) - d.abs()).abs();
            if sharp && contour.distance(p) > d.abs() {
                e = contour.carriers(p).iter().map(|x| (x - d.abs()).abs()).fold(f64::MAX, f64::min);
            }
            note(e, format!("on {}, {n}", show(p)));
        }
    }
    let mut g = Rng(7);
    let mut points = Vec::new();
    for (p, n) in contour.beside() {
        for s in [0.5, 0.9, 0.98, 0.999, 1.001, 1.02, 1.1, 1.5] {
            for side in [1., -1.] {
                points.push([p[0] + n[0] * d * s * side, p[1] + n[1] * d * s * side]);
            }
        }
    }
    let (lo, hi) = contour.bounds();
    let more = d.abs() * 1.3 + 0.01 * contour.size;
    for _ in 0..200 {
        points.push([lo[0] - more + (hi[0] - lo[0] + 2. * more) * g.next(), lo[1] - more + (hi[1] - lo[1] + 2. * more) * g.next()]);
    }
    for p in points {
        let x = contour.distance(p);
        let want = if open {
            x <= d.abs()
        } else if d > 0. {
            x <= d || contour.contains(p)
        } else {
            x >= -d && contour.contains(p)
        };
        // Sharp corners take more away or add more, where the point is near two edges that go on.
        let corner = || contour.carriers(p).iter().filter(|c| **c <= d.abs()).count() > 1;
        if result.contains(p) != want && !(sharp && x > d.abs() && corner()) {
            note((x - d.abs()).abs(), format!("{} should be {}", show(p), if want { "in" } else { "out" }));
        }
    }
    worst
}
