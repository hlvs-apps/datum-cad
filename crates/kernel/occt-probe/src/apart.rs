// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! How far the triangles of two bodies are apart, found without the search of the kernel.

use crate::measure::meshed;
use crate::shapes::each;
use crate::truth::{add, cross, dot, norm, scale, sub, V3};
use crate::whole::distance;
use crate::Outcome;
use occt_topo::{Face, Shape, ShapeEnum};

type Triangle = [V3; 3];

/// Triangles in a box, halved again and again.
struct Heap {
    low: V3,
    high: V3,
    halves: Option<Box<[Heap; 2]>>,
    triangles: Vec<Triangle>,
}

impl Heap {
    fn new(mut triangles: Vec<Triangle>) -> Heap {
        let of = |pick: fn(f64, f64) -> f64, from: f64| [0, 1, 2].map(|i| triangles.iter().flatten().map(|p| p[i]).fold(from, pick));
        let (low, high) = (of(f64::min, f64::INFINITY), of(f64::max, f64::NEG_INFINITY));
        if triangles.len() < 5 {
            return Heap { low, high, halves: None, triangles };
        }
        let axis = (0..3).fold(0, |a, b| if high[b] - low[b] > high[a] - low[a] { b } else { a });
        triangles.sort_by(|a, b| (a[0][axis] + a[1][axis] + a[2][axis]).total_cmp(&(b[0][axis] + b[1][axis] + b[2][axis])));
        let rest = triangles.split_off(triangles.len() / 2);
        Heap { low, high, halves: Some(Box::new([Heap::new(triangles), Heap::new(rest)])), triangles: Vec::new() }
    }

    fn least(&self, o: &Heap) -> f64 {
        norm([0, 1, 2].map(|i| (self.low[i] - o.high[i]).max(o.low[i] - self.high[i]).max(0.0)))
    }

    /// Makes `best` smaller where the two are nearer than that.
    fn between(&self, o: &Heap, best: &mut f64) {
        if self.least(o) >= *best {
            return;
        }
        let size = |h: &Heap| norm(sub(h.high, h.low));
        let mut pairs = match (&self.halves, &o.halves) {
            (Some(h), Some(_)) if size(self) >= size(o) => vec![(&h[0], o), (&h[1], o)],
            (_, Some(h)) => vec![(self, &h[0]), (self, &h[1])],
            (Some(h), None) => vec![(&h[0], o), (&h[1], o)],
            (None, None) => {
                for s in &self.triangles {
                    for t in &o.triangles {
                        *best = best.min(of_two(s, t));
                    }
                }
                return;
            }
        };
        pairs.sort_by(|a, b| a.0.least(a.1).total_cmp(&b.0.least(b.1)));
        for (a, b) in pairs {
            a.between(b, best);
        }
    }
}

/// Between the segments `p` to `p + d` and `q` to `q + e`.
fn of_segments(p: V3, d: V3, q: V3, e: V3) -> f64 {
    let (r, a, b, c) = (sub(p, q), dot(d, d).max(1e-300), dot(d, e), dot(e, e).max(1e-300));
    let across = a * c - b * b;
    let mut s = if across > 1e-14 * a * c { ((b * dot(e, r) - c * dot(d, r)) / across).clamp(0.0, 1.0) } else { 0.0 };
    let t = ((b * s + dot(e, r)) / c).clamp(0.0, 1.0);
    s = ((b * t - dot(d, r)) / a).clamp(0.0, 1.0);
    norm(sub(add(r, scale(d, s)), scale(e, t)))
}

/// Whether the segment from `p` to `q` goes through the triangle.
fn goes_through(p: V3, q: V3, t: &Triangle) -> bool {
    let normal = cross(sub(t[1], t[0]), sub(t[2], t[0]));
    let (from, to) = (dot(sub(p, t[0]), normal), dot(sub(q, t[0]), normal));
    if from * to >= 0.0 {
        return false;
    }
    let at = add(p, scale(sub(q, p), from / (from - to)));
    (0..3).all(|k| dot(cross(sub(t[(k + 1) % 3], t[k]), sub(at, t[k])), normal) >= 0.0)
}

fn of_two(s: &Triangle, t: &Triangle) -> f64 {
    let side = |t: &Triangle, k: usize| sub(t[(k + 1) % 3], t[k]);
    let mut least = f64::INFINITY;
    for i in 0..3 {
        least = least.min(distance(s, t[i])).min(distance(t, s[i]));
        if goes_through(s[i], s[(i + 1) % 3], t) || goes_through(t[i], t[(i + 1) % 3], s) {
            return 0.0;
        }
        for j in 0..3 {
            least = least.min(of_segments(s[i], side(s, i), t[j], side(t, j)));
        }
    }
    least
}

/// The distance of the triangles of `a` and `b`, which are nowhere farther than about `deflection` from the bodies.
pub fn between(a: &Shape, b: &Shape, deflection: f64) -> Outcome<f64> {
    let [a, b] = [a, b].map(|s| -> Outcome<Heap> {
        let mesh = meshed(s, deflection);
        let mut triangles = Vec::new();
        for f in each(s, ShapeEnum::Face) {
            let f = Face::try_from(f)?;
            let t = mesh.triangulation_for_face(&f).ok_or("a face without triangles")?;
            let corner = |i: usize| [t.nodes[i - 1].x(), t.nodes[i - 1].y(), t.nodes[i - 1].z()];
            triangles.extend(t.triangles.iter().map(|c| c.map(corner)));
        }
        Ok(Heap::new(triangles))
    });
    let mut best = f64::INFINITY;
    a?.between(&b?, &mut best);
    Ok(best)
}
