// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Two bodies that touch, or nearly: how deep they reach into each other, and how much they share.

use super::solid::slope;
use super::space::{add, dot, frame, norm, scale, sub, unit, V3};
use super::{Body, Number, Tree};
use std::collections::BinaryHeap;

/// Half the diagonal of a cube, per half of its side.
const CORNER: f64 = 1.7320508;

/// How much the bodies `a` and `b` share.
pub struct Overlap {
    /// The radius of the largest ball in both; minus half the gap when they are apart.
    pub depth: f64,
    pub volume: Number,
}

/// A cube: its middle, half its side, and a bound below what is in it.
struct Cell {
    c: V3,
    h: f64,
    low: f64,
}

impl Cell {
    /// The eight cubes in it.
    fn parts(&self) -> impl Iterator<Item = (V3, f64)> {
        let (c, h) = (self.c, self.h / 2.0);
        (0..8).map(move |k| (std::array::from_fn(|i| c[i] + if k >> i & 1 == 1 { h } else { -h }), h))
    }
}

impl PartialEq for Cell {
    fn eq(&self, o: &Cell) -> bool {
        self.low == o.low
    }
}
impl Eq for Cell {}
impl PartialOrd for Cell {
    fn partial_cmp(&self, o: &Cell) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Cell {
    /// The cell with the lowest bound is the greatest: it comes out of the heap first.
    fn cmp(&self, o: &Cell) -> std::cmp::Ordering {
        o.low.total_cmp(&self.low)
    }
}

struct Two<'a>(&'a Body, &'a Body);

impl Two<'_> {
    /// Below 0 in what both share.
    fn distance(&self, p: V3) -> f64 {
        self.0.distance(p).max(self.1.distance(p))
    }

    /// Walks downhill from `p` with steps of `s` at first, along the crease where both distances are equal.
    fn downhill(&self, mut p: V3, mut s: f64) -> (f64, V3) {
        let mut v = self.distance(p);
        for _ in 0..200 {
            if s <= 1e-9 {
                break;
            }
            let (a, b) = (self.0.distance(p), self.1.distance(p));
            let (ga, gb) = (slope(|q| self.0.distance(q), p), slope(|q| self.1.distance(q), p));
            let g = sub(ga, gb);
            let gg = dot(g, g);
            let (mut to_crease, mut down) = ([0.0; 3], if a > b { ga } else { gb });
            if gg > 1e-12 {
                let t = -(a - b) / gg;
                if t.abs() * gg.sqrt() < 4.0 * s {
                    to_crease = scale(g, t);
                    down = add(gb, scale(g, (-dot(gb, g) / gg).clamp(0.0, 1.0)));
                }
            }
            let mut next = add(p, to_crease);
            let steep = norm(down);
            if steep > 1e-9 {
                next = sub(next, scale(down, s / steep));
            }
            let w = self.distance(next);
            if w < v - 1e-13 {
                (v, p) = (w, next);
                s *= 1.5;
            } else {
                s *= 0.4;
            }
        }
        (v, p)
    }

    /// The least distance and where it is, to within `tol`: cubes are halved as long as they may hold a lesser one.
    fn deepest(&self, tol: f64) -> (f64, V3) {
        let ((ca, ra), (cb, rb)) = (self.0.around(), self.1.around());
        let start = if ra < rb { ca } else { cb };
        let reach = ra.min(rb) + 0.5 * (norm(sub(ca, cb)) - ra - rb).max(0.0) + 1e-3;
        let mut best = (self.distance(start), start);
        let first = self.downhill(start, reach / 4.0);
        if first.0 < best.0 {
            best = first;
        }
        let mut open = BinaryHeap::from([Cell { c: start, h: reach, low: best.0 - reach * CORNER }]);
        let mut looked = 0;
        while let Some(cell) = open.pop() {
            if cell.low >= best.0 - tol || looked >= 300_000 {
                break;
            }
            for (p, h) in cell.parts() {
                let v = self.distance(p);
                looked += 1;
                if v < best.0 {
                    let found = self.downhill(p, h / 2.0);
                    if found.0 < best.0 {
                        best = found;
                    }
                }
                let low = v - h * CORNER;
                if low < best.0 - tol {
                    open.push(Cell { c: p, h, low });
                }
            }
        }
        best
    }

    /// Cubes that cover what both share, the smaller the less it is.
    fn cover(&self) -> (V3, Vec<(V3, f64)>) {
        let ((ca, ra), (cb, rb)) = (self.0.around(), self.1.around());
        let (mut middle, mut reach) = (if ra < rb { ca } else { cb }, ra.min(rb) * 1.001);
        let mut kept = vec![];
        for _ in 0..12 {
            kept.clear();
            let (mut lo, mut hi) = ([1e9; 3], [-1e9; 3]);
            let mut open = vec![(middle, reach)];
            while let Some((c, h)) = open.pop() {
                let v = self.distance(c);
                if v >= h * CORNER {
                    continue;
                }
                if h <= reach / 40.0 || v <= -h * CORNER {
                    kept.push((c, h));
                    for q in 0..3 {
                        lo[q] = f64::min(lo[q], c[q] - h);
                        hi[q] = f64::max(hi[q], c[q] + h);
                    }
                } else {
                    open.extend(Cell { c, h, low: 0.0 }.parts());
                }
            }
            let r = (0..3).map(|q| (hi[q] - lo[q]) / 2.0).fold(f64::NEG_INFINITY, f64::max);
            if kept.is_empty() || r > 0.8 * reach {
                break;
            }
            (middle, reach) = (std::array::from_fn(|q| (lo[q] + hi[q]) / 2.0), r);
        }
        (middle, kept)
    }
}

/// `a` and `b` are used up: what they share is a body of its own.
pub fn overlap(a: Body, b: Body) -> Overlap {
    let two = Two(&a, &b);
    let (v, at) = two.deepest(2e-5);
    if v >= 0.0 {
        return Overlap { depth: -v, volume: Number::default() };
    }
    let (middle, kept) = two.cover();
    // Lines square to the contact, through the rectangle that the cubes throw on their plane.
    let d = sub(slope(|p| a.distance(p), at), slope(|p| b.distance(p), at));
    let d = unit(if norm(d) > 0.5 { d } else { [0.5377, 0.2411, 0.8079] });
    let (u, w) = frame(d);
    let shadow = |axis: V3| {
        let wide: f64 = axis.iter().map(|x| x.abs()).sum();
        kept.iter().fold((1e9, -1e9), |(lo, hi): (f64, f64), (c, h)| {
            let x = dot(sub(*c, middle), axis);
            (lo.min(x - h * wide), hi.max(x + h * wide))
        })
    };
    let (x, y) = (shadow(u), shadow(w));
    let shared = Body(Tree::Common(vec![a.0, b.0]));
    let mut volume = Number { value: shared.volume_along(d, middle, x, y, 331), error: f64::INFINITY };
    let mut n = 487;
    while n < 3500 && !(volume.error < 2e-6 || volume.error < 5e-4 * volume.value) {
        let now = shared.volume_along(d, middle, x, y, n);
        volume = Number { value: now, error: (now - volume.value).abs() };
        n = (n as f64 * 1.61) as usize;
    }
    Overlap { depth: -v, volume }
}

#[cfg(test)]
mod tests {
    use super::super::tests::lens;
    use super::*;
    use crate::shape_text::parse;

    fn body(s: &str) -> Body {
        Body::new(&parse(s).unwrap()).unwrap()
    }

    #[test]
    fn a_thin_lens_is_found_and_measured() {
        let o = overlap(body("(sphere 5)"), body("(move 8.99 0 0 (sphere 4))"));
        assert!((o.depth - 0.005).abs() < 3e-5, "{}", o.depth);
        let right = lens(5.0, 4.0, 8.99);
        assert!((o.volume.value - right).abs() < 1e-3 * right, "{:?} for {right}", o.volume);
    }

    #[test]
    fn bodies_apart_share_nothing() {
        let o = overlap(body("(torus 8 3)"), body("(move 0 0 5 (box 20 20 20))"));
        assert!((o.depth + 1.0).abs() < 3e-5 && o.volume.value == 0.0, "{}", o.depth);
    }
}
