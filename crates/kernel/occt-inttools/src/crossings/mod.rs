// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The crossings of two faces that no line passes. Not in OCCT.
//!
//! OCCT follows a crossing line well once it has a point of it. The points come from meshes, from the borders of the
//! faces and from steps of a fixed size, and what lies between them is lost without a word: the boolean builds its result
//! from whole faces. Here both surfaces are cut in pieces, with bounds for how much each is bent, until two pieces are
//! apart, only touch, or cross in one stretch of a line at most. Each such stretch has to have a point of a line that is
//! known. Where it has none the line is followed from there to both ends. What cannot be followed is told.

mod fit;
mod pair;

use std::collections::VecDeque;

use occt_classify::pieces::vec3::{along, dot, length, sub, times, V};
use occt_classify::pieces::{Node, Part, Piece};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomCurve, HSurface};
use occt_geom::GeomSurface;
use occt_intss::intpatch::intersection::seams::{Fix, Two, Uv};
use occt_intss::intpatch::intersection::trace::End;

use crate::curve::Curve3d;
use crate::error::Result;
pub(crate) use fit::{curve_on, curve_through, off};
use pair::{apart, judge, Verdict};

/// So many pairs of pieces are looked at. Faces that nearly touch along all of a face have no end of them.
const MOST_PAIRS: usize = 40_000;
/// So many points stand for a known curve, at least.
const POINTS: usize = 40;

/// What the search found besides the known lines.
#[derive(Default)]
pub(crate) struct Lost {
    /// Each by its points, from one end to the other.
    pub lines: Vec<Vec<Uv>>,
    /// Points on both faces whose line could not be followed.
    pub stuck: Vec<Uv>,
    /// How many pairs of pieces it took, and how many were left when it ended early.
    pub pairs: usize,
    pub left: usize,
}

/// The points of a known line, by their parameters on both surfaces.
struct Track(Vec<Uv>);

pub(crate) struct Search<'a> {
    two: &'a Two<'a>,
    period: [Option<f64>; 4],
    tol: f64,
    tracks: Vec<Track>,
    lost: Lost,
}

impl<'a> Search<'a> {
    pub fn new(two: &'a Two<'a>, surfaces: [&HSurface; 2], tol: f64) -> Search<'a> {
        let [a, b] = surfaces;
        let of = |s: &HSurface| {
            [s.is_u_periodic().then(|| s.u_period().ok()).flatten(), s.is_v_periodic().then(|| s.v_period().ok()).flatten()]
        };
        let ([a0, a1], [b0, b1]) = (of(a), of(b));
        Search { two, period: [a0, a1, b0, b1], tol, tracks: Vec::new(), lost: Lost::default() }
    }

    /// A curve that is known already.
    pub fn know(&mut self, c: &Curve3d) -> Result<()> {
        let (Some(c3), Some(p1), Some(p2)) = (c.curve(), c.first_curve2d(), c.second_curve2d()) else { return Ok(()) };
        let (from, to) = (c3.first_parameter(), c3.last_parameter());
        if !from.is_finite() || !to.is_finite() || from.abs() > 1e50 || to.abs() > 1e50 {
            return Ok(());
        }
        let knots = match &**c3 {
            occt_geom::Curve::BSpline(b) => 2 * b.nb_knots() as usize,
            _ => 0,
        };
        let count = POINTS.max(knots);
        let mut at = Vec::with_capacity(count + 1);
        for i in 0..=count {
            let t = from + (to - from) * i as f64 / count as f64;
            let (a, b) = (p1.d0(t)?, p2.d0(t)?);
            at.push(self.home([a.x(), a.y(), b.x(), b.y()]));
        }
        self.tracks.push(Track(at));
        Ok(())
    }

    /// The same point with its angles as near as can be to the ranges of the surfaces.
    fn home(&self, mut x: Uv) -> Uv {
        for i in 0..4 {
            if let Some(period) = self.period[i] {
                let middle = 0.5 * (self.two.lo[i] + self.two.hi[i]);
                x[i] -= ((x[i] - middle) / period).round() * period;
            }
        }
        x
    }

    pub fn run(mut self, a: &Part, b: &Part) -> Result<Lost> {
        let mut queue: VecDeque<(&Node, &Node)> = VecDeque::new();
        for p in a.pieces(0)? {
            queue.extend(b.pieces(0)?.iter().map(|q| (p, q)));
        }
        let least = (20.0 * self.tol).max(1e-5);
        while let Some((p, q)) = queue.pop_front() {
            if self.lost.pairs >= MOST_PAIRS {
                self.lost.left = queue.len() + 1;
                break;
            }
            self.lost.pairs += 1;
            let (Some(pp), Some(qq)) = (p.piece(), q.piece()) else {
                if !apart(p, q) {
                    let first = q.piece().is_some() || (p.piece().is_none() && p.reach >= q.reach);
                    if first {
                        queue.extend(a.below(p, 0)?.iter().map(|x| (x, q)));
                    } else {
                        queue.extend(b.below(q, 0)?.iter().map(|x| (p, x)));
                    }
                }
                continue;
            };
            // (A kink of a surface is no piece of it.)
            if p.count < 2 || q.count < 2 {
                continue;
            }
            match judge((p, pp), (q, qq), self.tol) {
                Verdict::Apart | Verdict::Contact => {}
                Verdict::Single => self.look((p, pp), (q, qq)),
                Verdict::Open if p.reach < least && q.reach < least => {}
                Verdict::Open => {
                    // The one that is bent more, unless it is much smaller already.
                    let first = if p.reach > 4.0 * q.reach {
                        p.off > 0.0 || q.off == 0.0
                    } else if q.reach > 4.0 * p.reach {
                        !(q.off > 0.0 || p.off == 0.0)
                    } else {
                        p.off >= q.off
                    };
                    if first {
                        queue.extend(a.below(p, across(p, pp))?.iter().map(|x| (x, q)));
                    } else {
                        queue.extend(b.below(q, across(q, qq))?.iter().map(|x| (p, x)));
                    }
                }
            }
        }
        self.over_seams();
        Ok(self.lost)
    }

    /// Lines that end on the seam of a surface go on from its other side. A piece there may be too short to have a pair of
    /// pieces of its own.
    fn over_seams(&mut self) {
        let mut next = 0;
        while next < self.tracks.len() && next < 1000 {
            let at = &self.tracks[next].0;
            next += 1;
            let count = at.len();
            if count < 2 || self.two.same(&at[0], &at[count - 1]) {
                continue;
            }
            for (x, beside) in [(at[0], at[1]), (at[count - 1], at[count - 2])] {
                let Some(over) = self.two.over_seam(&x, &beside) else { continue };
                let ends = self.tracks.iter().flat_map(|t| t.0.first().into_iter().chain(t.0.last()));
                if ends.into_iter().any(|e| self.two.same(e, &over)) {
                    continue;
                }
                let Some(i) = (0..4).find(|&i| over[i] != x[i]) else { continue };
                let Some(mut on) = self.two.solve(over, &Fix::Param(i, over[i])) else { continue };
                on[i] = over[i];
                let Some(t) = self.two.trace(&on).filter(|t| t.at.len() > 1 && !t.ends.contains(&End::Lost)) else { continue };
                self.lost.lines.push(t.at.clone());
                self.tracks.push(Track(t.at));
                break;
            }
        }
    }

    /// Two pieces that cross in one stretch at most.
    fn look(&mut self, a: (&Node, &Piece), b: (&Node, &Piece)) {
        let middle: Uv = [a.1.middle[0], a.1.middle[1], b.1.middle[0], b.1.middle[1]];
        let half: Uv = [a.1.half[0], a.1.half[1], b.1.half[0], b.1.half[1]];
        let within = |x: &Uv| (0..4).all(|i| (x[i] - middle[i]).abs() <= half[i] * 1.000001);
        if self.tracks.iter().any(|t| t.0.iter().any(within)) {
            return;
        }
        let Some(x) = self.inside(&middle, &half) else { return };
        if self.is_known(&x) {
            return;
        }
        let traced = self.two.trace(&x);
        match traced {
            Some(t) if !t.ends.contains(&End::Lost) => {
                self.lost.lines.push(t.at.clone());
                self.tracks.push(Track(t.at));
            }
            t => {
                self.lost.stuck.push(x);
                self.tracks.push(Track(t.map_or_else(|| vec![x], |t| t.at)));
            }
        }
    }

    /// A point of the line that crosses the two pieces, well inside both faces. None if there is no such point.
    fn inside(&self, middle: &Uv, half: &Uv) -> Option<Uv> {
        let on = self.nearest(middle, half, middle)?;
        let way = self.way(&on, half)?;
        // How far it stays in both pieces, in the units of their halves.
        let (mut from, mut to) = (f64::NEG_INFINITY, f64::INFINITY);
        for i in 0..4 {
            let at = (on[i] - middle[i]) / half[i];
            if way[i].abs() < 1e-12 {
                if at.abs() > 1.05 {
                    return None;
                }
                continue;
            }
            let (x, y) = ((-1.05 - at) / way[i], (1.05 - at) / way[i]);
            (from, to) = (from.max(x.min(y)), to.min(x.max(y)));
        }
        if from >= to {
            return None;
        }
        for w in [0.5, 0.15, 0.85] {
            let s = from + (to - from) * w;
            let guess = std::array::from_fn(|i| on[i] + way[i] * half[i] * s);
            if let Some(x) = self.nearest(&guess, half, middle) {
                if self.is_well_inside(&x) {
                    return Some(x);
                }
            }
        }
        None
    }

    /// The point on both surfaces that is nearest to `x`, measured in halves of the pieces.
    fn nearest(&self, x: &Uv, half: &Uv, middle: &Uv) -> Option<Uv> {
        let mut x = *x;
        for _ in 0..15 {
            let g = self.two.ders(&x)?;
            let d = [times(g.d[0], half[0]), times(g.d[1], half[1]), times(g.d[2], -half[2]), times(g.d[3], -half[3])];
            let miss = sub(g.q, g.p);
            // The shortest step: x = Dt (D Dt)^-1 miss.
            let mut m = [[0.0; 4]; 3];
            for r in 0..3 {
                for c in 0..3 {
                    m[r][c] = d.iter().map(|d| d[r] * d[c]).sum();
                }
                m[r][3] = miss[r];
            }
            let y = solve3(m)?;
            let s = d.map(|d| dot(d, y));
            if s.iter().any(|s| !s.is_finite() || s.abs() > 4.0) {
                return None;
            }
            for i in 0..4 {
                x[i] += s[i] * half[i];
                if (x[i] - middle[i]).abs() > 4.0 * half[i] {
                    return None;
                }
            }
            if s.iter().all(|s| s.abs() < 1e-9) {
                break;
            }
        }
        let g = self.two.ders(&x)?;
        (length(sub(g.p, g.q)) < 0.1 * self.tol).then_some(x)
    }

    /// Which way the line goes at `x`, by the four parameters in halves of the pieces; the largest changes by 1.
    fn way(&self, x: &Uv, half: &Uv) -> Option<Uv> {
        let g = self.two.ders(x)?;
        let d = [times(g.d[0], half[0]), times(g.d[1], half[1]), times(g.d[2], -half[2]), times(g.d[3], -half[3])];
        let det = |a: V, b: V, c: V| dot(a, occt_classify::pieces::vec3::cross(b, c));
        let way = [det(d[1], d[2], d[3]), -det(d[0], d[2], d[3]), det(d[0], d[1], d[3]), -det(d[0], d[1], d[2])];
        let most = way.iter().fold(0.0f64, |m, w| m.max(w.abs()));
        (most > 0.0).then(|| way.map(|w| w / most))
    }

    /// Not beside a border. (There the edges of the one face meet the other, which is looked for by itself.)
    fn is_well_inside(&self, x: &Uv) -> bool {
        let Some(g) = self.two.ders(x) else { return false };
        (0..4).all(|i| {
            let room = (x[i] - self.two.lo[i]).min(self.two.hi[i] - x[i]);
            if self.two.closed[i] {
                return room >= 0.0;
            }
            room * length(g.d[i]) > 10.0 * self.tol
        })
    }

    /// Whether one of the known lines goes through `x`.
    fn is_known(&self, x: &Uv) -> bool {
        let Some(g) = self.two.ders(x) else { return false };
        let at = |x: &Uv| self.two.ders(x).map(|g| g.p);
        for t in &self.tracks {
            // (Which points are near is seen by the parameters: a chord is short beside the surface.)
            for w in t.0.windows(2) {
                let (a, mut b) = (w[0], w[1]);
                for i in 0..4 {
                    if let Some(period) = self.period[i] {
                        b[i] -= ((b[i] - a[i]) / period).round() * period;
                    }
                }
                let near = (0..4).all(|i| {
                    let (low, high) = (a[i].min(b[i]), a[i].max(b[i]));
                    let room = 0.5 * (high - low) + 0.02 * self.two.width(i);
                    let off = |x: f64| x >= low - room && x <= high + room;
                    off(x[i]) || self.period[i].is_some_and(|p| off(x[i] - p) || off(x[i] + p))
                });
                if !near {
                    continue;
                }
                let (Some(p), Some(q)) = (at(&a), at(&b)) else { continue };
                let chord = sub(q, p);
                let size = length(chord);
                if size < 1e-12 {
                    continue;
                }
                let dir = times(chord, 1.0 / size);
                let part = dot(sub(g.p, p), dir) / size;
                if !(-0.05..=1.05).contains(&part) || length(along(sub(g.p, p), -part * size, dir)) > 0.3 * size + 10.0 * self.tol {
                    continue;
                }
                let guess = std::array::from_fn(|i| a[i] + (b[i] - a[i]) * part);
                let Some(y) = self.two.solve(guess, &Fix::Ahead(g.p, dir, 0.0)) else { continue };
                if at(&y).is_some_and(|y| length(sub(y, g.p)) < 2.0 * self.tol + 1e-3 * size.min(1e-3)) {
                    return true;
                }
            }
        }
        false
    }
}

/// Which parameter to cut a piece across: the one it is bent along, if that is what matters.
fn across(node: &Node, piece: &Piece) -> usize {
    piece.across(node, node.off > 0.02 * node.reach)
}

fn solve3(mut m: [[f64; 4]; 3]) -> Option<V> {
    for c in 0..3 {
        let b = (c..3).max_by(|&i, &k| m[i][c].abs().total_cmp(&m[k][c].abs()))?;
        if m[b][c] == 0.0 {
            return None;
        }
        m.swap(b, c);
        let pivot = m[c];
        for (r, row) in m.iter_mut().enumerate() {
            if r != c {
                let f = row[c] / pivot[c];
                for q in c..4 {
                    row[q] -= f * pivot[q];
                }
            }
        }
    }
    Some(std::array::from_fn(|c| m[c][3] / m[c][c]))
}
