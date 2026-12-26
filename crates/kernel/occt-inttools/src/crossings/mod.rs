// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The crossings of two faces that no line passes. Not in OCCT.
//!
//! OCCT follows a crossing line well once it has a point of it. The points come from meshes, from the borders of the
//! faces and from steps of a fixed size, and what lies between them is lost without a word: the boolean builds its result
//! from whole faces. Here both surfaces are cut in pieces, with bounds for how much each is bent, until two pieces are
//! apart, only touch, or cross in one stretch of a line at most. Each such stretch has to have a point of a line that is
//! known. Where it has none the line is followed from there to both ends. What cannot be followed is told.

mod beside;
mod contact;
mod edge;
mod fit;
mod nodes;
mod pair;
mod same;
mod twins;

use std::collections::VecDeque;

use occt_classify::pieces::vec3::{add as sum, along, cross, dot, length, sub, times, V};
use occt_classify::pieces::{Node, Part, Piece};
use occt_geom::geom2d::GeomCurve2d;
use occt_bnd::BndBox;
use occt_brepadaptor::CurveAdaptor;
use occt_geom::{CurveType, GeomAdaptorSurface, GeomCurve, GeomSurface, HSurface, SurfaceType};
use occt_gp::{Pnt, Vec3};
use occt_intss::intpatch::intersection::two::{Fix, Two, Uv};
use occt_intss::intpatch::intersection::trace::End;

use crate::curve::Curve3d;
use crate::error::Result;
use contact::{branches, parting, sides, sides_within};
pub use contact::cross_at;
pub(crate) use edge::places;
pub(crate) use fit::{anew, curve_through, is_exact, laid_anew, off, passes_a_pole, ASTRAY};
pub(crate) use nodes::to_nodes;
use pair::{apart, judge, Verdict};
pub(crate) use same::in_one_place;
use twins::Rect;
pub(crate) use twins::Twins;

/// So many pairs of pieces are looked at. Faces that nearly touch along all of a face have no end of them.
const MOST_PAIRS: usize = 200_000;
/// After so many the distance of the one surface from the other is looked at itself, which takes longer for each pair.
const FEW_PAIRS: usize = 50_000;
/// So many points stand for a known curve, at least.
const POINTS: usize = 40;

/// What the search found besides the known lines.
#[derive(Default)]
pub(crate) struct Lost {
    /// Each by its points, from one end to the other.
    pub lines: Vec<Vec<Uv>>,
    /// Points of lines that could not be followed, with the points that were reached.
    pub stuck: Vec<Vec<Uv>>,
    /// How many pairs of pieces it took, and how many were left when it ended early.
    pub pairs: usize,
    pub left: usize,
    /// Which of the known curves are to go: they are among the lines again, because they were not whole, or run along another one.
    pub gone: Vec<usize>,
    /// Pairs too small to cut that may still cross in any way.
    pub specks: usize,
}

/// What Newton's method says of two pieces that cross in one stretch at most.
enum Found {
    /// A point of the line, well inside both faces.
    Point(Uv),
    /// It runs along a border, where the edges of the one face are looked at with the other.
    Beside,
    /// No point of it was found, which does not say that there is none.
    Nothing,
}

/// The points of a known line, by their parameters on both surfaces.
struct Track(Vec<Uv>);

pub(crate) struct Search<'a> {
    two: &'a Two<'a>,
    period: [Option<f64>; 4],
    tol: f64,
    tracks: Vec<Track>,
    /// The numbers of the known curves that the first tracks are.
    known: Vec<usize>,
    /// Those of them that are no line or circle or the like, but laid through points.
    laid: Vec<usize>,
    lost: Lost,
}

impl<'a> Search<'a> {
    pub fn new(two: &'a Two<'a>, surfaces: [&HSurface; 2], tol: f64) -> Search<'a> {
        let [a, b] = surfaces;
        let of = |s: &HSurface| {
            [s.is_u_periodic().then(|| s.u_period().ok()).flatten(), s.is_v_periodic().then(|| s.v_period().ok()).flatten()]
        };
        let ([a0, a1], [b0, b1]) = (of(a), of(b));
        Search { two, period: [a0, a1, b0, b1], tol, tracks: Vec::new(), known: Vec::new(), laid: Vec::new(), lost: Lost::default() }
    }

    /// A curve that is known already, with its number. No if it is too short to say that the line is known where it is.
    pub fn know(&mut self, number: usize, c: &Curve3d) -> Result<bool> {
        let (Some(c3), Some(p1), Some(p2)) = (c.curve(), c.first_curve2d(), c.second_curve2d()) else { return Ok(true) };
        let (from, to) = (c3.first_parameter(), c3.last_parameter());
        if !is_finite(from) || !is_finite(to) {
            return Ok(true);
        }
        let (start, short) = (c3.d0(from)?, 100.0 * self.tol);
        if start.distance(&c3.d0(to)?) < short && start.distance(&c3.d0(0.5 * (from + to))?) < short {
            return Ok(false);
        }
        // (Where a line turns sharply its curve has many knots.)
        let mut ts: Vec<f64> = (0..=POINTS).map(|i| from + (to - from) * i as f64 / POINTS as f64).collect();
        if let occt_geom::Curve::BSpline(b) = &**c3 {
            let knots = b.knots();
            ts.extend(knots.iter().chain(knots.windows(2).map(|w| 0.5 * (w[0] + w[1])).collect::<Vec<_>>().iter()));
            ts.retain(|t| *t >= from && *t <= to);
            ts.sort_by(f64::total_cmp);
            // (The same place but for rounding says nothing of where the curve comes from.)
            ts.dedup_by(|t, before| *t - *before < 1e-9 * (to - from));
        }
        let count = ts.len() - 1;
        let mut at = Vec::with_capacity(count + 1);
        for t in ts {
            let (a, b) = (p1.d0(t)?, p2.d0(t)?);
            at.push(self.home([a.x(), a.y(), b.x(), b.y()]));
        }
        // An end on a seam lies on that side of it from which the curve comes.
        for (end, beside) in [(0, 1), (count, count - 1)] {
            for i in 0..4 {
                if let Some(period) = self.period[i] {
                    at[end][i] -= ((at[end][i] - at[beside][i]) / period).round() * period;
                }
            }
        }
        self.tracks.push(Track(at));
        self.known.push(number);
        if matches!(**c3, occt_geom::Curve::BSpline(_)) {
            self.laid.push(number);
        }
        Ok(true)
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

    /// The largest halves of a piece that is not cut any more.
    fn least(&self) -> f64 {
        (20.0 * self.tol).max(1e-5)
    }

    /// Two surfaces that lie in one place but for a hair.
    fn look_at_twins(&mut self, twins: &Twins) {
        let mut queue: VecDeque<Rect> = twins.rects(self.two, self.tol).into();
        while let Some(r) = queue.pop_front() {
            occt_parallel::tick();
            if self.lost.pairs >= MOST_PAIRS {
                self.lost.left = queue.len() + 1;
                return;
            }
            self.lost.pairs += 1;
            let small = twins.size(&r) < self.least();
            let across = match twins.judge(&r, self.tol) {
                Verdict::Apart | Verdict::Contact => continue,
                Verdict::Single(_) => {
                    let (middle, half) = twins.place(&r, self.two);
                    if self.look(&middle, &half) || small {
                        continue;
                    }
                    usize::from(r.half[1] > r.half[0])
                }
                Verdict::Open(_) if small => {
                    self.lost.specks += 1;
                    continue;
                }
                Verdict::Open(cut) => cut.map_or(0, |(_, across)| across),
            };
            for side in [-0.5, 0.5] {
                let mut part = r;
                part.half[across] *= 0.5;
                part.middle[across] += side * r.half[across];
                queue.push_back(part);
            }
        }
    }

    /// `parts`: the pieces of both. None if all of the first surface has its twin.
    pub fn run(mut self, parts: Option<[&Part; 2]>, twins: Option<&Twins>) -> Result<Lost> {
        self.once();
        if let Some(twins) = twins {
            self.look_at_twins(twins);
        }
        if let Some([a, b]) = parts.filter(|_| self.lost.left == 0) {
            self.look_at_pieces(a, b)?;
        }
        self.drop_doubles();
        self.drop_loose();
        self.go_on();
        self.at_touches();
        self.over_seams();
        // (Where a line touches a seam it goes on over it by nothing.)
        let short = 10.0 * self.tol;
        let two = self.two;
        self.lost.lines.retain(|at| at.windows(2).any(|w| match (two.ders(&w[0]), two.ders(&w[1])) {
            (Some(a), Some(b)) => length(sub(a.p, b.p)) > short,
            _ => true,
        }));
        Ok(self.lost)
    }

    /// First with the bounds of both pieces alone. If that does not end, with the distance of the one from the other, too.
    fn look_at_pieces(&mut self, a: &Part, b: &Part) -> Result<()> {
        if !self.look_through(a, b, false)? {
            let before = std::mem::take(&mut self.lost.pairs);
            self.lost.specks = 0;
            self.look_through(a, b, true)?;
            self.lost.pairs += before;
        }
        Ok(())
    }

    /// Whether it came to its end.
    fn look_through(&mut self, a: &Part, b: &Part, beside: bool) -> Result<bool> {
        let mut queue: VecDeque<(&Node, &Node)> = VecDeque::new();
        for p in a.pieces(0)? {
            queue.extend(b.pieces(0)?.iter().map(|q| (p, q)));
        }
        let least = self.least();
        while let Some((p, q)) = queue.pop_front() {
            occt_parallel::tick();
            if self.lost.pairs >= if beside { MOST_PAIRS } else { FEW_PAIRS } {
                self.lost.left = if beside { queue.len() + 1 } else { 0 };
                return Ok(false);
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
            let small = p.reach < least && q.reach < least;
            let mut verdict = judge((p, pp), (q, qq), self.tol);
            if beside && matches!(verdict, Verdict::Open(_)) {
                verdict = beside::judge((a, p, pp), (b, q, qq), self.tol).unwrap_or(verdict);
            }
            match verdict {
                Verdict::Apart | Verdict::Contact => {}
                Verdict::Single(_) if self.look_at(pp, qq) || small => {}
                Verdict::Open(_) if small => self.lost.specks += 1,
                verdict => {
                    let (first, across) = match verdict {
                        _ if tips_meet((p, pp), (q, qq)) => {
                            let first = p.reach >= q.reach;
                            (first, if first { tip(p, pp) } else { tip(q, qq) }.map_or(0, |(across, _)| across))
                        }
                        Verdict::Open(Some(cut)) | Verdict::Single(Some(cut)) => cut,
                        // The one that is bent more, unless it is much smaller already.
                        _ => {
                            let first = if p.reach > 4.0 * q.reach {
                                p.off > 0.0 || q.off == 0.0
                            } else if q.reach > 4.0 * p.reach {
                                !(q.off > 0.0 || p.off == 0.0)
                            } else {
                                p.off >= q.off
                            };
                            (first, if first { across(p, pp) } else { across(q, qq) })
                        }
                    };
                    if first {
                        queue.extend(a.below(p, across)?.iter().map(|x| (x, q)));
                    } else {
                        queue.extend(b.below(q, across)?.iter().map(|x| (p, x)));
                    }
                }
            }
        }
        Ok(true)
    }

    /// OCCT may walk round a loop again and again, or give a part of a line a second time: such a known curve is dropped.
    fn once(&mut self) {
        let mut k = 0;
        while k < self.tracks.len() {
            occt_parallel::tick();
            let track = self.tracks.remove(k);
            let (at, middle) = (&track.0, track.0.len() / 2);
            let again = self.runs_through(&track, &at[middle]).any(|n| n + 2 < middle || n > middle + 1);
            let inner = at.get(1..at.len() - 1).filter(|_| at.len() > 2);
            if again || self.is_known(&at[middle]) && inner.is_some_and(|at| at.iter().all(|x| self.is_known(x))) {
                self.lost.gone.push(self.known.remove(k));
            } else {
                self.tracks.insert(k, track);
                k += 1;
            }
        }
    }

    /// Where the surfaces only touch, a line may lie anywhere between the places where they come apart, and OCCT finds some
    /// twice: once along a seam, and once by its steps. The faces between the two would be slivers. One of them goes, first
    /// the one that was laid through points.
    fn drop_doubles(&mut self) {
        for laid in [true, false] {
            for k in (0..self.known.len()).rev().filter(|&k| self.laid.contains(&self.known[k]) == laid).collect::<Vec<_>>() {
                occt_parallel::tick();
                let track = self.tracks.remove(k);
                let last = track.0.len() - 1;
                let nine: [&Uv; 9] = std::array::from_fn(|i| &track.0[last * i / 8]);
                // (How far they are together is not seen at an end that lies on a border.)
                let together = nine[1..8].iter().try_fold(f64::INFINITY, |least, x| match parting(self.two, self.tol, x, 1e4) {
                    Some([Some((a, near)), Some((b, far))]) if a == b => Some(least.min(near).min(far)),
                    _ => None,
                });
                let goes_by = |x: &Uv, aside: f64| self.tracks.iter().any(|t| self.runs_beside(t, x, aside).next().is_some());
                if together.is_some_and(|aside| nine.iter().all(|x| goes_by(x, aside))) {
                    self.lost.gone.push(self.known.remove(k));
                } else {
                    self.tracks.insert(k, track);
                }
            }
        }
    }

    /// Whether `x` is on the border of a face in this direction, or nearer to it than `near`.
    fn is_at_border(&self, x: &Uv, i: usize, near: f64) -> bool {
        let room = (x[i] - self.two.lo[i]).min(self.two.hi[i] - x[i]);
        room < 1e-6 * self.two.width(i) || self.two.ders(x).is_some_and(|g| room * length(g.d[i]) < near)
    }

    /// Of a line where the surfaces only touch OCCT finds a stretch here and there, by the last digits. One that ends within
    /// both faces, where nothing goes on, is the border of nothing: it goes, and then what went on from it alone. So does one
    /// that comes back to where it began, but beside its own begin: that would be two corners, with no line between them.
    fn drop_loose(&mut self) {
        let near = 100.0 * self.tol;
        // The known lines along which the surfaces only touch, with their ends that lie on no border. A seam is none.
        let mut touching: Vec<(usize, [Option<V>; 2])> = Vec::new();
        let mut places: Vec<Option<[V; 2]>> = Vec::new();
        for (k, t) in self.tracks.iter().enumerate() {
            let place = |x: Option<&Uv>| x.and_then(|x| self.two.ders(x)).map(|g| g.p);
            let ends = place(t.0.first()).zip(place(t.0.last()));
            places.push(ends.map(|(p, q)| [p, q]));
            let Some((p, q)) = ends.filter(|(p, q)| k < self.known.len() && length(sub(*p, *q)) > self.tol) else { continue };
            let (at, last) = (&t.0, t.0.len() - 1);
            // (It may be no more than that in its middle, where two lines nearly meet.)
            if last == 0 || !(1..8).all(|i| self.is_contact(&at[(last * i).div_ceil(8)])) {
                continue;
            }
            // (Where they touch in a point alone it is a small loop, which may just not close: the surfaces do not come
            // apart within it. A long line round a drum may just not close, too.)
            let far = at.iter().filter_map(|x| Some(length(sub(place(Some(x))?, p)))).fold(0.0, f64::max);
            let is_open = length(sub(p, q)) > 0.5 * self.size(at);
            let ends = [(at[0], p), (at[last], q)].map(|(x, p)| {
                let on_border = (0..4).any(|i| !self.two.closed[i] && self.is_at_border(&x, i, near));
                let opens = || matches!(sides_within(self.two, 10.0 * self.tol, &x, 0.5 * far), Some([Some(_), Some(_)]));
                (!on_border && self.is_contact(&x) && (is_open || opens())).then_some(p)
            });
            touching.push((k, ends));
        }
        loop {
            occt_parallel::tick();
            let goes_on = |k: usize, p: V| {
                places.iter().enumerate().any(|(n, ends)| n != k && ends.iter().flatten().any(|q| length(sub(*q, p)) < near))
            };
            let loose = touching.iter().position(|(k, ends)| ends.iter().flatten().any(|p| !goes_on(*k, *p)));
            let Some(n) = loose else { return };
            let (k, _) = touching.swap_remove(n);
            places[k] = None;
            self.lost.gone.push(self.known[k]);
        }
    }

    /// Known lines that end inside both faces, where no other line begins and the surfaces do not touch, are followed on.
    fn go_on(&mut self) {
        let place = |x: &Uv| self.two.ders(x).map(|g| g.p);
        let ends_of = |t: &Track| Some([*t.0.first()?, *t.0.last()?]);
        // (So near to a border or to another end a line is not short of anything.)
        let near = 100.0 * self.tol;
        let mut ends: Vec<(usize, Uv, V)> = Vec::new();
        for (k, t) in self.tracks.iter().enumerate() {
            for x in ends_of(t).into_iter().flatten() {
                ends.extend(place(&x).map(|p| (k, x, p)));
            }
        }
        let mut more = Vec::new();
        let mut loops = Vec::new();
        for (k, t) in self.tracks.iter().enumerate().filter(|(_, t)| t.0.len() > 1) {
            let at = &t.0;
            let last = at.len() - 1;
            let Some(gap) = place(&at[0]).zip(place(&at[last])).map(|(p, q)| length(sub(p, q))) else { continue };
            if gap < near {
                // A loop that does not quite close: its two ends would be two corners.
                let inside = (0..4).all(|i| (at[0][i] - at[last][i]).abs() < 1e-3 * self.two.width(i));
                if let Some(number) = self.known.get(k).filter(|_| gap > 0.1 * self.tol && inside) {
                    let on = self.nearest(&at[0], &self.two.step(), &at[0]).and_then(|x| self.two.trace(&x));
                    if let Some(t) = on.filter(|t| t.ends == [End::Closed; 2]) {
                        loops.push((k, *number, t.at));
                    }
                }
                continue;
            }
            for (x, beside) in [(at[0], at[1]), (at[last], at[last - 1])] {
                let Some(g) = self.two.ders(&x) else { continue };
                let goes_on = |(n, _, p): &(usize, Uv, V)| *n != k && length(sub(*p, g.p)) < near;
                if (0..4).any(|i| self.is_at_border(&x, i, near)) || ends.iter().any(goes_on) {
                    continue;
                }
                if self.is_contact(&at[last / 2]) && self.is_contact(&x) {
                    continue;
                }
                let Some((mut on, end)) = self.two.follow(&x, &beside) else { continue };
                while let Some((n, y)) = self.first_met(&on, &ends) {
                    occt_parallel::tick();
                    let rest: Vec<Uv> = std::iter::once(y).chain(on.drain(n + 1..)).collect();
                    on.push(y);
                    more.push((std::mem::replace(&mut on, rest), true));
                    // Beyond that end it is the other line, or one that nobody knows, where lines cross each other.
                    if self.is_known(&on[on.len() / 2]) || self.size(&on) < near {
                        on.clear();
                    }
                }
                more.push((on, end != End::Lost));
            }
        }
        for (k, number, at) in loops {
            self.lost.gone.push(number);
            self.lost.lines.push(at.clone());
            self.tracks[k] = Track(at);
        }
        for (on, whole) in more.into_iter().filter(|(on, _)| on.len() > 1) {
            if whole { &mut self.lost.lines } else { &mut self.lost.stuck }.push(on.clone());
            self.tracks.push(Track(on));
        }
    }

    /// Where a line ends inside both faces because the surfaces touch there, another line goes through that place, or the
    /// same one goes on. A short one may have been too near to both surfaces to be found by the pieces.
    fn at_touches(&mut self) {
        let mut ends: Vec<Uv> = Vec::new();
        for x in self.tracks.iter().flat_map(|t| t.0.first().into_iter().chain(t.0.last())) {
            let is_new = |y: &Uv| !(0..4).all(|i| (x[i] - y[i]).abs() < 1e-6 * self.two.width(i));
            if self.is_well_inside(x) && ends.iter().all(is_new) {
                ends.push(*x);
            }
        }
        for x in ends {
            for y in branches(self.two, self.tol, &x).into_iter().flatten() {
                let is_inside = (0..4).all(|i| y[i] >= self.two.lo[i] && y[i] <= self.two.hi[i]);
                if !is_inside || self.is_known(&y) {
                    continue;
                }
                let Some(t) = self.two.trace(&y).filter(|t| t.at.len() > 1 && !t.ends.contains(&End::Lost)) else { continue };
                if self.is_contact(&t.at[t.at.len() / 2]) {
                    continue;
                }
                self.lost.lines.push(t.at.clone());
                self.tracks.push(Track(t.at));
            }
        }
    }

    /// How long the straight steps between the points of a line are together.
    fn size(&self, line: &[Uv]) -> f64 {
        let places: Vec<V> = line.iter().filter_map(|x| self.two.ders(x).map(|g| g.p)).collect();
        places.windows(2).map(|w| length(sub(w[1], w[0]))).sum()
    }

    /// The first of the `ends` that `line` runs over, and after which of its points.
    fn first_met(&self, line: &[Uv], ends: &[(usize, Uv, V)]) -> Option<(usize, Uv)> {
        let places: Vec<V> = line.iter().map_while(|x| self.two.ders(x).map(|g| g.p)).collect();
        for (n, w) in places.windows(2).enumerate() {
            let way = sub(w[1], w[0]);
            let size = length(way);
            let over = |p: &V| {
                let to = sub(*p, w[0]);
                let part = dot(to, way) / (size * size);
                let aside = length(along(to, -part, way));
                let begins = n == 0 && part * size < 100.0 * self.tol;
                (!begins && part > 0.0 && part <= 1.0 && aside < 0.1 * size + 10.0 * self.tol).then_some(part)
            };
            let met = ends.iter().filter_map(|(_, x, p)| over(p).map(|part| (part, *x)));
            // (Points with other parameters lie on another sheet of the same surface.)
            let beside = |x: &Uv| (0..4).all(|i| (x[i] - line[n][i]).abs() <= 2.0 * (line[n + 1][i] - line[n][i]).abs() + 1e-3 * self.two.width(i));
            if let Some((_, x)) = met.filter(|(_, x)| beside(x)).min_by(|a, b| a.0.total_cmp(&b.0)) {
                return Some((n, x));
            }
        }
        None
    }

    /// Lines that end on the seam of a surface go on from its other side. A piece there may be too short to have a pair of
    /// pieces of its own.
    fn over_seams(&mut self) {
        let mut next = 0;
        // Where a line goes over a seam and comes back at once: no step from there stays on that side.
        let mut turns: Vec<(usize, Uv)> = Vec::new();
        while next < self.tracks.len() && next < 1000 {
            occt_parallel::tick();
            let at = &self.tracks[next].0;
            next += 1;
            let count = at.len();
            // (A stretch of a line where the surfaces only touch goes on nowhere.)
            if count < 2 || self.two.same(&at[0], &at[count - 1]) || self.is_contact(&at[count / 2]) {
                continue;
            }
            for (x, beside) in [(at[0], at[1]), (at[count - 1], at[count - 2])] {
                let Some(over) = self.two.over_seam(&x, &beside) else { continue };
                let ends = self.tracks.iter().flat_map(|t| t.0.first().into_iter().chain(t.0.last()));
                // (A curve on a surface may be off by as much as mend_curves lets pass.)
                let same = |e: &Uv, i: usize| {
                    let (off, room) = (e[i] - over[i], 1e-4 * self.two.width(i));
                    // (A line that runs along a seam may be on either side of it.)
                    let along = (beside[i] - x[i]).abs() < 1e-7 * self.two.width(i);
                    off.abs() <= room || along && self.period[i].is_some_and(|p| (off.abs() - p).abs() <= room)
                };
                if ends.into_iter().any(|e| (0..4).all(|i| same(e, i))) {
                    continue;
                }
                let Some(i) = (0..4).find(|&i| over[i] != x[i]) else { continue };
                let Some(mut on) = self.two.solve(over, &Fix::Param(i, over[i])) else { continue };
                on[i] = over[i];
                let Some(t) = self.two.trace(&on).filter(|t| t.at.len() > 1 && !t.ends.contains(&End::Lost)) else {
                    let back = turns.iter().position(|(k, from)| *k == i && from[i] == on[i] && self.turn(from, &on).is_some());
                    if let Some(at) = back.and_then(|n| self.turn(&turns.swap_remove(n).1, &on)) {
                        self.lost.lines.push(at.clone());
                        self.tracks.push(Track(at));
                    } else {
                        turns.push((i, on));
                    }
                    continue;
                };
                self.lost.lines.push(t.at.clone());
                self.tracks.push(Track(t.at));
                break;
            }
        }
    }

    /// The short line from `a` to `b`, two places on a seam, if its middle lies inside both faces.
    fn turn(&self, a: &Uv, b: &Uv) -> Option<Vec<Uv>> {
        let (p, q) = (self.two.ders(a)?.p, self.two.ders(b)?.p);
        let (chord, half) = (sub(q, p), std::array::from_fn(|i| 0.5 * (a[i] + b[i])));
        let size = length(chord);
        let middle = self.two.solve(half, &Fix::Ahead(times(sum(p, q), 0.5), times(chord, 1.0 / size), 0.0))?;
        let is_inside = (0..4).all(|i| middle[i] >= self.two.lo[i] && middle[i] <= self.two.hi[i]);
        let is_beside = length(sub(self.two.ders(&middle)?.p, p)) < size;
        (is_inside && is_beside).then(|| vec![*a, middle, *b])
    }

    /// Two pieces that cross in one stretch at most. Whether that is known now.
    fn look_at(&mut self, a: &Piece, b: &Piece) -> bool {
        self.look(&[a.middle[0], a.middle[1], b.middle[0], b.middle[1]], &[a.half[0], a.half[1], b.half[0], b.half[1]])
    }

    /// The same for the pieces with these middles and halves.
    fn look(&mut self, middle: &Uv, half: &Uv) -> bool {
        let within = |x: &Uv| (0..4).all(|i| (x[i] - middle[i]).abs() <= half[i] * 1.000001);
        if self.tracks.iter().any(|t| t.0.iter().any(within)) {
            return true;
        }
        let x = match self.inside(middle, half) {
            Found::Point(x) => x,
            Found::Beside => return true,
            Found::Nothing => return false,
        };
        if !self.is_known(&x) && !self.is_contact(&x) {
            let traced = self.two.trace(&x);
            let whole = traced.as_ref().is_some_and(|t| !t.ends.contains(&End::Lost));
            let at = traced.map_or_else(|| vec![x], |t| t.at);
            if whole { &mut self.lost.lines } else { &mut self.lost.stuck }.push(at.clone());
            self.tracks.push(Track(at));
        }
        true
    }

    /// Whether the faces only touch where they seem to cross in `x`: the first is above the second on both sides of the line,
    /// or nowhere farther from it than the tolerance on one of them.
    fn is_contact(&self, x: &Uv) -> bool {
        match sides(self.two, self.tol, x) {
            Some([Some(a), Some(b)]) => a == b,
            Some(_) => true,
            None => false,
        }
    }

    /// A point of the line that crosses the two pieces, well inside both faces.
    fn inside(&self, middle: &Uv, half: &Uv) -> Found {
        let Some(mut on) = self.nearest(middle, half, middle) else { return Found::Nothing };
        // The stretch inside the faces may be a thousand times shorter than the pieces: then it is found step by step.
        for round in 0..6 {
            let (Some(way), Some(g)) = (self.way(&on, half), self.two.ders(&on)) else { return Found::Nothing };
            // How far it stays in both pieces, in the units of their halves, and how far in both faces.
            let (mut from, mut to) = (f64::NEG_INFINITY, f64::INFINITY);
            let (mut first, mut last) = (from, to);
            for i in 0..4 {
                let at = (on[i] - middle[i]) / half[i];
                if way[i].abs() < 1e-12 {
                    if at.abs() > 1.05 {
                        return Found::Nothing;
                    }
                    continue;
                }
                let part = |x: f64| (x - at) / way[i];
                let (x, y) = (part(-1.05), part(1.05));
                (from, to) = (from.max(x.min(y)), to.min(x.max(y)));
                if !self.two.closed[i] {
                    let room = 20.0 * self.tol / length(g.d[i]).max(1e-300);
                    let part = |x: f64| part((x - middle[i]) / half[i]);
                    let (x, y) = (part(self.two.lo[i] + room), part(self.two.hi[i] - room));
                    (first, last) = (first.max(x.min(y)), last.min(x.max(y)));
                }
            }
            if round == 0 && from >= to {
                return Found::Nothing;
            }
            // (Along a border the stretch inside begins anywhere, but the pieces end.)
            let (first, last) = (first.clamp(from.min(to), to.max(from)), last.clamp(from.min(to), to.max(from)));
            let mut next = None;
            for w in [0.5, 0.15, 0.85] {
                let s = first + (last - first) * w;
                let guess = std::array::from_fn(|i| on[i] + way[i] * half[i] * s);
                let Some(x) = self.nearest(&guess, half, middle) else { return Found::Nothing };
                if self.is_well_inside(&x) {
                    return Found::Point(x);
                }
                next = next.or(Some(x));
                // (Where the two borders leave no stretch, the place between them is the nearest to one.)
                if first >= last {
                    break;
                }
            }
            on = next.unwrap_or(on);
        }
        Found::Beside
    }

    /// The point on both surfaces that is nearest to `x`, measured in halves of the pieces.
    fn nearest(&self, x: &Uv, half: &Uv, middle: &Uv) -> Option<Uv> {
        let mut x = self.two.guide.and_then(|g| g.near(x, None)).unwrap_or(*x);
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
        let det = |a: V, b: V, c: V| dot(a, cross(b, c));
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
        self.tracks.iter().any(|t| self.runs_through(t, x).next().is_some())
    }

    /// The numbers of the steps of a line that go through `x`.
    fn runs_through<'b>(&'b self, t: &'b Track, x: &'b Uv) -> impl Iterator<Item = usize> + 'b {
        self.runs_beside(t, x, 0.0)
    }

    /// The same for those that go by it no farther than `aside`.
    fn runs_beside<'b>(&'b self, t: &'b Track, x: &'b Uv, aside: f64) -> impl Iterator<Item = usize> + 'b {
        let at = |x: &Uv| self.two.ders(x).map(|g| g.p);
        let place = at(x);
        let goes = move |n: usize, w: &[Uv]| -> Option<bool> {
            let (a, mut b, here) = (w[0], w[1], place?);
            for i in 0..4 {
                if let Some(period) = self.period[i] {
                    b[i] -= ((b[i] - a[i]) / period).round() * period;
                }
            }
            // (Which points are near is seen by the parameters: a chord is short beside the surface.)
            let near = (0..4).all(|i| {
                let (low, high) = (a[i].min(b[i]), a[i].max(b[i]));
                let room = 0.5 * (high - low) + 0.02 * self.two.width(i);
                let off = |x: f64| x >= low - room && x <= high + room;
                let round = self.period[i].or_else(|| self.two.closed[i].then(|| self.two.width(i)));
                off(x[i]) || round.is_some_and(|p| off(x[i] - p) || off(x[i] + p))
            });
            if !near {
                return None;
            }
            let p = at(&a)?;
            let chord = sub(at(&b)?, p);
            let size = length(chord);
            if size < 1e-12 {
                return None;
            }
            let dir = times(chord, 1.0 / size);
            let part = dot(sub(here, p), dir) / size;
            // (Beyond its ends a line is not known.)
            let beyond = |is_end: bool| if is_end { ((10.0 * self.tol).max(aside) / size).min(0.05) } else { 0.05 };
            let ends = -beyond(n == 0)..=1.0 + beyond(n + 2 == t.0.len());
            let off = length(along(sub(here, p), -part * size, dir));
            if !ends.contains(&part) || off > 0.3 * size + (10.0 * self.tol).max(aside) {
                return None;
            }
            let guess = std::array::from_fn(|i| a[i] + (b[i] - a[i]) * part);
            let Some(y) = self.two.solve(guess, &Fix::Ahead(here, dir, 0.0)).and_then(|y| at(&y)) else {
                // (There may be none beside a seam where a surface ends.)
                return Some(off < aside);
            };
            Some(length(sub(y, here)) < (2.0 * self.tol + 1e-3 * size.min(1e-3)).max(aside))
        };
        t.0.windows(2).enumerate().filter(move |(n, w)| goes(*n, w) == Some(true)).map(|(n, _)| n)
    }
}

/// How much of a surface is searched.
pub(crate) enum Cut {
    Whole,
    /// It has no end, and beyond this part it is outside of the box of the other face.
    Part(GeomAdaptorSurface),
}

/// `h` as far as `other` reaches. None where both have no end, or where that is not known for such a surface.
pub(crate) fn cut_to(h: &GeomAdaptorSurface, other: &BndBox) -> Result<Option<Cut>> {
    let (u0, u1, v0, v1) = h.bounds();
    let old = [[u0, u1], [v0, v1]];
    let ends = |i: usize| old[i].iter().all(|x| is_finite(*x));
    if ends(0) && ends(1) {
        return Ok(Some(Cut::Whole));
    }
    let Some(s) = h.surface() else { return Ok(None) };
    let Some(corners) = corners(other) else { return Ok(None) };
    // The first derivatives of a plane, and that of a straight line along `v`, are the same everywhere.
    let at = [0, 1].map(|i| if ends(i) { old[i][0] } else { 0.0 });
    let g = s.d1(at[0], at[1])?;
    let straight = match h.get_type() {
        SurfaceType::Plane => true,
        SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::SurfaceOfExtrusion => ends(0),
        _ => false,
    };
    if !straight {
        return Ok(None);
    }
    let mut range = old;
    for i in (0..2).filter(|&i| !ends(i)) {
        let d = [g.d1u, g.d1v][i];
        // For a round surface the way along its axis: its lines may lean.
        let (way, from) = match (h.get_type(), i) {
            (SurfaceType::Cone, 1) => {
                let c = h.cone()?;
                (Vec3::from_dir(c.axis().direction()).multiplied(1.0 / c.semi_angle().cos()), *c.location())
            }
            _ => (d.multiplied(1.0 / d.square_magnitude()), g.p),
        };
        // (The point on an extrusion that moves the least may lie anywhere along its curve.)
        let [low, high] = along_line(&from, &way, &corners);
        range[i] = [old[i][0].max(low), old[i][1].min(high)];
        if range[i][0] >= range[i][1] {
            range[i] = [low, high];
        }
    }
    let [[u0, u1], [v0, v1]] = range;
    Ok(Some(Cut::Part(GeomAdaptorSurface::with_bounds(s, u0, u1, v0, v1, 0.0, 0.0)?)))
}

/// The part of an edge without an end that a box reaches, by its parameters. None for one that is no straight line, or where
/// the box has no end either.
pub(crate) fn cut_line(c: &CurveAdaptor, range: [f64; 2], other: &BndBox) -> Result<Option<[f64; 2]>> {
    let Some(corners) = corners(other).filter(|_| c.get_type() == CurveType::Line) else { return Ok(None) };
    let line = c.line()?;
    let [low, high] = along_line(line.location(), &Vec3::from_dir(line.direction()), &corners);
    let (from, to) = (range[0].max(low), range[1].min(high));
    Ok(Some(if from < to { [from, to] } else { [low, high] }))
}

/// The corners of a box. None if it has no end.
fn corners(b: &BndBox) -> Option<[Pnt; 8]> {
    let (x0, y0, z0, x1, y1, z1) = b.get().ok().filter(|_| !b.is_open())?;
    let pick = |on: bool, a: f64, b: f64| if on { b } else { a };
    Some(std::array::from_fn(|n| Pnt::new(pick(n & 1 > 0, x0, x1), pick(n & 2 > 0, y0, y1), pick(n & 4 > 0, z0, z1))))
}

/// From where to where `points` lie along a way, with some room.
fn along_line(from: &Pnt, way: &Vec3, points: &[Pnt]) -> [f64; 2] {
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in points {
        let t = Vec3::from_points(from, p).dot(way);
        (low, high) = (low.min(t), high.max(t));
    }
    let room = 0.01 * (high - low) + 1.0;
    [low - room, high + room]
}

pub(crate) fn is_finite(x: f64) -> bool {
    x.abs() < 1e50
}

/// Which parameter to cut a piece across: the one it is bent along, if that is what matters.
fn across(node: &Node, piece: &Piece) -> usize {
    piece.across(node, node.off > 0.02 * node.reach)
}

/// Whether the points in which both pieces end are in one place, for their size. Cuts through such a point leave pieces that
/// meet there again, twice as many each time: only cuts round it part them.
fn tips_meet(a: (&Node, &Piece), b: (&Node, &Piece)) -> bool {
    tip(a.0, a.1).zip(tip(b.0, b.1)).is_some_and(|((_, p), (_, q))| length(sub(p, q)) < 0.1 * a.0.reach.min(b.0.reach))
}

/// Where a whole side of a piece is one point, as at the tip of a cone: the parameter that leads there, and the point.
fn tip(node: &Node, piece: &Piece) -> Option<(usize, V)> {
    let [uu, uv, vv] = piece.second;
    let sides = [(0, 1, vv), (0, 1, vv), (1, 0, uu), (1, 0, uu)].into_iter().zip([-1.0, 1.0, -1.0, 1.0]);
    sides.filter(|_| node.count > 1).find_map(|((k, to, bend), s)| {
        let wide = length(node.axes[k]);
        let point = along(along(node.centre, s, node.axes[to]), 0.5, bend);
        (length(along(node.axes[k], s, uv)) < 1e-6 * wide).then_some((to, point))
    })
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
