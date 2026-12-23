//! The union of filled areas as areas that are apart, every edge exact.
//!
//! The outline of the union consists of the parts of the given outlines with something filled on
//! one side only. Where that changes, another outline crosses or touches; those places are found by
//! halving, and the part between two of them is again a line, an arc or a Bézier curve. The parts
//! must join up to closed loops, which they do only when none was missed: a union that does not
//! close is an error, never a wrong outline.

use std::cell::Cell;

use super::outline::{Curve, Edge};
use super::{Area, Bounds, Loop, LoopVertex};
use crate::geom::{GeometryError, GeometryResult};

type Point = (f64, f64);

/// How far (mm) beside an outline its two sides are looked at: outlines closer than this are one.
const ASIDE: f64 = 1e-10;

/// How many pairs of pieces of two stretches are followed at once, first and when the union does
/// not close. Two outlines that cross need a few. Two that run along each other for a while are cut
/// no finer than this allows, and what they do between two cuts is not seen.
const PAIRS: usize = 1 << 10;
const MORE_PAIRS: usize = 1 << 14;

/// How often a stretch is cut in half at most: to a millionth of it.
const HALVINGS: usize = 20;

/// The largest gap (mm) between two stretches that join: outlines that cross at a small angle are
/// closer than [`ASIDE`] for a while.
const JOIN: f64 = 1e-4;

/// Points this close (mm) are one corner: an edge this short is left out, and so is a loop this
/// narrow. Outlines that nearly coincide leave such edges and loops where they cross, and the
/// kernel's booleans fail on them (seen up to 3e-5 mm).
pub(super) const CORNER: f64 = 5e-5;

/// Outlines this close (mm) touch: ten times what the kernel tells apart.
pub(super) const TOUCH: f64 = 1e-6;

/// The largest number of steps for one text (a step compares a stretch with a point or with another
/// stretch): several seconds. A letter of a font takes some 50,000, one with many edges ten times that.
const MAX_STEPS: usize = 2_000_000_000;

/// No outline goes on at this point.
fn open_at((x, y): Point) -> GeometryError {
    GeometryError::new(format!(
        "the outlines touch or cross near ({x:.4}, {y:.4}) mm in a way that leaves no closed outline"
    ))
}

/// The union of `areas` (what winds about a point at all is filled), apart from each other, in the
/// order of the outlines they start with. Parts that meet in a single point stay apart.
pub(super) fn union(areas: &[Area], steps: &Steps) -> GeometryResult<Vec<Area>> {
    filled(&areas.iter().map(Region::new).collect::<Vec<_>>(), steps)
}

/// What `contours` wind about when all of them are counted together, each with its direction: the
/// nonzero rule of font outlines. They may cross themselves and each other. The areas come as
/// those of a [`union`].
pub(super) fn wound(contours: &[Loop], steps: &Steps) -> GeometryResult<Vec<Area>> {
    let regions: Vec<Region> = contours
        .iter()
        .map(|c| Region::of(std::iter::once(c), c.bounds(), Counts::Turns))
        .collect();
    filled(&regions, steps)
}

/// The areas where the counts of `regions` do not add up to zero.
fn filled(regions: &[Region], steps: &Steps) -> GeometryResult<Vec<Area>> {
    let near: Vec<Vec<usize>> = (0..regions.len())
        .map(|i| {
            steps.take(regions.len())?;
            Ok((0..regions.len())
                .filter(|&j| regions[i].bounds.meets(&regions[j].bounds, ASIDE))
                .collect())
        })
        .collect::<GeometryResult<_>>()?;
    let outline = |pairs| {
        let mut parts = Vec::new();
        for (i, near) in near.iter().enumerate() {
            parts.extend(visible(regions, i, near, pairs, steps)?);
        }
        joined(parts)
    };
    nested(outline(PAIRS).or_else(|_| outline(MORE_PAIRS))?, steps)
}

/// Whether the outlines of two areas that share nothing come within [`TOUCH`] of each other: in a
/// point, or along a narrow gap. A little further apart may count too.
pub(super) fn touch(a: &Area, b: &Area, steps: &Steps) -> GeometryResult<bool> {
    if !a.outer.bounds().meets(&b.outer.bounds(), TOUCH) {
        return Ok(false);
    }
    let (a, b) = (Region::new(a), Region::new(b));
    steps.take(a.stretches.len() * b.stretches.len())?;
    for s in &a.stretches {
        for other in &b.stretches {
            let (s, other) = ((&a.curves[s.curve], s), (&b.curves[other.curve], other));
            if s.1.bounds().meets(&other.1.bounds(), TOUCH)
                && !meetings(s, other, TOUCH, PAIRS, steps)?.is_empty()
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// A closed outline that can be asked for points.
pub(super) struct Outline(Region);

impl Outline {
    pub(super) fn new(outer: Loop) -> Outline {
        Outline(Region::new(&Area {
            outer,
            holes: Vec::new(),
        }))
    }

    /// Whether `p` lies inside the outline or within `gap` of it. From an edge it may lie a
    /// thousandth of the edge further away.
    pub(super) fn holds(&self, p: Point, gap: f64, steps: &Steps) -> GeometryResult<bool> {
        if !self.0.bounds.meets(&Bounds::of(p), gap) {
            return Ok(false);
        }
        let inside = self.0.holds(p, steps);
        // An error where the walk took the last step.
        steps.take(0)?;
        if inside {
            return Ok(true);
        }
        let point = Curve::new(p, Edge::Line, p);
        let here = Stretch {
            curve: 0,
            from: (0.0, p),
            to: (1.0, p),
        };
        for s in &self.0.stretches {
            if s.bounds().meets(&here.bounds(), gap)
                && !meetings(
                    (&self.0.curves[s.curve], s),
                    (&point, &here),
                    gap,
                    PAIRS,
                    steps,
                )?
                .is_empty()
            {
                return Ok(true);
            }
        }
        Ok(false)
    }
}

/// The steps left for a text.
pub(super) struct Steps(Cell<usize>);

impl Steps {
    pub(super) fn new() -> Steps {
        Steps::paid(MAX_STEPS)
    }

    /// `n` steps, for work that is paid for in advance.
    pub(super) fn paid(n: usize) -> Steps {
        Steps(Cell::new(n))
    }

    pub(super) fn are_left(&self) -> bool {
        self.0.get() > 0
    }

    /// Count `n` steps that are done. The next [`Steps::take`] finds out when none are left.
    fn count(&self, n: usize) {
        self.0.set(self.0.get().saturating_sub(n));
    }

    fn take(&self, n: usize) -> GeometryResult<()> {
        self.count(n);
        if self.0.get() == 0 {
            return Err(GeometryError::new(
                "the outlines have too many edges close to each other",
            ));
        }
        Ok(())
    }
}

/// A stretch of an outline that runs one way in x and in y.
struct Stretch {
    /// The edge it belongs to, an index into [`Region::curves`].
    curve: usize,
    from: (f64, Point),
    to: (f64, Point),
}

/// An area, or a contour of a letter, as its outline.
struct Region {
    curves: Vec<Curve>,
    stretches: Vec<Stretch>,
    bounds: Bounds,
    counts: Counts,
}

/// What a [`Region`] counts at a point.
#[derive(Clone, Copy)]
enum Counts {
    /// One where its outline winds about the point.
    Once,
    /// How often its outline winds about the point, negative clockwise.
    Turns,
}

impl Region {
    fn new(area: &Area) -> Region {
        Region::of(area.loops(), area.outer.bounds(), Counts::Once)
    }

    fn of<'a>(loops: impl Iterator<Item = &'a Loop>, bounds: Bounds, counts: Counts) -> Region {
        let curves: Vec<Curve> = loops
            .flat_map(Loop::edges)
            .map(|(p, edge, q)| Curve::new(p, edge, q))
            .collect();
        let mut stretches = Vec::new();
        for (i, curve) in curves.iter().enumerate() {
            let mut from = (0.0, curve.from);
            let turns = curve.turns().into_iter().map(|t| (t, curve.at(t)));
            for to in turns.chain([(1.0, curve.to)]) {
                stretches.push(Stretch { curve: i, from, to });
                from = to;
            }
        }
        Region {
            curves,
            stretches,
            bounds,
            counts,
        }
    }

    /// Whether the region counts at `p`.
    fn holds(&self, p: Point, steps: &Steps) -> bool {
        self.count(p, steps) != 0
    }

    /// What the region counts at `p`: its outline is followed where it crosses the ray to the
    /// right.
    fn count(&self, p: Point, steps: &Steps) -> i32 {
        steps.count(self.stretches.len());
        let mut winding = 0;
        for s in &self.stretches {
            let ((_, a), (_, b)) = (s.from, s.to);
            let up = a.1 <= p.1;
            if up == (b.1 <= p.1) || p.0 >= a.0.max(b.0) {
                continue;
            }
            // Where the stretch is as high as `p`; that far down only where it matters.
            let across = || {
                steps.count(HALVED);
                let curve = &self.curves[s.curve];
                let t = halved(s.from.0, s.to.0, |t| (curve.at(t).1 <= p.1) == up);
                curve.at(t).0
            };
            if p.0 < a.0.min(b.0) || across() > p.0 {
                winding += if up { 1 } else { -1 };
            }
        }
        match self.counts {
            Counts::Once => i32::from(winding != 0),
            Counts::Turns => winding,
        }
    }

    /// Whether one of the first `n` stretches runs through `p`.
    fn passed(&self, p: Point, n: usize, steps: &Steps) -> bool {
        steps.count(n);
        let here = Bounds::of(p);
        self.stretches
            .iter()
            .take(n)
            .filter(|s| s.bounds().meets(&here, ASIDE))
            .any(|s| {
                let curve = &self.curves[s.curve];
                // The point of the stretch as far right as `p`, or as high.
                let beside = |of: fn(Point) -> f64| {
                    steps.count(HALVED);
                    let low = of(s.from.1) <= of(p);
                    let t = halved(s.from.0, s.to.0, |t| (of(curve.at(t)) <= of(p)) == low);
                    distance(curve.at(t), p) <= ASIDE
                };
                beside(|q| q.0) || beside(|q| q.1)
            })
    }
}

impl Stretch {
    fn bounds(&self) -> Bounds {
        Bounds::of(self.from.1).union(Bounds::of(self.to.1))
    }
}

/// How often [`halved`] cuts: as far as the numbers go.
const HALVED: usize = 52;

/// The last point from `lo` on where `same` still holds; it does at `lo` and not at `hi`.
fn halved(mut lo: f64, mut hi: f64, same: impl Fn(f64) -> bool) -> f64 {
    for _ in 0..HALVED {
        let mid = 0.5 * (lo + hi);
        if same(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

/// A piece of the union's outline.
struct Part {
    from: Point,
    edge: Edge,
    to: Point,
}

/// Which side of an outline is filled, where only one is.
#[derive(Clone, Copy, PartialEq)]
enum Filled {
    Left,
    Right,
}

/// The parts of the outline of region `i` that bound the union: one side of them is filled and the
/// other is not. They run with the filled side to their left. An outline that two regions share
/// belongs to the first of them, and one that a region follows twice counts the first time. `near`
/// are the regions whose boxes meet that of `i`, itself included.
fn visible(
    regions: &[Region],
    i: usize,
    near: &[usize],
    pairs: usize,
    steps: &Steps,
) -> GeometryResult<Vec<Part>> {
    let own = &regions[i];
    let mut parts = Vec::new();
    for (k, curve) in own.curves.iter().enumerate() {
        // `n` stretches of the region come before the one `t` lies on.
        let filled = |t: f64, n: usize| {
            let (p, d) = (curve.at(t), curve.slope(t));
            let len = d.0.hypot(d.1) / ASIDE;
            let left = (p.0 - d.1 / len, p.1 + d.0 / len);
            let right = (p.0 + d.1 / len, p.1 - d.0 / len);
            let mut sides = (0, 0);
            for &j in near {
                let here = (
                    regions[j].count(left, steps),
                    regions[j].count(right, steps),
                );
                if j < i && here.0 != here.1 {
                    return None;
                }
                sides = (sides.0 + here.0, sides.1 + here.1);
            }
            let side = match (sides.0 != 0, sides.1 != 0) {
                (true, false) => Filled::Left,
                (false, true) => Filled::Right,
                _ => return None,
            };
            (!own.passed(p, n, steps)).then_some(side)
        };
        // Where the side changes, and what it is from there on.
        let mut changes: Vec<(f64, Option<Filled>)> = Vec::new();
        let mut side = None;
        let stretches = own.stretches.iter().enumerate();
        for (n, stretch) in stretches.filter(|(_, s)| s.curve == k) {
            let mut before = None;
            let looked = looked_at(regions, i, near, stretch, pairs, steps)?;
            for t in looked {
                steps.take(1)?;
                let now = filled(t, n);
                if now != side {
                    // A stretch starts where the one before it ended.
                    let at =
                        before.map_or(stretch.from.0, |b| halved(b, t, |t| filled(t, n) == side));
                    changes.push((at, now));
                    side = now;
                }
                before = Some(t);
            }
        }
        let ends = changes.iter().skip(1).map(|c| c.0).chain([1.0]);
        for (&(from, side), to) in changes.iter().zip(ends) {
            match side {
                Some(Filled::Left) => parts.push(part(curve, from, to)),
                Some(Filled::Right) => parts.push(part(curve, to, from)),
                None => {}
            }
        }
    }
    Ok(parts)
}

/// The part of `curve` from `a` to `b`, against its direction where `b` comes first.
fn part(curve: &Curve, a: f64, b: f64) -> Part {
    let end = |t: f64| {
        if t == 0.0 {
            curve.from
        } else if t == 1.0 {
            curve.to
        } else {
            curve.at(t)
        }
    };
    Part {
        from: end(a),
        edge: if (a, b) == (0.0, 1.0) {
            curve.edge
        } else {
            curve.part(a, b)
        },
        to: end(b),
    }
}

/// The places of `stretch` to look at, at least one, in order: before and after everything that
/// comes near it.
fn looked_at(
    regions: &[Region],
    i: usize,
    near: &[usize],
    stretch: &Stretch,
    pairs: usize,
    steps: &Steps,
) -> GeometryResult<Vec<f64>> {
    let mut looked = Vec::new();
    for &j in near {
        steps.take(regions[j].stretches.len())?;
        for other in &regions[j].stretches {
            if (j == i && std::ptr::eq(other, stretch)) || !comes_near(stretch, other) {
                continue;
            }
            let (a, b) = (
                &regions[i].curves[stretch.curve],
                &regions[j].curves[other.curve],
            );
            looked.extend(meetings(
                (a, stretch),
                (b, other),
                4.0 * ASIDE,
                pairs,
                steps,
            )?);
        }
    }
    // Not at the ends themselves: a corner lies on two edges.
    let (first, last) = (stretch.from.0, stretch.to.0);
    let edge = 1e-9 * (last - first);
    looked.retain(|t| *t > first + edge && *t < last - edge);
    looked.sort_by(f64::total_cmp);
    looked.dedup();
    if looked.is_empty() {
        looked.push(0.5 * (first + last));
    }
    Ok(looked)
}

/// Where the first stretch comes within `gap` of the second: the ends of small pieces of it, outside
/// of which it does not. A piece of a stretch stays in the box between its ends, so two pieces are
/// apart when their boxes are.
fn meetings(
    a: (&Curve, &Stretch),
    b: (&Curve, &Stretch),
    gap: f64,
    pairs: usize,
    steps: &Steps,
) -> GeometryResult<Vec<f64>> {
    if let Some(found) = plain_meeting(a, b, gap) {
        steps.take(1)?;
        return Ok(found);
    }
    type End = (f64, Point);
    let halves = |curve: &Curve, [from, to]: [End; 2]| {
        let t = 0.5 * (from.0 + to.0);
        let mid = (t, curve.at(t));
        [[from, mid], [mid, to]]
    };
    let around = |[from, to]: [End; 2]| Bounds::of(from.1).union(Bounds::of(to.1));
    let mut left = vec![([a.1.from, a.1.to], [b.1.from, b.1.to])];
    for _ in 0..HALVINGS {
        steps.take(4 * left.len())?;
        let mut smaller = Vec::new();
        for &(p, q) in &left {
            let q = halves(b.0, q).map(|q| (q, around(q)));
            for p in halves(a.0, p) {
                let here = around(p);
                let met = q.iter().filter(|(_, there)| here.meets(there, gap));
                smaller.extend(met.map(|&(q, _)| (p, q)));
            }
        }
        if smaller.len() > pairs {
            break;
        }
        left = smaller;
    }
    Ok(left
        .into_iter()
        .flat_map(|([from, to], _)| [from.0, to.0])
        .collect())
}

/// [`meetings`] of two straight lines, or of a curve with itself: both ends of the one range where
/// they come that near, and its middle. `None` for other curves.
fn plain_meeting(a: (&Curve, &Stretch), b: (&Curve, &Stretch), gap: f64) -> Option<Vec<f64>> {
    let (from, to) = (a.1.from, a.1.to);
    let range = |(low, high): (f64, f64)| {
        let at = |s: f64| from.0 + s * (to.0 - from.0);
        vec![at(low), at(0.5 * (low + high)), at(high)]
    };
    if (a.0.edge, b.0.edge) != (Edge::Line, Edge::Line) {
        let ends = (distance(from.1, b.1.from.1), distance(to.1, b.1.to.1));
        let turned = (distance(from.1, b.1.to.1), distance(to.1, b.1.from.1));
        let here = |(p, q): (f64, f64)| p <= ASIDE && q <= ASIDE;
        let same = *a.0 == *b.0 && here(ends) || *a.0 == b.0.turned() && here(turned);
        return same.then(|| range((0.0, 1.0)));
    }
    let along = |p: Point, q: Point| (q.0 - p.0, q.1 - p.1);
    let (u, v) = (along(from.1, to.1), along(b.1.from.1, b.1.to.1));
    let start = along(b.1.from.1, from.1);
    let length = v.0.hypot(v.1);
    if length == 0.0 {
        return None;
    }
    let cross = |p: Point| (v.0 * p.1 - v.1 * p.0) / length;
    let dot = |p: Point| (v.0 * p.0 + v.1 * p.1) / length;
    // Where the point `s` of the way along the first line is beside the second, and within `gap`.
    let beside = where_between(dot(start), dot(u), (-gap, length + gap));
    let near = where_between(cross(start), cross(u), (-gap, gap));
    let found = beside
        .zip(near)
        .map(|(p, q)| (p.0.max(q.0), p.1.min(q.1)))
        .filter(|(low, high)| low <= high);
    Some(found.map_or_else(Vec::new, range))
}

/// The range of `s` from 0 to 1 in which `at + s * slope` lies between `low` and `high`.
fn where_between(at: f64, slope: f64, (low, high): (f64, f64)) -> Option<(f64, f64)> {
    if slope == 0.0 {
        return (low <= at && at <= high).then_some((0.0, 1.0));
    }
    let (p, q) = ((low - at) / slope, (high - at) / slope);
    let (from, to) = (p.min(q).max(0.0), p.max(q).min(1.0));
    (from <= to).then_some((from, to))
}

/// Whether `other` can meet `stretch` anywhere but at an end of it.
fn comes_near(stretch: &Stretch, other: &Stretch) -> bool {
    let (a, b) = (stretch.bounds(), other.bounds());
    let low = (a.min.0.max(b.min.0), a.min.1.max(b.min.1));
    let high = (a.max.0.min(b.max.0), a.max.1.min(b.max.1));
    let point = distance(low, high) <= ASIDE;
    let at_end = [stretch.from.1, stretch.to.1]
        .into_iter()
        .any(|end| distance(low, end) <= ASIDE);
    a.meets(&b, ASIDE) && !(point && at_end)
}

/// The parts as closed loops, none of which comes twice to one corner.
fn joined(parts: Vec<Part>) -> GeometryResult<Vec<Loop>> {
    let mut starts: Vec<usize> = (0..parts.len()).collect();
    starts.sort_by(|&a, &b| parts[a].from.0.total_cmp(&parts[b].from.0));
    let mut used = vec![false; parts.len()];
    // The unused part that starts nearest to `p`.
    let next = |p: Point, used: &[bool]| {
        let low = starts.partition_point(|&k| parts[k].from.0 < p.0 - JOIN);
        starts[low..]
            .iter()
            .take_while(|&&k| parts[k].from.0 <= p.0 + JOIN)
            .filter(|&&k| !used[k])
            .map(|&k| (distance(parts[k].from, p), k))
            .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
            .filter(|(d, _)| *d <= JOIN)
    };
    let mut loops = Vec::new();
    for first in 0..parts.len() {
        if used[first] {
            continue;
        }
        used[first] = true;
        let mut chain = vec![first];
        loop {
            let end = parts[chain[chain.len() - 1]].to;
            let home = distance(parts[first].from, end);
            match next(end, &used) {
                Some((d, k)) if d < home => {
                    used[k] = true;
                    chain.push(k);
                }
                _ if home <= JOIN => break,
                _ => return Err(open_at(end)),
            }
        }
        let chain: Vec<&Part> = chain.into_iter().map(|k| &parts[k]).collect();
        simple_loops(&chain, &mut loops);
    }
    Ok(loops)
}

/// Cut a closed chain of parts into loops where it comes back to a corner it had. Each part ends
/// where the next one starts.
fn simple_loops(chain: &[&Part], loops: &mut Vec<Loop>) {
    let mut keep = |vertices: Vec<LoopVertex>| {
        // What is left of a corner is a few corners around. A narrow loop is as wide as its area by
        // half its length.
        let length: f64 = (0..vertices.len())
            .map(|i| distance(vertices[i].at, vertices[(i + 1) % vertices.len()].at))
            .sum();
        let found = Loop { vertices };
        if length > 10.0 * CORNER && found.area().abs() > 0.5 * CORNER * length {
            loops.push(found);
        }
    };
    let mut open: Vec<LoopVertex> = Vec::new();
    for (part, next) in chain.iter().zip(chain.iter().cycle().skip(1)) {
        open.push(LoopVertex {
            at: part.from,
            edge: part.edge,
        });
        // The corner just added is one of them: a short edge is a loop of its own, and left out.
        let back = open
            .iter()
            .position(|v| distance(v.at, next.from) <= CORNER);
        if let Some(k) = back {
            keep(open.split_off(k));
        }
    }
    // What starts with short edges ends at a corner that is no longer there.
    keep(open);
}

fn distance(a: Point, b: Point) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// The loops as areas: each hole belongs to the smallest outline around it.
fn nested(loops: Vec<Loop>, steps: &Steps) -> GeometryResult<Vec<Area>> {
    let (outer, holes): (Vec<Loop>, Vec<Loop>) = loops.into_iter().partition(|l| l.area() > 0.0);
    let mut areas: Vec<Area> = outer
        .into_iter()
        .map(|outer| Area {
            outer,
            holes: Vec::new(),
        })
        .collect();
    let around: Vec<(Region, f64)> = areas
        .iter()
        .map(|a| (Region::new(a), a.outer.area()))
        .collect();
    for hole in holes {
        steps.take(1)?;
        // A point of the hole that is no corner: a corner may lie on the outline.
        let inner = hole
            .edges()
            .next()
            .map_or((0.0, 0.0), |(p, edge, q)| Curve::new(p, edge, q).at(0.5));
        let of = (0..areas.len())
            .filter(|&k| around[k].0.holds(inner, steps))
            .min_by(|&a, &b| around[a].1.total_cmp(&around[b].1));
        match of {
            Some(k) => areas[k].holes.push(hole),
            None => return Err(open_at(inner)),
        }
    }
    Ok(areas)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn polygon(points: &[Point]) -> Loop {
        let vertices = points
            .iter()
            .map(|&at| LoopVertex {
                at,
                edge: Edge::Line,
            })
            .collect();
        Loop { vertices }
    }

    fn rect(x: f64, y: f64, w: f64, h: f64) -> Area {
        Area {
            outer: polygon(&[(x, y), (x + w, y), (x + w, y + h), (x, y + h)]),
            holes: Vec::new(),
        }
    }

    /// A circle, counterclockwise for `turn` 1 and clockwise for −1.
    fn circle(c: Point, r: f64, turn: f64) -> Loop {
        let half = |x: f64, y: f64| LoopVertex {
            at: (c.0 + x, c.1),
            edge: Edge::Arc {
                through: (c.0, c.1 + y * turn),
            },
        };
        Loop {
            vertices: vec![half(r, r), half(-r, -r)],
        }
    }

    fn ring(c: Point, r: f64, hole: f64) -> Area {
        Area {
            outer: circle(c, r, 1.0),
            holes: vec![circle(c, hole, -1.0)],
        }
    }

    /// The union: the edges of each outer loop, the number of its holes, and the whole area.
    fn united(areas: &[Area]) -> (Vec<(usize, usize)>, f64) {
        let united = union(areas, &Steps::new()).expect("a union");
        let shapes = united
            .iter()
            .map(|a| (a.outer.vertices.len(), a.holes.len()))
            .collect();
        (shapes, united.iter().map(Area::area).sum())
    }

    fn check(areas: &[Area], shapes: &[(usize, usize)], area: f64) {
        let (got, sum) = united(areas);
        assert_eq!(got, shapes);
        assert!((sum - area).abs() < 1e-9, "{sum} {area}");
    }

    // Value: protects=what overlaps or shares a wall becomes one outline, what is apart or nested in
    // a hole stays as it is, bit for bit; fails_when=an inner part of an outline is kept, a shared
    // wall or an outline drawn twice counts twice, or a hole is lost; why_new=the union is datum's
    // own; no_claim=curves in general (datum-occt/tests/text.rs compares random ones with an
    // independent measure)
    #[test]
    fn overlapping_areas_become_one_outline() {
        let square = rect(0.0, 0.0, 2.0, 2.0);
        check(&[square.clone(), rect(1.0, 1.0, 2.0, 2.0)], &[(8, 0)], 7.0);
        // One wall in common, whole and in part; the same area twice; one inside the other.
        check(&[square.clone(), rect(2.0, 0.0, 2.0, 2.0)], &[(6, 0)], 8.0);
        check(&[square.clone(), rect(2.0, 0.5, 1.0, 1.0)], &[(8, 0)], 5.0);
        check(&[square.clone(), square.clone()], &[(4, 0)], 4.0);
        check(&[rect(0.5, 0.5, 1.0, 1.0), square.clone()], &[(4, 0)], 4.0);
        // A bar across a ring leaves two holes; four bars enclose one.
        let around = ring((0.0, 0.0), 3.0, 2.0);
        let (shapes, _) = united(&[around.clone(), rect(-2.5, -0.5, 5.0, 1.0)]);
        assert_eq!(shapes, [(2, 2)]);
        let frame = [
            rect(0.0, 0.0, 4.0, 1.0),
            rect(3.0, 0.0, 1.0, 4.0),
            rect(0.0, 3.0, 4.0, 1.0),
            rect(0.0, 0.0, 1.0, 4.0),
        ];
        let (shapes, area) = united(&frame);
        assert_eq!((shapes[0].1, area), (1, 12.0));
        let apart = [around, rect(-1.0, -1.0, 2.0, 2.0), rect(3.5, 0.0, 1.0, 1.0)];
        assert_eq!(union(&apart, &Steps::new()).expect("a union"), apart);
    }

    // Value: protects=corners that only meet: the areas stay two, and loops that share a corner are
    // cut there; fails_when=two squares corner to corner become one loop that passes a point twice,
    // which the kernel refuses; why_new=no other test has outlines that touch in a point;
    // no_claim=what the kernel makes of them (datum-occt/tests/text.rs)
    #[test]
    fn areas_that_meet_in_a_point_stay_apart() {
        let corner = [rect(0.0, 0.0, 2.0, 2.0), rect(2.0, 2.0, 2.0, 2.0)];
        assert_eq!(union(&corner, &Steps::new()).expect("a union"), corner);
        assert!(touch(&corner[0], &corner[1], &Steps::new()).expect("in steps"));
        assert!(!touch(&corner[0], &rect(2.001, 2.0, 2.0, 2.0), &Steps::new()).expect("in steps"));
        // Boxes that meet say nothing: a disc in the corner of an angle.
        let angle = Area {
            outer: polygon(&[
                (0.0, 0.0),
                (4.0, 0.0),
                (4.0, 1.0),
                (1.0, 1.0),
                (1.0, 4.0),
                (0.0, 4.0),
            ]),
            holes: Vec::new(),
        };
        let disc = |x: f64| Area {
            outer: circle((x, 2.5), 1.0, 1.0),
            holes: Vec::new(),
        };
        assert!(!touch(&angle, &disc(2.5), &Steps::new()).expect("in steps"));
        assert!(touch(&angle, &disc(2.0), &Steps::new()).expect("in steps"));
        // Squares in a ring that close it: the hole is cut where they meet.
        let closed = [
            rect(0.0, 0.0, 6.0, 1.0),
            rect(0.0, 5.0, 6.0, 1.0),
            rect(0.0, 0.0, 1.0, 6.0),
            rect(5.0, 0.0, 1.0, 6.0),
            rect(1.0, 1.0, 2.0, 2.0),
            rect(3.0, 3.0, 2.0, 2.0),
        ];
        let (shapes, area) = united(&closed);
        assert_eq!((shapes[0].1, area), (2, 28.0));
    }

    // Value: protects=an outline that crosses itself is filled by the nonzero rule, whichever way a
    // part of it runs; fails_when=a part that runs clockwise is dropped or counted against the rest;
    // why_new=fonts have such letters; no_claim=the rule even-odd
    #[test]
    fn an_outline_that_crosses_itself_is_filled() {
        let bow = Area {
            outer: polygon(&[(0.0, 0.0), (2.0, 2.0), (2.0, 0.0), (0.0, 2.0)]),
            holes: Vec::new(),
        };
        check(&[bow], &[(3, 0), (3, 0)], 2.0);
        // Round twice, the inner round smaller.
        let twice = Area {
            outer: polygon(&[
                (0.0, 0.0),
                (4.0, 0.0),
                (4.0, 4.0),
                (1.0, 4.0),
                (1.0, 1.0),
                (3.0, 1.0),
                (3.0, 3.0),
                (0.0, 3.0),
            ]),
            holes: Vec::new(),
        };
        check(&[twice], &[(6, 0)], 15.0);
    }

    // Value: protects=the contours of a font fill what they wind about in sum, whichever way they
    // run: a letter drawn clockwise, a hole across two pieces, a contour drawn twice, one that runs
    // back over itself; fails_when=each contour is filled on its own, a wall that is drawn twice
    // comes out twice, or a line back and forth leaves an open end; why_new=fonts have all of
    // these; no_claim=real fonts (font.rs)
    #[test]
    fn contours_fill_what_they_wind_about() {
        let turned = |mut l: Loop| {
            l.vertices.reverse();
            l
        };
        let square = |x: f64, y: f64, w: f64| rect(x, y, w, w).outer;
        let check = |contours: &[Loop], shapes: &[(usize, usize)], area: f64| {
            for all_turned in [false, true] {
                let mut contours = contours.to_vec();
                if all_turned {
                    contours = contours.into_iter().map(turned).collect();
                }
                let found = wound(&contours, &Steps::new()).expect("areas");
                let got: Vec<(usize, usize)> = found
                    .iter()
                    .map(|a| (a.outer.vertices.len(), a.holes.len()))
                    .collect();
                assert_eq!(got, shapes);
                assert!(found.iter().all(|a| a.outer.area() > 0.0));
                let sum: f64 = found.iter().map(Area::area).sum();
                assert!((sum - area).abs() < 1e-9, "{sum} {area}");
            }
        };
        let hole = |x: f64, y: f64, w: f64| turned(square(x, y, w));
        check(
            &[square(0.0, 0.0, 4.0), hole(1.0, 1.0, 2.0)],
            &[(4, 1)],
            12.0,
        );
        // The same way round, the inner one is filled already.
        check(
            &[square(0.0, 0.0, 4.0), square(1.0, 1.0, 2.0)],
            &[(4, 0)],
            16.0,
        );
        check(
            &[square(0.0, 0.0, 4.0), square(0.0, 0.0, 4.0)],
            &[(4, 0)],
            16.0,
        );
        // Two pieces that overlap where x is 3 to 4, and a hole from 1 to 6: it winds back once,
        // so where both lie a strip stays.
        let pieces = [
            rect(0.0, 0.0, 4.0, 3.0).outer,
            rect(3.0, 0.0, 4.0, 3.0).outer,
        ];
        let across = turned(rect(1.0, 1.0, 5.0, 1.0).outer);
        let [left, right] = pieces;
        check(&[left, right, across], &[(6, 2)], 21.0 - 4.0);
        // Up to 5 and back to 4 along the same line, and a wall that is followed three times.
        let spike = polygon(&[(0.0, 0.0), (4.0, 0.0), (4.0, 5.0), (4.0, 4.0), (0.0, 4.0)]);
        let found = wound(&[spike], &Steps::new()).expect("areas");
        assert_eq!((found.len(), found[0].area()), (1, 16.0));
        let again = [
            (0.0, 0.0),
            (4.0, 0.0),
            (4.0, 3.0),
            (4.0, 1.0),
            (4.0, 4.0),
            (0.0, 4.0),
        ];
        let found = wound(&[polygon(&again)], &Steps::new()).expect("areas");
        assert_eq!((found.len(), found[0].area()), (1, 16.0));
    }

    // Value: protects=a curve drawn twice, either way round, is found to be one without following
    // it piece by piece, and so are two lines along each other; fails_when=the short way misses
    // that they share a wall, or takes a thousand times the steps; why_new=only the cost changes;
    // no_claim=curves that share a part
    #[test]
    fn a_shared_wall_costs_little() {
        let leaf = |turned: bool| {
            let (from, to) = ((0.0, 0.0), (3.0, 1.0));
            let (first, second) = ((0.5, 2.0), (2.0, 3.0));
            let vertex = |at, edge| LoopVertex { at, edge };
            let vertices = if turned {
                let back = Edge::Cubic {
                    first: second,
                    second: first,
                };
                vec![vertex(to, back), vertex(from, Edge::Line)]
            } else {
                vec![
                    vertex(from, Edge::Cubic { first, second }),
                    vertex(to, Edge::Line),
                ]
            };
            Loop { vertices }
        };
        let one = leaf(false).area().abs();
        for contours in [
            vec![leaf(false), leaf(false)],
            vec![leaf(true), leaf(true), leaf(true)],
            // Three times one way and once the other.
            vec![leaf(false), leaf(true), leaf(false), leaf(false)],
        ] {
            let found = wound(&contours, &Steps::paid(20_000)).expect("in a few steps");
            assert_eq!(found.len(), 1);
            assert!((found[0].area() - one).abs() < 1e-12);
        }
        let none = wound(&[leaf(false), leaf(true)], &Steps::paid(20_000));
        assert_eq!(none.expect("in a few steps"), []);
        let steps = Steps::paid(5_000);
        let walls = [rect(0.0, 0.0, 2.0, 2.0), rect(2.0, 0.5, 2.0, 1.0)];
        assert_eq!(union(&walls, &steps).expect("in a few steps").len(), 1);
    }

    // Value: protects=a hostile text ends in an error soon, not in minutes of work; fails_when=the
    // steps are not counted; why_new=the evaluator's fuel does not reach the build; no_claim=the
    // limit itself, here a two-hundredth of the real one
    #[test]
    fn too_many_crossings_are_an_error() {
        let bars: Vec<Area> = (0..500)
            .flat_map(|k| {
                let at = f64::from(k) * 0.01;
                [rect(at, 0.0, 0.005, 5.0), rect(0.0, at, 5.0, 0.005)]
            })
            .collect();
        let e = union(&bars, &Steps::paid(10_000_000)).expect_err("too many steps");
        assert!(e.message.contains("too many edges"), "{}", e.message);
    }
}
