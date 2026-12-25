//! The places a bolt can stand in where no round hole says it: along a slot, in a window, a square hole, a
//! keyhole, in either part.
//!
//! A round hole has an axis. Any other opening has a middle: the points whose nearest walls stand on both sides
//! of them ([`middle`]), one of a square hole, a line of them along a slot. Where such a middle is too far
//! from its walls for the bolt's head to bear on both, the opening is a wide one, and nothing in it holds a bolt.
//! So a bolt can stand at the middles of the openings of the upper part, and at those of the lower one that the
//! upper one leaves open ([`lanes`]). Which of them are places, and which of those are of one kind, is read off the
//! triangles of the two parts ([`Two::look`]); of each kind a few are then measured as a round hole is.
//!
//! An opening costs as much as it has different places, not as much as its walls have facets: a wall whose
//! middle is known is passed over, and along a slot it is looked again where something round it changes.

use super::look::{Look, Two, NEAR_MM};
use super::seen::{
    cross, dot, less, middle, on, outwards, Middle, Seen, Triangle, Work, BOTH_SIDES,
};
use super::{beside, Shank};
use crate::bearing::in_triangles;
use crate::geom::{BBox, GeometryBackend, GeometryResult, Handle};
use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

/// A point on a wall every so many widths of the bolt.
const STEP: f64 = 0.15;

/// So close (in widths of the bolt) are the places looked at along a slot. (Nearer than half a width they are one.)
const PLACES: f64 = 0.4;

/// Places nearer to each other than this (mm) are one.
const SAME_MM: f64 = 0.02;

/// Walls whose middles are so high (mm) are of one opening where they are as far from the middle of one of them. (Those of
/// a fine STL may all be at heights of their own.)
const LEVEL_MM: f64 = 0.1;

/// Places where a bolt has the same.
pub(super) type Alike = Vec<[f64; 2]>;

/// Places where every comparison that decides on a bolt goes the same way ([`Look`]).
pub(super) struct Kind {
    /// Those to measure: one, and the ones at both ends of what is not the same at all of them ([`Look::numbers`]).
    pub ends: Alike,
    pub all: Alike,
    /// How far (mm) the bolt gets in at least, where it holds at all of them whatever is too near to call.
    pub holds: Option<f64>,
    /// Whether the lower part may have a hole of the thread's width there, and whether it is sure that they are places.
    pub threaded: bool,
    pub sure: bool,
    /// Whether they are in the opening of the upper part that the stack's axis is in.
    pub on_the_axis: bool,
}

/// What places are looked for. (Most parts that are bolted have many openings, and a few holes with a thread:
/// those are all that counts then.)
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Sought {
    /// Where the lower part has a hole of the thread's width, or may have: a few are for the kernel to say.
    Threads,
    /// Wherever it is open.
    Any,
}

/// A bolt that stands on the stack's axis: is any other place as good?
#[derive(Clone, Copy)]
pub(super) struct OnTheAxis {
    /// How high its head sits.
    pub seat: f64,
    /// Whether the search ends at the first place that seems to be as good: in another opening, or with the head
    /// at another height.
    pub first: bool,
}

/// Where the search for [`OnTheAxis`] ended.
#[derive(Clone, Copy, Default, PartialEq)]
pub(super) enum End {
    /// There is no other place.
    #[default]
    All,
    /// At one that the kernel has to look at: there may be more.
    First,
    /// At one that is another place for sure.
    Other,
}

/// The places in openings.
#[derive(Default)]
pub(super) struct Openings {
    pub kinds: Vec<Kind>,
    /// Whether the search came to its end ([`super::seen::MAX_WORK`]).
    pub all: bool,
    /// Whether there is one that may be a hole for this bolt or none: of a mesh, and a little narrower than the
    /// core of the thread.
    pub unsure: bool,
    pub end: End,
}

/// A hole of a mesh that is narrower than the core of the thread, but no less than this share of it, may be a
/// round one of few facets.
pub(super) const FEW_FACETS: f64 = 0.9;

/// The triangles of `part`, and whether it is nothing but a mesh: then its own.
fn triangles(
    backend: &mut impl GeometryBackend,
    part: Handle,
) -> GeometryResult<(Vec<Triangle>, bool)> {
    let mesh = backend.mesh_triangles(part)?;
    if !mesh.is_empty() && backend.face_count(part)? == mesh.len() {
        return Ok((mesh, true));
    }
    Ok((in_triangles(backend, part)?, false))
}

fn cell_of(at: [f64; 2], cell: f64) -> [i64; 2] {
    at.map(|x| (x / cell).floor() as i64)
}

/// The cell `at` is in, and those round it.
fn cells_round(at: [f64; 2], cell: f64) -> impl Iterator<Item = [i64; 2]> {
    let [x, y] = cell_of(at, cell);
    (-1..=1).flat_map(move |i| (-1..=1).map(move |j| [x + i, y + j]))
}

/// Points, to be asked for one that is nearer than `apart` (mm).
pub(crate) struct Points {
    apart: f64,
    of: BTreeMap<[i64; 2], Vec<[f64; 2]>>,
}

impl Points {
    pub(crate) fn new(apart: f64) -> Points {
        Points {
            apart,
            of: BTreeMap::new(),
        }
    }

    pub(crate) fn has(&self, at: [f64; 2]) -> bool {
        self.has_within(at, self.apart)
    }

    /// Whether there is one nearer than `by`, which is no more than that.
    pub(crate) fn has_within(&self, at: [f64; 2], by: f64) -> bool {
        let mut near = cells_round(at, self.apart)
            .filter_map(|c| self.of.get(&c))
            .flatten();
        near.any(|p| beside(p, &at, by))
    }

    pub(crate) fn put(&mut self, at: [f64; 2]) {
        self.of.entry(cell_of(at, self.apart)).or_default().push(at);
    }

    /// Whether it is a new one.
    fn add(&mut self, at: [f64; 2]) -> bool {
        let new = !self.has(at);
        if new {
            self.put(at);
        }
        new
    }
}

/// A piece of the middle of an opening of a part, in which that stays as it is.
#[derive(Clone, Copy)]
struct Lane {
    at: [f64; 2],
    /// Which way it goes (its length: 1; none: an opening that goes nowhere), and from where to where (mm, from
    /// `at` on). Many are but a point.
    along: [f64; 2],
    ends: [f64; 2],
    /// How far the walls are.
    far: f64,
    /// Over which height the part is looked at.
    above: f64,
}

impl Lane {
    fn point(&self, s: f64) -> [f64; 2] {
        on(self.at, self.along, s)
    }

    /// The two ends of it, the same for all that go from the one to the other.
    fn line(&self) -> [i64; 4] {
        let [a, b] = self.ends.map(|s| cell_of(self.point(s), SAME_MM));
        let [a, b] = if b < a { [b, a] } else { [a, b] };
        [a[0], a[1], b[0], b[1]]
    }

    /// Where on it is nearest to `p`.
    fn nearest(&self, p: [f64; 2]) -> f64 {
        dot(less(p, self.at), self.along).clamp(self.ends[0], self.ends[1])
    }

    /// Every `step` from one end to the other one.
    fn points(self, step: f64) -> impl Iterator<Item = [f64; 2]> {
        let [low, high] = self.ends;
        let steps = ((high - low) / step).ceil().max(1.0);
        let all = if high > low { steps as usize + 1 } else { 1 };
        (0..all).map(move |i| self.point(low + (high - low) * i as f64 / steps))
    }
}

/// The [`Lane`]s of a part by where they are.
struct Known {
    cell: f64,
    of: BTreeMap<(i64, [i64; 2]), Vec<Lane>>,
}

impl Known {
    fn put(&mut self, level: i64, lane: Lane) {
        for p in lane.points(0.8 * self.cell) {
            let of = self.of.entry((level, cell_of(p, self.cell))).or_default();
            of.push(lane);
        }
    }

    /// Whether the wall with a foot at `p` and the outwards direction `out` is one of those round such a middle:
    /// that is as far away as it is from them, but for as much as `off` along the wall and beside it. How far (mm)
    /// along `line` that goes on.
    fn has(
        &self,
        level: i64,
        (p, out, line): ([f64; 2], [f64; 2], [f64; 2]),
        off: [f64; 2],
    ) -> Option<f64> {
        let mut near = cells_round(p, self.cell)
            .filter_map(|c| self.of.get(&(level, c)))
            .flatten();
        near.find_map(|lane| {
            let middle = on(p, out, lane.far);
            let here = lane.nearest(middle);
            let by = less(middle, lane.point(here));
            let is = cross(out, by).abs() < off[0] && dot(out, by).abs() < off[1];
            let way = dot(lane.along, line);
            let goes = lane.ends.map(|end| (end - here) * way);
            is.then_some(if way.abs() > 1.0 - 1e-9 {
                goes[0].max(goes[1])
            } else {
                0.0
            })
        })
    }
}

/// From where to where the wall `t` goes, seen along the axis, and at which height. Of a wall that leans, it is
/// where that reaches out the farthest (`shadow`), or the middle of its height.
fn foot(t: &Triangle, out: [f64; 2], shadow: bool) -> Option<([[f64; 2]; 2], f64)> {
    let z = t.map(|p| p[2]);
    let [low, high] = [z[0].min(z[1]).min(z[2]), z[0].max(z[1]).max(z[2])];
    let height = 0.5 * (low + high);
    let mut points: Vec<[f64; 2]> = Vec::new();
    if shadow {
        let far = t.map(|p| dot([p[0], p[1]], out));
        let most = far.into_iter().fold(f64::NEG_INFINITY, f64::max);
        let outermost = t.iter().zip(far).filter(|(_, far)| *far > most - 1e-3);
        points.extend(outermost.map(|(p, _)| [p[0], p[1]]));
    } else {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if (a[2] < height) != (b[2] < height) {
                let s = (height - a[2]) / (b[2] - a[2]);
                points.push([a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])]);
            }
        }
    }
    let along = |p: &[f64; 2]| -cross(out, *p);
    let first = points.iter().min_by(|a, b| along(a).total_cmp(&along(b)))?;
    let last = points.iter().max_by(|a, b| along(a).total_cmp(&along(b)))?;
    Some(([*first, *last], height))
}

/// From where to where (mm) the line from `p` along `d` is in the box between two corners. `None`: nowhere.
fn in_the_box(p: [f64; 2], d: [f64; 2], [min, max]: [[f64; 2]; 2]) -> Option<[f64; 2]> {
    let [mut from, mut to] = [f64::NEG_INFINITY, f64::INFINITY];
    for k in 0..2 {
        if d[k].abs() < 1e-12 {
            if p[k] < min[k] || p[k] > max[k] {
                return None;
            }
            continue;
        }
        let [a, b] = [min[k], max[k]].map(|x| (x - p[k]) / d[k]);
        (from, to) = (from.max(a.min(b)), to.min(a.max(b)));
    }
    (from <= to).then_some([from, to])
}

/// How the openings of a part are looked for ([`lanes`]).
struct Search {
    /// In the part as a whole, or over the wall beside each.
    shadow: bool,
    /// Only within its `apart` of these. `None`: everywhere.
    near: Option<Points>,
    /// A wall is looked at once in so many mm, along and up.
    step: f64,
    storey: f64,
    /// Walls farther apart than twice this (mm) are of no opening.
    most: f64,
    /// How far (mm) round a line a bolt meets anything.
    reach: f64,
}

/// The middles of the openings of `part` within the box `there`. `None`: there is too much to look at.
fn lanes(part: &Seen, there: &BBox, search: &Search, work: &Work) -> Option<Vec<Lane>> {
    let Search {
        shadow,
        ref near,
        step,
        storey,
        most,
        reach,
    } = *search;
    let [min, max] = [there.min, there.max].map(|p| [p[0], p[1]]);
    let around = [min.map(|x| x - most), max.map(|x| x + most)];
    // (A hole with a floor is deeper than all there is of these.)
    let shallow = part.top - 2.0 * storey + NEAR_MM;
    // (One whose slope is so little is a face to stand on, but where it ends may be the wall of an opening.)
    let least_slope = if shadow { 0.02 } else { 0.3 };
    let mut found: Vec<Lane> = Vec::new();
    let mut known = Known {
        cell: 1.25 * most,
        of: BTreeMap::new(),
    };
    // (Two triangles make a wall, there may be several over each other, and thousands in a round one.)
    // Those that are over another piece of the part are kept by their height: what is under them may be a foot.
    let mut feet: BTreeMap<(i64, bool, bool), Points> = BTreeMap::new();
    let mut covered: BTreeMap<i64, Points> = BTreeMap::new();
    for t in &part.triangles {
        let Some(out) = outwards(t) else { continue };
        let slope = out[0].hypot(out[1]);
        let out = out.map(|x| x / slope);
        if slope <= least_slope {
            continue;
        }
        let is_shallow = !shadow && t.iter().all(|p| p[2] > shallow);
        let Some((ends, height)) = foot(t, out, shadow) else {
            continue;
        };
        let above = if shadow { f64::NEG_INFINITY } else { height };
        let level = if shadow {
            0
        } else {
            (height / LEVEL_MM).round() as i64
        };
        let line = less(ends[1], ends[0]);
        let long = line[0].hypot(line[1]);
        let line = if long > 0.0 {
            line.map(|x| x / long)
        } else {
            [1.0, 0.0]
        };
        let Some([from, to]) = in_the_box(ends[0], line, around) else {
            continue;
        };
        let every = long / (long / step).ceil().max(1.0);
        let mut s = 0.5 * every;
        if from > s {
            s += ((from - s) / every).ceil() * every;
        }
        // (Of a facet of a round wall half is seen here, and the point is in the middle of that.)
        let off = match long < step {
            true => [SAME_MM + 0.5 * long, SAME_MM],
            false => [1e-3; 2],
        };
        while s <= to.min(long) {
            let along_the_wall = s;
            s += every.max(1e-3);
            work.add(1);
            let foot = on(ends[0], line, along_the_wall);
            if near.as_ref().is_some_and(|near| !near.has(foot)) {
                continue;
            }
            let up = if shadow { 0.0 } else { height / storey };
            let side = (up.floor() as i64, out[0] > 0.0, out[1] > 0.0);
            let feet = feet.entry(side).or_insert_with(|| Points::new(0.25 * step));
            let covered = covered.entry((height / SAME_MM).round() as i64);
            let covered = covered.or_insert_with(|| Points::new(0.25 * step));
            if feet.has(foot) || covered.has(foot) {
                continue;
            }
            if let Some(on_to) = known.has(level, (foot, out, line), off) {
                s = s.max(along_the_wall + on_to);
                continue;
            }
            if work.is_too_much() {
                return None;
            }
            let from = on(foot, out, 1e-3);
            // (Most of a curved face is over another piece of that, and so is a wall over a step in it.)
            if part.far(above, from, 1e-9, work) < 1e-9 {
                covered.put(foot);
                continue;
            }
            feet.put(foot);
            if is_shallow && part.top_at(from, work).is_some_and(|floor| floor > shallow) {
                continue;
            }
            let Some(Middle { at, far, along }) =
                middle(&[(part, above)], from, (BOTH_SIDES, most), work)
            else {
                // (Nor is it farther along, as far as nothing changes there.)
                if to.min(long) - s > 4.0 * step {
                    let [_, on_to] = part.alike((foot, line), 2.0 * most, work);
                    s = s.max(along_the_wall + on_to);
                }
                continue;
            };
            let mut lane = Lane {
                at,
                along: along.unwrap_or([0.0; 2]),
                ends: along.map_or([0.0; 2], |d| part.alike((at, d), reach, work)),
                far,
                above,
            };
            known.put(level, lane);
            // (All along this wall that is as far as this lane goes.)
            if beside(&on(foot, out, far), &at, 1e-3) {
                let goes = lane.ends.map(|s| s * dot(lane.along, line));
                s = s.max(along_the_wall + goes[0].max(goes[1]));
            }
            let Some([from, to]) = in_the_box(at, lane.along, [min, max]) else {
                continue;
            };
            lane.ends = [lane.ends[0].max(from), lane.ends[1].min(to)];
            if lane.ends[0] <= lane.ends[1] {
                found.push(lane);
            }
        }
    }
    Some(found)
}

/// Whether a bolt gets from `a` straight to `b` in an opening of `part`: it needs so much `room` round its line.
fn gets_across(part: &Seen, [a, b]: [[f64; 2]; 2], room: f64, work: &Work) -> bool {
    let way = less(b, a);
    let long = way[0].hypot(way[1]);
    let mut s = 0.0;
    loop {
        let at = if long > 0.0 { on(a, way, s / long) } else { a };
        let far = part.far(f64::NEG_INFINITY, at, 4.0 * room, work);
        if far < room {
            return false;
        }
        if s >= long {
            return true;
        }
        s = (s + (far - room).max(0.1)).min(long);
    }
}

/// Those of the `lanes` of the upper part that are in one opening with the stack's axis: one is within `most` of
/// it, and each of the others `near` one of them.
fn one_opening(
    part: &Seen,
    lanes: &[Lane],
    [room, most, near]: [f64; 3],
    work: &Work,
) -> Vec<Lane> {
    let mut found: Vec<Lane> = Vec::new();
    let mut others: Vec<Lane> = lanes.to_vec();
    let axis = Lane {
        at: [0.0; 2],
        along: [0.0; 2],
        ends: [0.0; 2],
        far: 0.0,
        above: f64::NEG_INFINITY,
    };
    let (mut from, mut within) = (vec![axis], most);
    if part.far(f64::NEG_INFINITY, axis.at, room, work) < room {
        return found;
    }
    while let Some(one) = from.pop() {
        others.retain(|other| {
            // (Where they are the nearest to each other: at an end of one of them, or where they cross.)
            let ends = |a: &Lane, b: &Lane| {
                [a.ends[0], a.ends[1], a.nearest(b.at)].map(|s| {
                    let p = a.point(s);
                    [p, b.point(b.nearest(p))]
                })
            };
            let far = |[p, q]: &[[f64; 2]; 2]| (p[0] - q[0]).hypot(p[1] - q[1]);
            let ways = ends(&one, other).into_iter().chain(ends(other, &one));
            let way = ways.min_by(|a, b| far(a).total_cmp(&far(b)));
            work.add(1);
            let reached =
                way.is_some_and(|way| far(&way) <= within && gets_across(part, way, room, work));
            if reached {
                from.push(*other);
                found.push(*other);
            }
            !reached
        });
        within = near;
    }
    found
}

impl Two {
    /// A place in an opening of the lower part that is in its middle at `s` on the `lane`, moved along that to
    /// the middle of the opening over it: a bolt is put in there where the two cross. `None`: the upper part
    /// covers it.
    fn under_the_upper(&self, lane: &Lane, s: f64, most: f64) -> Option<[f64; 2]> {
        let (everywhere, work) = (f64::NEG_INFINITY, &self.work);
        let mut p = lane.point(s);
        let mut far = self.upper.far(everywhere, p, most, work);
        if far < 1e-9 {
            return None;
        }
        let mut by = 0.5 * most;
        for _ in 0..200 {
            if lane.along == [0.0; 2] || by < 1e-5 || far >= most {
                break;
            }
            let step = by.min(0.9 * far);
            let better = [step, -step].into_iter().find_map(|by| {
                let q = on(p, lane.along, by);
                let there = self.upper.far(everywhere, q, most, work);
                let as_wide = || self.lower.far(lane.above, q, most, work) > lane.far - 1e-3;
                (there > far + 1e-6 && as_wide()).then_some((q, there))
            });
            match better {
                Some(better) => (p, far) = better,
                None => by *= 0.5,
            }
        }
        Some(p)
    }

    /// What a bolt has at `at`, in the middle of an opening of the upper part. Over an opening that a nut or an
    /// insert may fill, it is in the middle of that, or of what both openings have in common.
    fn in_the_upper(&self, at: [f64; 2], most: f64) -> Option<([f64; 2], Look)> {
        let look = self.look(at)?;
        if look.threaded {
            return Some((at, look));
        }
        let work = &self.work;
        let over = look.floor + self.bolt.least_hole();
        let of_lower = middle(&[(&self.lower, over)], at, (BOTH_SIDES, most), work);
        let Some(m) = of_lower.filter(|m| beside(&m.at, &at, most)) else {
            return Some((at, look));
        };
        let lane = Lane {
            at: m.at,
            along: m.along.unwrap_or([0.0; 2]),
            ends: [0.0; 2],
            far: m.far,
            above: over,
        };
        let there = self.under_the_upper(&lane, 0.0, most);
        let there = there.and_then(|at| Some((at, self.look(at)?)));
        let there = there.or_else(|| {
            let both = [(&self.lower, over), (&self.upper, f64::NEG_INFINITY)];
            let at = middle(&both, at, (0.02, most), work)?.at;
            Some((at, self.look(at)?))
        });
        Some(there.unwrap_or((at, look)))
    }
}

/// The places of a kind, as they are found.
#[derive(Default)]
struct Found {
    looked: Vec<([f64; 2], Look)>,
    all: Alike,
}

impl Found {
    /// `axis`: whether it is asked for that: then the ones where the head sits the highest and the lowest are
    /// measured, too.
    fn kind(self, on_the_axis: bool, axis: bool) -> Kind {
        let mut found: Alike = Vec::new();
        found.extend(self.looked.first().map(|(at, _)| *at));
        let mut both_ends = |of: &dyn Fn(&Look) -> f64| {
            let each = || self.looked.iter().map(|(at, look)| (of(look), *at));
            let least = each().min_by(|a, b| a.0.total_cmp(&b.0));
            let most = each().max_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((least, most)) = least.zip(most).filter(|(a, b)| b.0 - a.0 > 1e-5) {
                found.extend([least.1, most.1]);
            }
        };
        for k in 0..self
            .looked
            .first()
            .map_or(0, |(_, look)| look.numbers.len())
        {
            both_ends(&|look| look.numbers.get(k).copied().unwrap_or(0.0));
        }
        if axis {
            both_ends(&|look| look.seat);
        }
        let mut once = Points::new(1e-6);
        found.retain(|at| once.add(*at));
        let least = self
            .looked
            .iter()
            .map(|(_, look)| look.gets)
            .reduce(f64::min);
        Kind {
            ends: found,
            all: self.all,
            holds: least.filter(|least| *least > NEAR_MM),
            threaded: self.looked.iter().any(|(_, look)| look.threaded),
            sure: self.looked.iter().all(|(_, look)| look.sure),
            on_the_axis,
        }
    }
}

/// The [`Openings`] of two parts, the `upper` one first, but for the places `taken`. `apart`: whether the lower
/// one ends before the upper one begins; `axis`: a bolt on that, where [`Kind::on_the_axis`] is asked for.
pub(super) fn openings(
    backend: &mut impl GeometryBackend,
    (parts, there, apart): ([Handle; 2], BBox, bool),
    bolt: Shank,
    (sought, axis): (Sought, Option<OnTheAxis>),
    taken: &[[f64; 2]],
) -> GeometryResult<Openings> {
    if (0..2).any(|k| there.min[k] >= there.max[k]) {
        return Ok(Openings {
            all: true,
            ..Default::default()
        });
    }
    let has_a_mesh = !backend.mesh_triangles(parts[1])?.is_empty();
    let [upper, lower] = parts.map(|p| triangles(backend, p));
    let [(upper, upper_is_mesh), (lower, lower_is_mesh)] = [upper?, lower?];
    let two = Two {
        upper: Seen::new(upper),
        lower: Seen::new(lower),
        bolt,
        is_mesh: [upper_is_mesh, lower_is_mesh],
        apart,
        threads_only: sought == Sought::Threads,
        work: Work::default(),
    };
    let taken_too_long = Openings::default();
    let most = 0.5 * bolt.bears;
    let step = STEP * bolt.nominal;
    let room = two.least_room(0);
    let search = |shadow: bool, near: Option<Points>, most: f64| Search {
        shadow,
        near,
        step,
        storey: 0.5 * bolt.least_hole(),
        most,
        reach: two.reach(),
    };
    let in_the_upper = || {
        let mut found = lanes(&two.upper, &there, &search(true, None, most), &two.work)?;
        found.retain(|lane| lane.far >= room);
        Some(found)
    };
    // (A hole of the thread's width is one of the lower part.)
    let (of_upper, of_lower) = match sought {
        Sought::Threads => (Vec::new(), search(false, None, two.of_a_thread())),
        Sought::Any => {
            let Some(of_upper) = in_the_upper() else {
                return Ok(taken_too_long);
            };
            // (No bolt is in an opening of the lower part that is under none of the upper one.)
            let mut under = Points::new(2.0 * most + step);
            let each = of_upper.iter().flat_map(|lane| lane.points(most));
            each.for_each(|at| under.put(at));
            (of_upper, search(false, Some(under), most))
        }
    };
    let Some(mut of_lower) = lanes(&two.lower, &there, &of_lower, &two.work) else {
        return Ok(taken_too_long);
    };
    // Nobody knows whether a hole of few facets is one for this bolt.
    let core = 0.5 * bolt.core();
    let few = |lane: &&Lane| (FEW_FACETS * core..two.least_room(1)).contains(&lane.far);
    let narrow = of_lower.iter().filter(few).filter(|_| has_a_mesh);
    let mut narrow = narrow.flat_map(|lane| {
        let each = lane.points(step).map(|p| lane.nearest(p));
        each.filter_map(|s| two.under_the_upper(lane, s, most))
    });
    let unsure = narrow.any(|at| two.holds(at) && !two.look(at).is_some_and(|l| l.threaded));
    of_lower.retain(|lane| lane.far >= two.least_room(1));
    // (A round groove has the same middle at every height: one is enough, and that where it is the narrowest.)
    of_lower.sort_by(|a, b| a.far.total_cmp(&b.far));
    let mut lines: BTreeSet<[i64; 4]> = BTreeSet::new();
    of_lower.retain(|lane| lines.insert(lane.line()));

    // (Most openings are straight. Round a bend it is gone from one piece of the middle to the next.)
    let mut round_the_bend: Option<Vec<Lane>> = None;
    let mut on_the_axis = |at: [f64; 2]| -> Option<bool> {
        let straight = |to: [f64; 2]| gets_across(&two.upper, [at, to], room, &two.work);
        if axis.is_none() || straight([0.0; 2]) {
            return Some(axis.is_some());
        }
        if round_the_bend.is_none() {
            let all = match sought {
                Sought::Threads => in_the_upper()?,
                Sought::Any => of_upper.clone(),
            };
            let limits = [room, most, 2.0 * step];
            round_the_bend = Some(one_opening(&two.upper, &all, limits, &two.work));
        }
        let mut own = round_the_bend.iter().flatten();
        Some(own.any(|lane| {
            let near = lane.point(lane.nearest(at));
            beside(&near, &at, most) && straight(near)
        }))
    };
    let mut kinds: BTreeMap<(bool, Vec<i64>), Found> = BTreeMap::new();
    let known = RefCell::new(Points::new(SAME_MM));
    let mut asked = Points::new(SAME_MM);
    let of_lower = of_lower.iter().map(|lane| (lane, false));
    for (lane, of_upper) in of_lower.chain(of_upper.iter().map(|lane| (lane, true))) {
        let look = |s: f64| match of_upper {
            true => two.in_the_upper(lane.point(s), most),
            false => {
                let at = two.under_the_upper(lane, s, most)?;
                // (All that are under the same opening of the upper part come to the same place.)
                let is_known = known.borrow().has(at);
                (!is_known).then(|| Some((at, two.look(at)?))).flatten()
            }
        };
        let other = if of_upper { &two.lower } else { &two.upper };
        let [mut s, end] = lane.ends;
        // (The facets of a round opening that leans, a countersink, all have the same middle.)
        if of_upper && s == end && !asked.add(lane.point(s)) {
            continue;
        }
        let mut here = look(s);
        loop {
            if two.work.is_too_much() {
                return Ok(taken_too_long);
            }
            let mut next = ((s + PLACES * bolt.nominal).min(end), None);
            if let Some((at, look_here)) = &here {
                let mut alike = vec![*at];
                // As far as nothing changes round it, it is all the same.
                let p = lane.point(s);
                if s < end && look_here.inside {
                    let [_, on_to] = other.alike((p, lane.along), two.reach() + most, &two.work);
                    let to = (s + on_to).min(end);
                    let moved = less(*at, p);
                    let there = (to > s + step).then(|| look(to)).flatten();
                    let same = there.as_ref().is_some_and(|(at, look)| {
                        beside(&less(*at, lane.point(to)), &moved, 1e-4) && look.is_like(look_here)
                    });
                    if same {
                        let steps = ((to - s) / step).ceil();
                        let each = (1..steps as usize).map(|i| s + (to - s) * i as f64 / steps);
                        alike.extend(each.map(|s| on(lane.point(s), moved, 1.0)));
                        next = (to, there);
                    }
                }
                let is_new =
                    known.borrow_mut().add(*at) && !taken.iter().any(|t| beside(t, at, SAME_MM));
                if is_new || alike.len() > 1 {
                    let Some(on_the_axis) = on_the_axis(*at) else {
                        return Ok(taken_too_long);
                    };
                    let better = |axis: OnTheAxis| {
                        let as_high = (look_here.seat - axis.seat).abs() < 2.0 * NEAR_MM;
                        axis.first
                            && !(on_the_axis && as_high)
                            && !beside(at, &[0.0; 2], 0.5 * bolt.nominal)
                    };
                    if axis.is_some_and(better) {
                        let kind = Kind {
                            ends: vec![*at],
                            all: vec![*at],
                            holds: None,
                            threaded: look_here.threaded,
                            sure: look_here.sure,
                            on_the_axis,
                        };
                        return Ok(Openings {
                            kinds: vec![kind],
                            all: true,
                            unsure,
                            end: match look_here.sure && apart {
                                true => End::Other,
                                false => End::First,
                            },
                        });
                    }
                    let kind = kinds.entry((on_the_axis, look_here.kind.clone()));
                    let kind = kind.or_default();
                    kind.looked.push((*at, look_here.clone()));
                    kind.all.extend(alike);
                }
            }
            if s >= end {
                break;
            }
            s = next.0;
            here = next.1.or_else(|| look(s));
        }
    }
    let kinds = kinds.into_iter();
    Ok(Openings {
        kinds: kinds
            .map(|((on_the_axis, _), found)| found.kind(on_the_axis, axis.is_some()))
            .collect(),
        all: true,
        unsure,
        end: End::All,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The wall of a hole whose corners are `points` (seen from above, against the clock) at one height and
    /// `out` times as far from the middle `at` at the other one.
    fn wall(at: [f64; 2], points: &[[f64; 2]], [low, high]: [f64; 2], out: f64) -> Vec<Triangle> {
        let corner = |k: usize, up: bool| {
            let p = points[k % points.len()];
            let far = if up { out } else { 1.0 };
            [
                at[0] + far * p[0],
                at[1] + far * p[1],
                if up { high } else { low },
            ]
        };
        let of = |k: usize| {
            let [a, b] = [k, k + 1].map(|k| corner(k, false));
            let [c, d] = [k + 1, k].map(|k| corner(k, true));
            [[a, c, b], [a, d, c]]
        };
        (0..points.len()).flat_map(of).collect()
    }

    fn circle(r: f64, facets: usize) -> Vec<[f64; 2]> {
        let turn = |k: usize| std::f64::consts::TAU * k as f64 / facets as f64;
        (0..facets)
            .map(|k| [r * turn(k).cos(), r * turn(k).sin()])
            .collect()
    }

    /// What is found in a part of these triangles for an M3, seen as the upper one (`shadow`) or the lower one, and
    /// the work of it. `done`: how much of that there was before.
    fn found_after(
        done: usize,
        shadow: bool,
        triangles: Vec<Triangle>,
        half: f64,
    ) -> (Option<Vec<Lane>>, usize) {
        let part = Seen::new(triangles);
        let there = BBox {
            min: [-half, -half, 0.0],
            max: [half, half, 4.0],
        };
        let search = Search {
            shadow,
            near: None,
            step: 0.45,
            storey: 0.375,
            most: 2.75,
            reach: 2.85,
        };
        let work = Work::default();
        work.add(done);
        (lanes(&part, &there, &search, &work), work.done())
    }

    fn found(triangles: Vec<Triangle>, half: f64) -> (Vec<Lane>, usize) {
        let (lanes, work) = found_after(0, true, triangles, half);
        (lanes.expect("the end of the search"), work)
    }

    // Value: protects=an opening costs as much as it has different places: a wide one with a rounded edge of many
    // strips a little for each facet of its rim, a round one little more than one search, a long slot no more than a
    // short one, and a leaning face ten metres wide next to nothing; fails_when=every strip of an edge, every facet of
    // a hole, every point along a slot or every cell under a wide face starts a search of its own (right designs run
    // into the limit, or take minutes and gigabytes); why_new=a time says nothing on a busy machine, the work counted
    // here does; seam=none; no_claim=what the kernel takes for the places it measures
    #[test]
    fn an_opening_costs_what_it_has_of_places() {
        let vent = |at: [f64; 2]| {
            let mut all = wall(at, &circle(4.0, 60), [0.5, 3.5], 1.0);
            for strip in 0..8 {
                let turn = |k: i32| f64::from(k) * std::f64::consts::PI / 16.0;
                let [a, b] = [strip, strip + 1].map(|k| 4.5 - 0.5 * turn(k).cos());
                let [low, high] = [strip, strip + 1].map(|k| 3.5 + 0.5 * turn(k).sin());
                all.extend(wall(at, &circle(a, 60), [low, high], b / a));
            }
            all
        };
        let at = |k: i32| {
            [
                f64::from(k % 10) * 12.0 - 54.0,
                f64::from(k / 10) * 12.0 - 54.0,
            ]
        };
        let (lanes, work) = found((0..100).flat_map(|k| vent(at(k))).collect(), 60.0);
        // (Each facet of the wall under the rounded edge is asked once, too.)
        assert!(lanes.is_empty() && work < 100 * 120_000, "{work}");
        let hole = |k: i32| wall(at(k), &circle(1.7, 60), [0.0, 4.0], 1.0);
        for shadow in [true, false] {
            let holes = (0..100).flat_map(hole).collect();
            let (lanes, work) = found_after(0, shadow, holes, 60.0);
            let lanes = lanes.expect("the end of the search").len();
            assert!(
                lanes == 100 && work < 100 * 5_000,
                "{shadow}: {lanes} {work}"
            );
        }
        // (Where there is too much, nothing is told rather than a part of it.)
        let (lanes, _) = found_after(super::super::seen::MAX_WORK, true, hole(0), 60.0);
        assert!(lanes.is_none());

        let slot = |long: f64| {
            let [x, y] = [0.5 * long, 1.7];
            let corners = [[-x, -y], [x, -y], [x, y], [-x, y]];
            found(wall([0.0; 2], &corners, [0.0, 4.0], 1.0), 500.0)
        };
        let [(short, few), (long, many)] = [20.0, 100.0].map(slot);
        assert!(many < 2 * few, "{few}, {many}");
        let reaches = |lanes: &[Lane], x: f64| {
            let mut ends = lanes.iter().flat_map(|l| l.ends.map(|s| l.point(s)));
            ends.any(|p| beside(&p, &[x, 0.0], 1e-3))
        };
        for (lanes, x) in [(&short, 8.3), (&long, 48.3)] {
            assert!(reaches(lanes, x) && reaches(lanes, -x), "{x}");
            assert!(lanes.len() < 60, "{}", lanes.len());
        }

        let corner = |x: f64, y: f64| [5000.0 * x, 5000.0 * y, 300.0 + 175.0 * x];
        let [a, b, c, d] = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
        let [a, b, c, d] = [a, b, c, d].map(|p| corner(p[0], p[1]));
        let (lanes, work) = found(vec![[a, b, c], [a, c, d]], 5000.0);
        assert!(lanes.is_empty() && work < 1_000_000, "{work}");
    }
}
