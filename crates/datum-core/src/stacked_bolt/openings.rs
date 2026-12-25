//! The places a bolt can stand in where no round hole says it: along a slot, in a window, a square hole, a
//! keyhole, in either part.
//!
//! A round hole has an axis. Any other opening has a middle: the points whose nearest walls stand on both sides
//! of them ([`middle`]), one of a square hole, a line of them along a slot. Where such a middle is too far
//! from its walls for the bolt's head to bear on both, the opening is a wide one, and nothing in it holds a bolt.
//! So a bolt can stand at the middles of the openings of the upper part, and at those of the lower one that the
//! upper one leaves open. Which of them are places, and how many of those are alike, is read off the triangles of
//! the two parts here ([`Two::look`]); one of each kind is then measured as a round hole is.

use super::{beside, hole_from, Shank};
use crate::bearing::{
    highest_of_mesh, in_triangles, of_triangles, round, seen_between, Footprint, Lies, Stretch,
};
use crate::geom::{BBox, GeometryBackend, GeometryResult, Handle};
use std::cell::Cell;
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

type Triangle = [[f64; 3]; 3];

/// A point on a wall every so many widths of the bolt: as close are the places along a slot.
const STEP: f64 = 0.15;

/// Places nearer to each other than this (mm) are one.
const SAME_MM: f64 = 0.02;

/// What two places have is alike when it differs by less than this (mm).
const ALIKE_MM: f64 = 0.02;

/// Walls that look at each other within this (the cosine of half the angle between them) are on both sides of
/// what is between them.
const BOTH_SIDES: f64 = 0.45;

/// So many distances from walls to points are measured at most; beyond that some openings stay unknown.
const MAX_WORK: usize = 40_000_000;

/// So many points are looked at at most.
const MAX_POINTS: usize = 20_000;

/// Places where a bolt has the same.
pub(super) type Alike = Vec<[f64; 2]>;

/// The places in openings that are not round, by what a bolt has there.
pub(super) struct Openings {
    /// Where the lower part has a hole of the thread's width.
    pub threaded: Vec<Alike>,
    /// Where it is merely open.
    pub open: Vec<Alike>,
    /// Whether all openings were looked at.
    pub all: bool,
    /// Whether there is one that may be a hole for this bolt or none: of a mesh, and a little narrower than the
    /// core of the thread.
    pub unsure: bool,
}

/// A part of the two, seen along `+Z`.
struct Seen {
    triangles: Vec<Triangle>,
    /// Those that are not level, and which of them may be near a cell of a net.
    walls: Vec<Triangle>,
    net: BTreeMap<[i64; 2], Vec<u32>>,
    cell: f64,
    /// All that is within `reach` of a line on such a tile, for those that were asked for.
    tiles: BTreeMap<[i64; 2], Vec<Triangle>>,
    reach: f64,
    top: f64,
}

/// A wall's nearest point: how far it is, and the direction from there.
type Near = (f64, [f64; 2]);

fn cell_of(at: [f64; 2], cell: f64) -> [i64; 2] {
    at.map(|x| (x / cell).floor() as i64)
}

fn less(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

fn on(p: [f64; 2], v: [f64; 2], by: f64) -> [f64; 2] {
    [p[0] + by * v[0], p[1] + by * v[1]]
}

/// The outwards direction of `t` as far as it is level (its length: 1 for an upright one). `None`: `t` is
/// level, or no triangle.
fn outwards(t: &Triangle) -> Option<[f64; 2]> {
    let [u, v] = [1, 2].map(|k| -> [f64; 3] { std::array::from_fn(|i| t[k][i] - t[0][i]) });
    let out = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let long = out.iter().map(|x| x * x).sum::<f64>().sqrt();
    let level = [out[0] / long, out[1] / long];
    (long > 0.0 && level[0].hypot(level[1]) > 1e-6).then_some(level)
}

/// Where the part of `t` over the height `above` is nearest to `p`, seen along the axis. `None`: it has none.
fn nearest(t: &Triangle, above: f64, p: [f64; 2]) -> Option<Near> {
    let mut corners = [[0.0; 2]; 4];
    let mut n = 0;
    for k in 0..3 {
        let (a, b) = (t[k], t[(k + 1) % 3]);
        if a[2] >= above {
            corners[n] = [a[0], a[1]];
            n += 1;
        }
        if (a[2] >= above) != (b[2] >= above) {
            let s = (above - a[2]) / (b[2] - a[2]);
            corners[n] = [a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])];
            n += 1;
        }
    }
    let mut best: Option<Near> = None;
    let mut sides = [0; 2];
    for k in 0..n {
        let (a, b) = (corners[k], corners[(k + 1) % n]);
        let d = less(b, a);
        let from = less(p, a);
        let long = d[0] * d[0] + d[1] * d[1];
        let s = match long > 0.0 {
            true => ((from[0] * d[0] + from[1] * d[1]) / long).clamp(0.0, 1.0),
            false => 0.0,
        };
        let turn = d[0] * from[1] - d[1] * from[0];
        sides[usize::from(turn > 0.0)] += usize::from(turn.abs() > 1e-9 * long.sqrt());
        let off = less(p, on(a, d, s));
        let far = off[0].hypot(off[1]);
        if best.is_none_or(|b| far < b.0) {
            best = Some((far, off.map(|x| x / far)));
        }
    }
    // (Under it, or over it.)
    match n > 2 && sides.contains(&n) {
        true => Some((0.0, [0.0; 2])),
        false => best,
    }
}

/// Which way leads away from walls that lie in these directions, and how fast (0: they are all round).
fn away(walls: impl Iterator<Item = [f64; 2]>) -> (f64, [f64; 2]) {
    let mut turns: Vec<f64> = walls.map(|d| d[1].atan2(d[0])).collect();
    turns.sort_by(f64::total_cmp);
    let (Some(first), Some(last)) = (turns.first(), turns.last()) else {
        return (0.0, [0.0; 2]);
    };
    // The widest gap between two of them: from which one on, and how wide.
    let mut widest = (*last, first + TAU - last);
    for w in turns.windows(2) {
        if w[1] - w[0] > widest.1 {
            widest = (w[0], w[1] - w[0]);
        }
    }
    let half = 0.5 * (TAU - widest.1);
    let middle = widest.0 + widest.1 + half;
    let speed = if half < 0.5 * PI { half.cos() } else { 0.0 };
    (speed, [middle.cos(), middle.sin()])
}

/// The middle of an opening.
#[derive(Clone, Copy)]
struct Middle {
    at: [f64; 2],
    /// How far its walls are.
    far: f64,
    /// The way along the opening, where it goes on as wide.
    along: Option<[f64; 2]>,
}

impl Seen {
    /// `cell`: how far from a wall is looked at; `reach`: how far from a line.
    fn new(triangles: Vec<Triangle>, there: &BBox, [cell, reach]: [f64; 2]) -> Seen {
        let top = triangles.iter().flatten().map(|p| p[2]);
        let mut seen = Seen {
            top: top.fold(f64::NEG_INFINITY, f64::max),
            walls: Vec::new(),
            net: BTreeMap::new(),
            cell,
            tiles: BTreeMap::new(),
            reach,
            triangles,
        };
        for t in &seen.triangles {
            let ends = [0, 1].map(|k| {
                let x = t.map(|p| p[k]);
                [
                    x[0].min(x[1]).min(x[2]).max(there.min[k] - cell),
                    x[0].max(x[1]).max(x[2]).min(there.max[k] + cell),
                ]
            });
            if ends.iter().any(|e| e[0] > e[1]) || outwards(t).is_none() {
                continue;
            }
            let k = seen.walls.len() as u32;
            seen.walls.push(*t);
            let [low, high] = [0, 1].map(|i| cell_of(ends.map(|e| e[i]), cell));
            for x in low[0]..=high[0] {
                for y in low[1]..=high[1] {
                    let middle = [x, y].map(|i| (i as f64 + 0.5) * cell);
                    let near = (low == high)
                        || nearest(t, f64::NEG_INFINITY, middle).is_some_and(|n| n.0 < 0.71 * cell);
                    if near {
                        seen.net.entry([x, y]).or_default().push(k);
                    }
                }
            }
        }
        seen
    }

    /// The walls within `far` of `p`.
    fn near(&self, p: [f64; 2], far: f64) -> Vec<u32> {
        let [low, high] = [-far, far].map(|by| cell_of(p.map(|x| x + by), self.cell));
        let mut found = Vec::new();
        for x in low[0]..=high[0] {
            for y in low[1]..=high[1] {
                found.extend(self.net.get(&[x, y]).into_iter().flatten().copied());
            }
        }
        found.sort_unstable();
        found.dedup();
        found
    }

    /// How far what these walls have over the height `above` is from `p`.
    fn far(&self, walls: &[u32], above: f64, p: [f64; 2], work: &Cell<usize>) -> f64 {
        work.set(work.get() + walls.len());
        let each = walls.iter().filter_map(|&k| {
            let wall = self.walls.get(k as usize)?;
            nearest(wall, above, p).map(|n| n.0)
        });
        each.fold(f64::INFINITY, f64::min)
    }

    /// The triangles within `reach` of `at`, and more.
    fn tile(&mut self, at: [f64; 2]) -> &[Triangle] {
        let (far, wide) = (self.reach, 4.0 * self.reach);
        let key = cell_of(at, wide);
        let triangles = &self.triangles;
        self.tiles.entry(key).or_insert_with(|| {
            let low = key.map(|i| i as f64 * wide - far);
            let high = low.map(|x| x + wide + 2.0 * far);
            let near = triangles.iter().filter(|t| meets(t, low, high));
            near.copied().collect()
        })
    }

    /// The triangles within `reach` of `at`, seen from there.
    fn round(&mut self, at: [f64; 2]) -> Vec<Triangle> {
        let far = self.reach;
        let [low, high] = [-far, far].map(|by| at.map(|x| x + by));
        let near = self.tile(at).iter().filter(|t| meets(t, low, high));
        near.map(|t| moved(t, at)).collect()
    }

    /// Whether the part is on every side of `at` between two heights. `near`: what is right round that.
    fn is_round(&self, at: [f64; 2], near: &[Triangle], heights: [f64; 2]) -> bool {
        if heights[1] - heights[0] <= 1e-6 {
            return false;
        }
        let near = seen_between(near, heights);
        if round(&near) == Some(Lies::Round) {
            return true;
        }
        // (With some of it in each eighth of the turn there is no need to look at the rest.)
        let mut eighths = 0_u8;
        let mut all = near;
        for t in &self.triangles {
            for p in seen_between(&[moved(t, at)], heights) {
                let steep = p[0].abs() < p[1].abs();
                eighths |=
                    1 << (u8::from(p[0] > 0.0) + 2 * u8::from(p[1] > 0.0) + 4 * u8::from(steep));
                all.push(p);
            }
            if eighths == u8::MAX {
                return true;
            }
        }
        round(&all) == Some(Lies::Round)
    }
}

/// The middle of the opening `from` is in, as each of the `parts` is over a height: from there away from the
/// nearest walls, until some are on both sides ([`BOTH_SIDES`]; `sides`: how nearly). `None`: none of them are
/// within `most` (mm).
fn middle(
    parts: &[(&Seen, f64)],
    from: [f64; 2],
    (sides, most): (f64, f64),
    work: &Cell<usize>,
) -> Option<Middle> {
    // How near a wall is: of which part, and which of its own.
    let nearest = |(part, k): (usize, u32), p: [f64; 2]| -> Option<Near> {
        let (part, above) = parts.get(part)?;
        nearest(part.walls.get(k as usize)?, *above, p)
    };
    let mut p = from;
    let mut walls: Vec<(usize, u32)> = Vec::new();
    let mut gathered: Option<[f64; 2]> = None;
    const TURNS: usize = 60;
    for turn in 0..=TURNS {
        if gathered.is_none_or(|g| !beside(&g, &p, most)) {
            let of = |(i, (part, _)): (usize, &(&Seen, f64))| {
                let near = part.near(p, 2.5 * most).into_iter();
                near.map(|k| (i, k)).collect::<Vec<_>>()
            };
            walls = parts.iter().enumerate().flat_map(of).collect();
            walls.retain(|&k| nearest(k, p).is_some());
            gathered = Some(p);
        }
        work.set(work.get() + walls.len());
        let near = walls.iter().filter_map(|&k| Some((k, nearest(k, p)?)));
        let mut near: Vec<((usize, u32), Near)> = near.collect();
        near.sort_by(|a, b| a.1 .0.total_cmp(&b.1 .0));
        let far = near.first()?.1 .0;
        if far >= most || far <= 1e-9 {
            return None;
        }
        let others = near.split_off(near.partition_point(|n| n.1 .0 <= far + 1e-4));
        let (speed, to) = away(near.iter().map(|n| n.1 .1));
        if speed < sides || turn == TURNS {
            let first = near.first()?.1 .1;
            let slot = near.iter().all(|n| {
                let across = n.1 .1[0] * first[1] - n.1 .1[1] * first[0];
                across.abs() < 0.05
            });
            let along = (slot && speed < sides).then_some([-first[1], first[0]]);
            return Some(Middle { at: p, far, along });
        }
        // As far as no other wall is nearer than these: but not past one.
        let own: Vec<(usize, u32)> = near.iter().map(|n| n.0).collect();
        let most_by = (most - far) / speed + 1e-3;
        let mut by = most_by.min(1.8 * far / (1.0 - speed).max(1e-9));
        let is_far = |k: (usize, u32), by: f64| {
            work.set(work.get() + 1);
            nearest(k, on(p, to, by)).map_or(f64::INFINITY, |n| n.0)
        };
        let from_own = |by: f64| {
            own.iter()
                .map(|&k| is_far(k, by))
                .fold(f64::INFINITY, f64::min)
        };
        loop {
            let here = from_own(by);
            let nearer = |n: &&((usize, u32), Near)| n.1 .0 - by < here && is_far(n.0, by) < here;
            let Some((k, _)) = others.iter().find(nearer) else {
                break;
            };
            let (mut low, mut high) = (0.0, by);
            while high - low > 1e-7 {
                let middle = 0.5 * (low + high);
                match is_far(*k, middle) < from_own(middle) {
                    true => high = middle,
                    false => low = middle,
                }
            }
            by = low;
        }
        p = on(p, to, by.max(1e-6));
    }
    None
}

/// Whether the box of `t` meets this one, seen along the axis.
fn meets(t: &Triangle, low: [f64; 2], high: [f64; 2]) -> bool {
    (0..2).all(|k| t.iter().any(|p| p[k] >= low[k]) && t.iter().any(|p| p[k] <= high[k]))
}

fn moved(t: &Triangle, at: [f64; 2]) -> Triangle {
    t.map(|p| [p[0] - at[0], p[1] - at[1], p[2]])
}

/// A place, as far as triangles tell it.
struct Look {
    /// Whether the lower part has a hole of the thread's width there.
    threaded: bool,
    /// How high the hole's floor is.
    floor: f64,
    /// What decides how far the bolt gets there.
    kind: Vec<i64>,
}

/// A hole of a mesh that is narrower than the core of the thread, but no less than this share of it, may be a
/// round one of few facets.
const FEW_FACETS: f64 = 0.9;

/// The upper and the lower part.
struct Two {
    upper: Seen,
    lower: Seen,
    bolt: Shank,
}

impl Two {
    fn within(&self, outer: f64) -> Footprint {
        Footprint {
            inner: self.bolt.core(),
            outer,
        }
    }

    /// How high its head sits on what the upper part has round it. `None`: that does not let it through, or
    /// does not hold its head.
    fn seat(&self, upper: &[Triangle]) -> Option<f64> {
        let bolt = self.bolt;
        let over = of_triangles(upper, &[], self.within(bolt.bears), ends(upper)?);
        if over.is_empty() || over.iter().any(|s| !s.free) {
            return None;
        }
        let ring = Footprint {
            inner: bolt.nominal,
            outer: bolt.bears,
        };
        highest_of_mesh(upper, ring, f64::INFINITY)
    }

    /// What a bolt has at `at`. `None`: it cannot stand there. (As [`super::place_on`] has it.)
    fn look(&mut self, at: [f64; 2]) -> Option<Look> {
        let bolt = self.bolt;
        let (upper, lower) = (self.upper.round(at), self.lower.round(at));
        let seat = self.seat(&upper)?;
        let under = seat + bolt.washer;
        let has = |outer: f64| -> Vec<Stretch> {
            let ends = ends(&lower).map(|[low, high]| [low, high.min(under)]);
            let ends = ends.filter(|[low, high]| high - low > 1e-5);
            ends.map_or(Vec::new(), |ends| {
                of_triangles(&lower, &[], self.within(outer), ends)
            })
        };
        let thread = has(bolt.thread());
        let threaded = hole_from(&thread, bolt, under).is_some();
        let floor = thread.iter().find(|s| s.floor()).map(|s| s.high);
        let floor = floor.unwrap_or(f64::NEG_INFINITY);
        let hole = floor + bolt.least_hole();
        if !threaded && (self.lower.top <= hole || !self.lower.is_round(at, &lower, [hole, under]))
        {
            return None;
        }
        let tip = under - bolt.length;
        let inside = highest_of_mesh(
            &upper,
            Footprint {
                inner: 0.0,
                outer: bolt.head,
            },
            tip,
        );
        let mut kind = vec![
            measure(seat),
            i64::from(self.lower.is_round(at, &lower, [tip, under])),
            i64::from(inside.is_some_and(|z| z > tip - 0.5 * ALIKE_MM)),
        ];
        for stretches in [thread, has(bolt.head)] {
            kind.push(-1);
            for s in stretches {
                let is = [s.round, s.facing, s.free].map(i64::from);
                kind.push(is[0] + 2 * is[1] + 4 * is[2]);
                kind.extend([s.low, s.high].map(measure));
            }
        }
        Some(Look {
            threaded,
            floor,
            kind,
        })
    }
}

fn measure(z: f64) -> i64 {
    (z / ALIKE_MM).round() as i64
}

/// From a little below to a little over these triangles. `None`: there are none.
fn ends(triangles: &[Triangle]) -> Option<[f64; 2]> {
    let z = || triangles.iter().flatten().map(|p| p[2]);
    Some([z().reduce(f64::min)? - 1.0, z().reduce(f64::max)? + 1.0])
}

/// The triangles of `part`: its own where it is a mesh.
fn triangles(backend: &mut impl GeometryBackend, part: Handle) -> GeometryResult<Vec<Triangle>> {
    let mesh = backend.mesh_triangles(part)?;
    if !mesh.is_empty() && backend.face_count(part)? == mesh.len() {
        return Ok(mesh);
    }
    in_triangles(backend, part)
}

/// Points no two of which are nearer to each other than `apart` (mm).
struct Points {
    apart: f64,
    all: Vec<[f64; 2]>,
    of: BTreeMap<[i64; 2], Vec<usize>>,
}

impl Points {
    fn new(apart: f64) -> Points {
        Points {
            apart,
            all: Vec::new(),
            of: BTreeMap::new(),
        }
    }

    /// Whether one of them is nearer to `at` than `apart`.
    fn has(&self, at: [f64; 2]) -> bool {
        let [x, y] = cell_of(at, self.apart);
        let near = (-1..=1).flat_map(|i| (-1..=1).map(move |j| [x + i, y + j]));
        let mut near = near.filter_map(|c| self.of.get(&c)).flatten();
        near.any(|&k| beside(&self.all[k], &at, self.apart))
    }

    /// Whether it is a new one.
    fn add(&mut self, at: [f64; 2]) -> bool {
        let new = !self.has(at);
        if new {
            self.put(at);
        }
        new
    }

    fn put(&mut self, at: [f64; 2]) {
        let cell = cell_of(at, self.apart);
        self.of.entry(cell).or_default().push(self.all.len());
        self.all.push(at);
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
        let far = t.map(|p| (p[0] * out[0] + p[1] * out[1]) / out[0].hypot(out[1]));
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
    let along = |p: &[f64; 2]| p[1] * out[0] - p[0] * out[1];
    let first = points.iter().min_by(|a, b| along(a).total_cmp(&along(b)))?;
    let last = points.iter().max_by(|a, b| along(a).total_cmp(&along(b)))?;
    Some(([*first, *last], height))
}

/// How the openings of a part are looked for ([`middles`]).
struct Search<'a> {
    /// In the part as a whole, or over the wall beside each.
    shadow: bool,
    /// The axes of its round holes, which are left out.
    round: &'a [[f64; 2]],
    /// Only within its `apart` of these. `None`: everywhere.
    near: Option<Points>,
    /// A wall is looked at once in so many mm, along and up.
    step: f64,
    storey: f64,
    /// Walls farther apart than twice this (mm) are of no opening.
    most: f64,
}

/// The middles of the openings of `part` within the box `there`, each with the height over which the part is
/// looked at. `None`: there is too much to look at.
fn middles(
    part: &Seen,
    there: &BBox,
    search: &Search<'_>,
    work: &Cell<usize>,
) -> Option<Vec<(Middle, f64)>> {
    let Search {
        shadow,
        round,
        ref near,
        step,
        storey,
        most,
    } = *search;
    let mut found: Vec<(Middle, f64)> = Vec::new();
    let mut known: BTreeMap<i64, Points> = BTreeMap::new();
    // (Two triangles make a wall, there may be several over each other, and thousands in a round one.)
    let mut feet: BTreeMap<(i64, bool, bool), Points> = BTreeMap::new();
    let mut wide: BTreeMap<(usize, i64), f64> = BTreeMap::new();
    let mut closed: Vec<([f64; 2], f64)> = Vec::new();
    let close = |closed: &mut Vec<([f64; 2], f64)>, hole: ([f64; 2], f64)| {
        let same = |c: &([f64; 2], f64)| {
            beside(&c.0, &hole.0, SAME_MM) && (c.1 - hole.1).abs() < 0.1 * most
        };
        if !closed.iter().any(same) {
            closed.push(hole);
        }
    };
    for t in &part.walls {
        let Some(out) = outwards(t).filter(|out| out[0].hypot(out[1]) > 0.3) else {
            continue;
        };
        let Some((ends, height)) = foot(t, out, shadow) else {
            continue;
        };
        let above = if shadow { f64::NEG_INFINITY } else { height };
        let level = if shadow { 0 } else { measure(height) };
        let line = less(ends[1], ends[0]);
        let long = line[0].hypot(line[1]);
        let points = (long / step).ceil().clamp(1.0, 1e5);
        for i in 0..points as usize {
            let foot = on(ends[0], line, (i as f64 + 0.5) / points);
            if (0..2).any(|k| foot[k] < there.min[k] - most || foot[k] > there.max[k] + most)
                || near.as_ref().is_some_and(|near| !near.has(foot))
            {
                continue;
            }
            let up = if shadow { 0.0 } else { height / storey };
            let side = (up.floor() as i64, out[0] > 0.0, out[1] > 0.0);
            let feet = feet.entry(side).or_insert_with(|| Points::new(0.25 * step));
            if !feet.add(foot) {
                continue;
            }
            // (One of many small ones round a middle that is known.)
            let of_closed = |(at, far): &([f64; 2], f64)| {
                let off = less(foot, *at);
                (off[0].hypot(off[1]) - far).abs() < 0.25 * most
            };
            if long < step && closed.iter().any(of_closed) {
                continue;
            }
            // (The wall of a round hole.)
            let of_round = round.iter().enumerate().find_map(|(k, axis)| {
                if !beside(axis, &foot, 2.0 * most) {
                    return None;
                }
                let wide = *wide.entry((k, level)).or_insert_with(|| {
                    let walls = part.near(*axis, 2.0 * most);
                    part.far(&walls, above, *axis, work)
                });
                beside(axis, &foot, wide + 0.5 * step).then_some((*axis, wide))
            });
            if let Some(hole) = of_round {
                close(&mut closed, hole);
                continue;
            }
            if work.get() > MAX_WORK || found.len() > MAX_POINTS {
                return None;
            }
            let from = on(foot, out, 1e-3 / out[0].hypot(out[1]));
            let Some(middle) = middle(&[(part, above)], from, (BOTH_SIDES, most), work) else {
                continue;
            };
            if middle.along.is_none() {
                close(&mut closed, (middle.at, middle.far));
            }
            let inside = (0..2).all(|k| (there.min[k]..=there.max[k]).contains(&middle.at[k]));
            let known = known.entry(level).or_insert_with(|| Points::new(SAME_MM));
            if inside && known.add(middle.at) {
                found.push((middle, above));
            }
        }
    }
    Some(found)
}

impl Two {
    /// The middle of an opening of the lower part, moved along that to the middle of the one over it: a bolt is
    /// put in there where the two cross. `None`: the upper part covers it.
    fn under_the_upper(
        &mut self,
        (middle, above): (Middle, f64),
        most: f64,
        work: &Cell<usize>,
    ) -> Option<[f64; 2]> {
        let mut p = middle.at;
        let tile = self.upper.tile(p);
        if tile.iter().any(|t| crate::bearing::over(t, p).is_some()) {
            return None;
        }
        let Some(along) = middle.along else {
            return Some(p);
        };
        let clear = |part: &Seen, above: f64, q: [f64; 2]| {
            part.far(&part.near(q, most), above, q, work).min(most)
        };
        let mut far = clear(&self.upper, f64::NEG_INFINITY, p);
        let mut by = 0.5 * most;
        for _ in 0..200 {
            if by < 1e-5 || far >= most {
                break;
            }
            let step = by.min(0.9 * far);
            let better = [step, -step].into_iter().find_map(|by| {
                let q = on(p, along, by);
                let there = clear(&self.upper, f64::NEG_INFINITY, q);
                let as_wide = || clear(&self.lower, above, q) > middle.far - 1e-3;
                (there > far + 1e-6 && as_wide()).then_some((q, there))
            });
            match better {
                Some(better) => (p, far) = better,
                None => by *= 0.5,
            }
        }
        Some(p)
    }
}

/// The [`Openings`] of two parts, the `upper` one first, that are no round holes: neither of `round`, the axes of
/// those that each part has, nor beside `taken`.
pub(super) fn openings(
    backend: &mut impl GeometryBackend,
    (parts, there): ([Handle; 2], BBox),
    bolt: Shank,
    round: [&[[f64; 2]]; 2],
    taken: &[[f64; 2]],
) -> GeometryResult<Openings> {
    let most = 0.5 * bolt.bears;
    let nothing = |all: bool| Openings {
        threaded: Vec::new(),
        open: Vec::new(),
        all,
        unsure: false,
    };
    if (0..2).any(|k| there.min[k] >= there.max[k]) {
        return Ok(nothing(true));
    }
    let is_mesh = !backend.mesh_triangles(parts[1])?.is_empty();
    let [upper, lower] = parts.map(|p| triangles(backend, p));
    let reach = 0.5 * bolt.bears.max(bolt.head) + 0.1;
    let [upper, lower] = [upper?, lower?].map(|t| Seen::new(t, &there, [most, reach]));
    let work = Cell::new(0);
    let mut search = Search {
        shadow: true,
        round: round[0],
        near: None,
        step: STEP * bolt.nominal,
        storey: 0.5 * bolt.least_hole(),
        most,
    };
    let Some(of_upper) = middles(&upper, &there, &search, &work) else {
        return Ok(nothing(false));
    };
    // (No bolt is in an opening of the lower part that is under none of the upper one.)
    let mut under = Points::new(2.0 * most + search.step);
    let of_upper_at = of_upper.iter().map(|(m, _)| m.at);
    of_upper_at
        .chain(round[0].iter().copied())
        .for_each(|at| under.put(at));
    (search.shadow, search.round, search.near) = (false, round[1], Some(under));
    let of_lower = middles(&lower, &there, &search, &work);
    let Some(of_lower) = of_lower else {
        return Ok(nothing(false));
    };
    let mut two = Two { upper, lower, bolt };
    let mut points = Points::new(SAME_MM);
    let mut narrow: Vec<[f64; 2]> = Vec::new();
    let core = 0.5 * bolt.core();
    for of_lower in of_lower {
        if let Some(at) = two.under_the_upper(of_lower, most, &work) {
            points.add(at);
            let free = core - crate::bearing::CHORD_MM;
            if is_mesh && (FEW_FACETS * core..free).contains(&of_lower.0.far) {
                narrow.push(at);
            }
        }
    }
    // (Nobody knows whether such a hole is one for this bolt.)
    let unsure = narrow.into_iter().any(|at| {
        let upper = two.upper.round(at);
        two.seat(&upper).is_some() && !two.look(at).is_some_and(|l| l.threaded)
    });
    let first_of_upper = points.all.len();
    for (middle, _) in of_upper {
        points.add(middle.at);
    }
    let mut kinds: [BTreeMap<Vec<i64>, Alike>; 2] = Default::default();
    for (k, mut at) in points.all.iter().copied().enumerate() {
        if taken.iter().any(|t| beside(t, &at, SAME_MM)) {
            continue;
        }
        let Some(mut look) = two.look(at) else {
            continue;
        };
        // Over an opening that a nut or an insert may fill, the bolt is in the middle of that, or of what both
        // openings have in common.
        if k >= first_of_upper && !look.threaded {
            let over = look.floor + bolt.least_hole();
            let sizes = (BOTH_SIDES, most);
            let of_lower = middle(&[(&two.lower, over)], at, sizes, &work);
            if let Some(of_lower) = of_lower.filter(|m| beside(&m.at, &at, most)) {
                let there = two.under_the_upper((of_lower, over), most, &work);
                let there = there.and_then(|at| Some((at, two.look(at)?)));
                let there = there.or_else(|| {
                    let both = [(&two.lower, over), (&two.upper, f64::NEG_INFINITY)];
                    let at = middle(&both, at, (0.02, most), &work)?.at;
                    Some((at, two.look(at)?))
                });
                if let Some(there) = there {
                    (at, look) = there;
                }
            }
        }
        let kind = &mut kinds[usize::from(look.threaded)];
        kind.entry(look.kind).or_default().push(at);
    }
    let [open, threaded] = kinds.map(|kinds| -> Vec<Alike> { kinds.into_values().collect() });
    let few = |places: &Vec<Alike>| places.len() <= super::MAX_PLACES;
    Ok(Openings {
        all: few(&open) && few(&threaded) && work.get() <= MAX_WORK,
        unsure,
        threaded: threaded.into_iter().take(super::MAX_PLACES).collect(),
        open: open.into_iter().take(super::MAX_PLACES).collect(),
    })
}
