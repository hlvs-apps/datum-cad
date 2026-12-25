//! A part seen along `+Z`, by its triangles: what is where, how far its walls are from a point, and where the
//! middle of an opening is. All of it asks one tree of boxes, so nothing here costs as much as the part has
//! triangles, or as its faces are wide.

use crate::bearing::{over, round, seen_between, widest_open, Lies, ON_THE_LINE};
use crate::collide::BoxTree;
use std::cell::Cell;
use std::f64::consts::{PI, TAU};

pub(super) type Triangle = [[f64; 3]; 3];

/// How far something is, and the direction from there.
type Near = (f64, [f64; 2]);

/// Walls that look at each other within this (the cosine of half the angle between them) are on both sides of
/// what is between them.
pub(super) const BOTH_SIDES: f64 = 0.45;

/// How far (mm) along a slot it is looked at once whether that goes on alike.
const LONG_MM: f64 = 60.0;

/// So many boxes and triangles are looked at at most, all in all. (A hundred vents with rounded edges take less than
/// ten million.)
pub(super) const MAX_WORK: usize = 400_000_000;

/// How much was looked at.
#[derive(Default)]
pub(super) struct Work(Cell<usize>);

impl Work {
    pub(super) fn add(&self, n: usize) {
        self.0.set(self.0.get().saturating_add(n));
    }

    pub(super) fn done(&self) -> usize {
        self.0.get()
    }

    pub(super) fn is_too_much(&self) -> bool {
        self.done() > MAX_WORK
    }
}

pub(super) fn less(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

pub(super) fn on(p: [f64; 2], v: [f64; 2], by: f64) -> [f64; 2] {
    [p[0] + by * v[0], p[1] + by * v[1]]
}

pub(super) fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

pub(super) fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// The outwards direction of `t` (its length: 1). `None`: it is no triangle.
pub(super) fn normal(t: &Triangle) -> Option<[f64; 3]> {
    let [u, v] = [1, 2].map(|k| -> [f64; 3] { std::array::from_fn(|i| t[k][i] - t[0][i]) });
    let out = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let long = out.iter().map(|x| x * x).sum::<f64>().sqrt();
    (long > 0.0).then(|| out.map(|x| x / long))
}

/// [`normal`] as far as it is level (its length: 1 for an upright one). `None`: `t` is level, or no triangle.
pub(super) fn outwards(t: &Triangle) -> Option<[f64; 2]> {
    let [x, y, _] = normal(t)?;
    (x.hypot(y) > 1e-6).then_some([x, y])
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
        let long = dot(d, d);
        let s = match long > 0.0 {
            true => (dot(from, d) / long).clamp(0.0, 1.0),
            false => 0.0,
        };
        let turn = cross(d, from);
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

/// How far the box between `min` and `max` is from `p`, seen along the axis; endless when nothing of it is over
/// the height `above`.
fn off_the_box(min: [f64; 3], max: [f64; 3], above: f64, p: [f64; 2]) -> f64 {
    let off = [0, 1].map(|k| (min[k] - p[k]).max(p[k] - max[k]).max(0.0));
    match max[2] >= above {
        true => off[0].hypot(off[1]),
        false => f64::INFINITY,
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
pub(super) struct Middle {
    pub at: [f64; 2],
    /// How far its walls are.
    pub far: f64,
    /// The way along the opening, where it goes on as wide.
    pub along: Option<[f64; 2]>,
}

/// A part.
pub(super) struct Seen {
    pub triangles: Vec<Triangle>,
    tree: BoxTree,
    pub top: f64,
    pub bottom: f64,
}

impl Seen {
    pub(super) fn new(triangles: Vec<Triangle>) -> Seen {
        let heights = || triangles.iter().flatten().map(|p| p[2]);
        Seen {
            top: heights().fold(f64::NEG_INFINITY, f64::max),
            bottom: heights().fold(f64::INFINITY, f64::min),
            tree: BoxTree::of(&triangles),
            triangles,
        }
    }

    fn triangle(&self, k: u32) -> &Triangle {
        &self.triangles[k as usize]
    }

    /// What of it over the height `above` is nearest to `p`, and how far: nearer than `most`.
    fn nearest(&self, above: f64, p: [f64; 2], most: f64, work: &Work) -> Option<(u32, f64)> {
        let (limit, mut found) = (Cell::new(most), None);
        let key = |min, max| off_the_box(min, max, above, p);
        work.add(self.tree.search(key, &limit, |k| {
            let far = nearest(self.triangle(k), above, p).map(|n| n.0);
            if let Some(far) = far.filter(|far| *far < limit.get()) {
                limit.set(far);
                found = Some((k, far));
            }
        }));
        found
    }

    /// How far what it has over the height `above` is from `p` (0: that is over or under it), or `most`.
    pub(super) fn far(&self, above: f64, p: [f64; 2], most: f64, work: &Work) -> f64 {
        self.nearest(above, p, most, work).map_or(most, |n| n.1)
    }

    /// All that it has over the height `above` within `far` of `p`.
    fn within(&self, above: f64, p: [f64; 2], far: f64, work: &Work) -> Vec<(u32, Near)> {
        let mut found = Vec::new();
        let key = |min, max| off_the_box(min, max, above, p);
        work.add(self.tree.search(key, &Cell::new(far), |k| {
            let near = nearest(self.triangle(k), above, p);
            found.extend(near.filter(|n| n.0 <= far).map(|n| (k, n)));
        }));
        found.sort_unstable_by_key(|n| n.0);
        found
    }

    /// The triangles within `reach` of `at`, seen from there, and how far each is.
    pub(super) fn round(&self, at: [f64; 2], reach: f64, work: &Work) -> (Vec<Triangle>, Vec<f64>) {
        let near = self.within(f64::NEG_INFINITY, at, reach, work);
        let near = near.into_iter();
        near.map(|(k, n)| (moved(self.triangle(k), at), n.0))
            .unzip()
    }

    /// How high the uppermost face over the line at `at` is.
    pub(super) fn top_at(&self, at: [f64; 2], work: &Work) -> Option<f64> {
        let at = [0, 1].map(|k| at[k] + ON_THE_LINE[k]);
        let mut top: Option<f64> = None;
        let key = |min, max| off_the_box(min, max, f64::NEG_INFINITY, at);
        work.add(self.tree.search(key, &Cell::new(0.0), |k| {
            top = top
                .into_iter()
                .chain(over(self.triangle(k), at))
                .reduce(f64::max);
        }));
        top
    }

    /// Whether the part is on every side of `at` between two heights ([`crate::bearing::lies`]). `near`: what is
    /// right round that.
    pub(super) fn is_round(
        &self,
        at: [f64; 2],
        near: &[Triangle],
        heights: [f64; 2],
        work: &Work,
    ) -> bool {
        let [low, high] = heights;
        if high - low <= 1e-6 {
            return false;
        }
        let mut seen = seen_between(near, heights);
        loop {
            if round(&seen) == Some(Lies::Round) {
                return true;
            }
            // Anything of it on the open side, as far out as there is?
            let to = widest_open(&seen).unwrap_or([1.0, 0.0]);
            let out = |p: [f64; 2]| dot(less(p, at), to);
            let key = |min: [f64; 3], max: [f64; 3]| {
                let corner = [0, 1].map(|k| if to[k] > 0.0 { max[k] } else { min[k] });
                match max[2] >= low && min[2] <= high {
                    true => -out(corner),
                    false => f64::INFINITY,
                }
            };
            let (limit, mut found) = (Cell::new(-1e-9), None);
            work.add(self.tree.search(key, &limit, |k| {
                for p in seen_between(&[moved(self.triangle(k), at)], heights) {
                    // (Not one that is known, at the very edge of it.)
                    let ahead = dot(p, to) > 2e-6 * p[0].hypot(p[1]);
                    if ahead && -dot(p, to) < limit.get() {
                        limit.set(-dot(p, to));
                        found = Some(p);
                    }
                }
            }));
            match found {
                Some(p) => seen.push(p),
                None => return false,
            }
        }
    }

    /// From where to where (mm, the first one 0 or less, the second one 0 or more) one may go from `p` along `d`
    /// while all that the part has within `reach` stays as it is: a surface that runs along `d` there.
    pub(super) fn alike(&self, (p, d): ([f64; 2], [f64; 2]), reach: f64, work: &Work) -> [f64; 2] {
        let [low, high] = [-LONG_MM, LONG_MM].map(Cell::new);
        let open = Cell::new(1.0);
        let of_line = |q: [f64; 2]| [dot(less(q, p), d), cross(d, less(q, p))];
        let key = |min: [f64; 3], max: [f64; 3]| {
            let [along, aside] = of_line([0, 1].map(|k| 0.5 * (min[k] + max[k])));
            let half = [0, 1].map(|k| 0.5 * (max[k] - min[k]));
            let [long, wide] = [[d[0], d[1]], [d[1], d[0]]]
                .map(|v| v[0].abs() * half[0] + v[1].abs() * half[1] + reach);
            let there =
                aside.abs() <= wide && along - long <= high.get() && along + long >= low.get();
            if there {
                0.0
            } else {
                f64::INFINITY
            }
        };
        work.add(self.tree.search(key, &open, |k| {
            let t = self.triangle(k);
            if normal(t).is_none_or(|n| dot([n[0], n[1]], d).abs() <= 1e-6) {
                return;
            }
            let Some([from, to]) = beside_the_line(&t.map(|p| of_line([p[0], p[1]])), reach) else {
                return;
            };
            let [from, to] = [from - reach, to + reach];
            if from > 0.0 {
                high.set(high.get().min(from));
            } else if to < 0.0 {
                low.set(low.get().max(to));
            } else {
                // (Right here.)
                [&low, &high].iter().for_each(|c| c.set(0.0));
                open.set(-1.0);
            }
        }));
        [low.get(), high.get()]
    }
}

/// From where to where along a line what this triangle (its corners: along the line, and beside it) has within
/// `reach` beside it goes. `None`: nothing.
fn beside_the_line(t: &[[f64; 2]; 3], reach: f64) -> Option<[f64; 2]> {
    let mut ends: Option<[f64; 2]> = None;
    let mut see = |s: f64| {
        let [low, high] = ends.unwrap_or([s, s]);
        ends = Some([low.min(s), high.max(s)]);
    };
    for k in 0..3 {
        let (a, b) = (t[k], t[(k + 1) % 3]);
        if a[1].abs() <= reach {
            see(a[0]);
        }
        for side in [-reach, reach] {
            if (a[1] < side) != (b[1] < side) {
                see(a[0] + (side - a[1]) / (b[1] - a[1]) * (b[0] - a[0]));
            }
        }
    }
    ends
}

/// The middle of the opening `from` is in, as each of the `parts` is over a height: from there away from the
/// nearest walls, until some are on both sides ([`BOTH_SIDES`]; `sides`: how nearly). `None`: none of them are
/// within `most` (mm).
pub(super) fn middle(
    parts: &[(&Seen, f64)],
    from: [f64; 2],
    (sides, most): (f64, f64),
    work: &Work,
) -> Option<Middle> {
    // Which wall of which part, and how far that is.
    type Wall = (usize, u32);
    let wall = |(part, k): Wall, p: [f64; 2]| -> f64 {
        work.add(1);
        let (part, above) = parts[part];
        nearest(part.triangle(k), above, p).map_or(f64::INFINITY, |n| n.0)
    };
    let first = |p: [f64; 2], most: f64| -> Option<(Wall, f64)> {
        let mut found: Option<(Wall, f64)> = None;
        for (i, (part, above)) in parts.iter().enumerate() {
            let most = found.map_or(most, |f| f.1);
            let near = part.nearest(*above, p, most, work);
            found = near.map(|(k, far)| ((i, k), far)).or(found);
        }
        found
    };
    let mut p = from;
    const TURNS: usize = 60;
    for turn in 0..=TURNS {
        let (_, far) = first(p, most)?;
        if far <= 1e-9 {
            return None;
        }
        let mut near: Vec<(Wall, Near)> = Vec::new();
        for (i, (part, above)) in parts.iter().enumerate() {
            let those = part.within(*above, p, far + 1e-4, work).into_iter();
            near.extend(those.map(|(k, n)| ((i, k), n)));
        }
        let (speed, to) = away(near.iter().map(|n| n.1 .1));
        if speed < sides || turn == TURNS {
            let first = near.first()?.1 .1;
            let slot = near.iter().all(|n| cross(n.1 .1, first).abs() < 0.05);
            let along = (slot && speed < sides).then_some([-first[1], first[0]]);
            return Some(Middle { at: p, far, along });
        }
        // As far as no other wall is nearer than these: but not past one.
        let from_own = |by: f64| {
            let each = near.iter().map(|n| wall(n.0, on(p, to, by)));
            each.fold(f64::INFINITY, f64::min)
        };
        let most_by = (most - far) / speed + 1e-3;
        let mut by = most_by.min(1.8 * far / (1.0 - speed).max(1e-9));
        for _ in 0..TURNS {
            let Some((other, _)) = first(on(p, to, by), from_own(by) - 1e-9) else {
                break;
            };
            let (mut low, mut high) = (0.0, by);
            while high - low > 1e-7 {
                let middle = 0.5 * (low + high);
                match wall(other, on(p, to, middle)) < from_own(middle) {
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

pub(super) fn moved(t: &Triangle, at: [f64; 2]) -> Triangle {
    t.map(|p| [p[0] - at[0], p[1] - at[1], p[2]])
}
