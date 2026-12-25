//! That no place of a bolt was missed.
//!
//! [`super::openings`] looks for places and may miss one. Before a bolt is told to be long enough wherever it can
//! be, all of the plane is gone over here, and nothing of that search is used but that some place has a thread, which was
//! measured. (Where none is known, it is gone over twice: first no hole with a thread may be there that the bolt misses.)
//! The plane is cut into squares, and each into four until one look at its middle speaks for all of it: a point of
//! the square is no farther than half its diagonal `h` from the middle, so no wall is nearer to it, or farther from it,
//! by more than `h`. What a bolt may meet at any point of the square is thus among the walls that reach within
//! its width and `h` more, and what it meets at every point is what the walls close round the middle within `h`
//! less. (`may` and `must` below; how far the triangles are off the real faces is added to `h`.) A square is done when
//! at every point of it
//!
//! - the upper part does not let the bolt's core through, or has nothing under its head on both sides, or lets the
//!   head fall through right beside that;
//! - or the lower part has no hole for the thread, where there is one with a thread elsewhere, or none at all;
//! - or the bolt is long enough;
//! - or it is one place with one that is: within half its width of a point where it holds for sure.
//!
//! A square that is not done is never left out: it is cut up, then measured by the kernel, and where that does not
//! settle it the answer is that it is not known. So a mistake in the search costs an answer, and not a bolt.
//!
//! That a bolt is too short wherever it can be is shown the same way ([`Proof::short`]): then a square is done when there
//! is no place at any point of it, or none where the bolt gets into its hole.

use super::openings::{Points, FEW_FACETS};
use super::seen::Triangle;
use super::{Order, Shank, Unseen};
use crate::bearing::{highest_of_all, over, Footprint, CHORD_MM, ON_THE_LINE};
use crate::geom::{GeometryBackend, GeometryResult, Handle};
use std::cell::Cell;
use std::f64::consts::{PI, TAU};
use std::rc::Rc;

/// A square no wider than this (mm) is not cut up any more.
const LEAST_MM: f64 = 0.005;

/// So much of a bolt (mm) is in its thread at least where it holds: well over the noise of plain faces.
const HOLDS_MM: f64 = 2e-4;

/// And less than this of one is as good as nothing: it ends where its thread begins.
const REACHES_MM: f64 = 5e-5;

/// Faces off their triangles by less than this (mm) are plain ones, and as high as those say.
const PLAIN_MM: f64 = 1e-4;

/// So many points are given to the kernel at most.
const MAX_ASKED: usize = 32;

/// So many triangles are looked at at most, one as often as squares and heights are near it.
const MAX_LOOKED: usize = 400_000_000;

const LIMIT: Unseen =
    "the proof that no other place was missed stopped at its limit, the parts have too many walls \
                       for it";
const NOT_SHOWN: Unseen =
    "right beside one of their walls it is too close to call whether there is another place";
const NO_MESH: Unseen = "one of the parts has a face whose shape could not be read closely enough";

/// What [`Proof::next`] comes to.
pub(crate) enum Step {
    /// There is no place where the bolt does not hold but those that are known.
    Proven,
    /// Here may be one: for the kernel to say, with this part as the upper one. ([`Proof::holds_at`] takes note of
    /// it when the bolt holds there.)
    Measure([f64; 2], Order),
    /// Nobody knows.
    Open(Unseen),
}

struct Wall {
    t: Triangle,
    /// How far (mm) the real face may be from it, and how far from its plane.
    off: f64,
    lean: f64,
}

impl Wall {
    fn exact(t: Triangle) -> Wall {
        Wall {
            t,
            off: 0.0,
            lean: 0.0,
        }
    }
}

/// A part as triangles.
struct Part {
    walls: Vec<Wall>,
    /// Whether it is nothing but a mesh. (Its round walls stand a little inside their circles: [`CHORD_MM`].)
    is_mesh: bool,
    /// Whether some of it is one: a hole in that may be a round one of [`FEW_FACETS`].
    has_a_mesh: bool,
    top: f64,
}

impl Part {
    /// `None`: nobody knows how far its triangles are from its faces.
    fn of(backend: &mut impl GeometryBackend, part: Handle) -> GeometryResult<Option<Part>> {
        let mesh = backend.mesh_triangles(part)?;
        let has_a_mesh = !mesh.is_empty();
        let is_mesh = has_a_mesh && backend.face_count(part)? == mesh.len();
        let walls: Vec<Wall> = if is_mesh {
            mesh.into_iter().map(Wall::exact).collect()
        } else {
            let Some(shown) = backend.coarse_mesh(part) else {
                return Ok(None);
            };
            let each = shown.triangles(&crate::assembly::Transform::IDENTITY);
            let least = if has_a_mesh { CHORD_MM } else { 0.0 };
            let wall = |(k, t): (usize, Triangle)| Wall {
                t,
                off: shown.mesh.reach(k as u32).max(least),
                lean: shown.mesh.off_the_plane(k as u32),
            };
            each.into_iter().enumerate().map(wall).collect()
        };
        Ok(Some(Part::from(walls, [is_mesh, has_a_mesh])))
    }

    fn from(walls: Vec<Wall>, [is_mesh, has_a_mesh]: [bool; 2]) -> Part {
        let heights = walls.iter().flat_map(|w| w.t.map(|p| p[2]));
        Part {
            top: heights.fold(f64::NEG_INFINITY, f64::max),
            walls,
            is_mesh,
            has_a_mesh,
        }
    }
}

/// A wall seen from a point.
struct Near {
    t: Triangle,
    off: f64,
    lean: f64,
    id: u32,
    /// How far it is, seen from above.
    far: f64,
    low: f64,
    high: f64,
    /// It has no height; it has the same section at every one.
    level: bool,
    upright: bool,
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn flat(p: [f64; 3]) -> [f64; 2] {
    [p[0], p[1]]
}

/// The point between `a` and `b` that is nearest to the origin.
fn nearest_between(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    let d = [b[0] - a[0], b[1] - a[1]];
    let long = dot(d, d);
    let s = if long > 0.0 {
        (-dot(a, d) / long).clamp(0.0, 1.0)
    } else {
        0.0
    };
    [a[0] + s * d[0], a[1] + s * d[1]]
}

fn long(p: [f64; 2]) -> f64 {
    p[0].hypot(p[1])
}

/// How far the origin is from these corners of a piece of a triangle, in their order (0: it is in it), and
/// where that is nearest.
fn off(corners: &[[f64; 2]]) -> (f64, [f64; 2]) {
    let n = corners.len();
    let mut best = (f64::INFINITY, [0.0; 2]);
    let mut sides = [0; 2];
    for k in 0..n {
        let (a, b) = (corners[k], corners[(k + 1) % n]);
        let turn = a[0] * b[1] - a[1] * b[0];
        sides[usize::from(turn > 0.0)] += usize::from(turn != 0.0);
        let p = nearest_between(a, b);
        if long(p) < best.0 {
            best = (long(p), p);
        }
    }
    match n > 2 && sides.contains(&n) {
        true => (0.0, [0.0; 2]),
        false => best,
    }
}

/// What of `t` is between two heights: its corners, in their order.
fn between(t: &Triangle, [low, high]: [f64; 2]) -> Vec<[f64; 2]> {
    let part = crate::bearing::clipped(&crate::bearing::clipped(t, high, 1.0), low, -1.0);
    part.into_iter().map(flat).collect()
}

/// Directions (radians): from where, less than a whole turn, and to where, not less than that.
type Turn = [f64; 2];

/// The widest gap that these leave open, and that together with the second one.
fn gaps(mut turns: Vec<Turn>) -> [f64; 2] {
    turns.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let Some(last) = turns.iter().map(|t| t[1]).reduce(f64::max) else {
        return [TAU; 2];
    };
    let (mut to, mut widest) = (last - TAU, [0.0_f64; 2]);
    for [from, end] in turns {
        let open = from - to;
        if open > widest[0] {
            widest = [open, widest[0]];
        } else {
            widest[1] = widest[1].max(open);
        }
        to = to.max(end);
    }
    [widest[0], widest[0] + widest[1]]
}

/// On both sides of a line: no gap is half a turn wide. All round it: nor are two together three quarters of one.
/// (As `bearing` has it.)
fn both_sides(gaps: [f64; 2]) -> bool {
    gaps[0] < PI - 1e-6
}

fn all_round(gaps: [f64; 2]) -> bool {
    both_sides(gaps) && gaps[1] < 1.5 * PI
}

fn turned(p: [f64; 2]) -> f64 {
    p[1].atan2(p[0]).rem_euclid(TAU)
}

/// Every direction in which any point within `h` of the origin may see what these corners are round within `r`.
/// `None`: none.
fn may_see(corners: &[[f64; 2]], h: f64, r: f64) -> Option<Turn> {
    let (far, first) = off(corners);
    if far > r + h {
        return None;
    }
    if far <= h + 1e-9 {
        return Some([0.0, TAU]);
    }
    let middle = first[1].atan2(first[0]);
    let mut turn = [0.0_f64; 2];
    let mut see = |p: [f64; 2]| {
        let by = (p[1].atan2(p[0]) - middle + PI).rem_euclid(TAU) - PI;
        let wide = (h / long(p)).min(1.0).asin();
        turn = [turn[0].min(by - wide), turn[1].max(by + wide)];
    };
    see(first);
    for k in 0..corners.len() {
        let (p, q) = (corners[k], corners[(k + 1) % corners.len()]);
        if long(p) <= r + h {
            see(p);
        }
        for s in crossings(p, q, r + h).into_iter().flatten() {
            see([p[0] + s * (q[0] - p[0]), p[1] + s * (q[1] - p[1])]);
        }
    }
    let from = (middle + turn[0] - 1e-9).rem_euclid(TAU);
    Some([from, from + turn[1] - turn[0] + 2e-9])
}

fn crossings(p: [f64; 2], q: [f64; 2], r: f64) -> [Option<f64>; 2] {
    crate::bearing::crossings([p[0], p[1], 0.0], [q[0], q[1], 0.0], r)
}

/// The directions in which every point within `h` of the origin sees one of these pieces of walls (each cut at one
/// height) within `r`. Walls that touch are one: a line from there past the end of the one meets the other.
fn must_see(walls: impl Iterator<Item = [[f64; 2]; 2]>, h: f64, r: f64) -> Vec<Turn> {
    let mut pieces: Vec<(Turn, [[f64; 2]; 2])> = Vec::new();
    let r = r - h;
    for [p, q] in walls {
        let nearest = long(nearest_between(p, q));
        if nearest <= h + 1e-9 {
            return Vec::new();
        }
        if nearest >= r {
            continue;
        }
        let at = |s: f64| [p[0] + s * (q[0] - p[0]), p[1] + s * (q[1] - p[1])];
        let [first, last] = crossings(p, q, r);
        let ends = [first.map_or(p, at), last.map_or(q, at)];
        let [a, b] = ends.map(|p| p[1].atan2(p[0]));
        let by = (b - a + PI).rem_euclid(TAU) - PI;
        let ends = if by < 0.0 { [ends[1], ends[0]] } else { ends };
        let from = turned(ends[0]);
        pieces.push(([from, from + by.abs()], ends));
    }
    pieces.sort_by(|a, b| a.0[0].total_cmp(&b.0[0]).then(a.0[1].total_cmp(&b.0[1])));
    let less = |p: [f64; 2]| (h / long(p)).min(1.0).asin();
    let touch = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]) < 1e-6;
    let goes_on = |a: &(Turn, [[f64; 2]; 2]), b: &(Turn, [[f64; 2]; 2]), over: f64| {
        touch(a.1[1], b.1[0]) || b.0[0] + over + less(b.1[0]) <= a.0[1] - less(a.1[1])
    };
    let mut all: Vec<(Turn, [[f64; 2]; 2])> = Vec::new();
    for next in pieces {
        match all.last_mut().filter(|last| goes_on(last, &next, 0.0)) {
            Some(last) if next.0[1] > last.0[1] => {
                (last.0[1], last.1[1]) = (next.0[1], next.1[1]);
            }
            Some(_) => {}
            None => all.push(next),
        }
    }
    // (What ends past a whole turn may go on at its beginning.)
    if let (Some(first), Some(last)) = (all.first(), all.last()) {
        if last.0[1] >= TAU - 1e-6 && goes_on(last, first, TAU) {
            if all.len() == 1 {
                return vec![[0.0, TAU]];
            }
            let first = all.remove(0);
            if let Some(last) = all.last_mut() {
                if first.0[1] + TAU > last.0[1] {
                    (last.0[1], last.1[1]) = (first.0[1] + TAU, first.1[1]);
                }
            }
        }
    }
    let shrunk = all.into_iter().map(|(turn, ends)| {
        let [from, to] = [turn[0] + less(ends[0]), turn[1] - less(ends[1])];
        let by = to - from;
        let from = from.rem_euclid(TAU);
        [from, from + by]
    });
    shrunk.filter(|t| t[1] > t[0]).collect()
}

/// What of a part is near a point, seen from there.
struct Around {
    near: Vec<Near>,
    is_mesh: bool,
    has_a_mesh: bool,
    /// [`Proof::looked`].
    looked: Rc<Cell<usize>>,
}

/// How high a bolt's head sits, at any point of a square.
struct Seat {
    /// The tip of the bolt is no higher than this.
    tip: f64,
    /// What it bears on is no higher, and no lower, than this.
    under: [f64; 2],
}

/// Whether a bolt is long enough for a thread, at any point of a square.
#[derive(PartialEq)]
enum Thread {
    /// There is none.
    None,
    Held,
    /// It may begin below the tip, at about this height.
    Below(f64),
}

/// What of a part is there at one height after the other, from above down: so not all of it is asked at each of them.
struct Down<'a> {
    around: &'a Around,
    /// The walls that have a height, the ones that begin the highest first, and how many of them were met.
    walls: Vec<&'a Near>,
    met: usize,
    /// Those that are there, all along between the two heights it was last asked for.
    there: Vec<&'a Near>,
    /// Where the point itself goes into its material, and out of it.
    crossed: Vec<(f64, f64)>,
}

impl<'a> Down<'a> {
    fn of(around: &'a Around) -> Down<'a> {
        let with_a_height = around.near.iter().filter(|w| !w.level);
        let mut walls: Vec<&Near> = with_a_height.collect();
        walls.sort_by(|a, b| b.high.total_cmp(&a.high));
        let crossed = around.near.iter().filter_map(|w| {
            let [a, b, c] = w.t.map(flat);
            let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            Some((over(&w.t, ON_THE_LINE)?, area.signum()))
        });
        around.look(2 * around.near.len());
        Down {
            around,
            crossed: crossed.collect(),
            walls,
            met: 0,
            there: Vec::new(),
        }
    }

    /// On to these two heights, which are between two of its corners and no higher than the last ones.
    fn to(&mut self, [low, high]: [f64; 2]) -> &[&'a Near] {
        while let Some(w) = self.walls.get(self.met).filter(|w| w.high >= high - 1e-9) {
            self.there.push(*w);
            self.met += 1;
        }
        self.around.look(self.there.len());
        self.there.retain(|w| w.low <= low + 1e-9);
        &self.there
    }

    /// Whether all within `h` of the point is inside of the material at the height `z`, which is between those two.
    fn is_solid(&self, z: f64, h: f64) -> bool {
        self.around.look(self.crossed.len());
        let over = self.crossed.iter().filter(|c| c.0 > z);
        over.map(|c| c.1).sum::<f64>() != 0.0 && self.there.iter().all(|w| w.far - w.off > h)
    }
}

impl Around {
    fn look(&self, n: usize) {
        self.looked.set(self.looked.get().saturating_add(n));
    }

    /// Then nothing more is found out: whatever may be so is taken to be so, and nothing to be sure.
    fn is_too_much(&self) -> bool {
        self.looked.get() > MAX_LOOKED
    }

    /// The radius within which a wall of it counts as one within this width of the bolt.
    fn within(&self, width: f64) -> f64 {
        0.5 * width - if self.is_mesh { CHORD_MM } else { 0.0 }
    }

    fn nearest(&self, h: f64) -> f64 {
        let each = self.near.iter().map(|w| w.far + w.off);
        each.fold(f64::INFINITY, f64::min) + h
    }

    /// From where to where what it has beside the point goes. `None`: nothing is there.
    fn ends(&self) -> Option<[f64; 2]> {
        let walls = || self.near.iter().filter(|w| !w.level);
        let low = walls().map(|w| w.low).reduce(f64::min)?;
        Some([low, walls().map(|w| w.high).reduce(f64::max)?])
    }

    /// The heights at which something within `r` of the point begins or ends, from `high` down.
    fn heights(&self, r: f64, high: f64) -> Vec<f64> {
        let walls = self.near.iter().filter(|w| w.far - w.off <= r);
        let mut heights: Vec<f64> = walls.flat_map(|w| w.t.map(|p| p[2])).collect();
        heights.push(high);
        heights.retain(|z| *z <= high);
        heights.sort_by(|a, b| b.total_cmp(a));
        heights.dedup_by(|b, a| *a - *b < 1e-9);
        heights
    }

    /// How far the real faces may be from the triangles that are within `r`.
    fn off_within(&self, r: f64) -> f64 {
        let off = self.near.iter().filter(|w| w.far <= r);
        off.map(|w| w.off).fold(0.0, f64::max)
    }

    /// Whether the `walls`, that stand at the height `z`, are within the radius `r` of every point within `h`, and so
    /// that it `is` round them. `off`: [`Self::off_within`] that.
    fn must(
        &self,
        walls: &[&Near],
        z: f64,
        (h, r, off): (f64, f64, f64),
        is: fn([f64; 2]) -> bool,
    ) -> bool {
        let cut = walls.iter().filter_map(|w| cut(&w.t, z));
        !self.is_too_much() && is(gaps(must_see(cut, h + off, r)))
    }

    /// Whether the `walls`, that stand between two heights, may, at any of them, be within the radius `r` of a point
    /// within `h` so that it `is` round that, and at least `free` away from it: how high at most.
    fn may(
        &self,
        walls: &[&Near],
        ends: [f64; 2],
        (h, r, free): (f64, f64, f64),
        is: fn([f64; 2]) -> bool,
    ) -> Option<f64> {
        let [low, high] = ends;
        if self.is_too_much() {
            return Some(high);
        }
        self.look(walls.len());
        let middle = 0.5 * (low + high);
        let (mut turns, mut lean) = (Vec::new(), 0.0_f64);
        let mut nearest = f64::INFINITY;
        for w in walls.iter().filter(|w| w.far - w.off <= r + h) {
            if let Some([p, q]) = cut(&w.t, middle) {
                nearest = nearest.min(long(nearest_between(p, q)) + w.off);
            }
            let piece = between(&w.t, ends);
            turns.extend(may_see(&piece, h + w.off, r));
            if !w.upright {
                let wide = |k: usize| {
                    let x = || piece.iter().map(|p| p[k].clamp(-r - h, r + h));
                    x().fold(f64::NEG_INFINITY, f64::max) - x().fold(f64::INFINITY, f64::min)
                };
                let goes = (high - low) * slope(&w.t);
                lean = lean.max(goes.min(wide(0).hypot(wide(1))));
            }
        }
        // (From the middle to either height a wall goes no farther than half of that.)
        if nearest + 0.5 * lean + h < free {
            return None;
        }
        if !is(gaps(turns)) {
            return None;
        }
        if lean <= h.max(0.005) || high - low < 1e-5 {
            return Some(high);
        }
        // (A wall that leans is somewhere else at each height.)
        self.may(walls, [middle, high], (h, r, free), is)
            .or_else(|| self.may(walls, [low, middle], (h, r, free), is))
    }

    /// How far what it has between two heights is, at every point within `h` no more than that much farther.
    fn far_between(&self, ends: [f64; 2]) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.look(self.near.len());
        let there = move |w: &&Near| w.high >= ends[0] && w.low <= ends[1];
        self.near.iter().filter(there).map(move |w| {
            let far = match w.low >= ends[0] && w.high <= ends[1] {
                true => w.far,
                false => off(&between(&w.t, ends)).0,
            };
            (far, w.off)
        })
    }
}

/// How far along a leaning wall a section goes for each mm of height.
fn slope(t: &Triangle) -> f64 {
    let n = super::seen::normal(t).unwrap_or([1.0, 0.0, 0.0]);
    n[2].abs() / long([n[0], n[1]]).max(1e-12)
}

/// Where the plane at the height `z` cuts it.
fn cut(t: &Triangle, z: f64) -> Option<[[f64; 2]; 2]> {
    let mut found: Option<[[f64; 2]; 2]> = None;
    let mut see = |p: [f64; 2]| {
        let far = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
        found = Some(match found {
            None => [p, p],
            Some([a, b]) if far(a, p) > far(a, b) => [a, p],
            Some(both) => both,
        });
    };
    for k in 0..3 {
        // (The same way along an edge for both triangles it is of, so that their ends meet.)
        let (mut p, mut q) = (t[k], t[(k + 1) % 3]);
        if (q[2], q[0], q[1]) < (p[2], p[0], p[1]) {
            (p, q) = (q, p);
        }
        if p[2] == z {
            see(flat(p));
        }
        if q[2] == z {
            see(flat(q));
        }
        if p[2] < z && z < q[2] {
            let s = (z - p[2]) / (q[2] - p[2]);
            see([p[0] + s * (q[0] - p[0]), p[1] + s * (q[1] - p[1])]);
        }
    }
    found
}

/// A square of the plane, and what of the two parts may be near a bolt in it.
#[derive(Clone)]
struct Square {
    at: [f64; 2],
    half: f64,
    near: [Rc<Vec<u32>>; 2],
    /// How often the middle of the hole it is in was looked at, and whether the kernel was asked there, and here.
    tried: i32,
    asked: bool,
    last: bool,
}

/// The plane of a stack, with one of the two parts as the upper one.
struct Plane {
    order: Order,
    parts: [Part; 2],
    /// Whether this is the order of the two as a whole.
    as_a_whole: bool,
    /// The outline of all of the lower part, seen from above, without its notches.
    outline: Vec<[f64; 2]>,
    open: Vec<Square>,
}

/// The corners of the outline of a part without its notches, against the clock.
fn outline(part: &Part) -> Vec<[f64; 2]> {
    let mut points: Vec<[f64; 2]> = part.walls.iter().flat_map(|w| w.t.map(flat)).collect();
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    points.dedup();
    let half = |points: &mut dyn Iterator<Item = &[f64; 2]>| {
        let mut found: Vec<[f64; 2]> = Vec::new();
        for &p in points {
            while let [.., a, b] = found[..] {
                if (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) > 0.0 {
                    break;
                }
                found.pop();
            }
            found.push(p);
        }
        found.pop();
        found
    };
    let mut all = half(&mut points.iter());
    all.extend(half(&mut points.iter().rev()));
    all
}

/// What is to be shown of a bolt.
#[derive(Clone, Copy, PartialEq)]
pub(crate) struct Goal {
    /// Some place has a thread: one that is merely open is none then.
    pub threaded: bool,
    /// That it is too short wherever it can be, and not that it is long enough.
    pub short: bool,
}

/// The proof for one bolt. It goes on where it was after a point was measured.
pub(crate) struct Proof {
    /// `None`: of one of the parts nobody knows how far its triangles are from its faces.
    planes: Option<Vec<Plane>>,
    bolt: Shank,
    goal: Goal,
    /// Whether it is gone over for holes with a thread. (First for those, and where none is known then for all.)
    threaded: bool,
    there: [[f64; 2]; 2],
    /// Where the bolt holds for sure: in merely open holes, and in ones with a thread.
    held: [Points; 2],
    /// Where it is known to be too short.
    short: Points,
    asked: usize,
    looked: Rc<Cell<usize>>,
}

impl Seat {
    /// The tip of the bolt is no lower than this.
    fn lowest_tip(&self, bolt: Shank) -> f64 {
        self.under[0] - bolt.length
    }
}

/// Whether the head of a bolt falls through a part, that has these `walls` round the line (and how far each may be off),
/// right beside every point within `h` of that: going away from the walls it comes to where nothing is under it.
pub(super) fn falls_beside<'a>(
    walls: impl Iterator<Item = (&'a Triangle, f64)> + Clone,
    bolt: Shank,
    h: f64,
) -> bool {
    let need = 0.5 * bolt.bears;
    let mut p = [0.0; 2];
    for _ in 0..24 {
        let each = walls.clone().map(|(t, by)| {
            let (far, at) = off(&t.map(|q| [q[0] - p[0], q[1] - p[1]]));
            (far - by, at)
        });
        let Some((far, wall)) = each.min_by(|a, b| a.0.total_cmp(&b.0)) else {
            return true;
        };
        if long(p) + h > bolt.beside_a_fall() || long(wall) < 1e-9 {
            return false;
        }
        if far >= need {
            return true;
        }
        let by = (need - far + 1e-4) / long(wall);
        p = [p[0] - by * wall[0], p[1] - by * wall[1]];
    }
    false
}

/// What a square comes to.
enum Is {
    Done,
    /// Not done, and this is where to look for the middle of what it is in: at this height.
    Open(Option<f64>),
}

impl Proof {
    /// `orders`: with which of the two as the upper one, the one of the two as a whole first (the other one only where
    /// they reach into each other). `there`: where both are.
    pub(crate) fn of(
        backend: &mut impl GeometryBackend,
        (solids, orders): ([Handle; 2], &[Order]),
        there: [[f64; 2]; 2],
        (bolt, goal): (Shank, Goal),
    ) -> GeometryResult<Proof> {
        let mut planes = Some(Vec::new());
        for order in orders {
            let [upper, lower] = order.map(|k| Part::of(backend, solids[k]));
            planes = match (planes, upper?, lower?) {
                (Some(mut planes), Some(upper), Some(lower)) => {
                    planes.push(([upper, lower], *order));
                    Some(planes)
                }
                _ => None,
            };
        }
        Ok(Proof::new(planes, there, (bolt, goal)))
    }

    fn new(
        parts: Option<Vec<([Part; 2], Order)>>,
        there: [[f64; 2]; 2],
        (bolt, goal): (Shank, Goal),
    ) -> Proof {
        let plane = |(k, (parts, order)): (usize, ([Part; 2], Order))| Plane {
            order,
            // (Where only a thread counts it is not asked for.)
            outline: if goal.threaded {
                Vec::new()
            } else {
                outline(&parts[1])
            },
            parts,
            as_a_whole: k == 0,
            open: Vec::new(),
        };
        let half = 0.5 * bolt.nominal;
        let mut proof = Proof {
            planes: parts.map(|parts| parts.into_iter().enumerate().map(plane).collect()),
            bolt,
            goal,
            threaded: true,
            there,
            held: [half; 2].map(Points::new),
            short: Points::new(half),
            asked: 0,
            looked: Rc::default(),
        };
        proof.begin();
        proof
    }

    /// All of the plane is to be gone over.
    fn begin(&mut self) {
        let there = self.there;
        let wide = [0, 1].map(|k| there[1][k] - there[0][k]);
        for plane in self.planes.iter_mut().flatten() {
            let near = [0, 1].map(|k| Rc::new((0..plane.parts[k].walls.len() as u32).collect()));
            let whole = Square {
                // (No round number: a wall through the middle of a square is the worst place for it.)
                at: [0, 1].map(|k| 0.5 * (there[0][k] + there[1][k]) + 0.00317),
                half: 0.5 * wide[0].max(wide[1]) + 0.01,
                near,
                tried: 0,
                asked: false,
                last: false,
            };
            let empty = wide.iter().any(|w| *w < 0.0);
            plane.open = if empty { Vec::new() } else { vec![whole] };
        }
    }

    /// Takes note of a place that was measured (`threaded`: with a thread): whether the bolt holds there.
    pub(crate) fn takes_note(&mut self, at: [f64; 2], threaded: bool, holds: bool) {
        if holds {
            self.held[usize::from(threaded)].put(at);
        } else if threaded == self.goal.threaded {
            self.short.put(at);
        }
    }

    /// Whether a place of this kind is one of those that are gone over now.
    pub(crate) fn asks_for(&self, threaded: bool) -> bool {
        threaded || !self.threaded
    }

    /// Goes on until the proof is done, or something has to be measured.
    pub(crate) fn next(&mut self) -> Step {
        let Some(planes) = self.planes.as_ref().map(Vec::len) else {
            return Step::Open(NO_MESH);
        };
        loop {
            for k in 0..planes {
                if let Some(step) = self.next_in(k) {
                    return step;
                }
            }
            if !self.threaded || self.goal.threaded {
                return Step::Proven;
            }
            self.threaded = false;
            self.begin();
        }
    }

    fn plane(&self, k: usize) -> Option<&Plane> {
        self.planes.as_ref()?.get(k)
    }

    fn open(&mut self, k: usize) -> Option<&mut Vec<Square>> {
        Some(&mut self.planes.as_mut()?.get_mut(k)?.open)
    }

    /// [`Self::next`] with one of the two as the upper one. `None`: all of that is done.
    fn next_in(&mut self, k: usize) -> Option<Step> {
        while let Some(mut square) = self.open(k)?.pop() {
            let h = square.half * std::f64::consts::SQRT_2;
            let is = self.look(k, &mut square);
            if self.looked.get() > MAX_LOOKED {
                return Some(Step::Open(LIMIT));
            }
            let Is::Open(height) = is else { continue };
            let smallest = square.half <= 0.5 * LEAST_MM;
            if !smallest && (square.asked || h >= 0.04) {
                self.cut(k, square);
                continue;
            }
            if square.last || self.asked == MAX_ASKED {
                return Some(Step::Open(NOT_SHOWN));
            }
            // The kernel is asked at the middle of what the square is in, and last at the smallest one itself.
            let at = match square.asked {
                true => square.at,
                false => self.middle(k, &square, height),
            };
            (square.last, square.asked) = (square.asked, true);
            if !square.last && self.is_done_at(k, &square, at) {
                self.cut(k, square);
                continue;
            }
            self.asked += 1;
            let order = self.plane(k)?.order;
            self.open(k)?.push(square);
            return Some(Step::Measure(at, order));
        }
        None
    }

    /// Four squares for this one.
    fn cut(&mut self, k: usize, square: Square) {
        let half = 0.5 * square.half;
        for turn in 0..4 {
            let by = [turn % 2, turn / 2].map(|side| half * f64::from(2 * side - 1));
            let at = [0, 1].map(|i| square.at[i] + by[i]);
            let beside =
                |i: usize| at[i] + half < self.there[0][i] || at[i] - half > self.there[1][i];
            if beside(0) || beside(1) {
                continue;
            }
            if let Some(open) = self.open(k) {
                open.push(Square {
                    at,
                    half,
                    ..square.clone()
                });
            }
        }
    }

    fn core(&self) -> f64 {
        self.bolt.room()
    }

    /// Less than this between its line and the lower part, and that has no hole for it there. (Of a mesh nobody knows
    /// whether one that is a little too narrow is a round one of few facets.)
    fn room_in(&self, l: &Around) -> f64 {
        match l.has_a_mesh {
            true => 0.5 * FEW_FACETS * self.bolt.core(),
            false => self.core(),
        }
    }

    /// How far round a square anything counts.
    fn reaches(&self) -> [f64; 2] {
        let half = 0.5 * self.bolt.nominal;
        let head = 0.5 * self.bolt.bears.max(self.bolt.head) + 0.1;
        [head + half.max(self.bolt.beside_a_fall()), head + half]
    }

    /// What of the part `side` is within `r` of `at`, of what is `known` to be near.
    fn around(&self, k: usize, side: usize, known: &[u32], at: [f64; 2], r: f64) -> Around {
        let part = self.plane(k).map(|plane| &plane.parts[side]);
        let near = known.iter().filter_map(|&id| {
            let wall = part?.walls.get(id as usize)?;
            for i in 0..2 {
                let x = wall.t.map(|p| p[i]);
                let [low, high] = [x[0].min(x[1]).min(x[2]), x[0].max(x[1]).max(x[2])];
                if low - at[i] > r + wall.off || at[i] - high > r + wall.off {
                    return None;
                }
            }
            let t = super::seen::moved(&wall.t, at);
            let far = off(&t.map(flat)).0;
            let z = t.map(|p| p[2]);
            let [low, high] = [z[0].min(z[1]).min(z[2]), z[0].max(z[1]).max(z[2])];
            (far - wall.off <= r).then(|| Near {
                upright: slope(&t) * (high - low) < PLAIN_MM,
                t,
                off: wall.off,
                lean: wall.lean,
                id,
                far,
                low,
                high,
                level: high - low < 1e-9,
            })
        });
        let around = Around {
            near: near.collect(),
            is_mesh: part.is_some_and(|part| part.is_mesh),
            has_a_mesh: part.is_some_and(|part| part.has_a_mesh),
            looked: Rc::clone(&self.looked),
        };
        around.look(known.len());
        around
    }

    /// Whether a wall of the upper part, of those that are `known` to be near, is nearer than `far` to `at`: a few tell,
    /// where most are.
    fn is_under(&self, k: usize, known: &[u32], at: [f64; 2], far: f64) -> bool {
        let Some(plane) = self.plane(k).filter(|_| far > 0.0) else {
            return false;
        };
        let nearer = |id: &u32| {
            let wall = plane.parts[0].walls.get(*id as usize);
            wall.is_some_and(|w| off(&w.t.map(|p| [p[0] - at[0], p[1] - at[1]])).0 + w.off < far)
        };
        let met = known.iter().position(nearer);
        let looked = met.map_or(known.len(), |k| k + 1);
        self.looked.set(self.looked.get().saturating_add(looked));
        met.is_some()
    }

    /// How high the lower part is.
    fn top_of_lower(&self, k: usize) -> f64 {
        (self.plane(k)).map_or(f64::INFINITY, |plane| plane.parts[1].top)
    }

    fn look(&mut self, k: usize, square: &mut Square) -> Is {
        let h = square.half * std::f64::consts::SQRT_2;
        let [upper, lower] = self.reaches();
        let corners = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
        let corners = corners.map(|c| c.map(|x| x * square.half));
        let covers = |w: &&Near| w.far == 0.0 && corners.iter().all(|c| over(&w.t, *c).is_some());
        let core = self.core();
        let half = 0.5 * self.bolt.nominal;
        let held = usize::from(self.threaded);
        if !self.goal.short && h < half && self.held[held].has_within(square.at, half - h) {
            return Is::Done;
        }
        let covered = |u: &Around| u.nearest(h) < core || u.near.iter().any(|w| covers(&w));
        // (The part that tells more is looked at first: most small squares are under the upper one.)
        let of_upper = |proof: &Proof| {
            if proof.is_under(k, &square.near[0], square.at, core - h) {
                return None;
            }
            let u = proof.around(k, 0, &square.near[0], square.at, h + upper);
            (!covered(&u)).then_some(u)
        };
        let mut u = None;
        let [of_u, of_l] = [0, 1].map(|side| square.near[side].len());
        if !self.threaded || h <= core && of_u <= of_l {
            u = of_upper(self);
            if u.is_none() {
                return Is::Done;
            }
        }
        let l = self.around(k, 1, &square.near[1], square.at, h + lower);
        let thread = 0.5 * self.bolt.thread();
        // (Far from every wall of the lower part there is no hole in it.)
        let near = |w: &Near| !w.level && w.far - w.off <= thread + h;
        if self.threaded && !l.near.iter().any(near) {
            return Is::Done;
        }
        let Some(u) = u.or_else(|| of_upper(self)) else {
            return Is::Done;
        };
        square.near = [&u, &l].map(|a| Rc::new(a.near.iter().map(|w| w.id).collect()));
        let least = self.top_of_lower(k) - self.bolt.least_hole() + 0.02;
        if !self.threaded && l.near.iter().filter(covers).any(|w| w.low > least) {
            return Is::Done;
        }
        if h > core {
            return Is::Open(None);
        }
        let is = self.is(k, (&u, &l), square.at, h);
        let Is::Open(height) = is else { return is };
        if square.tried < 3 && h < 0.25_f64.powi(1 + square.tried) * half {
            square.tried += 1;
            let at = self.middle(k, square, height);
            let by = long([at[0] - square.at[0], at[1] - square.at[1]]) + h;
            if !self.goal.short && by <= half && self.holds(k, &square.near, at) {
                self.held[held].put(at);
                return Is::Done;
            }
            // (In a hole a little too wide for a thread it is only pushed to the side of that.)
            let elsewhere = |z: &f64| {
                let seat = self.seat(k, &u, h);
                self.threaded && self.thread(&l, &seat, h, Some(*z)) == Thread::None
            };
            let own = height.filter(elsewhere);
            if own.is_some_and(|z| by <= self.play(k, square, at, z)) {
                return Is::Done;
            }
            // (Where the thread is cut away, it may hold beside that.)
            if !self.goal.short && self.finds_one_beside(k, &square.near, at, (square.at, h)) {
                return Is::Done;
            }
        }
        Is::Open(height)
    }

    /// The point near the square's middle, less than half the bolt's width away, that is the farthest from the walls of
    /// both parts: the middle of the hole it is in, at this height (`None`: of the upper part's).
    fn middle(&self, k: usize, square: &Square, height: Option<f64>) -> [f64; 2] {
        let most = 0.49 * self.bolt.nominal - square.half * std::f64::consts::SQRT_2;
        let [upper, lower] = self.reaches();
        let u = self.around(k, 0, &square.near[0], square.at, upper);
        let l = self.around(k, 1, &square.near[1], square.at, lower);
        let cuts: Vec<[[f64; 2]; 2]> = height.map_or(Vec::new(), |z| {
            l.near.iter().filter_map(|w| cut(&w.t, z)).collect()
        });
        let covered: Vec<[[f64; 2]; 3]> = u.near.iter().map(|w| w.t.map(flat)).collect();
        let free = |p: [f64; 2]| {
            let less = |q: [f64; 2]| [q[0] - p[0], q[1] - p[1]];
            let of_upper = covered.iter().map(|t| off(&t.map(less)).0);
            let of_lower = cuts
                .iter()
                .map(|[a, b]| long(nearest_between(less(*a), less(*b))));
            of_upper.chain(of_lower).fold(f64::INFINITY, f64::min)
        };
        let (mut p, mut far, mut by) = ([0.0; 2], free([0.0; 2]), 0.3);
        let mut turns = 0;
        while by > 1e-4 && turns < 400 {
            let better = (0..12).find_map(|i| {
                turns += 1;
                let (sin, cos) = (f64::from(i) * PI / 6.0).sin_cos();
                let q = [p[0] + by * cos, p[1] + by * sin];
                let there = (long(q) <= most).then(|| free(q))?;
                (there > far + 1e-7).then_some((q, there))
            });
            match better {
                Some(better) => (p, far) = better,
                None => by *= 0.4,
            }
        }
        u.look(turns * (covered.len() + cuts.len()));
        [square.at[0] + p[0], square.at[1] + p[1]]
    }

    /// How far from `at`, the middle of a hole of the lower part at the height `z`, a bolt in that is still in
    /// it, only pushed to its side. 0: it has a thread there.
    fn play(&self, k: usize, square: &Square, at: [f64; 2], z: f64) -> f64 {
        let [upper, lower] = self.reaches();
        let u = self.around(k, 0, &square.near[0], at, upper);
        let l = self.around(k, 1, &square.near[1], at, lower);
        let seat = self.seat(k, &u, 0.0);
        if self.thread(&l, &seat, 0.0, None) != Thread::None {
            return 0.0;
        }
        let far = l.far_between([z, z]).map(|(far, off)| far - off);
        far.fold(f64::INFINITY, f64::min) - self.core()
    }

    /// Whether nothing has to be measured at this one point.
    fn is_done_at(&self, k: usize, square: &Square, at: [f64; 2]) -> bool {
        let [upper, lower] = self.reaches();
        let u = self.around(k, 0, &square.near[0], at, upper);
        let l = self.around(k, 1, &square.near[1], at, lower);
        u.nearest(0.0) < self.core() || matches!(self.is(k, (&u, &l), at, 0.0), Is::Done)
    }

    /// What is so at every point within `h` of `at`.
    fn is(&self, k: usize, (u, l): (&Around, &Around), at: [f64; 2], h: f64) -> Is {
        let bears = 0.5 * self.bolt.bears;
        u.look(4 * u.near.len());
        if u.near.iter().all(|w| w.far - w.off > bears + h) {
            return Is::Done;
        }
        let seat = self.seat(k, u, h);
        let height = match (self.threaded, self.goal.short) {
            (true, false) => match self.thread(l, &seat, h, None) {
                Thread::Below(z) => Some(z),
                _ => None,
            },
            (true, true) => {
                let within = (h, self.bolt.thread(), self.room_in(l));
                let over = self.over_the_tip(l, &seat, within);
                over.filter(|_| self.thread(l, &seat, h, None) != Thread::None)
            }
            (false, short) => {
                let none = self.lets_none_in(k, l, &seat, h)
                    || short && self.is_short_in_the_open(k, l, &seat, (at, h));
                // (Its tip may be below that part: then half way down.)
                (!none).then(|| match l.ends() {
                    Some([low, high]) if seat.tip <= low => 0.5 * (low + high),
                    _ => seat.tip,
                })
            }
        };
        let done = height.is_none()
            || !self.may_bear(u, h)
            || self.plane(k).is_some_and(|plane| !plane.as_a_whole)
                && self.is_the_other_way(u, l, h)
            || falls_beside(u.near.iter().map(|w| (&w.t, w.off)), self.bolt, h)
            || !self.threaded && self.is_beside(k, at, h);
        match done {
            true => Is::Done,
            false => Is::Open(height),
        }
    }

    /// Whether the bolt gets nowhere into the lower part where that is merely open, at every point within `h` of `at`: it
    /// ends over all of that, or right beside a place where it is known to be too short, and nothing is round it within the
    /// width of its head.
    fn is_short_in_the_open(
        &self,
        k: usize,
        l: &Around,
        seat: &Seat,
        (at, h): ([f64; 2], f64),
    ) -> bool {
        let half = 0.5 * self.bolt.nominal;
        seat.lowest_tip(self.bolt) >= self.top_of_lower(k) - REACHES_MM
            || h < half
                && self.short.has_within(at, half - h)
                && self
                    .over_the_tip(l, seat, (h, self.bolt.head, 0.0))
                    .is_none()
    }

    /// Whether the upper part may have something under the head on both sides of a point.
    fn may_bear(&self, u: &Around, h: f64) -> bool {
        let r = u.within(self.bolt.bears);
        let near = u.near.iter().filter(|w| !w.level);
        let all = near.filter_map(|w| may_see(&w.t.map(flat), h + w.off, r));
        both_sides(gaps(all.collect())) && {
            let heights = u.heights(r + h, f64::INFINITY);
            let mut between = heights.windows(2).map(|z| [z[1], z[0]]);
            let mut walls = Down::of(u);
            between.any(|z| u.may(walls.to(z), z, (h, r, 0.0), both_sides).is_some())
        }
    }

    /// Whether the part that is the lower one here is the upper one under the head at every point
    /// ([`super::orders`]): each face of it that looks up is over all that the other one has there.
    fn is_the_other_way(&self, u: &Around, l: &Around, h: f64) -> bool {
        let r = 0.5 * self.bolt.bears + h;
        let there = |a: &'_ Around| -> Vec<[f64; 3]> {
            let near = a.near.iter().filter(|w| w.far - w.off <= r);
            let up = near.map(|w| {
                [
                    w.low,
                    w.high,
                    super::seen::normal(&w.t).map_or(0.0, |n| n[2]),
                ]
            });
            up.collect()
        };
        let highest = there(u)
            .iter()
            .map(|w| w[1])
            .fold(f64::NEG_INFINITY, f64::max);
        let looks_up = there(l).into_iter().filter(|w| w[2] > 1e-9);
        looks_up.map(|w| w[0]).fold(f64::INFINITY, f64::min) >= highest - 1e-6
    }

    fn seat(&self, k: usize, u: &Around, h: f64) -> Seat {
        let bolt = self.bolt;
        let top = (self.plane(k)).map_or(f64::INFINITY, |plane| plane.parts[0].top);
        // How high a wall reaches in a ring round every point within `h` (`more`: -1), or round any (1).
        let reaches = |w: &Near, ring: Footprint, more: f64| {
            let by = 2.0 * more * (h + w.off);
            let play = if more < 0.0 && u.is_mesh {
                2.0 * CHORD_MM
            } else {
                0.0
            };
            let ring = Footprint {
                inner: (ring.inner - by).max(0.0),
                outer: ring.outer + by - play,
            };
            let there = highest_of_all(std::slice::from_ref(&w.t), ring, f64::INFINITY);
            there.filter(|_| ring.outer > ring.inner)
        };
        let up = |w: &Near| super::seen::normal(&w.t).map_or(1.0, |n| n[2]);
        // (A round face is higher than its triangles, or lower.)
        let lean = |w: &Near| match w.lean > PLAIN_MM {
            true => w.lean / up(w).abs().max(0.1),
            false => 0.0,
        };
        let highest = |ring: Footprint, more: f64| {
            let each = u.near.iter();
            let each = each.filter_map(|w| Some(reaches(w, ring, more)? + more * lean(w)));
            each.reduce(f64::max)
        };
        // How low the highest in the ring may be. `None`: at no point there is anything. (That is on a face that looks up.)
        let lowest = |ring: Footprint| {
            highest(ring, -1.0).or_else(|| {
                let faces = u.near.iter().filter(|w| up(w) > 1e-9);
                let there = faces.filter(|w| reaches(w, ring, 1.0).is_some());
                there.map(|w| w.low - lean(w)).reduce(f64::min)
            })
        };
        let ring = bolt.seats.ring;
        // (With nothing there it is on top of the part.)
        let sure = highest(ring, -1.0).is_some();
        let high = highest(ring, 1.0).filter(|_| sure).unwrap_or(top);
        let mut low = lowest(ring).map_or(top, |z| z.min(high));
        if bolt.washer > 0.0 {
            // (Or its washer lies under a roof that lets only the head through.)
            let head = bolt.seats.head.and_then(lowest);
            low = head.map_or(low, |head| low.min(head));
        }
        Seat {
            tip: high + bolt.washer - bolt.length,
            under: [low + bolt.washer, high + bolt.washer],
        }
    }

    /// Whether the lower part may have a thread at a point within `h` that begins below the bolt's tip: gone over from
    /// the head down. `but`: not in the hole that goes straight down at this height.
    fn thread(&self, l: &Around, seat: &Seat, h: f64, but: Option<f64>) -> Thread {
        let r = l.within(self.bolt.thread());
        let in_thread = seat.tip + HOLDS_MM;
        let heights = l.heights(r + h, seat.under[1]);
        let within = (h, r, self.room_in(l));
        let mut walls = Down::of(l);
        let mut from: Option<f64> = None;
        let mut below: Option<f64> = None;
        let mut floor = f64::NEG_INFINITY;
        // What stands upright over the tip, and goes on down.
        let mut goes_on: Option<Vec<u32>> = None;
        for z in heights.windows(2) {
            let ends = [z[1], z[0]];
            if l.is_too_much() {
                return Thread::Below(z[1]);
            }
            walls.to(ends);
            if walls.is_solid(0.5 * (z[0] + z[1]), h) {
                floor = z[0];
                break;
            }
            let there = walls.there.as_slice();
            let near = there.iter().filter(|w| w.far - w.off <= r + h);
            // (A round hole in it is the same one at every height.)
            let upright = near.clone().all(|w| w.upright);
            if upright && but.is_some_and(|but| ends[0] < but && but < ends[1]) {
                goes_on = None;
                continue;
            }
            from = from.or_else(|| l.may(there, ends, within, all_round));
            let mut own: Vec<u32> = near.map(|w| w.id).collect();
            own.sort_unstable();
            let as_over_it = |over: &Vec<u32>| own.iter().all(|w| over.binary_search(w).is_ok());
            goes_on = if upright && (z[0] > in_thread || goes_on.as_ref().is_some_and(as_over_it)) {
                Some(own)
            } else {
                None
            };
            if goes_on.is_none() && z[1] < in_thread && below.is_none() {
                let ends = [z[1], z[0].min(in_thread)];
                let begins = l.may(there, ends, within, all_round);
                below = begins.map(|high| 0.5 * (high + z[1]));
            }
        }
        let deep = |from: &f64| from - floor > self.bolt.least_hole() - 0.02;
        if !from.as_ref().is_some_and(deep) {
            return Thread::None;
        }
        match below {
            Some(z) if !self.closes_over_the_tip(l, seat, (h, self.bolt.thread())) => {
                Thread::Below(z)
            }
            _ => Thread::Held,
        }
    }

    /// Where, over the lowest that the tip may be at and under the head, the lower part may be all round a point within
    /// `h`, within this `width`, and at least `free` away from it: at about which height.
    fn over_the_tip(
        &self,
        l: &Around,
        seat: &Seat,
        (h, width, free): (f64, f64, f64),
    ) -> Option<f64> {
        let r = l.within(width);
        let tip = seat.lowest_tip(self.bolt) + REACHES_MM;
        let heights = l.heights(r + h, seat.under[1]);
        let mut walls = Down::of(l);
        let mut over = heights.windows(2).take_while(|z| z[0] > tip);
        over.find_map(|z| {
            let there = walls.to([z[1], z[0]]);
            let ends = [z[1].max(tip), z[0]];
            let high = l.may(there, ends, (h, r, free), all_round)?;
            Some(0.5 * (high + ends[0]))
        })
    }

    /// Whether the lower part is all round every point within `h`, within this `width`, somewhere over the tip and
    /// under the head.
    fn closes_over_the_tip(&self, l: &Around, seat: &Seat, (h, width): (f64, f64)) -> bool {
        self.closing(l, seat, (h, width), all_round)
            .next()
            .is_some()
    }

    /// The heights where what is there `is` so round them.
    fn closing<'a>(
        &self,
        l: &'a Around,
        seat: &Seat,
        (h, width): (f64, f64),
        is: fn([f64; 2]) -> bool,
    ) -> impl Iterator<Item = f64> + 'a {
        let r = l.within(width);
        let [low, high] = [seat.tip + HOLDS_MM, seat.under[0]];
        let heights = l.heights(r + h, high);
        let ends = heights.into_iter().scan(f64::INFINITY, |over, z| {
            Some([z, std::mem::replace(over, z)])
        });
        let ends = ends.take_while(move |z| z[1] > low);
        let ends = ends.map(move |[z, over]| [z.max(low), over.min(high)]);
        let each = ends.filter(|z| z[1] - z[0] > 1e-5);
        let mut each = each.flat_map(|[z, over]| [0.5 * (z + over), z + 0.01 * (over - z)]);
        let (mut walls, off) = (Down::of(l), l.off_within(r));
        std::iter::from_fn(move || {
            each.find(|&z| {
                walls.to([z, z]);
                walls.is_solid(z, h) || l.must(&walls.there, z, (h, r, off), is)
            })
        })
    }

    /// Whether at no point within `h` the lower part is open for the bolt: its core would cut into it over the tip,
    /// or there is nothing of it but the top of a floor.
    fn lets_none_in(&self, k: usize, l: &Around, seat: &Seat, h: f64) -> bool {
        let beside = l.far_between([seat.tip + HOLDS_MM, seat.under[0]]);
        let mut beside = beside.map(|(far, off)| far + off + h);
        if beside.any(|far| far < self.core()) {
            return true;
        }
        let least = self.top_of_lower(k) - self.bolt.least_hole() + 0.02;
        let mut walls = Down::of(l);
        walls.to([least, least]);
        walls.is_solid(least, h)
    }

    /// Whether all of the lower part is on one side of every point within `h` of `at`.
    fn is_beside(&self, k: usize, at: [f64; 2], h: f64) -> bool {
        let outline = self.plane(k).map_or(&[][..], |plane| &plane.outline);
        (0..outline.len()).any(|i| {
            let (a, b) = (outline[i], outline[(i + 1) % outline.len()]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let by = d[0] * (at[1] - a[1]) - d[1] * (at[0] - a[0]);
            by < -(h + CHORD_MM) * long(d)
        })
    }

    /// Whether the bolt surely holds at a point within half its width of `at`: then a place there is one with it.
    pub(crate) fn is_one_with_a_place(&mut self, at: [f64; 2]) -> bool {
        let half = 0.5 * self.bolt.nominal;
        if self.held[usize::from(self.goal.threaded)].has(at) {
            return true;
        }
        let Some(plane) = self.plane(0) else {
            return false;
        };
        let all: [Vec<u32>; 2] = [0, 1].map(|k| (0..plane.parts[k].walls.len() as u32).collect());
        let reach = self.reaches().map(|r| r + half);
        let near = [0, 1].map(|side| {
            let near = self.around(0, side, &all[side], at, reach[side]).near;
            Rc::new(near.iter().map(|w| w.id).collect::<Vec<u32>>())
        });
        let now = std::mem::replace(&mut self.threaded, self.goal.threaded);
        let found = self.finds_one_beside(0, &near, at, (at, 0.0));
        self.threaded = now;
        found
    }

    /// Whether it holds at one of a few points round `middle` that all within `h` of `at` are one with: the
    /// nearest one is taken note of.
    fn finds_one_beside(
        &mut self,
        k: usize,
        near: &[Rc<Vec<u32>>; 2],
        middle: [f64; 2],
        (at, h): ([f64; 2], f64),
    ) -> bool {
        let half = 0.5 * self.bolt.nominal;
        let mut around = [0.12, 0.24, 0.35, 0.6, 0.8, 0.87, 0.92, 0.97]
            .into_iter()
            .flat_map(|share| {
                (0..24).map(move |i| {
                    let (sin, cos) = (f64::from(i) * PI / 12.0).sin_cos();
                    [
                        middle[0] + share * half * cos,
                        middle[1] + share * half * sin,
                    ]
                })
            });
        let found = around
            .find(|p| long([p[0] - at[0], p[1] - at[1]]) + h < half && self.holds(k, near, *p));
        let held = usize::from(self.threaded);
        found.map(|p| self.held[held].put(p)).is_some()
    }

    /// Whether a bolt at `at` is in a place, and holds: by all that the triangles say.
    fn holds(&self, k: usize, near: &[Rc<Vec<u32>>; 2], at: [f64; 2]) -> bool {
        let [upper, lower] = self.reaches();
        let u = self.around(k, 0, &near[0], at, upper);
        let l = self.around(k, 1, &near[1], at, lower);
        l.look(4 * (u.near.len() + l.near.len()));
        let r = u.within(self.bolt.bears);
        let clear = |a: &Around, ends: [f64; 2], r: f64| {
            a.far_between(ends).all(|(far, off)| far - off > r)
        };
        let everywhere = [f64::NEG_INFINITY, f64::INFINITY];
        let heights = u.heights(r, f64::INFINITY);
        let mut middles = heights.windows(2).map(|z| 0.5 * (z[0] + z[1]));
        let (mut walls, off) = (Down::of(&u), u.off_within(r));
        let bears = middles.any(|z| u.must(walls.to([z, z]), z, (0.0, r, off), both_sides));
        let as_a_whole = self.plane(k).is_some_and(|plane| plane.as_a_whole);
        if !bears || !clear(&u, everywhere, self.core()) || !as_a_whole {
            return false;
        }
        let seat = self.seat(k, &u, 0.0);
        let least = self.bolt.least_hole() + 0.02;
        let in_a_thread = self.closing(&l, &seat, (0.0, self.bolt.thread()), all_round);
        let ends = |z: f64| [z - least, seat.under[1]];
        if in_a_thread
            .into_iter()
            .any(|z| clear(&l, ends(z), self.core()))
        {
            return true;
        }
        if self.threaded {
            return false;
        }
        // In a hole that is wider than its thread, with nothing on one side of it alone, nor of the upper part at its tip.
        let thread = self.bolt.thread();
        let head = 0.5 * self.bolt.head;
        let mut in_a_hole = self.closing(&l, &seat, (0.0, self.bolt.head), all_round);
        let mut between = self.closing(&l, &seat, (0.0, thread), both_sides);
        let over_the_tip = [seat.tip, seat.under[1]];
        clear(&l, over_the_tip, self.core())
            && (clear(&l, over_the_tip, 0.5 * thread) || between.next().is_some())
            && clear(&u, [f64::NEG_INFINITY, seat.tip + 0.02], head)
            && in_a_hole.any(|z| z > seat.tip + least)
            && self.thread(&l, &seat, 0.0, None) == Thread::None
    }
}

#[cfg(test)]
mod tests;
