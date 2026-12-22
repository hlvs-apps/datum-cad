//! The capture of a `rail_along` carriage BETWEEN two stations of [`super::travel`]: the walls
//! that hold it at one pose are FOLLOWED along the path to the next.
//!
//! A station's certificate ([`super::groove`]) chains fixed points of the carriage (its spokes, in
//! one section across its frame) with wall points of the guide. The carriage is rigid, so in its
//! own frame the spokes are the same at every pose. What is left to show is that the guide still
//! has material where the chain needs its walls, at EVERY coordinate on the way — an opening can
//! hide between any two poses, however close, so more stations never show it.
//!
//! - WALLS. For a stretch `[u0, u1]` and one centre, exact rays at both ends give the guide's
//!   first material in each direction. The wall point is one fixed place `Q` of the carriage's
//!   frame, some way behind the farther face of the two ([`DEPTHS_MM`]).
//! - STRANDS. As the carriage travels, `Q` runs along a curve in the world. Between two
//!   coordinates it is replaced by its chord, the STRAND. One exact ray along it says where it
//!   meets a face; between two such places it is all material or none, so more rays, from the
//!   centre out to points of each part, say which ([`whole`]). All of them inside: the whole
//!   strand is the guide's material.
//! - DRIFT. In the section at any coordinate between, the strand passes within `eps` of `Q`: read
//!   off the path's frames at steps along it, and between two steps bounded by the path's own
//!   length and turning there ([`Way::strays`]) — not by the poses, which could hide a ripple.
//!   Where a chord strays further it is halved.
//! - CHAIN. [`groove::holds`]: the chain closes wherever within `eps` of their places the walls
//!   are, each on its own. With the strands' points as walls that is the station's certificate at
//!   every coordinate of the chord.
//!
//! Walls whose strand is broken are left out (fewer walls only ever prove less), so a small hole
//! in the guide does no harm where the rest still holds. What is still open is halved, a new
//! station measured in the middle: there the carriage is held by the old centre, by another one
//! (the pin behind an opening hands over to the one before it; a stretch that stays open is
//! searched for all of them, [`SEARCHED_MM`]), by another member of the guide, or by nothing. Two neighbouring certificates share the pose where they meet, so none is left out.
//!
//! What is shown is that ON ITS PATH the carriage cannot be moved out sideways at any coordinate.
//! It says nothing of a carriage that leaves the path inside a wider groove and travels on in a
//! second one beside it (a siding).
//!
//! Deterministic (`Vec`s / `BTreeMap`, a fixed order), bounded ([`MAX_STRETCHES`], [`MAX_RAYS`],
//! [`MAX_CHORDS`], [`MAX_STEPS`]); what cannot be measured is never a pass.

use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use super::{crossings, groove, material_hits, scale2, GROOVE_MARGIN_MM, GROOVE_RAYS};
use crate::assembly::Transform;
use crate::geom::{GeometryBackend, Handle};
use crate::path_rail::PathRailSpec;

/// How deep (mm) behind the guide's face the walls are followed: the deepest first for which the
/// chain still closes, the usual ones and then those of a tenon hardly wider than its neck. Half
/// of it is what a strand may drift, so the other half keeps it off the face: a ray that all but
/// touches a curved face is where the kernel's hits are not to be relied on (within some 0.01 mm
/// it reports ones that are none and misses ones that are).
const DEPTHS_MM: [[f64; 4]; 2] = [[0.3, 0.2, 0.1, 0.05], [0.025, 0.01, 5e-3, 2e-3]];
/// The most depths tried on one stretch with one centre: something behind the wall (a screw's
/// hole) may leave less than the chain would.
const DEPTHS_TRIED: usize = 3;
/// The longest strand (mm): a wall that widens gently enough to leave it at a grazing angle does
/// not go far in this length.
const LONGEST_MM: f64 = 6.5;
/// How much more (rad) than the path's turning says its frame may turn: beside a cusp that much can
/// hide ([`crate::path_frame::Rail::turning`]), on a path that reads straight next to nothing.
const HIDDEN_RAD: f64 = 1e-4;
const STILL_RAD: f64 = 1e-6;
/// How much longer (mm) than the difference of two arc lengths the way between them may be (the
/// path's lengths are good to 1e-8 of themselves and 1e-7 mm).
const RUN_SLACK_MM: f64 = 1e-4;
/// The most strands one after the other in one stretch.
const MAX_CHORDS: usize = 64;
/// The most steps the drift along one strand is read in.
const MAX_STEPS: usize = 256;
/// The shortest stretch (mm) that is halved again: a hold that changes over less is not shown.
const SHORTEST_MM: f64 = 0.05;
/// A stretch (mm) this short that is still open is searched for every centre there is, once: the
/// halving may never meet an opening narrower than itself (a slit across the guide, which the
/// next pin bridges).
const SEARCHED_MM: f64 = 1.0;
/// The most stretches one capture may take, and the most exact rays between its stations: along the
/// strands, in the fans and in the searches.
const MAX_STRETCHES: usize = 2048;
pub(super) const MAX_RAYS: usize = 500_000;
/// The most coordinates searched before the rays are counted again.
const SEARCHED_AT_ONCE: usize = 16;
/// The most parts the faces on its way may cut a strand in, and how far apart (mm) the points are
/// at most that each part is looked at in. One would do if the ray met every face; along a face of
/// many spline spans the kernel can miss both sides of an opening. One it steps over is then
/// shorter than this, and no carriage whose tenon is as long as this leaves through it.
const MOST_PARTS: usize = 16;
const POINTS_MM: f64 = 1.0;
/// Two faces this close (mm) are met at one place.
const SAME_MM: f64 = 1e-6;
/// The most centres tried on one stretch.
const MAX_WITNESSES: usize = 8;
/// A chain is first tried with every such-and-such wall only: a strand costs two exact rays.
const EVERY: [usize; 3] = [4, 2, 1];

/// The directions of a fan of [`GROOVE_RAYS`] rays in a section.
pub(super) fn directions() -> Vec<[f64; 2]> {
    (0..GROOVE_RAYS)
        .map(|k| {
            let (s, c) = (std::f64::consts::TAU * k as f64 / GROOVE_RAYS as f64).sin_cos();
            [c, s]
        })
        .collect()
}

/// What an exact fan from a centre reads of the guide.
#[derive(Debug)]
pub(super) struct Fan {
    /// Per direction the guide's first stretch of material `[from, to]` (mm from the centre);
    /// `None` where there is none, the crossings do not pair up or the ray cannot be read.
    walls: Vec<Option<[f64; 2]>>,
}

impl Fan {
    /// `hits` is one ray per direction; `None` when the centre is not shown outside the guide: at
    /// least 7/8 of the rays must cross it an even number of times (one that grazes an edge may
    /// count a touch).
    pub(super) fn read(hits: &[Option<Vec<f64>>]) -> Option<Fan> {
        let mut outside = 0;
        let walls = hits
            .iter()
            .map(|h| {
                let c = h.as_ref()?;
                if !c.len().is_multiple_of(2) {
                    return None;
                }
                outside += 1;
                (c.len() >= 2).then(|| [c[0], c[1]])
            })
            .collect();
        (outside >= GROOVE_RAYS * 7 / 8).then_some(Fan { walls })
    }

    /// Whether the carriage's `spokes` are captured among these walls ([`groove::capture`]).
    pub(super) fn captures(&self, spokes: &[([f64; 2], f64)], dirs: &[[f64; 2]]) -> bool {
        let walls = self.walls(self, dirs, GROOVE_MARGIN_MM);
        near_first(&walls)
            .iter()
            .any(|w| groove::holds(spokes, &points(w), 0.0))
    }

    /// The wall points `depth` past the farther of the two fans' first faces, where both have
    /// material: `(direction, point)`.
    fn walls(&self, other: &Fan, dirs: &[[f64; 2]], depth: f64) -> Vec<(usize, [f64; 2])> {
        self.walls
            .iter()
            .zip(&other.walls)
            .enumerate()
            .filter_map(|(k, (a, b))| {
                let (a, b) = ((*a)?, (*b)?);
                let at = a[0].max(b[0]) + depth;
                (at + GROOVE_MARGIN_MM < a[1].min(b[1])).then(|| (k, scale2(dirs[k], at)))
            })
            .collect()
    }
}

fn points(walls: &[(usize, [f64; 2])]) -> Vec<[f64; 2]> {
    walls.iter().map(|w| w.1).collect()
}

/// The walls near the centre alone, then all of them. A far wall seen through the groove's neck
/// (the channel's other side) makes a chain the neck itself would close impossible to keep turning,
/// and a far point drifts further.
fn near_first(walls: &[(usize, [f64; 2])]) -> Vec<Vec<(usize, [f64; 2])>> {
    let far = |w: &[f64; 2]| w[0].hypot(w[1]);
    let mut d: Vec<f64> = walls.iter().map(|w| far(&w.1)).collect();
    d.sort_by(f64::total_cmp);
    let cap = 4.0 * d.get(d.len() / 2).copied().unwrap_or(0.0);
    let near: Vec<_> = walls.iter().copied().filter(|w| far(&w.1) <= cap).collect();
    if near.len() < walls.len() {
        vec![near, walls.to_vec()]
    } else {
        vec![near]
    }
}

/// What shows the carriage captured at a pose: a member of the guide and a centre in one section
/// of the carriage, with the carriage's spokes from there (they travel with it).
#[derive(Clone, Debug)]
pub(super) struct Witness {
    pub guide: usize,
    /// The section's place along the carriage frame's +Z (mm), the centre in it.
    pub dz: f64,
    pub centre: [f64; 2],
    pub spokes: Rc<Vec<([f64; 2], f64)>>,
}

impl Witness {
    fn key(&self) -> [u64; 4] {
        [
            self.guide as u64,
            self.dz.to_bits(),
            self.centre[0].to_bits(),
            self.centre[1].to_bits(),
        ]
    }

    /// Its fan's place in [`Fans`] at coordinate `u`.
    pub(super) fn at(&self, u: f64) -> ([u64; 4], u64) {
        (self.key(), u.to_bits())
    }

    /// A point of its section, `w` from its centre, in the carriage's frame.
    fn place(&self, w: [f64; 2]) -> [f64; 3] {
        [self.centre[0] + w[0], self.centre[1] + w[1], self.dz]
    }
}

/// The carriage's frame along the driven path, the track standing still.
pub(super) struct Way<'a> {
    pub rail: &'a PathRailSpec,
    /// The path's coordinates in the world.
    pub base: Transform,
}

/// One strand's stretch of the way, and how far past its ends it must run in the material.
#[derive(Clone, Copy, Debug)]
struct Chord {
    from: f64,
    to: f64,
    past: f64,
}

impl Way<'_> {
    pub(super) fn frame(&self, u: f64) -> Option<Transform> {
        let f = self.rail.frame(self.rail.shown(u))?;
        Some(self.base.compose(&f))
    }

    fn turning(&self, u0: f64, u1: f64) -> Option<f64> {
        let t = self
            .rail
            .frames
            .0
            .turning(self.rail.shown(u0), self.rail.shown(u1))?;
        let more = if t > STILL_RAD { HIDDEN_RAD } else { STILL_RAD };
        Some(t * crate::motion_check::TURN_SLACK + more).filter(|t| t.is_finite())
    }

    /// The carriage's frame within `chord` whose section `dz` along its +Z holds the world point
    /// `x` (the nearest one there is).
    fn section_of(&self, x: [f64; 3], dz: f64, chord: Chord) -> Option<Transform> {
        let (mut lo, mut hi) = (chord.from, chord.to);
        for _ in 0..30 {
            let mid = 0.5 * (lo + hi);
            if self.frame(mid)?.inverse().apply(x)[2] > dz {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        self.frame(0.5 * (lo + hi))
    }

    /// Whether the straight strand of each of `places` (fixed in the carriage's frame) from `u0`
    /// to `u1` passes within `eps` of it in the section at EVERY coordinate between: then how far
    /// past its ends (mm) a strand may be met. `None` when that is not shown.
    ///
    /// The strand's point in the section at `u` is read exactly at steps. Between two of them, `run`
    /// mm of path apart over which the frame turns through `turn`, it moves in the frame only as
    /// the frame turns about it (`turn · reach`) and as it runs along the strand, which leans
    /// against the frame's tangent by at most `lean`: over `(run + turn · reach) / cos lean` of the
    /// strand, `sin lean` of that across the section. So it strays from the nearer step by at most
    /// half of all of it.
    fn strays(&self, (u0, u1): (f64, f64), places: &[[f64; 3]], eps: f64) -> Option<f64> {
        let norm = |p: [f64; 3]| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
        let (f0, f1) = (self.frame(u0)?, self.frame(u1)?);
        // Each strand: its start, its direction, its length, its place's reach from the frame.
        let strands: Vec<([f64; 3], [f64; 3], f64, f64)> = places
            .iter()
            .map(|&q| {
                let (a, b) = (f0.apply(q), f1.apply(q));
                let d: [f64; 3] = std::array::from_fn(|i| b[i] - a[i]);
                let len = norm(d);
                (len > 1e-6).then(|| (a, d.map(|v| v / len), len, norm(q) + eps))
            })
            .collect::<Option<_>>()?;
        let reach = strands.iter().map(|s| s.3).fold(0.0, f64::max);
        let turn = self.turning(u0, u1)?;
        // In the section at a frame: how far from its place, where along the strand, its lean.
        let read = |f: &Transform, q: &[f64; 3], s: &([f64; 3], [f64; 3], f64, f64)| {
            let back = f.inverse();
            let (a, d) = (back.apply(s.0), back.apply_dir(s.1));
            let t = (q[2] - a[2]) / d[2];
            let off = (a[0] + t * d[0] - q[0]).hypot(a[1] + t * d[1] - q[1]);
            (d[2] > 0.5 && off.is_finite()).then(|| (off, t, d[2].min(1.0).acos()))
        };
        // The middle strays most: where that is too far no steps are worth reading.
        let middle = self.frame(0.5 * (u0 + u1))?;
        for (q, s) in places.iter().zip(&strands) {
            if read(&middle, q, s)?.0 > eps {
                return None;
            }
        }
        let mut steps = (2.0 * turn * (reach + (u1 - u0)) / eps).ceil().max(1.0);
        while steps <= MAX_STEPS as f64 {
            let n = steps as usize;
            let at = |m: usize| match m {
                0 => u0,
                m if m == n => u1,
                m => u0 + (u1 - u0) * m as f64 / n as f64,
            };
            let first = |f: &Transform| -> Option<Vec<(f64, f64, f64)>> {
                places
                    .iter()
                    .zip(&strands)
                    .map(|(q, s)| read(f, q, s))
                    .collect()
            };
            let mut last = first(&f0)?;
            let (mut worst, mut past) = (0.0_f64, 0.0_f64);
            for m in 1..=n {
                let next = first(&self.frame(at(m))?)?;
                let run = at(m) - at(m - 1) + RUN_SLACK_MM;
                let turn = self.turning(at(m - 1), at(m))?;
                for ((a, b), s) in last.iter().zip(&next).zip(&strands) {
                    let swing = turn * s.3;
                    let lean = a.2.min(b.2) + turn;
                    if lean > 1.0 {
                        return None;
                    }
                    let along = (run + swing) / lean.cos();
                    worst = worst.max(a.0.max(b.0) + 0.5 * (swing + along * lean.sin()));
                    let more = 0.5 * (along - (b.1 - a.1).abs()).max(0.0);
                    past = past.max(more - a.1.min(b.1)).max(a.1.max(b.1) + more - s.2);
                }
                last = next;
            }
            if worst <= eps {
                return Some(past);
            }
            steps *= 2.0;
        }
        None
    }

    /// `[u0, u1]` in chords of at most [`LONGEST_MM`] no strand of which strays further than `eps`;
    /// `None` when that takes too many.
    fn chords(&self, (u0, u1): (f64, f64), places: &[[f64; 3]], eps: f64) -> Option<Vec<Chord>> {
        let mut out = Vec::new();
        // Still to be read, the next one last.
        let mut open = vec![(u0, u1)];
        while let Some((from, to)) = open.pop() {
            if to - from <= LONGEST_MM {
                if let Some(past) = self.strays((from, to), places, eps) {
                    out.push(Chord { from, to, past });
                    continue;
                }
            }
            let mid = 0.5 * (from + to);
            if out.len() + open.len() + 2 > MAX_CHORDS || !(from < mid && mid < to) {
                return None;
            }
            open.push((mid, to));
            open.push((from, mid));
        }
        Some(out)
    }
}

/// How a stretch is to be shown with one witness: the walls to follow and the chords.
struct Plan {
    eps: f64,
    /// The walls the chain is tried with first, and those left out of it (they cost rays).
    walls: Vec<(usize, [f64; 2])>,
    spare: Vec<(usize, [f64; 2])>,
    chords: Vec<Chord>,
}

/// The plan for `[u0, u1]` between the fans `(a, b)` of `w` at its ends, without the kernel, at
/// the `nth` of the depths at which a chain closes among the walls the two have in common; `None`
/// when there are no more, or the way is too crooked.
fn plan(
    way: &Way,
    w: &Witness,
    (a, b): (&Fan, &Fan),
    dirs: &[[f64; 2]],
    ends: (f64, f64),
    nth: usize,
) -> Option<Plan> {
    let tries = DEPTHS_MM.iter().flat_map(|depths| {
        EVERY
            .iter()
            .flat_map(move |&every| depths.iter().map(move |&depth| (every, depth)))
    });
    let mut closed: Vec<f64> = Vec::new();
    let (eps, walls, spare) = tries.into_iter().find_map(|(every, depth)| {
        if closed.contains(&depth) {
            return None;
        }
        let eps = 0.5 * depth;
        for walls in near_first(&a.walls(b, dirs, depth)) {
            let (kept, spare) = thinned(&walls, every);
            if groove::holds(&w.spokes, &points(&kept), eps) {
                closed.push(depth);
                return (closed.len() > nth).then_some((eps, kept, spare));
            }
        }
        None
    })?;
    let places: Vec<[f64; 3]> = walls
        .iter()
        .chain(&spare)
        .map(|(_, p)| w.place(*p))
        .collect();
    let chords = way.chords(ends, &places, eps)?;
    Some(Plan {
        eps,
        walls,
        spare,
        chords,
    })
}

type Walls = Vec<(usize, [f64; 2])>;

/// Every `every`-th of the walls and those beside a gap (a neck's two), and the others.
fn thinned(walls: &[(usize, [f64; 2])], every: usize) -> (Walls, Walls) {
    let n = walls.len();
    let follows = |q: usize| (walls[q].0 + 1) % GROOVE_RAYS == walls[(q + 1) % n].0;
    let (mut kept, mut spare) = (Vec::new(), Vec::new());
    for (q, w) in walls.iter().enumerate() {
        if w.0 % every == 0 || !follows(q) || !follows((q + n - 1) % n) {
            kept.push(*w);
        } else {
            spare.push(*w);
        }
    }
    (kept, spare)
}

/// Why a stretch between two stations is not shown.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Lost {
    /// Nothing captures the carriage at this coordinate; `measured` says the kernel could tell.
    At { u: f64, measured: bool },
    /// Captured at both ends, but not shown to stay so between.
    Between { from: f64, to: f64 },
    /// It would take more than [`MAX_STRETCHES`] stretches or [`MAX_RAYS`] rays.
    TooMany,
    /// The kernel could not answer.
    Unmeasured,
}

impl Lost {
    /// Whether it was lost between the coordinates of `stretch` (what names no place: nowhere).
    pub(super) fn lies_in(&self, stretch: (f64, f64)) -> bool {
        match *self {
            Lost::At { u, .. } => stretch.0 < u && u < stretch.1,
            Lost::Between { from, to } => stretch.0 <= from && to <= stretch.1,
            Lost::TooMany | Lost::Unmeasured => false,
        }
    }
}

/// The exact rays cast (with a body of several solids: at each of them), and the most there may be:
/// asked before every batch of the follower's own, and after every few searches.
struct Purse {
    spent: usize,
    most: usize,
}

impl Purse {
    /// Whether `more` may still be cast.
    fn holds(&self, more: usize) -> Result<(), Lost> {
        (self.spent + more <= self.most)
            .then_some(())
            .ok_or(Lost::TooMany)
    }
}

/// A stretch of the way still to be shown, and what captures the carriage at its ends.
pub(super) struct Stretch {
    pub from: f64,
    pub to: f64,
    pub by: Vec<Witness>,
    /// Every centre there is has been searched for ([`SEARCHED_MM`]).
    pub searched: bool,
}

/// A coordinate to be searched: for what captures the carriage there, or for everything that does.
#[derive(Clone, Copy, Debug)]
pub(super) struct Wanted {
    pub u: f64,
    pub every: bool,
}

/// The exact fans of the guide read so far, by witness and coordinate (`None`: its centre is not
/// outside the guide there).
pub(super) type Fans = BTreeMap<([u64; 4], u64), Option<Rc<Fan>>>;

/// Shows the carriage captured at every coordinate of `stretches` (each with the witnesses of its
/// ends), or says where not. `find` searches each of the coordinates given it for witnesses: none
/// where nothing captures the carriage, `None` where that cannot be told; it counts the exact rays
/// it casts. `most`: how many there may be in all ([`MAX_RAYS`]).
pub(super) fn follow<B: GeometryBackend>(
    way: &Way,
    backend: &mut B,
    handles: &[Option<Handle>],
    fans: &mut Fans,
    stretches: Vec<Stretch>,
    most: usize,
    find: &mut impl FnMut(&mut B, &mut Fans, &[Wanted], &mut usize) -> Vec<Option<Vec<Witness>>>,
) -> Result<(), Lost> {
    let dirs = directions();
    let mut open: Vec<Stretch> = stretches
        .into_iter()
        .filter(|s| s.to > s.from)
        .map(|s| Stretch {
            by: distinct(s.by),
            ..s
        })
        .collect();
    let mut count = open.len();
    let mut purse = Purse { spent: 0, most };
    while !open.is_empty() {
        // What no witness has shown yet, by stretch.
        let mut left: Vec<Vec<(f64, f64)>> = open.iter().map(|s| vec![(s.from, s.to)]).collect();
        for (n, depth) in (0..MAX_WITNESSES).flat_map(|n| (0..DEPTHS_TRIED).map(move |d| (n, d))) {
            let asked: Vec<(usize, (f64, f64))> = (0..open.len())
                .filter(|&i| open[i].by.len() > n)
                .flat_map(|i| left[i].iter().map(move |&ends| (i, ends)))
                .collect();
            if asked.is_empty() {
                continue;
            }
            let jobs: Vec<Job> = asked
                .iter()
                .map(|&(i, ends)| (&open[i].by[n], ends))
                .collect();
            let shown = show(
                way,
                backend,
                handles,
                fans,
                &dirs,
                (&jobs, depth),
                &mut purse,
            )?;
            left.iter_mut().zip(&open).for_each(|(l, s)| {
                if s.by.len() > n {
                    l.clear();
                }
            });
            for ((i, _), rest) in asked.into_iter().zip(shown) {
                left[i].extend(rest);
            }
        }
        // Halve what is left, a new station in its middle.
        let halves: Vec<(usize, f64, f64)> = left
            .iter()
            .enumerate()
            .flat_map(|(i, l)| l.iter().map(move |&(from, to)| (i, from, to)))
            .collect();
        if let Some(&(_, from, to)) = halves.iter().find(|(_, a, b)| b - a <= SHORTEST_MM) {
            return Err(Lost::Between { from, to });
        }
        count += 2 * halves.len();
        if count > MAX_STRETCHES {
            return Err(Lost::TooMany);
        }
        let mids: Vec<Wanted> = halves
            .iter()
            .map(|&(i, from, to)| Wanted {
                u: 0.5 * (from + to),
                every: to - from <= SEARCHED_MM && !open[i].searched,
            })
            .collect();
        let mut found = Vec::with_capacity(mids.len());
        for some in mids.chunks(SEARCHED_AT_ONCE) {
            found.extend(find(backend, fans, some, &mut purse.spent));
            purse.holds(0)?;
        }
        let mut next = Vec::with_capacity(2 * halves.len());
        for (((i, from, to), Wanted { u, every }), found) in halves.into_iter().zip(mids).zip(found)
        {
            let mut by = found.ok_or(Lost::At { u, measured: false })?;
            if by.is_empty() {
                return Err(Lost::At { u, measured: true });
            }
            // (Those found last first: they hold at one end of either half.)
            by.extend(open[i].by.iter().cloned());
            let by = distinct(by);
            let searched = every || open[i].searched;
            for (from, to) in [(from, u), (u, to)] {
                next.push(Stretch {
                    from,
                    to,
                    by: by.clone(),
                    searched,
                });
            }
        }
        open = next;
    }
    Ok(())
}

/// `by` without repeats, at most [`MAX_WITNESSES`].
fn distinct(by: Vec<Witness>) -> Vec<Witness> {
    let mut out: Vec<Witness> = Vec::with_capacity(by.len());
    for w in by {
        if out.len() < MAX_WITNESSES && out.iter().all(|o| o.key() != w.key()) {
            out.push(w);
        }
    }
    out
}

/// A stretch to be shown with one witness.
type Job<'a> = (&'a Witness, (f64, f64));

/// What is NOT shown of each job's stretch by its witness, the walls followed at the `depth`-th of
/// the depths that close ([`plan`]). `purse` counts the exact rays.
fn show(
    way: &Way,
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    fans: &mut Fans,
    dirs: &[[f64; 2]],
    (jobs, depth): (&[Job], usize),
    purse: &mut Purse,
) -> Result<Vec<Vec<(f64, f64)>>, Lost> {
    let wanted: Vec<(&Witness, f64)> = jobs
        .iter()
        .flat_map(|&(w, (a, b))| [(w, a), (w, b)])
        .collect();
    let new: BTreeSet<_> = wanted.iter().map(|(w, u)| w.at(*u)).collect();
    let new = new.iter().filter(|k| !fans.contains_key(k)).count();
    purse.holds(new * dirs.len())?;
    let spent = &mut purse.spent;
    read_fans(way, backend, handles, fans, dirs, &wanted, spent).ok_or(Lost::Unmeasured)?;
    let plans: Vec<Option<Plan>> = jobs
        .iter()
        .map(|&(w, (a, b))| {
            let fan = |u: f64| fans.get(&w.at(u))?.clone();
            plan(way, w, (&*fan(a)?, &*fan(b)?), dirs, (a, b), depth)
        })
        .collect();
    // The chain's own walls everywhere, then the spare ones where a strand of those is broken.
    let mut held: Vec<Vec<Walls>> = plans
        .iter()
        .map(|p| vec![Walls::new(); p.as_ref().map_or(0, |p| p.chords.len())])
        .collect();
    let mut shown: Vec<Vec<bool>> = held.iter().map(|h| vec![false; h.len()]).collect();
    for spare in [false, true] {
        let mut asked: Vec<(usize, usize, usize, [f64; 2])> = Vec::new();
        for (i, p) in plans.iter().enumerate() {
            let Some(p) = p else { continue };
            let walls = if spare { &p.spare } else { &p.walls };
            for c in (0..p.chords.len()).filter(|&c| !shown[i][c]) {
                asked.extend(walls.iter().map(|&(k, at)| (i, c, k, at)));
            }
        }
        let strands: Option<Vec<(usize, Strand)>> = asked
            .iter()
            .map(|&(i, c, _, at)| {
                let (w, chord) = (jobs[i].0, plans[i].as_ref()?.chords[c]);
                Some((w.guide, strand(way, w, at, chord)?))
            })
            .collect();
        let strands = strands.ok_or(Lost::Unmeasured)?;
        let whole = whole(way, backend, handles, &strands, purse)?;
        for ((i, c, k, at), whole) in asked.into_iter().zip(whole) {
            if whole {
                held[i][c].push((k, at));
            }
        }
        for (i, p) in plans.iter().enumerate() {
            let Some(p) = p.as_ref().filter(|p| !(spare && p.spare.is_empty())) else {
                continue;
            };
            for c in 0..p.chords.len() {
                if shown[i][c] {
                    continue;
                }
                held[i][c].sort_by_key(|w| w.0);
                // None broken: the plan's own chain. With one broken, what is left is tried once
                // the spare walls have been asked too.
                let unbroken = !spare && held[i][c].len() == p.walls.len();
                let asked_all = spare || p.spare.is_empty();
                shown[i][c] = unbroken
                    || asked_all
                        && near_first(&held[i][c])
                            .iter()
                            .any(|w| groove::holds(&jobs[i].0.spokes, &points(w), p.eps));
            }
        }
    }
    if std::env::var("DATUM_CAPTURE_DEBUG").is_ok_and(|v| v == "1") {
        for ((p, shown), (w, ends)) in plans.iter().zip(&shown).zip(jobs) {
            eprintln!(
                "[capture-debug] follow {ends:?} dz {} centre {:?} on #{}: {}",
                w.dz,
                w.centre,
                w.guide,
                p.as_ref().map_or("no plan".to_string(), |p| format!(
                    "drift {}, {} + {} walls, {} chords, open {:?}",
                    p.eps,
                    p.walls.len(),
                    p.spare.len(),
                    p.chords.len(),
                    open_runs(&p.chords, shown)
                ))
            );
        }
    }
    let rest = plans.iter().zip(shown).zip(jobs);
    Ok(rest
        .map(|((p, shown), job)| match p {
            None => vec![job.1],
            Some(p) => open_runs(&p.chords, &shown),
        })
        .collect())
}

/// The runs of neighbouring chords that are not shown.
fn open_runs(chords: &[Chord], shown: &[bool]) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    for (c, _) in chords.iter().zip(shown).filter(|(_, s)| !**s) {
        match out.last_mut() {
            Some(last) if last.1 == c.from => last.1 = c.to,
            _ => out.push((c.from, c.to)),
        }
    }
    out
}

/// The straight way of one wall point over a chord.
struct Strand {
    /// Its ray, begun before its start by what it must run past it.
    ray: [f64; 6],
    /// How far it must run in the material.
    len: f64,
    chord: Chord,
    /// The centre of its section, in the carriage's frame.
    centre: [f64; 3],
}

fn strand(way: &Way, w: &Witness, at: [f64; 2], chord: Chord) -> Option<Strand> {
    let q = w.place(at);
    let (a, b) = (
        way.frame(chord.from)?.apply(q),
        way.frame(chord.to)?.apply(q),
    );
    let (d, len) = towards(a, b)?;
    let o: [f64; 3] = std::array::from_fn(|i| a[i] - d[i] * chord.past);
    Some(Strand {
        ray: [o[0], o[1], o[2], d[0], d[1], d[2]],
        len: len + 2.0 * chord.past,
        chord,
        centre: w.place([0.0, 0.0]),
    })
}

/// The direction and the distance from `a` to `b`; `None` where they all but meet.
fn towards(a: [f64; 3], b: [f64; 3]) -> Option<([f64; 3], f64)> {
    let d: [f64; 3] = std::array::from_fn(|i| b[i] - a[i]);
    let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    (len > 1e-6).then(|| (d.map(|v| v / len), len))
}

/// A look from a section's centre at a point of a strand, `len` along the ray.
struct Look {
    strand: usize,
    ray: [f64; 6],
    len: f64,
}

/// Whether each `(guide, strand)` runs in the guide's material all along. The faces it meets on
/// the way cut it in parts that are each inside or outside as a whole, so one point of every part
/// must be inside (a hit that is none only cuts it once more), and as the ray may miss a face, one
/// every [`POINTS_MM`]: seen from the section's centre, behind an odd number of faces. That ray meets the wall squarely where the strand runs along it.
/// The centre itself must be outside the guide (an even number of faces in all): it lies in the
/// carriage, but where nothing shows the carriage clear of the guide (a closed path past its
/// range) it can be in material. A strand cut in more than [`MOST_PARTS`] is given up.
fn whole(
    way: &Way,
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    strands: &[(usize, Strand)],
    purse: &mut Purse,
) -> Result<Vec<bool>, Lost> {
    purse.holds(strands.len())?;
    // (Every face of every solid of the guide: where two of them meet it is only cut once more.)
    purse.spent += strands.len();
    let hits = by_guide(handles, strands, |guide, mine| {
        let rays: Vec<[f64; 6]> = mine.iter().map(|s| s.ray).collect();
        backend.ray_hits(guide, &rays).ok()
    })
    .ok_or(Lost::Unmeasured)?;
    // The points each part is looked at in: which strand's, how far along it.
    let mut whole = vec![true; strands.len()];
    let mut points: Vec<(usize, f64)> = Vec::with_capacity(strands.len());
    for (n, ((_, s), h)) in strands.iter().zip(&hits).enumerate() {
        let mut at = vec![0.0];
        at.extend(crossings(h).into_iter().filter(|t| *t < s.len));
        at.push(s.len);
        at.dedup_by(|b, a| *b - *a <= SAME_MM);
        if at.len() > MOST_PARTS + 1 {
            whole[n] = false;
            continue;
        }
        for w in at.windows(2) {
            let parts = ((w[1] - w[0]) / POINTS_MM).ceil().max(1.0);
            points.extend((0..parts as usize).map(|k| {
                let t = w[0] + (w[1] - w[0]) * (k as f64 + 0.5) / parts;
                (n, t)
            }));
        }
    }
    purse.holds(points.len())?;
    // Each seen from the centre of its section.
    let mut looks: Vec<(usize, Look)> = Vec::with_capacity(points.len());
    for (n, t) in points {
        let (guide, s) = &strands[n];
        let x: [f64; 3] = std::array::from_fn(|i| s.ray[i] + t * s.ray[i + 3]);
        let frame = way.section_of(x, s.centre[2], s.chord);
        let o = frame.ok_or(Lost::Unmeasured)?.apply(s.centre);
        let (d, len) = towards(o, x).ok_or(Lost::Unmeasured)?;
        let ray = [o[0], o[1], o[2], d[0], d[1], d[2]];
        looks.push((
            *guide,
            Look {
                strand: n,
                ray,
                len,
            },
        ));
    }
    let spent = &mut purse.spent;
    let inside = by_guide(handles, &looks, |guide, mine| {
        let rays: Vec<[f64; 6]> = mine.iter().map(|l| l.ray).collect();
        let hits = material_hits(backend, guide, &rays, spent)?;
        let before = |h: &[f64], len: f64| h.iter().filter(|t| **t < len).count();
        let behind = |h: &[f64], len: f64| h.len().is_multiple_of(2) && before(h, len) % 2 == 1;
        let seen = hits.iter().zip(mine);
        Some(
            seen.map(|(h, l)| h.as_ref().is_some_and(|h| behind(h, l.len)))
                .collect(),
        )
    })
    .ok_or(Lost::Unmeasured)?;
    for ((_, look), inside) in looks.into_iter().zip(inside) {
        whole[look.strand] &= inside;
    }
    Ok(whole)
}

/// Reads the fans `wanted` that are not known yet.
pub(super) fn read_fans(
    way: &Way,
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    fans: &mut Fans,
    dirs: &[[f64; 2]],
    wanted: &[(&Witness, f64)],
    spent: &mut usize,
) -> Option<()> {
    let mut todo: Vec<(usize, (&Witness, f64))> = Vec::new();
    for &(w, u) in wanted {
        let new =
            !fans.contains_key(&w.at(u)) && todo.iter().all(|(_, (o, v))| o.at(*v) != w.at(u));
        if new {
            todo.push((w.guide, (w, u)));
        }
    }
    let mut frames = Vec::with_capacity(todo.len());
    for (_, (_, u)) in &todo {
        frames.push(way.frame(*u)?);
    }
    let rays: Vec<(usize, Vec<[f64; 6]>)> = todo
        .iter()
        .zip(&frames)
        .map(|((g, (w, _)), f)| {
            let o = f.apply(w.place([0.0, 0.0]));
            let fan = dirs.iter().map(|d| {
                let v = f.apply_dir([d[0], d[1], 0.0]);
                [o[0], o[1], o[2], v[0], v[1], v[2]]
            });
            (*g, fan.collect())
        })
        .collect();
    let hits = by_guide(handles, &rays, |guide, mine| {
        let all: Vec<[f64; 6]> = mine.iter().flat_map(|r| r.iter().copied()).collect();
        let hits = material_hits(backend, guide, &all, spent)?;
        Some(hits.chunks(dirs.len()).map(<[_]>::to_vec).collect())
    })?;
    for ((_, (w, u)), h) in todo.into_iter().zip(hits) {
        fans.insert(w.at(u), Fan::read(&h).map(Rc::new));
    }
    Some(())
}

/// Every job's answer from its guide member's body, one kernel batch per member (it prepares a
/// body once per batch): `ask` answers for all the jobs of one. `None` when the kernel cannot.
fn by_guide<J, A>(
    handles: &[Option<Handle>],
    jobs: &[(usize, J)],
    mut ask: impl FnMut(Handle, &[&J]) -> Option<Vec<A>>,
) -> Option<Vec<A>> {
    let mut guides: Vec<usize> = jobs.iter().map(|j| j.0).collect();
    guides.sort_unstable();
    guides.dedup();
    let mut out: Vec<Option<A>> = jobs.iter().map(|_| None).collect();
    for g in guides {
        let guide = handles.get(g).copied().flatten()?;
        let mine: Vec<usize> = (0..jobs.len()).filter(|&i| jobs[i].0 == g).collect();
        let asked: Vec<&J> = mine.iter().map(|&i| &jobs[i].1).collect();
        let answers = ask(guide, &asked)?;
        if answers.len() != mine.len() {
            return None;
        }
        for (i, a) in mine.into_iter().zip(answers) {
            out[i] = Some(a);
        }
    }
    out.into_iter().collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{GeometryResult, PathUp, PointPathSpec};
    use crate::path_frame::Rail;
    use crate::path_rail::RailFrames;

    fn rail(frames: Rail) -> PathRailSpec {
        let frames = RailFrames(std::sync::Arc::new(frames));
        let home = 0.3 * frames.0.length();
        PathRailSpec {
            path: crate::ir::PathId(0),
            track: crate::ir::ShapeId(0),
            carriage: 0,
            home,
            home_frame: crate::path_rail::frame_transform(&frames.0.frame(home).unwrap()),
            frames,
            span: crate::span::Span::new(0, 0),
        }
    }

    fn through(points: impl Iterator<Item = (f64, f64, f64)>, up: PathUp) -> PathRailSpec {
        let spec = PointPathSpec {
            points: points.collect(),
            closed: false,
            up,
        };
        rail(Rail::points(&spec).unwrap())
    }

    /// A track of exact pieces: a line, a level turn, a line, a climb with transitions, a line.
    fn pieces() -> PathRailSpec {
        let src = r#"
            fn main() {
                process fdm;
                let path = segment_path((0mm, 0mm, 0mm), 20deg, [path_line(12mm), path_turn(18mm, 75deg),
                    path_line(6mm), path_bend(30mm, 25deg, 4mm), path_line(10mm)]);
                emit sweep(circle_profile(2mm), path);
            }"#;
        let compiled = crate::pipeline::compile(src);
        let design = compiled
            .design
            .unwrap_or_else(|| panic!("{:?}", compiled.diagnostics));
        rail(Rail::from_design(&design, crate::ir::PathId(0)).unwrap())
    }

    /// `rail` standing askew in the world.
    fn way(rail: &PathRailSpec) -> Way<'_> {
        let base = Transform::rotation(0.3, -0.5, 0.8, 1.1).unwrap();
        let base = Transform {
            trans: [40.0, -7.0, 12.0],
            ..base
        };
        Way { rail, base }
    }

    /// How far the strand of `q` from `u0` to `u1` strays from it, and how far past its ends it is
    /// met, read at `n` coordinates.
    fn seen(way: &Way, (u0, u1): (f64, f64), q: [f64; 3], n: usize) -> (f64, f64) {
        let (a, b) = (
            way.frame(u0).unwrap().apply(q),
            way.frame(u1).unwrap().apply(q),
        );
        let d: [f64; 3] = std::array::from_fn(|i| b[i] - a[i]);
        let len = d.iter().map(|v| v * v).sum::<f64>().sqrt();
        let (mut off, mut past) = (0.0_f64, 0.0_f64);
        for k in 0..=n {
            let f = way
                .frame(u0 + (u1 - u0) * k as f64 / n as f64)
                .unwrap()
                .inverse();
            let (a, d) = (f.apply(a), f.apply_dir(d));
            let t = (q[2] - a[2]) / d[2];
            off = off.max((a[0] + t * d[0] - q[0]).hypot(a[1] + t * d[1] - q[1]));
            past = past.max(-t * len).max((t - 1.0) * len);
        }
        (off, past)
    }

    // Value: protects=a strand taken to pass within `eps` of its wall point in every section on
    // the way really does, on arcs, helices, banked and climbing curves, a path of exact pieces
    // whose bend starts and ends at once, across a path's end, for
    // walls beside, before and behind the frame; fails_when=a drift bound is read at samples only
    // or leaves out the lean or the turn between them (a strand outside the guide's wall reads as
    // that wall); why_new=nothing followed a wall along a curved path; seam=none; no_claim=the
    // kernel's rays along the strands (datum-occt/tests/path_rail_capture.rs)
    #[test]
    fn a_strand_strays_no_further_than_it_is_taken_to() {
        let tau = std::f64::consts::TAU;
        let rails = [
            rail(Rail::arc(25.0, 2.0).unwrap()),
            rail(Rail::helix(18.0, 14.0, 2.0).unwrap()),
            through(
                (0..=40).map(|i| {
                    let t = f64::from(i) / 40.0;
                    let s = t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
                    (120.0 * t, 25.0 * s, 20.0 * s)
                }),
                PathUp::Fixed((0.0, 0.0, 1.0)),
            ),
            through(
                (0..=30).map(|i| {
                    let a = tau * f64::from(i) / 40.0;
                    (30.0 * a.cos(), 30.0 * a.sin(), 6.0 * (2.0 * a).sin())
                }),
                PathUp::Fixed((0.2, 0.1, 1.0)),
            ),
            pieces(),
        ];
        let places = [
            [0.0, 0.0, 0.0],
            [2.3, 0.0, 0.0],
            [-1.7, 1.5, 3.0],
            [0.4, -6.0, -5.0],
            [-9.0, 4.0, 1.0],
        ];
        let (mut shown, mut refused) = (0, 0);
        for r in &rails {
            let way = way(r);
            let len = r.length();
            for eps in DEPTHS_MM.concat().into_iter().map(|d| 0.5 * d) {
                for piece in [0.05, 0.4, 1.6, 6.0, 25.0] {
                    for at in [-0.02, 0.0, 0.21, 0.5, 0.77, 0.99] {
                        let u0 = at * len - r.home;
                        let ends = (u0, u0 + piece);
                        let Some(past) = way.strays(ends, &places, eps) else {
                            refused += 1;
                            continue;
                        };
                        shown += 1;
                        for q in places {
                            let (off, out) = seen(&way, ends, q, 400);
                            assert!(off <= eps + 1e-9, "{ends:?} {q:?}: {off} > {eps}");
                            assert!(out <= past + 1e-9, "{ends:?} {q:?}: {out} past, {past}");
                        }
                    }
                }
            }
        }
        // (Neither all shown nor none: the bound tells long pieces from short ones.)
        assert!(shown > 100 && refused > 100, "{shown} shown, {refused} not");
    }

    // Value: protects=a path that ripples between the coordinates the strand is read at is still
    // seen to; fails_when=the drift is taken from the poses at the ends, the middle and evenly
    // spaced steps, all of which lie on the ripple's crests; why_new=see above; seam=none;
    // no_claim=none
    #[test]
    fn a_ripple_in_step_with_the_steps_does_not_hide() {
        // Eight waves of 0.3 mm either way over 32 mm: every half, quarter and eighth is a crest.
        let ripple = through(
            (0..=512).map(|i| {
                let x = f64::from(i) * 0.125;
                (x, 0.3 * (std::f64::consts::TAU * x / 4.0).cos(), 0.0)
            }),
            PathUp::Fixed((0.0, 0.0, 1.0)),
        );
        let way = way(&ripple);
        // Crests lie a wave's length of path apart, from the start on.
        let wave = ripple.length() / 16.0;
        let ends = (4.0 * wave - ripple.home, 12.0 * wave - ripple.home);
        let (off, _) = seen(&way, ends, [2.0, 0.0, 0.0], 4000);
        assert!(off > 0.5, "{off}");
        for eps in DEPTHS_MM.concat().into_iter().map(|d| 0.5 * d) {
            assert_eq!(way.strays(ends, &[[2.0, 0.0, 0.0]], eps), None, "{eps}");
        }
    }

    // Value: protects=a stretch is cut into neighbouring chords without a gap, one where the path
    // is straight, more where it bends; fails_when=a chord is left out (a stretch nobody looked
    // at) or a straight guide costs rays it does not need; why_new=see above; seam=none;
    // no_claim=none
    #[test]
    fn chords_cover_their_stretch_and_follow_the_bend() {
        let straight = through(
            (0..=4).map(|i| (25.0 * f64::from(i), 0.0, 0.0)),
            PathUp::Fixed((0.0, 0.0, 1.0)),
        );
        let bend = rail(Rail::arc(60.0, 1.0).unwrap());
        for (r, eps, few, many) in [
            (&straight, 1e-3, 4, 4),
            (&bend, 0.05, 4, 16),
            (&bend, 0.01, 8, 32),
        ] {
            let chords = way(r)
                .chords((1.0, 26.0), &[[2.3, 0.0, 0.0], [-1.7, 1.5, 3.0]], eps)
                .unwrap();
            assert!(
                (few..=many).contains(&chords.len()),
                "{eps}: {}",
                chords.len()
            );
            assert_eq!((chords[0].from, chords[chords.len() - 1].to), (1.0, 26.0));
            assert!(chords.windows(2).all(|w| w[0].to == w[1].from));
        }
    }

    // Value: protects=what is left to show after some chords are: every one of them, neighbours
    // joined; fails_when=an open chord is dropped; why_new=see above; seam=none; no_claim=none
    #[test]
    fn what_is_not_shown_stays_open() {
        let chords: Vec<Chord> = (0..5)
            .map(|k| Chord {
                from: f64::from(k),
                to: f64::from(k + 1),
                past: 0.0,
            })
            .collect();
        for (shown, want) in [
            ([true; 5], vec![]),
            ([false; 5], vec![(0.0, 5.0)]),
            (
                [false, true, false, false, true],
                vec![(0.0, 1.0), (2.0, 4.0)],
            ),
        ] {
            assert_eq!(open_runs(&chords, &shown), want);
        }
    }

    // Value: protects=the walls the guide has at BOTH ends of a stretch are followed, behind the
    // farther face; a direction open at one end, or whose material the two do not share, gives
    // none; fails_when=a wall seen at one end only holds the carriage at the other; why_new=see
    // above; seam=none; no_claim=none
    #[test]
    fn only_material_both_ends_share_is_followed() {
        let dirs = directions();
        let fan = |walls: [Option<[f64; 2]>; 4]| Fan {
            walls: walls.to_vec(),
        };
        let a = fan([Some([2.0, 5.0]), Some([2.0, 5.0]), None, Some([2.0, 2.4])]);
        let b = fan([Some([2.5, 4.0]), None, Some([2.0, 5.0]), Some([2.6, 5.0])]);
        let walls = a.walls(&b, &dirs, 0.05);
        assert_eq!(walls.len(), 1, "{walls:?}");
        assert_eq!(walls[0].0, 0);
        assert!((walls[0].1[0] - 2.55).abs() < 1e-12);
    }

    /// A kernel whose only body is the points `.1` holds (world coordinates), met by rays to 1e-6 mm
    /// where it is thicker and wider than 0.05 mm, out to `.2` such steps; a ray along `.3` misses
    /// every face.
    struct Solid<F: Fn([f64; 3]) -> bool>(crate::geom::StubBackend, F, u32, [f64; 3]);

    impl<F: Fn([f64; 3]) -> bool> GeometryBackend for Solid<F> {
        fn ray_hits(&mut self, _: Handle, rays: &[[f64; 6]]) -> GeometryResult<Vec<Vec<f64>>> {
            const STEP: f64 = 0.05;
            let at = |r: &[f64; 6], t: f64| (self.1)(std::array::from_fn(|i| r[i] + t * r[i + 3]));
            let hits = rays.iter().map(|r| {
                let mut out = Vec::new();
                if (0..3).map(|i| r[i + 3] * self.3[i]).sum::<f64>() > 0.9 {
                    return out;
                }
                let mut last = at(r, 0.0);
                for k in 1..=self.2 {
                    let (mut lo, mut hi) = (f64::from(k - 1) * STEP, f64::from(k) * STEP);
                    let now = at(r, hi);
                    if now != last {
                        while hi - lo > 1e-6 {
                            let mid = 0.5 * (lo + hi);
                            if at(r, mid) == last {
                                lo = mid;
                            } else {
                                hi = mid;
                            }
                        }
                        out.push(0.5 * (lo + hi));
                    }
                    last = now;
                }
                out
            });
            Ok(hits.collect())
        }
        fn solids_of(&mut self, h: Handle) -> GeometryResult<Vec<Handle>> {
            Ok(vec![h])
        }
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.0.cylinder(d, h)
        }
        fn cone(&mut self, d0: f64, d1: f64, h: f64) -> GeometryResult<Handle> {
            self.0.cone(d0, d1, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.0.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.0.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.0.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
            self.0.translate(h, x, y, z)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.0.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.0.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.0.common_volume(a, b)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.0.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<f64> {
            self.0.bounding_extent(h, x, y, z)
        }
        fn write_step(&mut self, h: Handle, path: &std::path::Path) -> GeometryResult<()> {
            self.0.write_step(h, path)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.0.write_stl(h, p, d)
        }
    }

    /// A round tenon of radius 2 mm about the frame's origin.
    fn tenon() -> Witness {
        let spokes = directions().into_iter().map(|d| (d, 1.999)).collect();
        Witness {
            guide: 0,
            dz: 0.0,
            centre: [0.0, 0.0],
            spokes: Rc::new(spokes),
        }
    }

    /// The straight path along +X from 0 to 100, and a coordinate `x` on it as the joint counts.
    fn straight() -> PathRailSpec {
        through(
            (0..=4).map(|i| (25.0 * f64::from(i), 0.0, 0.0)),
            PathUp::Fixed((0.0, 0.0, 1.0)),
        )
    }

    /// Follows [`tenon`] from x = 10 to 30 mm of [`straight`] through the body `solid(x, side,
    /// up)`; a search captures it wherever the walls there do, or `blindly` everywhere. `misses`:
    /// the kernel sees no face along the path. `most`: the rays there may be.
    fn through_body(
        solid: impl Fn(f64, f64, f64) -> bool,
        (blindly, misses): (bool, bool),
        most: usize,
    ) -> Result<(), Lost> {
        let rail = straight();
        let way = way(&rail);
        let back = way.base.inverse();
        let body = |p| {
            let q = back.apply(p);
            solid(q[0], q[1], q[2])
        };
        let along = if misses { 1.0 } else { 0.0 };
        let along = way.base.apply_dir([along, 0.0, 0.0]);
        let mut kernel = Solid(crate::geom::StubBackend::new(), body, 600, along);
        let handles = [Some(kernel.box3(1.0, 1.0, 1.0).unwrap())];
        let (w, dirs) = (tenon(), directions());
        let stretch = Stretch {
            from: 10.0 - rail.home,
            to: 30.0 - rail.home,
            by: vec![w.clone()],
            searched: false,
        };
        follow(
            &way,
            &mut kernel,
            &handles,
            &mut Fans::new(),
            vec![stretch],
            most,
            &mut |kernel, fans, wanted: &[Wanted], spent: &mut usize| {
                let us: Vec<(&Witness, f64)> = wanted.iter().map(|v| (&w, v.u)).collect();
                read_fans(&way, kernel, &handles, fans, &dirs, &us, spent).unwrap();
                us.iter()
                    .map(|(w, u)| {
                        let fan = fans[&w.at(*u)].as_ref();
                        let holds = fan.is_some_and(|f| f.captures(&w.spokes, &dirs));
                        Some(vec![(*w).clone(); usize::from(holds || blindly)])
                    })
                    .collect()
            },
        )
    }

    /// A 14 x 8 mm guide with a 4.5 mm bore under a 3.4 mm neck.
    fn keyhole(side: f64, up: f64) -> bool {
        let bore = side.hypot(up) < 2.25;
        let neck = side.abs() < 1.7 && up > 0.0;
        side.abs() < 7.0 && up.abs() < 4.0 && !bore && !neck
    }

    // Value: protects=an opening on the way is never taken for wall: not where plugs stand in the
    // bore in it (seen from inside one, the open side is behind one face too), not where the
    // kernel misses its faces along the path, and not because a search claims the carriage
    // captured there; fails_when=the centre is taken to be outside the guide unasked, a strand is
    // judged by its ray alone, or a stretch passes on its search alone; why_new=review of issue
    // #43 (an imported guide with one long spline face at its neck passed); seam=none;
    // no_claim=an opening shorter than 1 mm whose faces the kernel misses
    #[test]
    fn an_opening_is_no_wall_whatever_the_kernel_sees_of_it() {
        for misses in [false, true] {
            let whole = through_body(|_, s, u| keyhole(s, u), (false, misses), MAX_RAYS);
            assert_eq!(whole, Ok(()), "{misses}");
        }
        // The roof gone from 15.6 to 17.4 mm (within one strand), and that with two plugs in the
        // bore, clear of the walls: just where the open side is looked at from.
        let open = |x: f64, s: f64, u: f64| keyhole(s, u) && !(u > 0.0 && x > 15.6 && x < 17.4);
        let plugs = |x: f64, s: f64, u: f64| {
            let in_one = (x - 16.05).abs() < 0.06 || (x - 16.95).abs() < 0.06;
            open(x, s, u) || in_one && s.abs() < 1.5 && u.abs() < 1.5
        };
        for how in [(false, false), (true, false), (false, true), (true, true)] {
            assert!(through_body(open, how, MAX_RAYS).is_err(), "{how:?}");
            assert!(
                through_body(plugs, how, MAX_RAYS).is_err(),
                "{how:?}, plugs"
            );
        }
        // (The search that sees nothing there says where.)
        let Err(Lost::At { u, measured }) = through_body(open, (false, false), MAX_RAYS) else {
            panic!("not lost at a station");
        };
        let x = u + straight().home;
        assert!(measured && (15.6..=17.4).contains(&x), "x = {x}");
    }

    // Value: protects=what the kernel cannot answer, and what takes too long, is never shown;
    // fails_when=an error or a spent budget ends the search as if nothing were left open;
    // why_new=review of issue #43; seam=none; no_claim=how long it takes
    #[test]
    fn what_is_not_answered_or_not_settled_is_never_shown() {
        let rail = straight();
        let way = way(&rail);
        let stretches = |n: usize| -> Vec<Stretch> {
            let from = |k: usize| 20.0 * k as f64 - rail.home;
            (0..n)
                .map(|k| Stretch {
                    from: from(k),
                    to: from(k + 1),
                    by: vec![tenon()],
                    searched: false,
                })
                .collect()
        };
        let always = |wanted: &[Wanted]| vec![Some(vec![tenon()]); wanted.len()];
        // A kernel without rays.
        let mut stub = crate::geom::StubBackend::new();
        let handles = [Some(stub.box3(1.0, 1.0, 1.0).unwrap())];
        let got = follow(
            &way,
            &mut stub,
            &handles,
            &mut Fans::new(),
            stretches(1),
            MAX_RAYS,
            &mut |_, _, wanted: &[Wanted], _: &mut usize| always(wanted),
        );
        assert_eq!(got, Err(Lost::Unmeasured));
        // Solid all through (no fan has a wall), the search claims a hold everywhere:
        // one stretch is halved to the shortest, four take too many.
        let mut fog = Solid(
            crate::geom::StubBackend::new(),
            |_: [f64; 3]| true,
            1,
            [0.0; 3],
        );
        for (n, want) in [(1, false), (4, true)] {
            let got = follow(
                &way,
                &mut fog,
                &handles,
                &mut Fans::new(),
                stretches(n),
                MAX_RAYS,
                &mut |_, _, wanted: &[Wanted], _: &mut usize| always(wanted),
            );
            match got {
                Err(Lost::Between { from, to }) => assert!(!want && to - from <= SHORTEST_MM),
                Err(Lost::TooMany) => assert!(want),
                other => panic!("{n}: {other:?}"),
            }
        }
        // A search that cannot tell.
        let got = follow(
            &way,
            &mut fog,
            &handles,
            &mut Fans::new(),
            stretches(1),
            MAX_RAYS,
            &mut |_, _, wanted: &[Wanted], _: &mut usize| vec![None; wanted.len()],
        );
        assert!(
            matches!(
                got,
                Err(Lost::At {
                    measured: false,
                    ..
                })
            ),
            "{got:?}"
        );
    }

    // Value: protects=the exact rays are bounded in all, and a spent budget refuses; fails_when=
    // the rays of the fans, the strands or the looks at them are not counted, or a sound guide
    // passes unproven once they are spent; why_new=review of issue #43; seam=the budget is a
    // parameter; no_claim=the searches' own rays (counted by the caller)
    #[test]
    fn a_spent_budget_refuses_a_sound_guide() {
        let sound = |most| through_body(|_, s, u| keyhole(s, u), (false, false), most);
        // (Two fans, 15 walls in 4 strands of 5 mm, each looked at from 6 points.)
        for most in [0, 127, 150, 500] {
            assert_eq!(sound(most), Err(Lost::TooMany), "{most}");
        }
        assert_eq!(sound(600), Ok(()));
    }

    // Value: protects=a failure is kept for the stretch it lies in, so the claim the other way is
    // not refused for one that is not its own; fails_when=one at a stretch's end is filed under
    // its neighbour, or one that names no place under any; why_new=review of issue #43;
    // seam=none; no_claim=none
    #[test]
    fn a_failure_lies_in_its_own_stretch() {
        let (before, own) = ((0.0, 25.0), (25.0, 50.0));
        let at = |u| Lost::At { u, measured: true };
        let between = |from, to| Lost::Between { from, to };
        for (lost, want) in [
            (at(37.5), true),
            (between(25.0, 25.04), true),
            (between(49.96, 50.0), true),
            (Lost::TooMany, false),
            (Lost::Unmeasured, false),
        ] {
            assert_eq!(lost.lies_in(own), want, "{lost:?}");
            assert!(!lost.lies_in(before), "{lost:?}");
        }
    }
}
