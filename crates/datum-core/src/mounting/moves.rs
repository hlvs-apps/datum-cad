//! The MOTION of the mounting steps, each recorded by the branch of the writer that writes the
//! step's sentence, from the same part of the verified order: what is shown is the way the
//! search certified, never one that was worked out again.
//!
//! Everything is named as the order names it ([`Item`]) and seen from its place in the solved
//! pose the order belongs to, so nothing here knows a scene, a kernel or a body's size. Where a
//! part comes from outside ([`Move::from`]) only the direction is known: how far out it starts
//! is for who knows the bodies.

use std::f64::consts::FRAC_PI_2;

use crate::assembly::Transform;

pub(super) type Vec3 = [f64; 3];

/// One thing that goes in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Item {
    /// A member of the assembly graph.
    Member(usize),
    /// The bolt with its washer, or the panel nut, of this connector.
    Hardware(usize),
    /// The spring of this site.
    Spring(usize),
}

/// One step of the mounting.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Step {
    /// What to do.
    pub text: String,
    pub place: Place,
    /// What is there from this step on. Everything comes in exactly one step.
    pub brings: Vec<Come>,
    /// What is not mounted (`reference(…)`) and is there from this step on, the first whose words
    /// fix something to it. It is on [`Come::onto`] and goes along with that in all `stages` from
    /// here on.
    pub references: Vec<Come>,
    /// What moves, stage after stage; the moves of one stage at the same time.
    pub stages: Vec<Vec<Move>>,
}

/// Where a step is done.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Place {
    /// On the machine.
    #[default]
    Machine,
    /// Apart from it: what the step brings stays where the later step that takes it to the
    /// machine starts from, and its moves are seen from there.
    Bench,
    /// Everything goes from the pose it was mounted in to the one it is emitted in.
    Travel,
}

/// What a step brings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Come {
    pub item: Item,
    /// What it goes onto; `None` for the base, and for what nothing holds yet.
    pub onto: Option<Item>,
    /// The first part of what it is put together with on the bench ([`Place::Bench`]): it goes to
    /// the machine with that. `None` for that part itself, and for what goes in there on its own.
    pub bench: Option<Item>,
    /// It is of a piece with `onto` and never apart from it (a living hinge's halves).
    pub fixed: bool,
}

/// How items move together as one rigid body.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Move {
    pub items: Vec<Item>,
    /// They come from outside: from this side (a unit world direction), straight to the first
    /// pose of `way`. `None`: that is where they are already.
    pub from: Option<Vec3>,
    /// The world point they turn about.
    pub pivot: Vec3,
    /// Where they are before they come from outside: a chain waits beside the machine. The last
    /// one is where [`Self::from`] leads outside. Empty: they are there from the beginning.
    pub waits: Vec<Wait>,
    /// Empty: the step is about them, and they stay where they are.
    pub way: Vec<Key>,
}

/// Where the items of a [`Move`] are at one moment before they come in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wait {
    /// As [`Key::at`], before the first of the [`Move::way`].
    pub at: f64,
    /// As [`Key::pose`], but for how far they are from there: that is for who knows the bodies.
    pub pose: Transform,
    /// In this direction (a unit world direction) they are past everything.
    pub out: Option<Vec3>,
    /// And in this one or the other way round, whichever is nearer.
    pub beside: Option<Vec3>,
}

/// Where the items of a [`Move`] are at one moment. Between two they turn the shorter way round,
/// a quarter turn at most, while the pivot shifts in a straight line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Key {
    /// When, from 0 to 1 over the stage.
    pub at: f64,
    /// The rigid motion from their place to there (world).
    pub pose: Transform,
}

/// So many mm of way count as much as a turn of one radian where a way is timed.
const RADIAN_MM: f64 = 8.0;

/// Two orientations are the same within rounding, radians.
pub(super) const SAME_TURN: f64 = 1e-6;

/// A sampled way is as near as this to its curve: mm at the pivot, and radians.
const CURVE: (f64, f64) = (0.01, 2e-4);

impl Move {
    /// The step is about them.
    pub(super) fn still(items: Vec<Item>) -> Self {
        Move {
            items,
            ..Move::default()
        }
    }

    /// Through `poses`, as fast as the way is long.
    pub(super) fn along(
        items: Vec<Item>,
        from: Option<Vec3>,
        pivot: Vec3,
        poses: Vec<Transform>,
    ) -> Self {
        let at = timed(&[(pivot, &poses)]);
        Self::at(items, from, pivot, poses, &at)
    }

    pub(super) fn at(
        items: Vec<Item>,
        from: Option<Vec3>,
        pivot: Vec3,
        poses: Vec<Transform>,
        at: &[f64],
    ) -> Self {
        let keys = at.iter().zip(poses);
        Move {
            items,
            from,
            pivot,
            waits: Vec::new(),
            way: keys.map(|(&at, pose)| Key { at, pose }).collect(),
        }
    }

    /// From outside, straight to `offset` from their place.
    pub(super) fn coming(items: Vec<Item>, from: Vec3, offset: Vec3) -> Self {
        Self::along(items, Some(from), [0.0; 3], vec![shift(offset)])
    }

    /// Straight home from `offset`.
    pub(super) fn home(items: Vec<Item>, offset: Vec3) -> Self {
        let poses = vec![shift(offset), Transform::IDENTITY];
        Self::along(items, None, [0.0; 3], poses)
    }

    /// The same, all of it shifted by `by`.
    pub(super) fn shifted(mut self, by: Vec3) -> Self {
        let by = shift(by);
        self.way.iter_mut().for_each(|k| {
            k.pose = by.compose(&k.pose);
        });
        self
    }
}

/// When poses are reached on ways that are gone at the same time, pose by pose: by the longest.
pub(super) fn timed(ways: &[(Vec3, &[Transform])]) -> Vec<f64> {
    let count = ways.iter().map(|w| w.1.len()).max().unwrap_or(0);
    let length = |i: usize| {
        let of = ways.iter().filter_map(|(pivot, poses)| {
            let (a, b) = (poses.get(i)?, poses.get(i + 1)?);
            let way = norm(sub(b.apply(*pivot), a.apply(*pivot)));
            Some(way + RADIAN_MM * turn_between(a, b))
        });
        of.fold(0.0, f64::max)
    };
    let mut gone = vec![0.0; count];
    for i in 1..count {
        gone[i] = gone[i - 1] + length(i - 1);
    }
    let all = gone.last().copied().unwrap_or(0.0);
    gone.iter()
        .map(|g| if all > 0.0 { g / all } else { 1.0 })
        .collect()
}

/// The angle between two poses.
pub(super) fn turn_between(a: &Transform, b: &Transform) -> f64 {
    let between = b.compose(&a.inverse());
    between.axis_angle().map_or(0.0, |(_, angle)| angle)
}

pub(super) fn shift(v: Vec3) -> Transform {
    Transform::translation(v[0], v[1], v[2])
}

pub(super) fn scale(v: Vec3, by: f64) -> Vec3 {
    v.map(|x| x * by)
}

pub(super) fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] - b[k])
}

pub(super) fn dot(a: Vec3, b: Vec3) -> f64 {
    (0..3).map(|k| a[k] * b[k]).sum()
}

pub(super) fn norm(v: Vec3) -> f64 {
    dot(v, v).sqrt()
}

/// Turned by `angle` about `axis` through `pivot`, then shifted.
pub(super) fn turned(pivot: Vec3, axis: Vec3, angle: f64, by: Vec3) -> Transform {
    let turn = Transform::rotation(axis[0], axis[1], axis[2], angle);
    let Some(mut t) = turn.filter(|_| angle != 0.0) else {
        return shift(by);
    };
    let back = t.apply_dir(pivot);
    t.trans = std::array::from_fn(|k| pivot[k] - back[k] + by[k]);
    t
}

/// The share `t` of the way from `a` to `b` ([`Move::way`]).
pub(super) fn part_way(pivot: Vec3, a: &Transform, b: &Transform, t: f64) -> Transform {
    let (from, to) = (a.apply(pivot), b.apply(pivot));
    let (axis, angle) = b.compose(&a.inverse()).axis_angle().unwrap_or_default();
    turned(from, axis, angle * t, scale(sub(to, from), t)).compose(a)
}

/// About `axis` through `pivot` from one angle to another while the shift along the axis goes
/// from one length to another, a quarter turn at a time.
pub(super) fn screwed(pivot: Vec3, axis: Vec3, angle: [f64; 2], along: [f64; 2]) -> Vec<Transform> {
    let steps = ((angle[1] - angle[0]).abs() / FRAC_PI_2 - 1e-9)
        .ceil()
        .max(1.0);
    (0..=steps as usize)
        .map(|i| {
            let t = i as f64 / steps;
            let mix = |v: [f64; 2]| {
                if t < 1.0 {
                    v[0] + (v[1] - v[0]) * t
                } else {
                    v[1]
                }
            };
            turned(pivot, axis, mix(angle), scale(axis, mix(along)))
        })
        .collect()
}

/// Ways that are gone at the same time, pose by pose, with more poses where one of them has two
/// that are over a quarter turn apart.
pub(super) fn in_quarters(ways: Vec<(Vec3, Vec<Transform>)>) -> Vec<(Vec3, Vec<Transform>)> {
    let count = ways.iter().map(|w| w.1.len()).max().unwrap_or(0);
    let steps: Vec<usize> = (1..count)
        .map(|i| {
            let turns = ways
                .iter()
                .filter_map(|(_, poses)| Some(turn_between(poses.get(i - 1)?, poses.get(i)?)));
            let most = turns.fold(0.0, f64::max);
            ((most / FRAC_PI_2 - 1e-9).ceil() as usize).max(1)
        })
        .collect();
    let finer = |(pivot, poses): (Vec3, Vec<Transform>)| {
        let mut out: Vec<Transform> = poses.first().copied().into_iter().collect();
        for (pair, &n) in poses.windows(2).zip(&steps) {
            let between = (1..n).map(|k| k as f64 / n as f64);
            out.extend(between.map(|t| part_way(pivot, &pair[0], &pair[1], t)));
            out.push(pair[1]);
        }
        (pivot, out)
    };
    ways.into_iter().map(finer).collect()
}

pub(super) fn one_in_quarters(pivot: Vec3, poses: Vec<Transform>) -> Vec<Transform> {
    let ways = in_quarters(vec![(pivot, poses)]);
    ways.into_iter().next().unwrap_or_default().1
}

/// Whether two poses are the same within [`CURVE`].
fn alike(pivot: Vec3, a: &Transform, b: &Transform) -> bool {
    norm(sub(a.apply(pivot), b.apply(pivot))) <= CURVE.0 && turn_between(a, b) <= CURVE.1
}

/// Only the keys that are needed to stay as near to all of them.
pub(super) fn thinned(pivot: Vec3, keys: Vec<Key>) -> Vec<Key> {
    let mut out: Vec<Key> = keys.first().copied().into_iter().collect();
    let mut i = 0;
    while i + 1 < keys.len() {
        let fits = |j: &usize| {
            let (a, b) = (&keys[i], &keys[*j]);
            turn_between(&a.pose, &b.pose) <= FRAC_PI_2
                && keys[i + 1..*j].iter().all(|k| {
                    let t = (k.at - a.at) / (b.at - a.at);
                    alike(pivot, &part_way(pivot, &a.pose, &b.pose, t), &k.pose)
                })
        };
        i = (i + 2..keys.len()).take_while(fits).last().unwrap_or(i + 1);
        out.push(keys[i]);
    }
    out
}

/// The poses of several bodies over one coordinate, as many as their curves need: `(coordinate,
/// every body's pose)`.
pub(super) type Samples = Vec<(f64, Vec<Transform>)>;

pub(super) fn sampled(
    pivots: &[Vec3],
    (from, to): (f64, f64),
    poses: &impl Fn(f64) -> Option<Vec<Transform>>,
) -> Option<Samples> {
    // (Never only the ends: a closed curve has both in the same place.)
    const FIRST: usize = 16;
    const DEEPEST: usize = 7;
    let mut out: Samples = vec![(from, poses(from)?)];
    for i in 1..=FIRST {
        let u = from + (to - from) * i as f64 / FIRST as f64;
        // What is still to be looked at, the next one last.
        let mut todo = vec![(u, poses(u)?, 0)];
        while let Some((u, there, depth)) = todo.pop() {
            let (last, before) = out.last()?;
            let middle = 0.5 * (last + u);
            let at_middle = poses(middle)?;
            let near = pivots.iter().enumerate().all(|(k, &p)| {
                let half = part_way(p, &before[k], &there[k], 0.5);
                alike(p, &half, &at_middle[k]) && turn_between(&before[k], &there[k]) <= FRAC_PI_2
            });
            if near || depth >= DEEPEST {
                out.push((u, there));
            } else {
                todo.push((u, there, depth + 1));
                todo.push((middle, at_middle, depth + 1));
            }
        }
    }
    Some(out)
}
