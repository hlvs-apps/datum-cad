//! The MOTION of the mounting steps, each recorded by the branch of the writer that writes the
//! step's sentence, from the same part of the verified order: what is shown is the way the
//! search certified, never one that was worked out again.
//!
//! Everything is named as the order names it ([`Item`]) and seen from its place in the solved
//! pose the order belongs to, so nothing here knows a scene, a kernel or a body's size. Where a
//! part comes from outside ([`Move::from`]) only the direction is known: how far out it starts
//! is for who knows the bodies.

use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, TAU};

use crate::assembly::{world_interface_frame, AssemblyGraph, SolveResult, Transform};
use crate::insertion::threading::{moved_aside, Replay};
use crate::insertion::{HardwareKind, HardwareStep, InsertionOrder, JointWay, RigidPath};
use crate::ir::{ConnectorKind, Design, NutRef};
use crate::ride_assembly::{ChainInto, ChainWay};
use crate::ride_motion::{Carrier, ThreadedChain};
use crate::spring_pose::PoseSet;

type Vec3 = [f64; 3];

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
    /// Empty: the step is about them, and they stay where they are.
    pub way: Vec<Key>,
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
const SAME_TURN: f64 = 1e-6;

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
    fn along(items: Vec<Item>, from: Option<Vec3>, pivot: Vec3, poses: Vec<Transform>) -> Self {
        let at = timed(&[(pivot, &poses)]);
        Self::at(items, from, pivot, poses, &at)
    }

    fn at(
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
    fn shifted(mut self, by: Vec3) -> Self {
        let by = shift(by);
        self.way.iter_mut().for_each(|k| {
            k.pose = by.compose(&k.pose);
        });
        self
    }
}

/// When poses are reached on ways that are gone at the same time, pose by pose: by the longest.
fn timed(ways: &[(Vec3, &[Transform])]) -> Vec<f64> {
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
fn turn_between(a: &Transform, b: &Transform) -> f64 {
    let between = b.compose(&a.inverse());
    between.axis_angle().map_or(0.0, |(_, angle)| angle)
}

fn shift(v: Vec3) -> Transform {
    Transform::translation(v[0], v[1], v[2])
}

pub(super) fn scale(v: Vec3, by: f64) -> Vec3 {
    v.map(|x| x * by)
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] - b[k])
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    (0..3).map(|k| a[k] * b[k]).sum()
}

fn norm(v: Vec3) -> f64 {
    dot(v, v).sqrt()
}

/// Turned by `angle` about `axis` through `pivot`, then shifted.
fn turned(pivot: Vec3, axis: Vec3, angle: f64, by: Vec3) -> Transform {
    let turn = Transform::rotation(axis[0], axis[1], axis[2], angle);
    let Some(mut t) = turn.filter(|_| angle != 0.0) else {
        return shift(by);
    };
    let back = t.apply_dir(pivot);
    t.trans = std::array::from_fn(|k| pivot[k] - back[k] + by[k]);
    t
}

/// The share `t` of the way from `a` to `b` ([`Move::way`]).
fn part_way(pivot: Vec3, a: &Transform, b: &Transform, t: f64) -> Transform {
    let (from, to) = (a.apply(pivot), b.apply(pivot));
    let (axis, angle) = b.compose(&a.inverse()).axis_angle().unwrap_or_default();
    turned(from, axis, angle * t, scale(sub(to, from), t)).compose(a)
}

/// About `axis` through `pivot` from one angle to another while the shift along the axis goes
/// from one length to another, a quarter turn at a time.
fn screwed(pivot: Vec3, axis: Vec3, angle: [f64; 2], along: [f64; 2]) -> Vec<Transform> {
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
fn in_quarters(ways: Vec<(Vec3, Vec<Transform>)>) -> Vec<(Vec3, Vec<Transform>)> {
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

fn one_in_quarters(pivot: Vec3, poses: Vec<Transform>) -> Vec<Transform> {
    let ways = in_quarters(vec![(pivot, poses)]);
    ways.into_iter().next().unwrap_or_default().1
}

/// How a part turns in its thread.
struct Helix {
    /// Which member turns: the part itself, or what it goes onto.
    by: usize,
    /// A point of the axis, and the unit direction the part comes OFF along.
    pivot: Vec3,
    out: Vec3,
    pitch: f64,
    /// How far it is in the thread.
    engaged: f64,
}

impl Helix {
    /// The turn of the part `off` its seat, from there about [`Self::out`]: every thread here is
    /// right-handed.
    fn angle(&self, off: f64) -> f64 {
        TAU * off.min(self.engaged) / self.pitch
    }

    /// The part `off` its seat.
    fn pose(&self, off: f64) -> Transform {
        turned(self.pivot, self.out, self.angle(off), scale(self.out, off))
    }

    /// From `off` its seat home, the turns only where the thread is.
    fn home(&self, off: f64) -> Vec<Transform> {
        let from = off.min(self.engaged);
        let mut out = Vec::new();
        if off > from + 1e-9 {
            out.push(self.pose(off));
        }
        let angle = [self.angle(from), 0.0];
        out.extend(screwed(self.pivot, self.out, angle, [from, 0.0]));
        out
    }
}

/// The way of one body: where from, about which point, through which poses.
struct Way {
    from: Option<Vec3>,
    pivot: Vec3,
    poses: Vec<Transform>,
}

/// Poses given in the order of the way OUT, from where the straight `lead` ends, turned round. The
/// last leg leads straight outside: its direction is where the body comes from.
fn inwards(mut out: Vec<Transform>, may_trim: bool) -> (Option<Vec3>, Vec<Transform>) {
    let mut from = None;
    if let [.., a, b] = out.as_slice() {
        let leg = sub(b.trans, a.trans);
        let length = norm(leg);
        if may_trim && turn_between(a, b) < SAME_TURN && length > 1e-9 {
            from = Some(scale(leg, 1.0 / length));
            out.pop();
        }
    }
    out.reverse();
    (from, out)
}

/// Reads the motions off a verified order.
pub(super) struct Motions<'a> {
    pub design: &'a Design,
    pub graph: &'a AssemblyGraph,
    pub solved: &'a SolveResult,
    pub order: &'a InsertionOrder,
    /// Every member's place in the order.
    pub position: Vec<Option<usize>>,
    pub springs: PoseSet,
}

impl Motions<'_> {
    /// How many members are mounted onto the base.
    fn mounted(&self) -> usize {
        self.order.order.len().saturating_sub(1)
    }

    fn at(&self, m: usize) -> Option<usize> {
        self.position.get(m).copied().flatten()
    }

    /// The members a piece of hardware is fixed to (what stands about is none).
    fn holds(&self, h: &HardwareStep) -> Vec<usize> {
        let mounted = |m: &usize| {
            let part = self.graph.parts.get(*m);
            *m == 0 || part.is_some_and(|p| !self.design.is_environment(p.shape))
        };
        h.members.into_iter().filter(mounted).collect()
    }

    /// `members` with the hardware between them alone, as far as it `is_in`.
    pub fn with_hardware(
        &self,
        members: &[usize],
        is_in: impl Fn(&HardwareStep) -> bool,
    ) -> Vec<Item> {
        let fixed = |h: &&HardwareStep| {
            let holds = self.holds(h);
            !holds.is_empty() && holds.iter().all(|m| members.contains(m)) && is_in(h)
        };
        let hardware = self.order.hardware.iter().filter(fixed);
        let members = members.iter().map(|&m| Item::Member(m));
        members
            .chain(hardware.map(|h| Item::Hardware(h.connector)))
            .collect()
    }

    /// A pre-assembled group: its members with what was fastened to them on the bench.
    pub fn group(&self, members: &[usize]) -> Vec<Item> {
        let mut out = self.with_hardware(members, |h| h.bench);
        let inside = |s: &&crate::spring_mount::SpringStep| {
            members.contains(&s.seat) && members.contains(&s.closer)
        };
        let springs = self.order.spring_steps.iter().filter(inside);
        out.extend(springs.map(|s| Item::Spring(s.site)));
        out
    }

    /// How far maneuver `i` and those before it have moved what `moved` says they moved.
    fn standing(&self, i: usize, moved: impl Fn(&crate::insertion::Maneuver) -> bool) -> Vec3 {
        let mut off = [0.0; 3];
        for mv in self.order.maneuvers.iter().take(i).filter(|mv| moved(mv)) {
            for (o, a) in off.iter_mut().zip(mv.axis) {
                *o += a * mv.distance;
            }
        }
        off
    }

    /// The same for a member, which only a maneuver before it was taken out has moved.
    fn standing_member(&self, m: usize, i: usize) -> Vec3 {
        let removed = self.at(m).map(|p| self.mounted().saturating_sub(p));
        self.standing(i, |mv| {
            mv.members.contains(&m) && removed.is_some_and(|r| mv.after_removed <= r)
        })
    }

    /// Where member `m` goes in, seen from its final place, when that is not there.
    pub fn displaced(&self, m: usize) -> Option<Vec3> {
        let off = self.standing_member(m, self.order.maneuvers.len());
        (norm(off) > 1e-6).then_some(off)
    }

    fn standing_hardware(&self, h: &HardwareStep, i: usize) -> Vec3 {
        let holds = self.holds(h);
        self.standing(i.min(h.displaced), |mv| {
            !holds.is_empty() && holds.iter().all(|m| mv.members.contains(m))
        })
    }

    /// Maneuver `i` undone.
    pub fn undo(&self, i: usize) -> Vec<Vec<Move>> {
        let Some(mv) = self.order.maneuvers.get(i) else {
            return Vec::new();
        };
        let at = self.mounted().saturating_sub(mv.after_removed);
        let members = mv.members.iter().copied();
        let members: Vec<usize> = members
            .filter(|&m| self.at(m).is_some_and(|p| p <= at))
            .collect();
        // In before it: at the same place in the order hardware says how many still stood.
        let is_in = |h: &HardwareStep| h.after <= at || (h.after == at + 1 && h.displaced > i);
        // Those that stand the same move together.
        let mut moves: Vec<([Vec3; 2], Vec<Item>)> = Vec::new();
        for item in self.with_hardware(&members, is_in) {
            let between = match item {
                Item::Member(m) => [i + 1, i].map(|k| self.standing_member(m, k)),
                Item::Hardware(c) => {
                    let h = self.order.hardware.iter().find(|h| h.connector == c);
                    [i + 1, i].map(|k| h.map_or([0.0; 3], |h| self.standing_hardware(h, k)))
                }
                Item::Spring(_) => continue,
            };
            match moves.iter_mut().find(|(b, _)| *b == between) {
                Some((_, items)) => items.push(item),
                None => moves.push((between, vec![item])),
            }
        }
        let moves = moves.into_iter().map(|(between, items)| {
            Move::along(items, None, [0.0; 3], between.map(shift).to_vec())
        });
        vec![moves.collect()]
    }

    /// The thread member `m` goes onto or into at one of the `placed` members, coming off it
    /// along `out`.
    fn helix(&self, m: usize, out: Vec3, placed: impl Fn(usize) -> bool) -> Option<Helix> {
        self.graph.edges.iter().find_map(|e| {
            let conn = self.design.connectors.get(e.connector)?;
            let ConnectorKind::Screw { screw } = conn.kind else {
                return None;
            };
            // The hole's part is the first.
            let other = if e.a == m { e.b } else { e.a };
            if (e.a != m && e.b != m) || !placed(other) {
                return None;
            }
            let spec = self.design.screws.get(screw)?;
            let thread = self.design.threads.get(spec.thread)?;
            let hole = self.design.threads.get(spec.hole)?;
            let frame = world_interface_frame(self.design, self.graph, self.solved, conn.a, e.a)?;
            // Its +Z leads into the hole.
            let into = dot(frame.z_axis(), out) * if e.b == m { 1.0 } else { -1.0 };
            if into.abs() < 1.0 - 1e-6 {
                return None;
            }
            let turns = spec.turns();
            let own = if e.b == m {
                turns.thread()
            } else {
                turns.hole()
            };
            Some(Helix {
                by: if own { m } else { other },
                pivot: frame.trans,
                out,
                pitch: thread.pitch,
                // On through the hole it has to pass all of it.
                engaged: if into < 0.0 {
                    spec.engaged
                } else {
                    hole.length
                },
            })
        })
    }

    /// Member `m` goes in, onto the `placed` ones.
    pub fn member(&self, m: usize, placed: impl Fn(usize) -> bool) -> Vec<Vec<Move>> {
        let stands = self.standing_member(m, self.order.maneuvers.len());
        if let Some(threading) = self.threading(m) {
            return threading;
        }
        let out = self.order.withdrawals.get(m).copied().flatten();
        let pre = self.order.withdrawal_pre.get(m).copied().flatten();
        let first = pre.map(|(axis, _)| axis).or(out);
        let helix = first.and_then(|axis| self.helix(m, axis, placed));
        let own = helix.as_ref().filter(|h| h.by == m);
        let way = if let Some(path) = self.order.fastener_paths.get(&m) {
            let poses = path.poses.iter();
            let poses = poses.map(|p| turned(path.pivot, path.axis, p.angle, p.offset));
            let (from, poses) = inwards(poses.collect(), true);
            self.after_lead(own, from, path.pivot, poses)
        } else if let Some(path) = self.order.rigid_paths.get(&m) {
            return self.path(vec![Item::Member(m)], path, own, stands);
        } else {
            self.straight(m, out, pre, own)
        };
        let moves = Move::along(
            vec![Item::Member(m)],
            way.from,
            way.pivot,
            way.poses.clone(),
        );
        let mut stages = vec![vec![moves.shifted(stands)]];
        // What it goes onto turns in its place instead: it is turned to where the thread begins
        // first.
        if let Some(h) = helix.filter(|h| h.by != m) {
            let from = -h.angle(h.engaged);
            let back = from - TAU * (from / TAU).round();
            let other = |angle: [f64; 2]| screwed(h.pivot, h.out, angle, [0.0; 2]);
            let turn = |poses| Move::along(vec![Item::Member(h.by)], None, h.pivot, poses);
            let start = shift(scale(h.out, h.engaged));
            let mut coming: Vec<Transform> = way.poses.clone();
            coming.pop();
            coming.push(start);
            let item = || vec![Item::Member(m)];
            let coming = Move::along(item(), way.from, h.pivot, coming);
            let home = Move::along(item(), None, h.pivot, vec![start, Transform::IDENTITY]);
            stages = vec![
                vec![turn(other([0.0, back]))],
                vec![coming.shifted(stands)],
                vec![home.shifted(stands), turn(other([from, 0.0]))],
            ];
        }
        stages
    }

    /// Straight in, round a corner where there is one; a part of a retained joint, and a hub
    /// that winds its spring, with their turn at the end.
    fn straight(
        &self,
        m: usize,
        out: Option<Vec3>,
        pre: Option<(Vec3, f64)>,
        helix: Option<&Helix>,
    ) -> Way {
        let still = [0.0; 3];
        let seat = Transform::IDENTITY;
        let plain = |poses| Way {
            from: out,
            pivot: still,
            poses,
        };
        match self.order.joint_ways.get(&m) {
            Some(&JointWay::Turned {
                axis,
                origin,
                angle,
            }) => {
                return Way {
                    from: out,
                    pivot: origin,
                    poses: screwed(origin, axis, [angle, 0.0], [0.0; 2]),
                }
            }
            Some(&JointWay::Parked { travel }) => {
                let parked = shift(scale(out.unwrap_or(still), travel));
                return Way {
                    from: None,
                    ..plain(vec![parked, seat])
                };
            }
            None => {}
        }
        let hub = self.order.spring_steps.iter().find_map(|s| {
            let angle = s.hub_entry_angle.filter(|_| s.closer == m)?;
            let pose = self.springs.general.iter().find(|p| p.site.0 == s.site)?;
            Some((pose.frames[0], angle))
        });
        if let Some((frame, angle)) = hub {
            return Way {
                from: out,
                pivot: frame.trans,
                poses: screwed(frame.trans, frame.z_axis(), [angle, 0.0], [0.0; 2]),
            };
        }
        match (helix, pre) {
            (Some(h), _) => Way {
                from: out,
                pivot: h.pivot,
                poses: h.home(pre.map_or(h.engaged, |(_, length)| length)),
            },
            (None, Some((axis, length))) => plain(vec![shift(scale(axis, length)), seat]),
            (None, None) => plain(vec![seat]),
        }
    }

    /// `poses` in to where the thread begins, then the turns.
    fn after_lead(
        &self,
        helix: Option<&Helix>,
        from: Option<Vec3>,
        pivot: Vec3,
        mut poses: Vec<Transform>,
    ) -> Way {
        let lead = poses.last().copied().unwrap_or(Transform::IDENTITY);
        match helix {
            Some(h) => {
                // It is turned in the thread already, whichever way it leans.
                let off = dot(sub(lead.apply(h.pivot), h.pivot), h.out);
                let begun = turned(h.pivot, h.out, h.angle(off), [0.0; 3]);
                poses.pop();
                poses.iter_mut().for_each(|p| *p = p.compose(&begun));
                poses.extend(h.home(off));
            }
            None => poses.push(Transform::IDENTITY),
        }
        poses.dedup();
        Way {
            from,
            pivot,
            poses: one_in_quarters(pivot, poses),
        }
    }

    /// A pre-assembled group along a path with turns.
    pub fn group_path(&self, members: &[usize], path: &RigidPath) -> Vec<Vec<Move>> {
        self.path(self.group(members), path, None, [0.0; 3])
    }

    /// `items` along a path with turns; the joints it opens move with it.
    fn path(
        &self,
        items: Vec<Item>,
        path: &RigidPath,
        thread: Option<&Helix>,
        stands: Vec3,
    ) -> Vec<Vec<Move>> {
        let joints: Vec<Vec<f64>> = (0..path.joints.len())
            .map(|j| {
                let at = path.poses.iter();
                at.map(|p| p.joints.get(j).copied().unwrap_or(0.0))
                    .collect()
            })
            .collect();
        let poses = path.poses.iter().map(|p| {
            let angle = norm(p.rotation);
            turned(path.pivot, p.rotation, angle, p.offset)
        });
        let still = |j: &Vec<f64>| matches!(j.as_slice(), [.., a, b] if (a - b).abs() < 1e-12);
        let (from, poses) = inwards(poses.collect(), joints.iter().all(still));
        if path.joints.is_empty() {
            let way = self.after_lead(thread, from, path.pivot, poses);
            let coming = Move::along(items, way.from, way.pivot, way.poses);
            return vec![vec![coming.shifted(stands)]];
        }
        // Pose by pose with the joints. (No thread comes with one: the search opens a joint for
        // a part that slides past it.)
        let count = poses.len();
        let mut ways = vec![(path.pivot, poses)];
        ways.extend(path.joints.iter().zip(&joints).map(|(j, at)| {
            let at = at.iter().take(count).rev();
            let poses = at.map(|&q| match j.angular {
                true => turned(j.origin, j.axis, q, [0.0; 3]),
                false => shift(scale(j.axis, q)),
            });
            (j.origin, poses.collect())
        }));
        let ways = in_quarters(ways);
        let at = {
            let ways = ways.iter().map(|(p, poses)| (*p, poses.as_slice()));
            let ways: Vec<(Vec3, &[Transform])> = ways.collect();
            timed(&ways)
        };
        let with = |j: &crate::insertion::PathJoint| self.with_hardware(&j.members, |h| !h.bench);
        let moving = std::iter::once(items).chain(path.joints.iter().map(with));
        let mut begin = Vec::new();
        let mut run = Vec::new();
        for (k, (items, (pivot, poses))) in moving.zip(ways).enumerate() {
            let first = poses.first().copied().unwrap_or(Transform::IDENTITY);
            if k == 0 {
                run.push(Move::at(items, from, pivot, poses, &at).shifted(stands));
                continue;
            }
            if first != Transform::IDENTITY {
                let open = one_in_quarters(pivot, vec![Transform::IDENTITY, first]);
                begin.push(Move::along(items.clone(), None, pivot, open));
            }
            run.push(Move::at(items, None, pivot, poses, &at));
        }
        let begin = (!begin.is_empty()).then_some(begin);
        begin.into_iter().chain([run]).collect()
    }

    /// A bolt with its washer, or a nut.
    pub fn hardware(&self, h: &HardwareStep) -> Vec<Vec<Move>> {
        let item = vec![Item::Hardware(h.connector)];
        let stands = self.standing_hardware(h, h.displaced);
        let lead = h.legs.first().copied();
        let turns = lead.and_then(|(out, _)| self.in_its_thread(h, out));
        if let Some(path) = &h.path {
            return self.path(item, path, turns.as_ref(), stands);
        }
        let (from, corner) = match h.legs.as_slice() {
            [corner, .., (last, _)] => (Some(*last), Some(*corner)),
            [(only, _)] => (Some(*only), None),
            [] => (None, None),
        };
        let poses = match (&turns, corner) {
            (Some(t), _) => t.home(corner.map_or(t.engaged, |(_, length)| length)),
            (None, Some((axis, length))) => {
                vec![shift(scale(axis, length)), Transform::IDENTITY]
            }
            (None, None) => vec![Transform::IDENTITY],
        };
        let pivot = turns.map_or([0.0; 3], |t| t.pivot);
        vec![vec![Move::along(item, from, pivot, poses).shifted(stands)]]
    }

    /// The thread of a piece of hardware that comes off along `out`; `None` where its pitch is
    /// not known (a nut of the design's own).
    fn in_its_thread(&self, h: &HardwareStep, out: Vec3) -> Option<Helix> {
        let conn = self.design.connectors.get(h.connector)?;
        let part = match h.kind {
            HardwareKind::Bolt { screw, .. } => screw,
            HardwareKind::PanelNut => match conn.panel_nut?.nut {
                NutRef::Standard(i) => i,
                NutRef::Solid(_) => return None,
            },
        };
        let pitch = self
            .design
            .standard_parts
            .get(part)?
            .dimensions
            .get("pitch")?;
        // (One without a place of its own stands on the stack's axis.)
        let pivot = match crate::assembly::connector_is_located(self.design, conn) {
            true => {
                let (d, g, s) = (self.design, self.graph, self.solved);
                world_interface_frame(d, g, s, conn.a, h.members[0])?.trans
            }
            false => [0.0; 3],
        };
        (h.engaged > 1e-9 && pitch.value > 1e-9).then_some(Helix {
            by: usize::MAX,
            pivot,
            out,
            pitch: pitch.value,
            engaged: h.engaged,
        })
    }

    /// Member `m` run along its path from an open end, and the pinions it rolls.
    fn threading(&self, m: usize) -> Option<Vec<Vec<Move>>> {
        let th = self.order.threadings.get(&m)?;
        let at = self.at(m)?;
        let removed = self.mounted().saturating_sub(at);
        let standing = self.order.maneuvers.iter();
        let standing = standing
            .take_while(|mv| mv.after_removed <= removed)
            .count();
        let now = moved_aside(self.solved, &self.order.maneuvers[..standing]);
        let present: Vec<bool> = (0..self.graph.parts.len())
            .map(|k| self.at(k).is_some_and(|p| p <= at))
            .collect();
        let run = Replay::new(self.design, self.graph, &now, &present, (m, th))?;
        let movers = run.movers();
        let poses = |u: f64| -> Option<Vec<Transform>> {
            let all = run.at(u)?;
            let of = |(members, _): &(Vec<usize>, Vec3)| {
                let k = *members.first()?;
                let there = all.get(k).copied().flatten()?;
                Some(there.compose(&self.solved.placement(k)?.inverse()))
            };
            movers.iter().map(of).collect()
        };
        let pivots: Vec<Vec3> = movers.iter().map(|x| x.1).collect();
        let mut samples = sampled(&pivots, (run.from, run.to), &poses)?;
        let is_in = |h: &HardwareStep| h.after <= at;
        let items: Vec<Vec<Item>> = movers
            .iter()
            .map(|(members, _)| self.with_hardware(members, is_in))
            .collect();
        let stands: Vec<Transform> = movers
            .iter()
            .map(|(members, _)| {
                let k = members.first().copied().unwrap_or(m);
                shift(self.standing_member(k, self.order.maneuvers.len()))
            })
            .collect();
        // (Home to the last digit.)
        samples.last_mut()?.1 = stands.clone();
        Some(rolled_in(&items, &pivots, &stands, samples, 1))
    }

    /// The open chain of ride `way.ride` into its track; and once it is closed, how far (mm) it
    /// then runs on to its place, where it was closed somewhere else.
    pub fn chain(&self, way: &ChainWay) -> (Vec<Vec<Move>>, Option<(f64, Vec<Vec<Move>>)>) {
        match &way.into {
            ChainInto::Lowered(links) => {
                let links = links.iter().map(|link| {
                    let items = self.with_hardware(&link.members, |h| h.bench);
                    Move::along(items, Some(link.out), [0.0; 3], vec![Transform::IDENTITY])
                });
                (vec![links.collect()], None)
            }
            ChainInto::Threaded {
                entry,
                out,
                travel,
                window,
            } => {
                let found = self.threaded_chain(way.ride, (*entry, *travel), *out, *window);
                found.map_or((Vec::new(), None), |(into, on)| (into, Some(on)))
            }
        }
    }

    /// The links put in at the entry one after the other, each pulled on along the track.
    fn threaded_chain(
        &self,
        ride: usize,
        held: (f64, f64),
        out: Option<Vec3>,
        window: (f64, f64),
    ) -> Option<Threaded> {
        let setup = crate::ride::setups(self.design, self.graph)
            .into_iter()
            .nth(ride)?
            .ok()?;
        let chain = ThreadedChain::new(self.design, self.graph, self.solved, &setup, held)?;
        let movers = chain.movers();
        let up = |k: usize, pose: &Transform| {
            let own = self.solved.placement(setup.links[k]);
            let z = own.map_or([0.0, 0.0, 1.0], |p| {
                p.compose(&setup.link_frames[k]).z_axis()
            });
            out.unwrap_or_else(|| pose.apply_dir(z))
        };
        // A link waits over the entry, as far out as it still has to go.
        let enters: BTreeMap<usize, f64> = (0..setup.links.len())
            .filter_map(|k| Some((k, chain.enters(k)?)))
            .collect();
        let poses = |phase: f64| -> Option<Vec<Transform>> {
            let now = chain.at(phase)?;
            let of = |(c, members, _): &(Carrier, Vec<usize>, Vec3)| {
                let first = *members.first()?;
                let Carrier::Link(k) = c else {
                    return now.get(first).copied();
                };
                let begin = *enters.get(k)?;
                if phase >= begin {
                    return now.get(first).copied();
                }
                let there = *chain.at(begin)?.get(first)?;
                let to_go = scale(up(*k, &there), begin - phase);
                Some(shift(to_go).compose(&there))
            };
            movers.iter().map(of).collect()
        };
        let pivots: Vec<Vec3> = movers.iter().map(|x| x.2).collect();
        let samples = sampled(&pivots, window, &poses)?;
        let items: Vec<Vec<Item>> = movers
            .iter()
            .map(|(_, members, _)| self.with_hardware(members, |_| true))
            .collect();
        let links = movers.iter().filter(|x| matches!(x.0, Carrier::Link(_)));
        let home = vec![Transform::IDENTITY; movers.len()];
        let slack = samples.last()?.1.clone();
        let into = rolled_in(&items, &pivots, &home, samples, links.count());
        // Closed and tensioned it is certified all the way round.
        let run = chain.on();
        let closed = |phase: f64| {
            let now = chain.closed(phase)?;
            let of = |(_, members, _): &(Carrier, Vec<usize>, Vec3)| now.get(*members.first()?);
            movers.iter().map(|x| of(x).copied()).collect()
        };
        let mut samples = sampled(&pivots, run, &closed)?;
        samples.last_mut()?.1 = home;
        let on = rolled_in(&items, &pivots, &slack, samples, 0);
        Some((into, ((run.1 - run.0).abs(), on)))
    }
}

/// How a threaded chain goes in, and how far and how it then runs on.
type Threaded = (Vec<Vec<Move>>, (f64, Vec<Vec<Move>>));

/// Whether two poses are the same within [`CURVE`].
fn alike(pivot: Vec3, a: &Transform, b: &Transform) -> bool {
    norm(sub(a.apply(pivot), b.apply(pivot))) <= CURVE.0 && turn_between(a, b) <= CURVE.1
}

/// Only the keys that are needed to stay as near to all of them.
fn thinned(pivot: Vec3, keys: Vec<Key>) -> Vec<Key> {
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
type Samples = Vec<(f64, Vec<Transform>)>;

fn sampled(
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

/// The stages of bodies that move together over `samples`; the first `coming` of them come with
/// the step. The others stand as `stands` says, and first go to where the run begins.
fn rolled_in(
    items: &[Vec<Item>],
    pivots: &[Vec3],
    stands: &[Transform],
    samples: Samples,
    coming: usize,
) -> Vec<Vec<Move>> {
    let (Some(first), Some(last)) = (samples.first(), samples.last()) else {
        return Vec::new();
    };
    let at: Vec<f64> = samples
        .iter()
        .map(|(u, _)| match last.0 == first.0 {
            true => 1.0,
            false => (u - first.0) / (last.0 - first.0),
        })
        .collect();
    let begin: Vec<Move> = (coming..items.len())
        .filter(|&k| {
            let (stands, begins) = (&stands[k], &first.1[k]);
            let off = norm(sub(stands.apply(pivots[k]), begins.apply(pivots[k])));
            off > 1e-9 || turn_between(stands, begins) > SAME_TURN
        })
        .map(|k| {
            let turn = one_in_quarters(pivots[k], vec![stands[k], first.1[k]]);
            Move::along(items[k].clone(), None, pivots[k], turn)
        })
        .collect();
    let run = (0..items.len()).map(|k| {
        let poses: Vec<Transform> = samples.iter().map(|(_, p)| p[k]).collect();
        let mut run = Move::at(items[k].clone(), None, pivots[k], poses, &at);
        run.way = thinned(run.pivot, run.way);
        run
    });
    let run = run.collect();
    match begin.is_empty() {
        true => vec![run],
        false => vec![begin, run],
    }
}
