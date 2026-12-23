//! Reads the motion of every step off a verified order.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use super::moves::{
    dot, in_quarters, norm, one_in_quarters, sampled, scale, screwed, shift, sub, thinned, timed,
    turn_between, turned, Item, Move, Samples, Vec3, SAME_TURN,
};
use crate::assembly::{world_interface_frame, AssemblyGraph, SolveResult, Transform};
use crate::insertion::threading::{moved_aside, Mover, Replay};
use crate::insertion::{HardwareKind, HardwareStep, InsertionOrder, JointWay, RigidPath};
use crate::ir::{ConnectorKind, Design, NutRef};
use crate::ride_assembly::{ChainInto, ChainWay};
use crate::ride_motion::{Carrier, ThreadedChain};
use crate::spring_pose::PoseSet;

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

/// The verified order with what its motions are read from.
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
        if let Some(threading) = self.threading(m, None) {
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
            let at = self.at(m);
            let is_in = |h: &HardwareStep| at.is_some_and(|at| h.after <= at);
            return self.path(vec![Item::Member(m)], path, own, stands, is_in);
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
        let last = members.last().and_then(|&m| self.at(m));
        let is_in = |h: &HardwareStep| last.is_some_and(|at| h.after <= at);
        self.path(self.group(members), path, None, [0.0; 3], is_in)
    }

    /// `items` along a path with turns; the joints it opens move with it, and the hardware on
    /// them that `is_in`.
    fn path(
        &self,
        items: Vec<Item>,
        path: &RigidPath,
        thread: Option<&Helix>,
        stands: Vec3,
        is_in: impl Fn(&HardwareStep) -> bool,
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
        let with = |j: &crate::insertion::PathJoint| self.with_hardware(&j.members, &is_in);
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
            let is_in = |other: &HardwareStep| other.after < h.after;
            return self.path(item, path, turns.as_ref(), stands, is_in);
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
    /// not known (a nut of the design's own), and for a nut whose part comes later.
    fn in_its_thread(&self, h: &HardwareStep, out: Vec3) -> Option<Helix> {
        let conn = self.design.connectors.get(h.connector)?;
        let waits = self.at(h.members[1]).is_some_and(|p| p >= h.after);
        if waits && h.kind == HardwareKind::PanelNut {
            return None;
        }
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

    /// The pre-assembled `members` threaded in as one, led by the first.
    pub fn unit_threading(&self, members: &[usize]) -> Vec<Vec<Move>> {
        let lead = members.first();
        let found = lead.and_then(|&m| self.threading(m, Some(members)));
        found.unwrap_or_default()
    }

    /// Member `m` run along its path from an open end with what goes along, and the pinions that
    /// rolls. `unit`: the group it leads there from the bench.
    fn threading(&self, m: usize, unit: Option<&[usize]>) -> Option<Vec<Vec<Move>>> {
        let th = self.order.threadings.get(&m)?;
        let at = self.at(unit.and_then(|u| u.last()).copied().unwrap_or(m))?;
        let removed = self.mounted().saturating_sub(at);
        let standing = self.order.maneuvers.iter();
        let standing = standing
            .take_while(|mv| mv.after_removed <= removed)
            .count();
        let now = moved_aside(self.solved, &self.order.maneuvers[..standing]);
        // (On the bench only its own group is there.)
        let mut groups = self.order.subassemblies.iter();
        let bench = groups.find(|s| unit.is_none() && s.members.contains(&m));
        let present: Vec<bool> = (0..self.graph.parts.len())
            .map(|k| {
                self.at(k).is_some_and(|p| p <= at) && bench.is_none_or(|s| s.members.contains(&k))
            })
            .collect();
        let run = Replay::new(self.design, self.graph, &now, &present, (m, th))?;
        // (Environment geometry is swept along, but it is no part of the steps.)
        let mut movers = run.movers();
        movers
            .iter_mut()
            .for_each(|x| x.members.retain(|&k| self.at(k).is_some()));
        movers.retain(|x| !x.members.is_empty());
        let poses = |u: f64| -> Option<Vec<Transform>> {
            let all = run.at(u)?;
            let of = |mover: &Mover| {
                let k = *mover.members.first()?;
                let there = all.get(k).copied().flatten()?;
                Some(there.compose(&self.solved.placement(k)?.inverse()))
            };
            movers.iter().map(of).collect()
        };
        let pivots: Vec<Vec3> = movers.iter().map(|x| x.pivot).collect();
        let mut samples = sampled(&pivots, (run.from, run.to), &poses)?;
        let is_in = |h: &HardwareStep| h.after <= at || (unit.is_some() && h.bench);
        let items: Vec<Vec<Item>> = movers
            .iter()
            .map(|x| self.with_hardware(&x.members, is_in))
            .collect();
        // (Home to the last digit.)
        let home = movers.iter().map(|x| {
            let k = x.members.first().copied().unwrap_or(m);
            shift(self.standing_member(k, self.order.maneuvers.len()))
        });
        samples.last_mut()?.1 = home.collect();
        // A pinion first turns to where it is when the run begins: the way it turns on the run, back
        // again. One that comes along does so on the threaded part, which waits outside.
        let before = |k: usize| -> Vec<Transform> {
            let Some((_, first)) = samples.first() else {
                return Vec::new();
            };
            let back = samples.iter().rev().map(|(_, now)| match movers[k].comes {
                true => first[0].compose(&now[0].inverse()).compose(&now[k]),
                false => now[k],
            });
            back.collect()
        };
        let before = (1..movers.len()).map(before).collect();
        Some(rolled_in(&items, &pivots, before, samples))
    }

    /// The open chain of ride `way.ride` into its track.
    pub fn chain(&self, way: &ChainWay) -> ChainMoves {
        match &way.into {
            ChainInto::Lowered(links) => {
                let links = links.iter().map(|link| {
                    let items = self.with_hardware(&link.members, |h| h.bench);
                    Move::along(items, Some(link.out), [0.0; 3], vec![Transform::IDENTITY])
                });
                ChainMoves {
                    into: vec![links.collect()],
                    on: None,
                }
            }
            ChainInto::Threaded {
                entry,
                out,
                travel,
                window,
            } => {
                let found = self.threaded_chain(way.ride, (*entry, *travel), *out, *window);
                found.unwrap_or_default()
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
    ) -> Option<ChainMoves> {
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
        // (What the chain would be in the way of goes in after it.)
        let is_in = |h: &HardwareStep| h.bench || h.after < self.order.order.len();
        let items: Vec<Vec<Item>> = movers
            .iter()
            .map(|(_, members, _)| self.with_hardware(members, is_in))
            .collect();
        let links = movers.iter().filter(|x| matches!(x.0, Carrier::Link(_)));
        let home = vec![Transform::IDENTITY; movers.len()];
        let slack = samples.last()?.1.clone();
        // (The wheels turn the shorter way round to where it begins.)
        let turned = |stands: &[Transform], samples: &Samples, coming: usize| {
            let begins = samples.first().map(|x| x.1.clone()).unwrap_or_default();
            let both = stands.iter().zip(begins).skip(coming);
            both.map(|(a, b)| vec![*a, b]).collect::<Vec<_>>()
        };
        let before = turned(&home, &samples, links.count());
        let into = rolled_in(&items, &pivots, before, samples);
        // Closed and tensioned it is certified all the way round.
        let run = chain.on();
        let closed = |phase: f64| {
            let now = chain.closed(phase)?;
            let of = |(_, members, _): &(Carrier, Vec<usize>, Vec3)| now.get(*members.first()?);
            movers.iter().map(|x| of(x).copied()).collect()
        };
        let mut samples = sampled(&pivots, run, &closed)?;
        samples.last_mut()?.1 = home;
        let before = turned(&slack, &samples, 0);
        let on = rolled_in(&items, &pivots, before, samples);
        let far = (run.1 - run.0).abs();
        Some(ChainMoves {
            into,
            on: Some((far, on)),
        })
    }
}

/// How a ride's chain goes into its track.
#[derive(Default)]
pub(super) struct ChainMoves {
    pub into: Vec<Vec<Move>>,
    /// How far (mm) and how it runs on to its place once it is closed, where it was closed
    /// somewhere else.
    pub on: Option<(f64, Vec<Vec<Move>>)>,
}

/// The stages of bodies that move together over `samples`. The last ones first go to where the run
/// begins: `before`, the poses of each on the way there.
fn rolled_in(
    items: &[Vec<Item>],
    pivots: &[Vec3],
    before: Vec<Vec<Transform>>,
    samples: Samples,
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
    let coming = items.len().saturating_sub(before.len());
    let begin: Vec<Move> = (coming..items.len())
        .zip(before)
        .filter(|(k, way)| match way.as_slice() {
            [stands, .., begins] => {
                let off = norm(sub(stands.apply(pivots[*k]), begins.apply(pivots[*k])));
                off > 1e-9 || turn_between(stands, begins) > SAME_TURN
            }
            _ => false,
        })
        .map(|(k, way)| {
            let turn = one_in_quarters(pivots[k], way);
            let mut turn = Move::along(items[k].clone(), None, pivots[k], turn);
            turn.way = thinned(turn.pivot, turn.way);
            turn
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
