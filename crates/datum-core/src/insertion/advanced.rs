//! Connect the rigid path search to assembly states and their existing mates.

use super::rigid_path::{self, JointTrial, Solid};
use super::threading::Threading;
use super::{
    BBox, GeometryBackend, Handle, LocatedGeom, PathJoint, RigidPath, RigidWaypoint, Withdrawal,
};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::discharge::Status;
use crate::ir::{ConnectorKind, Design};
use std::collections::BTreeMap;

pub(super) fn plain(geom: &LocatedGeom<'_>, m: usize) -> bool {
    matches!(geom.motions.get(m), Some(super::JointMotion::Straight))
        && geom.extra.get(m).is_some_and(|x| {
            !x.unbuilt
                && x.carved_self.is_none()
                && x.partners.is_empty()
                && x.press.is_empty()
                && x.locked_by.is_empty()
        })
}

/// The spring and rigid solvers use the same path scene after they have found
/// the moving members and verified any required joint-specific lead.
pub(super) fn solids(
    geom: &LocatedGeom<'_>,
    members: impl IntoIterator<Item = usize>,
) -> Option<Vec<Solid>> {
    members
        .into_iter()
        .map(|m| Some((geom.handles[m], geom.sboxes[m]?)))
        .collect()
}

pub(super) fn remaining<'a>(
    present: &'a [bool],
    except: &'a [usize],
) -> impl Iterator<Item = usize> + 'a {
    present
        .iter()
        .enumerate()
        .filter(|&(m, p)| *p && !except.contains(&m))
        .map(|(m, _)| m)
}

pub(super) fn free_to_remove(geom: &LocatedGeom<'_>, present: &[bool], moving: &[usize]) -> bool {
    moving
        .iter()
        .all(|&m| plain(geom, m) && !super::environment(geom.design, geom.graph.parts[m].shape))
        && geom
            .graph
            .edges
            .iter()
            .filter(|e| {
                present[e.a] && present[e.b] && (moving.contains(&e.a) != moving.contains(&e.b))
            })
            .all(|e| {
                let c = &geom.design.connectors[e.connector];
                super::both_ways_kind(c.kind)
                    && !matches!(
                        c.kind,
                        ConnectorKind::Screw { .. }
                            | ConnectorKind::Bolted { .. }
                            | ConnectorKind::BoltedWithWasher { .. }
                            | ConnectorKind::PanelMount
                            | ConnectorKind::Attach
                    )
                    && crate::assembly::connector_is_located(geom.design, c)
            })
}

fn has_missing_attachment(geom: &LocatedGeom<'_>, present: &[bool], member: usize) -> bool {
    geom.graph.edges.iter().any(|e| {
        geom.design.connectors[e.connector].kind == ConnectorKind::Attach
            && ((e.a == member && !present[e.b]) || (e.b == member && !present[e.a]))
    })
}

pub(super) fn components(geom: &LocatedGeom<'_>, present: &[bool]) -> Vec<Vec<usize>> {
    let mut groups = BTreeMap::<usize, Vec<usize>>::new();
    let mut labels: Vec<_> = (0..present.len()).collect();
    for e in &geom.graph.edges {
        if e.a == 0 || e.b == 0 {
            continue;
        }
        if !(present[e.a] && present[e.b] && super::binds(geom.design.connectors[e.connector].kind))
        {
            continue;
        }
        let a = labels[e.a];
        let b = labels[e.b];
        if a != b {
            for id in &mut labels {
                if *id == b {
                    *id = a;
                }
            }
        }
    }
    for (m, &here) in present.iter().enumerate() {
        if here {
            groups.entry(labels[m]).or_default().push(m);
        }
    }
    groups.into_values().collect()
}

/// One step out of the machine: a part, or a group that is put together on the bench first.
pub(super) struct Removal {
    pub base: usize,
    /// From the last mounted bench part to the first, followed by the base separately (`None`:
    /// threaded onto the others, [`Removal::threadings`]).
    pub bench: Vec<(usize, Option<Withdrawal>)>,
    /// The base's way out: along this path, or along a `rail_along`'s ([`Removal::threadings`]).
    pub path: Option<RigidPath>,
    pub threadings: Vec<(usize, Threading)>,
}

/// How the search for a path with turns ended without one.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum NoPath {
    NotSearched,
    NoneFound,
    LimitReached,
    /// A group has a way out, but its parts cannot be put together first.
    NotOnTheBench,
}

/// How many stuck parts and groups are searched for a path with turns.
const MAX_GROUPS: usize = 16;

struct Blocker {
    motion: PathJoint,
    anchor: usize,
    limits: (f64, f64),
}

/// A bolt, washer or panel nut that is in: both parts it fastens are.
pub(crate) struct Hardware {
    pub name: String,
    /// The member it moves with.
    pub owner: usize,
    pub members: [usize; 2],
    pub solid: Solid,
}

/// The hardware that is in, where the `solved` pose has it (`members`: the parts' geometry
/// there). `None`: one of them could not be placed or measured.
pub(super) fn hardware(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    members: &[Option<Handle>],
    present: &[bool],
    backend: &mut impl GeometryBackend,
) -> Option<Vec<Hardware>> {
    crate::assembly_collision::spring_hardware(design, graph, solved, members, backend)
        .into_iter()
        .filter(|item| item.members.iter().all(|&m| present[m]))
        .map(|item| {
            let handle = item.handle.ok()?;
            Some(Hardware {
                name: item.name,
                owner: item.owner?,
                members: item.members,
                solid: (handle, super::member_box(backend, handle)?),
            })
        })
        .collect()
}

pub(super) struct RigidAssembly<'a, 'g> {
    pub geom: &'a LocatedGeom<'g>,
    pub solved: &'a SolveResult,
    pub present: &'a [bool],
}

impl RigidAssembly<'_, '_> {
    /// The first certified removal, or how the search for one ended.
    pub(super) fn withdraw(&self, backend: &mut impl GeometryBackend) -> Result<Removal, NoPath> {
        let geom = self.geom;
        let present = self.present;
        let groups: Vec<_> = (1..present.len())
            .filter(|&m| present[m])
            .map(|m| vec![m])
            .chain(
                components(geom, present)
                    .into_iter()
                    .filter(|g| g.len() > 1 && !g.contains(&0)),
            )
            // A path's offsets are measured from the seated pose.
            .filter(|g| !g.iter().any(|&m| geom.moved[m]) && free_to_remove(geom, present, g))
            .collect();
        if groups.is_empty() {
            return Err(NoPath::NotSearched);
        }
        // Each has a work limit of its own: what one spends must not decide, by the order of
        // the parts, whether another is found.
        let budgets: Vec<_> = groups
            .iter()
            .take(MAX_GROUPS)
            .map(|_| rigid_path::Budget::one_of(groups.len().min(MAX_GROUPS)))
            .collect();
        let displaced = geom.moved.contains(&true);
        let members: Vec<_> = geom.handles.iter().copied().map(Some).collect();
        let mut hardware = Vec::new();
        let has_hardware = geom.graph.edges.iter().any(|e| {
            matches!(
                geom.design.connectors[e.connector].kind,
                ConnectorKind::Bolted { .. }
                    | ConnectorKind::BoltedWithWasher { .. }
                    | ConnectorKind::PanelMount
            )
        });
        // The hardware is measured at the solved poses only.
        if has_hardware && displaced {
            return Err(NoPath::NotSearched);
        }
        if has_hardware {
            hardware = self::hardware(
                geom.design,
                geom.graph,
                self.solved,
                &members,
                present,
                backend,
            )
            .ok_or(NoPath::NotSearched)?;
        }
        let mut not_on_the_bench = false;
        // Try cheap poses first. Add nearby joint coordinates before spending
        // the wider search's budget on any one choice of moving bodies.
        for (count, seed_only) in [
            (0, true),
            (1, true),
            (2, true),
            (0, false),
            (1, false),
            (2, false),
        ] {
            for (group, budget) in groups.iter().zip(&budgets) {
                if budget.spent() {
                    continue;
                }
                let Some(mut moving) = solids(geom, group.iter().copied()) else {
                    continue;
                };
                moving.extend(
                    hardware
                        .iter()
                        .filter(|h| group.contains(&h.owner))
                        .map(|h| h.solid),
                );
                let Some(pivot) = rigid_path::center(&moving) else {
                    continue;
                };
                let axes = super::group_axes(geom, group);
                let joints = if count == 0 {
                    Vec::new()
                } else {
                    if displaced {
                        break;
                    }
                    self.joints(group)
                };
                let combinations = match count {
                    0 => vec![vec![]],
                    1 => joints.iter().map(|j| vec![j]).collect(),
                    _ => joints
                        .iter()
                        .enumerate()
                        .flat_map(|(i, a)| {
                            joints[i + 1..]
                                .iter()
                                .filter(move |b| {
                                    !a.motion.members.contains(&b.anchor)
                                        && !b.motion.members.contains(&a.anchor)
                                })
                                .map(move |b| vec![a, b])
                        })
                        .collect(),
                };
                for blockers in combinations {
                    let mut excluded = group.clone();
                    let joint_solids: Option<Vec<_>> = blockers
                        .iter()
                        .map(|j| {
                            let members = &j.motion.members;
                            let mut bodies = solids(geom, members.iter().copied())?;
                            bodies.extend(
                                hardware
                                    .iter()
                                    .filter(|h| members.contains(&h.owner))
                                    .map(|h| h.solid),
                            );
                            excluded.extend(members);
                            Some(bodies)
                        })
                        .collect();
                    let Some(joint_solids) = joint_solids else {
                        continue;
                    };
                    let joint_data: Vec<_> = blockers
                        .iter()
                        .zip(&joint_solids)
                        .map(|(j, bodies)| JointTrial {
                            motion: &j.motion,
                            limits: j.limits,
                            bodies,
                        })
                        .collect();
                    let Some(mut fixed) = solids(geom, remaining(present, &excluded)) else {
                        continue;
                    };
                    fixed.extend(
                        hardware
                            .iter()
                            .filter(|h| !excluded.contains(&h.owner))
                            .map(|h| h.solid),
                    );
                    let search = rigid_path::Search {
                        moving: &moving,
                        fixed: &fixed,
                        envelopes: &[],
                        joints: &joint_data,
                        pivot,
                        preferred: &axes,
                        budget,
                    };
                    let began = std::time::Instant::now();
                    let path = search.find(backend, RigidWaypoint::default(), false, seed_only);
                    if path.is_some() || began.elapsed().as_secs_f64() >= 1.0 {
                        crate::ride_assembly::note(
                            &format!(
                                "  structure: rigid path for {} with {count} moving joints ({})",
                                super::member_list(group),
                                if path.is_some() {
                                    "certified"
                                } else {
                                    "unverified"
                                }
                            ),
                            began,
                        );
                    }
                    let Some(path) = path else {
                        continue;
                    };
                    let base = super::group_base(geom, group);
                    if let Some(bench) = self.bench_order(backend, group, base, &hardware) {
                        return Ok(Removal {
                            base,
                            bench,
                            path: Some(path),
                            threadings: Vec::new(),
                        });
                    }
                    not_on_the_bench = true;
                }
            }
        }
        Err(if not_on_the_bench {
            NoPath::NotOnTheBench
        } else if groups.len() > MAX_GROUPS || budgets.iter().any(|b| b.spent()) {
            NoPath::LimitReached
        } else {
            NoPath::NoneFound
        })
    }

    fn bench_order(
        &self,
        backend: &mut impl GeometryBackend,
        group: &[usize],
        base: usize,
        hardware: &[Hardware],
    ) -> Option<Vec<(usize, Option<Withdrawal>)>> {
        let mut present: Vec<_> = (0..self.present.len())
            .map(|m| group.contains(&m))
            .collect();
        let mut bench = Vec::new();
        for _ in 1..group.len() {
            let (m, withdrawal) = bench_step(self.geom, backend, base, &present, hardware)?;
            present[m] = false;
            bench.push((m, Some(withdrawal)));
        }
        Some(bench)
    }

    fn joints(&self, moving: &[usize]) -> Vec<Blocker> {
        let geom = self.geom;
        let joints = crate::mechanism::joint_values(geom.design, geom.graph, self.solved);
        let clusters =
            crate::retention::rigid_clusters_present(geom.design, geom.graph, self.present);
        let mut seen = Vec::new();
        let mut result = Vec::new();
        for m in remaining(self.present, moving).filter(|&m| clusters[m] != clusters[0]) {
            let cluster = clusters[m];
            if seen.contains(&cluster) {
                continue;
            }
            seen.push(cluster);
            let members: Vec<_> = (1..self.present.len())
                .filter(|&i| self.present[i] && clusters[i] == cluster)
                .collect();
            if members.iter().any(|&i| {
                moving.contains(&i)
                    || !plain(geom, i)
                    || has_missing_attachment(geom, self.present, i)
                    || super::environment(geom.design, geom.graph.parts[i].shape)
            }) {
                continue;
            }
            let mut edges = geom.graph.edges.iter().filter(|e| {
                self.present[e.a]
                    && self.present[e.b]
                    && (members.contains(&e.a) != members.contains(&e.b))
            });
            let Some(e) = edges.next() else {
                continue;
            };
            if edges.next().is_some() || !members.contains(&e.b) || moving.contains(&e.a) {
                continue;
            }
            let conn = &geom.design.connectors[e.connector];
            let (joint, angular) = match conn.kind {
                ConnectorKind::Pivot { joint } => (joint, true),
                ConnectorKind::Slide { joint } | ConnectorKind::Rail { joint } => (joint, false),
                _ => continue,
            };
            let Some(q) = joints
                .get(joint)
                .and_then(|v| v.as_ref())
                .and_then(|v| v.first())
                .copied()
            else {
                continue;
            };
            let Some((lo, hi)) = geom.design.mech_joints.get(joint).and_then(|s| s.range) else {
                continue;
            };
            if lo > q + 1e-8 || hi < q - 1e-8 {
                continue;
            }
            let Some(frame) = crate::assembly::world_interface_frame(
                geom.design,
                geom.graph,
                self.solved,
                conn.a,
                e.a,
            ) else {
                continue;
            };
            let gap = moving
                .iter()
                .flat_map(|&a| {
                    members
                        .iter()
                        .map(move |&b| box_gap(geom.boxes[a], geom.boxes[b]))
                })
                .fold(f64::INFINITY, f64::min);
            result.push((
                gap,
                Blocker {
                    motion: PathJoint {
                        members,
                        connector: e.connector,
                        angular,
                        axis: frame.z_axis(),
                        origin: frame.trans,
                    },
                    limits: ((lo - q).min(0.0), (hi - q).max(0.0)),
                    anchor: e.a,
                },
            ));
        }
        // The nearest joints first. What the search already measured must not decide it: the
        // pruned and the exhaustive search know different pairs and have to agree.
        result.sort_by(|a, b| a.0.total_cmp(&b.0));
        result.into_iter().take(3).map(|(_, j)| j).collect()
    }
}

fn box_gap(a: BBox, b: BBox) -> f64 {
    (0..3)
        .map(|i| (a.min[i] - b.max[i]).max(b.min[i] - a.max[i]))
        .fold(f64::NEG_INFINITY, f64::max)
}

/// The first of the `present` parts of a group that leaves the others on the bench, where the
/// `base` stays, and its way. The parts that hold no other are tried first: mounted the other way
/// round, a part goes onto the one that holds it.
pub(super) fn bench_step(
    geom: &LocatedGeom<'_>,
    backend: &mut impl GeometryBackend,
    base: usize,
    present: &[bool],
    hardware: &[Hardware],
) -> Option<(usize, Withdrawal)> {
    let parents = crate::assembly::parent_edges(geom.graph);
    let mut left: Vec<usize> = remaining(present, &[base]).collect();
    left.sort_by_key(|&m| super::has_dependents(geom.graph, &parents, present, m));
    left.into_iter().find_map(|m| {
        let (along, stand) =
            super::threading::beside(geom.design, geom.graph, present, base, m).unwrap_or_default();
        way_out(
            geom,
            backend,
            m,
            present,
            (&along, &stand),
            (hardware, true),
        )
        .map(|w| (m, w))
    })
}

/// The first way `m` leaves the other parts that are `present`, straight or round one corner: clear
/// of them on the samples and (`certify`: on the bench, like a group's own way in) continuously
/// between them; continuously clear also of the `hardware` that stays, and with it the environment
/// geometry that goes `along` and its hardware, of all that stays, that on the `stand`ing parts
/// included ([`super::threading::beside`]). A part with a motion of its own (a snap, a keyed turn, a
/// lock collar's slide) has none here.
pub(super) fn way_out(
    geom: &LocatedGeom<'_>,
    backend: &mut impl GeometryBackend,
    m: usize,
    present: &[bool],
    (along, stand): (&[bool], &[bool]),
    (hardware, certify): (&[Hardware], bool),
) -> Option<Withdrawal> {
    if !plain(geom, m) {
        return None;
    }
    let is = |set: &[bool], k: usize| set.get(k) == Some(&true);
    let goes = |k: usize| k == m || is(along, k);
    let stays = |k: usize| !goes(k) && (present[k] || is(stand, k));
    let bodies = |of: &dyn Fn(usize) -> bool| -> Option<Vec<Solid>> {
        let bolts = hardware.iter().filter(|h| h.members.iter().all(|&k| of(k)));
        let mut all = solids(geom, (0..present.len()).filter(|&k| !present[k] && of(k)))?;
        all.extend(bolts.map(|h| h.solid));
        Some(all)
    };
    let (ride, still) = (bodies(&goes)?, bodies(&stays)?);
    let others: Vec<usize> = remaining(present, &[m]).collect();
    let own = solids(geom, [m])?;
    let theirs = solids(geom, others.iter().copied())?;
    let mover = geom.mover(backend, m);
    let way = geom.cands[m].iter().enumerate().find(|&(k, way)| {
        // (Each pair judged as the pruned search judges it, whichever search asks.)
        others
            .iter()
            .all(|&o| geom.pair_pruned(backend, &mover, m, k, o) == Status::Pass)
            && (!certify || {
                // Out of its seat, where a printed screw's engaged thread is no obstacle and a
                // coaxial seat is excused, as on the samples; round the corner nothing is.
                let (axis, travel) = way.pre.unwrap_or((way.axis, way.retraction));
                others.iter().zip(&theirs).all(|(&o, &its)| {
                    let cut = |a, b, axis, whole: Solid| match geom.hole_cut(a, b, axis) {
                        Some((h, b)) => Some((h, b?)),
                        None => Some(whole),
                    };
                    cut(o, m, axis, its)
                        .zip(cut(m, o, axis.map(|x| -x), own[0]))
                        .is_some_and(|(its, own)| {
                            slides_clear(
                                backend,
                                own,
                                its,
                                (axis, travel),
                                geom.coax.contains(m, o),
                            )
                        })
                }) && way.pre.is_none_or(|leg| {
                    shifted(backend, own[0], leg).is_some_and(|b| {
                        legs_clear(backend, &[(way.axis, way.retraction)], b, &theirs)
                    })
                })
            })
            && {
                let last = [(way.axis, way.retraction)];
                let legs: Vec<Leg> = way.pre.into_iter().chain(last).collect();
                let mut clear = |b, of: &[Solid]| legs_clear(backend, &legs, b, of);
                clear(own[0], &still) && ride.iter().all(|&b| clear(b, &theirs) && clear(b, &still))
            }
    });
    way.map(|(_, way)| (way.axis, way.pre))
}

/// One leg of a way: its axis and length.
type Leg = ([f64; 3], f64);

/// `body` moved along a leg.
fn shifted(
    backend: &mut impl GeometryBackend,
    (body, bounds): Solid,
    (axis, travel): Leg,
) -> Option<Solid> {
    let body = super::translate_sample(backend, body, axis, travel).ok()?;
    Some((body, super::shifted_box(&bounds, axis, travel)))
}

/// Whether `body` moved along `legs` one after the other is certified clear of all that is
/// `still` ([`slides_clear`]).
fn legs_clear(
    backend: &mut impl GeometryBackend,
    legs: &[Leg],
    mut body: Solid,
    still: &[Solid],
) -> bool {
    legs.iter().enumerate().all(|(i, &leg)| {
        if i > 0 {
            match shifted(backend, body, legs[i - 1]) {
                Some(b) => body = b,
                None => return false,
            }
        }
        still
            .iter()
            .all(|&s| slides_clear(backend, body, s, leg, false))
    })
}

/// Whether `body` moved along a leg is certified clear of `other` all the way
/// ([`super::continuous_slide_status`]).
fn slides_clear(
    backend: &mut impl GeometryBackend,
    (body, bounds): Solid,
    (other, its): Solid,
    (axis, travel): Leg,
    excused: bool,
) -> bool {
    super::continuous_slide_status(
        backend,
        body,
        &bounds,
        other,
        &its,
        axis,
        travel,
        super::PRESS_FIT_ALLOWANCE,
        excused,
    ) == Status::Pass
}
