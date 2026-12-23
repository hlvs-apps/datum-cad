//! Connect the rigid path search to assembly states and their existing mates.

use super::rigid_path::{self, JointTrial, Solid};
use super::{BBox, GeometryBackend, Judge, LocatedGeom, PathJoint, RigidPath, RigidWaypoint};
use crate::assembly::SolveResult;
use crate::discharge::Status;
use crate::ir::ConnectorKind;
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
        .all(|&m| plain(geom, m) && !geom.design.is_environment(geom.graph.parts[m].shape))
        && geom
            .graph
            .edges
            .iter()
            .filter(|e| {
                present[e.a]
                    && present[e.b]
                    && (moving.contains(&e.a) != moving.contains(&e.b))
                    && !geom.unfastened(e, present)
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
        if !(present[e.a]
            && present[e.b]
            && super::binds(geom.design.connectors[e.connector].kind)
            && geom.joined(e, present))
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

pub(super) struct Removal {
    /// The hardware that holds it to what stays, which leaves first: `(item, way)`.
    pub first: Vec<(usize, usize)>,
    pub base: usize,
    /// From the last mounted bench piece to the first, followed by the base separately.
    pub bench: Vec<Bench>,
    pub path: RigidPath,
}

/// A piece taken off a group on the bench, along one of its candidate ways.
pub(super) enum Bench {
    Member(usize, usize),
    Hardware(usize, usize),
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

pub(super) struct RigidAssembly<'a, 'g> {
    pub geom: &'a LocatedGeom<'g>,
    pub solved: &'a SolveResult,
    /// What is in: the members, then the hardware.
    pub present: &'a [bool],
    /// The members earlier maneuvers moved off their seated poses.
    pub moved: &'a [bool],
}

impl RigidAssembly<'_, '_> {
    /// The first certified removal, or how the search for one ended.
    pub(super) fn withdraw(
        &self,
        judge: &mut Judge,
        backend: &mut impl GeometryBackend,
    ) -> Result<Removal, NoPath> {
        let geom = self.geom;
        let members = self.members();
        let groups: Vec<_> = (1..members)
            .filter(|&m| self.present[m])
            .map(|m| vec![m])
            .chain(
                components(geom, self.present)
                    .into_iter()
                    .filter(|g| g.len() > 1 && !g.contains(&0)),
            )
            // A path's offsets are measured from the seated pose.
            .filter(|g| !g.iter().any(|&m| self.moved[m]))
            .filter_map(|g| {
                let (first, present) = self.unfasten(judge, backend, &g)?;
                free_to_remove(geom, &present, &g).then_some((g, first, present))
            })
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
        let displaced = self.moved.contains(&true);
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
            for ((group, first, present), budget) in groups.iter().zip(&budgets) {
                if budget.spent() {
                    continue;
                }
                let unit = geom.with_hardware(group, present);
                let Some(moving) = solids(geom, unit.iter().copied()) else {
                    continue;
                };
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
                    let mut excluded = unit.clone();
                    let joint_solids: Option<Vec<_>> = blockers
                        .iter()
                        .map(|j| {
                            let unit = geom.with_hardware(&j.motion.members, present);
                            let bodies = solids(geom, unit.iter().copied())?;
                            excluded.extend(unit);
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
                    let Some(fixed) = solids(geom, remaining(present, &excluded)) else {
                        continue;
                    };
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
                    if let Some(bench) = self.bench_order(backend, group, base, &unit) {
                        return Ok(Removal {
                            first: first.clone(),
                            base,
                            bench,
                            path,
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

    fn members(&self) -> usize {
        self.geom.graph.parts.len()
    }

    /// The state without the hardware that holds `group` to what stays, taken out as far as it
    /// can leave: `(the hardware out, the state)`. `None`: some of it stays.
    fn unfasten(
        &self,
        judge: &mut Judge,
        backend: &mut impl GeometryBackend,
        group: &[usize],
    ) -> Option<super::hardware::Unfastened> {
        let geom = self.geom;
        let inside = geom.with_hardware(group, self.present);
        let mut present = self.present.to_vec();
        let mut first = Vec::new();
        let mut held: Vec<usize> = group
            .iter()
            .flat_map(|&m| geom.fittings(m, &present))
            .filter(|h| !inside.contains(h))
            .collect();
        while !held.is_empty() {
            let (at, way) = held
                .iter()
                .enumerate()
                .find_map(|(at, &h)| Some((at, judge.first_clear(geom, backend, h, &present)?)))?;
            let h = held.remove(at);
            present[h] = false;
            first.push((h, way));
        }
        Some((first, present))
    }

    /// How the group (`unit`: its members and the hardware between them) comes apart on the
    /// bench, its `base` last.
    pub(super) fn bench_order(
        &self,
        backend: &mut impl GeometryBackend,
        group: &[usize],
        base: usize,
        unit: &[usize],
    ) -> Option<Vec<Bench>> {
        let geom = self.geom;
        let mut present: Vec<_> = (0..self.present.len()).map(|m| unit.contains(&m)).collect();
        let mut bench = Vec::new();
        while group.iter().any(|&m| present[m] && m != base) {
            if let Some((first, m)) = self.bench_member(backend, group, base, &present) {
                for x in first.into_iter().chain([m]) {
                    let way = self.bench_withdrawal(backend, x, &present)?;
                    present[x] = false;
                    bench.push(if x == m {
                        Bench::Member(x, way)
                    } else {
                        Bench::Hardware(x, way)
                    });
                }
                continue;
            }
            // Hardware in the way of a part comes off before it: the piece that lets one
            // leave, else any that can.
            let mut free = Vec::new();
            for h in geom.hardware().filter(|&h| present[h]) {
                if let Some(way) = self.bench_withdrawal(backend, h, &present) {
                    free.push((h, way));
                }
            }
            let helps = free.iter().copied().find(|&(h, _)| {
                let mut without = present.clone();
                without[h] = false;
                self.bench_member(backend, group, base, &without).is_some()
            });
            let (h, way) = helps.or(free.first().copied())?;
            present[h] = false;
            bench.push(Bench::Hardware(h, way));
        }
        // (A nut whose part came off before it.)
        while let Some(h) = geom.hardware().find(|&h| present[h]) {
            let way = self.bench_withdrawal(backend, h, &present)?;
            present[h] = false;
            bench.push(Bench::Hardware(h, way));
        }
        Some(bench)
    }

    /// The first member that can leave the bench, and its hardware, which leaves before it.
    fn bench_member(
        &self,
        backend: &mut impl GeometryBackend,
        group: &[usize],
        base: usize,
        present: &[bool],
    ) -> Option<(Vec<usize>, usize)> {
        let mut leaving = group.iter().copied().filter(|&m| present[m] && m != base);
        leaving.find_map(|m| {
            let out = self.geom.leave(m, present, &mut |x, state| match self
                .bench_withdrawal(backend, x, state)
            {
                Some(_) => Status::Pass,
                None => Status::Fail,
            });
            (out.status == Status::Pass).then_some((out.first, m))
        })
    }

    /// The first straight way `m` leaves the others of its group on the bench: clear on the
    /// samples and, like a group's own way in, continuously between them. The hardware there
    /// is in the way like a part, and takes any of its own ways out.
    fn bench_withdrawal(
        &self,
        backend: &mut impl GeometryBackend,
        m: usize,
        present: &[bool],
    ) -> Option<usize> {
        let geom = self.geom;
        let body = geom.sboxes[m]?;
        let item = geom.item(m).is_some();
        let others: Vec<(Solid, bool)> = remaining(present, &[m])
            .map(|o| Some(((geom.handles[o], geom.sboxes[o]?), geom.coax.contains(m, o))))
            .collect::<Option<_>>()?;
        (0..geom.cands[m].len()).find(|&k| {
            let way = geom.cands[m][k];
            (item || way.pre.is_none())
                && geom.status_exhaustive_along(backend, m, k, present) == Status::Pass
                && (item
                    || others.iter().all(|&((other, bounds), coaxial)| {
                        super::continuous_slide_status(
                            backend,
                            geom.handles[m],
                            &body,
                            other,
                            &bounds,
                            way.axis,
                            way.retraction,
                            super::PRESS_FIT_ALLOWANCE,
                            coaxial,
                        ) == Status::Pass
                    }))
        })
    }

    fn joints(&self, moving: &[usize]) -> Vec<Blocker> {
        let geom = self.geom;
        let joints = crate::mechanism::joint_values(geom.design, geom.graph, self.solved);
        let clusters =
            crate::retention::rigid_clusters_present(geom.design, geom.graph, self.present);
        let mut seen = Vec::new();
        let mut result = Vec::new();
        let in_place = &self.present[..self.members()];
        for m in remaining(in_place, moving).filter(|&m| clusters[m] != clusters[0]) {
            let cluster = clusters[m];
            if seen.contains(&cluster) {
                continue;
            }
            seen.push(cluster);
            let members: Vec<_> = (1..self.members())
                .filter(|&i| self.present[i] && clusters[i] == cluster)
                .collect();
            if members.iter().any(|&i| {
                moving.contains(&i)
                    || !plain(geom, i)
                    || has_missing_attachment(geom, self.present, i)
                    || geom.design.is_environment(geom.graph.parts[i].shape)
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

/// How a piece of hardware that no straight or bent way lets out leaves the state `present`:
/// off its thread along its axis (`(direction, mm)`), then along a path with turns.
pub(super) fn hardware_path(
    geom: &LocatedGeom<'_>,
    backend: &mut impl GeometryBackend,
    present: &[bool],
) -> Option<(usize, ([f64; 3], f64), RigidPath)> {
    let waiting: Vec<usize> = geom
        .hardware()
        .filter(|&h| present[h] && !geom.by_tool_alone(h))
        .collect();
    let others = |h: usize| remaining(present, &[]).filter(move |&o| o != h);
    // (Its tool comes straight in, so a path helps only where that is free.)
    let within_reach: Vec<usize> = waiting
        .into_iter()
        .filter(|&h| {
            others(h).all(|o| {
                geom.tool_spec(h, o)
                    .is_none_or(|spec| geom.swept(backend, &spec) == Status::Pass)
            })
        })
        .take(MAX_GROUPS)
        .collect();
    for &h in &within_reach {
        // (The last resort for small bodies: an eighth of one full search for all together, each
        // its own share.)
        let budget = rigid_path::Budget::one_of(MAX_GROUPS * within_reach.len());
        let mut leads: Vec<([f64; 3], f64)> = Vec::new();
        for (k, way) in geom.cands[h].iter().enumerate() {
            let Some(lead) = way.pre.filter(|p| !leads.contains(p)) else {
                continue;
            };
            leads.push(lead);
            let mv = geom.mover(backend, h);
            let off = others(h).all(|o| {
                let mut sweeps = geom.pair_specs(&mv, h, k, o).sweeps;
                // (All but the way on from the corner.)
                sweeps.pop();
                sweeps
                    .iter()
                    .all(|spec| geom.swept(backend, spec) == Status::Pass)
            });
            if !off {
                continue;
            }
            let (moving, fixed) = (solids(geom, [h])?, solids(geom, others(h))?);
            let search = rigid_path::Search {
                moving: &moving,
                fixed: &fixed,
                envelopes: &[],
                joints: &[],
                pivot: rigid_path::center(&moving)?,
                preferred: &[lead.0],
                budget: &budget,
            };
            let start = RigidWaypoint {
                offset: lead.0.map(|d| d * lead.1),
                ..Default::default()
            };
            let on_a_thread = !geom.loose(h, present);
            let mark = backend.arena_mark();
            let found = [true, false]
                .into_iter()
                .find_map(|seed_only| search.find(backend, start, on_a_thread, seed_only));
            backend.arena_truncate(mark).ok()?;
            if let Some(path) = found {
                return Some((h, lead, path));
            }
        }
    }
    None
}

fn box_gap(a: BBox, b: BBox) -> f64 {
    (0..3)
        .map(|i| (a.min[i] - b.max[i]).max(b.min[i] - a.max[i]))
        .fold(f64::NEG_INFINITY, f64::max)
}
