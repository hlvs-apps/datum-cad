//! THREADING a `rail_along` carriage in from an open end of its path: a carriage captured
//! in its guide (a round tenon in a keyhole groove) cannot leave it along any straight mate
//! axis, only along the path. When the straight search is stuck, a carriage that nothing
//! but its `rail_along` still holds is driven along its path from its pose to an open end of the
//! path and on, straight along the end tangent, until it is FREE: its box clear of the box of every
//! other part still present ([`run_clear`] — a guide may run on past the path's end, the path a
//! stretch of a longer guide, and hold it there; a run that only stops being obstructed proves
//! nothing). The run is certified like the motion check certifies a sweep
//! ([`crate::motion_check::travel_clearance`]: refined samples, every interval certified,
//! contacts split at their plane), against every part still present and the bolts, washers and
//! nuts that fasten two of them. A run whose free end
//! cannot be shown is not certified (INDETERMINATE), never threaded. A collision while the
//! carriage's frame is still on the path blocks that end for good; one only past the path's end
//! blocks nothing but the straight run on from there — a guide may end in a loading pocket the
//! carriage is lifted out of — and decides nothing (INDETERMINATE). The nearer end is tried
//! first. Mounting reverses it: the carriage is threaded onto the track at that end and run
//! along the path to its seat.
//!
//! A TRACK that hangs on its carriage alone (the carriage fixed to the base) leaves it the same
//! way: the same run, seen from the carriage — the coordinate is still the carriage's, so the end
//! it leaves by is the path's end the carriage comes out of. Mounting threads the track over the carriage, that end first. Every carriage is
//! tried before any track.
//!
//! A part may ride SEVERAL `rail_along`s (a track over two shoes, a carriage between two
//! tracks): it is then driven along the path of each in turn. Round a bend they are not the same
//! run: past the path's end the frame of the first shoe to come out runs straight on while the
//! track still turns round the other. Whichever run is certified past everything else is a way
//! out; it is measured, not assumed, that the others let it go.
//!
//! Where none can leave alone, one leaves TOGETHER with what it still carries: a roof on the track
//! may keep a pinion and its cap on the carriage. The GROUP is every part that would be left
//! hanging on it ([`leaving`]) — joined to it by whatever connector and not to the standing
//! side without it. A part joined to the standing side by anything but a `rail_along` does not
//! leave, alone or loaded. The group runs as one: every part of it, with the bolts, washers and nuts
//! that fasten them to each other, is swept against every part that stays, until all of it is free,
//! and what moves within it — a pinion the standing rack rolls — against the rest of the group.
//! Mounting puts it together on the bench first, on the threaded part ([`State::bench`]: a certified
//! straight way on for each part with only the group's own parts there, or a threading onto a track
//! of the group); a part that has none shown (a snap, a keyed turn, a cap that cannot go on) leaves
//! the threading undecided.
//!
//! A blocked group is blocked FOR GOOD only by what the threaded part cannot leave without
//! ([`State::for_good`]). A plate that merely rests on the carriage could be put in its place first
//! and the carriage run in under it, so a plate that hits something proves nothing about the
//! machine: INDETERMINATE, as where a part in the way sits on a joint of its own. (That smaller
//! group is not searched: the parts left behind would hang in the air, held by hand in a guide.)
//!
//! Only what leaves moves, and what its travel turns (a pinion on the carriage rolls on
//! the track's rack): everything else still in stands where it is ([`RunView::Leaving`]). The
//! design's own solver is not asked: it still knows the connectors of the parts that are out,
//! and a loop one of them closed makes it move the wrong side. A part an earlier maneuver of the
//! search moved aside stands where that left it.
//!
//! Deterministic (edge order, a fixed end order) and bounded (the sweep's sample caps).

use super::advanced::{self, Hardware, Removal};
use super::{LocatedGeom, Withdrawal};
use crate::assembly::{
    located_relative, world_interface_frame, AssemblyEdge, AssemblyGraph, SolveResult, SubPart,
    Transform,
};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::{ConnectorKind, Design, MechKind};
use crate::motion_check::{Fastener, Leaving, PairMotion, RunView, Side, TravelClearance};

/// The gap (mm) the leaving part's box keeps from every other present part's box where its run
/// out ends ([`run_clear`]).
const CLEAR_MM: f64 = 1.0;

/// How a carriage goes in along its path, or its track over it (see the module docs).
#[derive(Clone, Debug, PartialEq)]
pub struct Threading {
    /// The `rail_along` connector.
    pub connector: usize,
    /// The track's member (the member threaded itself, when the track goes over its carriage).
    pub track: usize,
    /// The arc length of the path's end the carriage enters the track at (`0` or the path's
    /// length, mm).
    pub entry: f64,
    /// The arc length the carriage runs to in the track (its seat in the mounted pose, mm).
    pub seat: f64,
    /// The samples the certified sweep took.
    pub samples: usize,
}

/// What [`thread_out`] found.
pub(super) enum Thread {
    /// This part, with what it carries, can be threaded out (in, when mounting).
    Out(Removal),
    /// Nothing could be certified out; why one could not be decided.
    Unsure(String),
    /// Nothing can come out along its path.
    No,
}

/// The first part that can leave along a `rail_along`'s path past the `present` members, an open
/// path's nearer end first: one that nothing but `rail_along`s holds to them, then one together
/// with what it still carries. The carriages (in edge order), then the tracks.
pub(super) fn thread_out(
    geom: &LocatedGeom<'_>,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    present: &[bool],
    maneuvers: &[super::Maneuver],
) -> Thread {
    let (design, graph) = (geom.design, geom.graph);
    let handles: Option<Vec<Handle>> =
        crate::geom::lower_with_placements_with_warnings(design, backend)
            .ok()
            .and_then(|l| {
                let of = |p: &SubPart| crate::geom::placement_of(&l.placements, p.shape);
                graph.parts.iter().map(of).collect()
            });
    let Some(handles) = handles else {
        return Thread::Unsure("the geometry could not be built".into());
    };
    let members: Vec<_> = handles.iter().copied().map(Some).collect();
    let hardware = advanced::hardware(design, graph, solved, &members, present, backend);
    let state = State {
        geom,
        solved,
        now: &moved_aside(solved, maneuvers),
        handles: &handles,
        hardware: hardware.as_deref(),
        present,
        fixed: 0,
    };
    let mut unsure = None;
    for loaded in [false, true] {
        match state.out(backend, loaded) {
            Thread::Unsure(why) => unsure = unsure.or(Some(why)),
            Thread::No => {}
            out => return out,
        }
    }
    unsure.map_or(Thread::No, Thread::Unsure)
}

/// What leaves when `m` is run along its path past `other`. Alone: `m`, where nothing but
/// `rail_along`s joins it to a part that is in (`on`). `loaded`: `m` with all that would be left
/// hanging on it — the parts joined to it, by whatever connector, and not to `other` or the member
/// that is `fixed` without it (a carriage on a track it carries hangs on it by a `rail_along`).
/// `None` where it holds to the standing side by anything but `rail_along`s, or carries nothing.
fn leaving(
    design: &Design,
    graph: &AssemblyGraph,
    on: &dyn Fn(usize) -> bool,
    fixed: usize,
    (m, other): (usize, usize),
    loaded: bool,
) -> Option<Vec<bool>> {
    let guides = |e: &AssemblyEdge| {
        let c = design.connectors.get(e.connector);
        c.is_some_and(|c| matches!(c.kind, ConnectorKind::PathRail { .. }))
    };
    let several = |group: &[bool]| group.iter().filter(|g| **g).count() > 1;
    // What is joined to it by anything else can only go where it goes.
    let held = joined(graph, m, on, &|e| !guides(e));
    if !loaded {
        return (!several(&held)).then_some(held);
    }
    if held[other] || held[fixed] {
        return None;
    }
    let stands = [other, fixed].map(|s| joined(graph, s, &|k| on(k) && !held[k], &|_| true));
    let hangs = |k: usize| on(k) && !stands.iter().any(|s| s[k]);
    Some(joined(graph, m, &hangs, &|_| true)).filter(|group| several(group))
}

/// The members that are in, where they stand: what a part is threaded out of.
#[derive(Clone, Copy)]
struct State<'a, 'g> {
    geom: &'a LocatedGeom<'g>,
    solved: &'a SolveResult,
    /// Where every member stands ([`moved_aside`]).
    now: &'a SolveResult,
    /// The members' geometry at the solved pose.
    handles: &'a [Handle],
    /// The bolts, washers and nuts that are in; `None`: one could not be placed.
    hardware: Option<&'a [Hardware]>,
    present: &'a [bool],
    /// The member that stays whatever leaves: the ground, or the base of a group on the bench.
    fixed: usize,
}

impl State<'_, '_> {
    fn on(&self, k: usize) -> bool {
        self.present.get(k).copied().unwrap_or(false)
    }

    /// The first part that can leave, alone or (`loaded`) with what it carries.
    fn out(&self, backend: &mut impl GeometryBackend, loaded: bool) -> Thread {
        let (design, graph) = (self.geom.design, self.geom.graph);
        let mut unsure: Option<String> = None;
        for (e, takes_track) in [false, true]
            .into_iter()
            .flat_map(|t| graph.edges.iter().map(move |e| (e, t)))
        {
            let Some(conn) = design.connectors.get(e.connector) else {
                continue;
            };
            let ConnectorKind::PathRail { joint } = conn.kind else {
                continue;
            };
            let (m, other) = if takes_track { (e.a, e.b) } else { (e.b, e.a) };
            if m == self.fixed || !self.on(m) || !self.on(other) {
                continue;
            }
            let on = |k: usize| self.on(k);
            let Some(group) = leaving(design, graph, &on, self.fixed, (m, other), loaded) else {
                continue;
            };
            if path_rail(design, joint).is_none_or(|spec| spec.closed()) {
                continue;
            }
            match self.run_out(backend, (e, joint), m, &group) {
                Thread::Unsure(why) => unsure = unsure.or(Some(why)),
                Thread::No => {}
                out => return out,
            }
        }
        unsure.map_or(Thread::No, Thread::Unsure)
    }

    /// The hardware that is in with the parts `group` on their way: what fastens two parts that
    /// leave, or two that stand.
    fn fasteners(&self, group: &[bool]) -> Option<Vec<Fastener>> {
        let hardware = self.hardware?.iter();
        let both = hardware.filter(|h| h.members.iter().all(|&m| self.on(m)));
        Some(
            both.filter(|h| group[h.members[0]] == group[h.members[1]])
                .map(|h| Fastener {
                    name: h.name.clone(),
                    owner: h.owner,
                    handle: h.solid.0,
                })
                .collect(),
        )
    }

    /// `m`'s run out along the path of `rail_along` joint `joint` (`edge`) with the rest of
    /// `group`, the nearer end first.
    fn run_out(
        &self,
        backend: &mut impl GeometryBackend,
        (edge, joint): (&AssemblyEdge, usize),
        m: usize,
        group: &[bool],
    ) -> Thread {
        let (design, graph) = (self.geom.design, self.geom.graph);
        let n = graph.parts.len();
        let on_track = m == edge.a;
        let load: Vec<usize> = (0..n).filter(|&k| k != m && group[k]).collect();
        let (mut who, how, from) = if on_track {
            (
                format!("the track #{m}"),
                format!("over its carriage #{} along its path", edge.b),
                "its carriage",
            )
        } else {
            (
                format!("the carriage #{m}"),
                "along its path".to_string(),
                "its guide",
            )
        };
        if !load.is_empty() {
            who = format!("{who} (with {} on it)", super::member_list(&load));
        }
        // (The parts of a group are put together, and its hardware is measured, where the solved
        // pose has them.)
        let aside = |k: usize| self.on(k) && self.now.placement(k) != self.solved.placement(k);
        if !load.is_empty() && (0..n).any(|k| group[k] && aside(k)) {
            return Thread::Unsure(format!(
                "{who}: a part of it was moved aside, and putting them together there is not searched"
            ));
        }
        let run = match Run::new(
            design,
            graph,
            self.now,
            self.present,
            (edge, joint),
            (m, group),
        ) {
            Ok(run) => run,
            Err(why) => return Thread::Unsure(format!("{who}'s run out {how}: {why}")),
        };
        let Some(spec) = path_rail(design, joint) else {
            return Thread::No;
        };
        let u_b = run.u_b;
        let s_b = spec.shown(u_b);
        let len = spec.length();
        let Some(fasteners) = self.fasteners(group) else {
            return Thread::Unsure(format!(
                "{who}'s run out {how}: the bolts, washers and nuts in the machine could not be placed"
            ));
        };
        // The group's own reach: far enough past the end to be clear of the other side.
        let owned = fasteners.iter().filter(|f| group[f.owner]);
        let boxes: Option<Vec<BBox>> = (0..n)
            .filter(|&k| group[k])
            .map(|k| self.handles[k])
            .chain(owned.map(|f| f.handle))
            .map(|h| backend.measure_bbox(h).ok())
            .collect();
        let Some(boxes) = boxes else {
            return Thread::Unsure(format!("{who} could not be measured"));
        };
        let all = super::box_union(&boxes, &(0..boxes.len()).collect::<Vec<_>>());
        let reach = (0..3)
            .map(|i| (all.max[i] - all.min[i]).powi(2))
            .sum::<f64>()
            .sqrt();
        let mut ends = [(0.0, -1.0), (len, 1.0)];
        if len - s_b < s_b {
            ends.swap(0, 1);
        }
        let movers: Vec<usize> = std::iter::once(m).chain(load.iter().copied()).collect();
        let others: Vec<usize> = (0..n).filter(|&k| self.on(k) && !group[k]).collect();
        let mut unsure: Option<String> = None;
        for (entry, dir) in ends {
            let u_end = entry - spec.home;
            // On past the end until it is free of every other present part (its guide too).
            let u_out = match run.seen(self.solved, &fasteners, |view| {
                run_clear(
                    design,
                    graph,
                    backend,
                    joint,
                    view,
                    (&movers, &others),
                    (u_end, u_end + dir * (reach + 2.0), dir),
                )
            }) {
                Ok(u) => u,
                Err(why) => {
                    unsure.get_or_insert_with(|| {
                        format!(
                            "{who}'s run out {how} at s = {entry:.4}mm is not shown to leave \
                             {from} ({why})"
                        )
                    });
                    continue;
                }
            };
            let r = self.sweep(backend, &run, &fasteners, u_out);
            match r.status {
                Status::Pass => {
                    let threading = Threading {
                        connector: edge.connector,
                        track: edge.a,
                        entry,
                        seat: s_b,
                        samples: r.samples,
                    };
                    match self.bench(backend, m, group) {
                        Ok((bench, mut threadings)) => {
                            threadings.push((m, threading));
                            return Thread::Out(Removal {
                                base: m,
                                bench,
                                path: None,
                                threadings,
                            });
                        }
                        // (The same for the other end.)
                        Err(why) => {
                            return Thread::Unsure(format!(
                                "{who} comes out {how} at s = {entry:.4}mm, but {why}"
                            ))
                        }
                    }
                }
                Status::Indeterminate => {
                    unsure.get_or_insert_with(|| {
                        format!(
                            "{who}'s run out {how} at s = {entry:.4}mm is not certified ({})",
                            r.worst.map(|p| p.detail).unwrap_or_default()
                        )
                    });
                }
                Status::Fail => {
                    // The first collision along the run, and whether the carriage's frame is
                    // still on the path there. A collision past the end hides nothing on the
                    // path: that stretch is then swept alone.
                    let first = |r: &TravelClearance| {
                        r.pairs
                            .iter()
                            .filter(|p| p.status == Status::Fail)
                            .filter_map(|p| Some((dir * (p.at? - entry), p.clone())))
                            .min_by(|a, b| a.0.total_cmp(&b.0))
                    };
                    // (Blocked for good, unless a part moved aside could make way again, or what
                    // is in the way is not held there.)
                    let mut blocked = |backend: &mut _, r: &TravelClearance| {
                        if (0..n).any(aside) {
                            unsure.get_or_insert_with(|| {
                                format!(
                                    "{who} is blocked {how} at s = {entry:.4}mm with other parts \
                                     moved aside; whether they could make way is not searched"
                                )
                            });
                        } else if !self.for_good(backend, &run, (u_end, dir), &r.pairs) {
                            let hit = first(r).map(|(_, p)| p.detail).unwrap_or_default();
                            unsure.get_or_insert_with(|| {
                                format!(
                                    "{who} is blocked {how} at s = {entry:.4}mm ({hit}); whether \
                                     one of the two could make way, or go in at another step, is \
                                     not searched"
                                )
                            });
                        }
                    };
                    let Some((past, hit)) = first(&r).filter(|(past, _)| *past > 1e-9) else {
                        blocked(backend, &r);
                        continue;
                    };
                    let on_path = ((u_b - u_end).abs() > 1e-9)
                        .then(|| self.sweep(backend, &run, &fasteners, u_end));
                    let shown_to_the_end = match on_path {
                        Some(r) if r.status == Status::Fail => {
                            blocked(backend, &r);
                            continue;
                        }
                        Some(r) => r.status == Status::Pass,
                        None => true,
                    };
                    let (it, into) = if group[hit.a] {
                        (hit.a, hit.b)
                    } else {
                        (hit.b, hit.a)
                    };
                    let its = if it == m {
                        String::new()
                    } else {
                        format!(" with #{it}")
                    };
                    unsure.get_or_insert_with(|| {
                        format!(
                            "{who}, run out {how} at s = {entry:.4}mm, {} and straight on from \
                             there runs{its} into part #{into} {past:.4}mm past the path's end; \
                             another way out from there (a loading pocket) is not searched",
                            if shown_to_the_end {
                                "comes clear to the path's end"
                            } else {
                                "is not certified clear up to the path's end"
                            }
                        )
                    });
                }
            }
        }
        unsure.map_or(Thread::No, Thread::Unsure)
    }

    /// The sweep of `run` from the seat to coordinate `to`.
    fn sweep(
        &self,
        backend: &mut impl GeometryBackend,
        run: &Run,
        fasteners: &[Fastener],
        to: f64,
    ) -> TravelClearance {
        run.seen(self.solved, fasteners, |view| {
            crate::motion_check::travel_clearance(
                self.geom.design,
                self.geom.graph,
                backend,
                run.joint,
                (run.u_b, to),
                view,
                self.present,
                // (What stands still keeps the place it was found clear in.)
                &|a, b| run.moves(a) || run.moves(b),
            )
        })
    }

    /// Whether what `whole` (the run of a part with all it carries, blocked by the collisions
    /// `known`) runs into on the path, up to its end `u_end`, keeps that part in FOR GOOD. A
    /// carried part could also be left where it is while the other goes in under it (a plate
    /// resting on it), so only what the part cannot leave without counts: that, `with`, grows by the
    /// carried parts the others of it run into where they stand. A part that is not held where the
    /// run has it (on a joint of its own, a pinion off its rack's teeth) could make way, and a
    /// bolt could be put in later: neither blocks anything for good.
    fn for_good(
        &self,
        backend: &mut impl GeometryBackend,
        whole: &Run,
        (u_end, dir): (f64, f64),
        known: &[PairMotion],
    ) -> bool {
        let (design, graph) = (self.geom.design, self.geom.graph);
        let Some(spec) = path_rail(design, whole.joint) else {
            return false;
        };
        let clusters = crate::retention::rigid_clusters_present(design, graph, self.present);
        let fast = [whole.edge.a, whole.edge.b, self.fixed].map(|k| clusters[k]);
        let held = |k: usize, at: f64| {
            let rolled = |p: &Rolled| {
                let on_teeth = |s| design.rack_drives[p.drive].on_teeth(spec, s);
                p.joint == whole.joint
                    && clusters[p.pinion] == clusters[k]
                    && on_teeth(spec.shown(whole.u_b))
                    && on_teeth(at)
            };
            fast.contains(&clusters[k]) || whole.pinions.iter().any(rolled)
        };
        let mut with = vec![false; graph.parts.len()];
        with[whole.lead] = true;
        loop {
            let pairs = if with == whole.out && self.hardware.is_some_and(<[_]>::is_empty) {
                known.to_vec()
            } else {
                let (edge, lead) = ((whole.edge, whole.joint), (whole.lead, &with[..]));
                match Run::new(design, graph, self.now, self.present, edge, lead) {
                    Ok(run) => self.sweep(backend, &run, &[], u_end).pairs,
                    Err(_) => return false,
                }
            };
            let mut more = Vec::new();
            for p in pairs.iter().filter(|p| p.status == Status::Fail) {
                let on_path = |at: f64| dir * (at - spec.shown(u_end)) <= 1e-9;
                if !p
                    .at
                    .is_some_and(|at| on_path(at) && held(p.a, at) && held(p.b, at))
                {
                    continue;
                }
                let left = [p.a, p.b].into_iter().filter(|&k| whole.out[k] && !with[k]);
                let before = more.len();
                more.extend(left);
                if more.len() == before {
                    return true;
                }
            }
            if more.is_empty() {
                return false;
            }
            for k in more {
                with[k] = true;
            }
        }
    }

    /// How `group` is put together on its own, on the bench: the way each part but `base` leaves
    /// the others there, the last mounted one first, and the threadings of those that go onto a
    /// `rail_along` of the group. `Err`: what could not be shown to go on.
    #[allow(clippy::type_complexity)]
    fn bench(
        &self,
        backend: &mut impl GeometryBackend,
        base: usize,
        group: &[bool],
    ) -> Result<(Vec<(usize, Option<Withdrawal>)>, Vec<(usize, Threading)>), String> {
        let mut present = group.to_vec();
        let (mut bench, mut threadings) = (Vec::new(), Vec::new());
        loop {
            let left: Vec<usize> = advanced::remaining(&present, &[base]).collect();
            if left.is_empty() {
                return Ok((bench, threadings));
            }
            let hardware = self.hardware.unwrap_or_default();
            let step = advanced::bench_step(self.geom, backend, base, &present, hardware);
            let m = if let Some((m, way)) = step {
                bench.push((m, Some(way)));
                m
            } else {
                let alone = State {
                    present: &present,
                    fixed: base,
                    ..*self
                };
                let Thread::Out(r) = alone.out(backend, false) else {
                    return Err(format!(
                        "{} could not be shown to go onto it on the bench",
                        super::member_list(&left)
                    ));
                };
                bench.push((r.base, None));
                threadings.extend(r.threadings);
                r.base
            };
            present[m] = false;
        }
    }
}

/// The solved pose with every member moved as the `maneuvers` made so far moved it.
fn moved_aside(solved: &SolveResult, maneuvers: &[super::Maneuver]) -> SolveResult {
    let mut now = solved.clone();
    for mv in maneuvers {
        let [x, y, z] = mv.axis.map(|a| a * mv.distance);
        for &m in &mv.members {
            if let Some(Some(p)) = now.placements.get_mut(m) {
                *p = Transform::translation(x, y, z).compose(p);
            }
        }
    }
    now
}

/// One part's run along the path of `rail_along` joint `joint` (`edge`) with what goes with it,
/// everything else still in standing still but the pinions the run rolls.
///
/// The parts that leave move as ONE rigid body, but for a pinion on them that the standing rack
/// rolls (and what hangs on it), which also turns about its pivot. That is all [`Side`] tells the
/// path's bound ([`crate::motion_check`]'s `along`): seen from its own side of the path, a member
/// moves not at all or turns about a pivot fixed there, by how far the pitch point runs over the
/// pitch radius; two members of one side therefore move past each other by those turns alone, two
/// of different sides by the path's run and turning as well. Which side stands is not asked: the
/// bound is on their RELATIVE motion.
///
/// The poses are one way to do it, held by hand where nothing forces a part (a pinion off the
/// rack's teeth, a lever on the carriage): a run certified clear on them can be done.
struct Run<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    /// Where every member stands before the run ([`moved_aside`]).
    now: &'a SolveResult,
    edge: &'a AssemblyEdge,
    joint: usize,
    /// The part that is run along the path, and all that leaves with it (the part included).
    lead: usize,
    out: &'a [bool],
    /// The coordinate it sits at.
    u_b: f64,
    /// The `rail_along`'s two mate frames before the run.
    frames: (Transform, Transform),
    /// How each member moves.
    sides: Vec<Side>,
    pinions: Vec<Rolled<'a>>,
}

/// A pinion the leaving part's travel turns, with what hangs on it.
struct Rolled<'a> {
    drive: usize,
    sign: f64,
    /// Its `rail_along` (another one than the run's where the part rides several), and the
    /// coordinate there before the run.
    edge: &'a AssemblyEdge,
    joint: usize,
    u_b: f64,
    /// Its pivot, where that is before the run, and the member that holds it.
    pivot: &'a AssemblyEdge,
    axis: [f64; 3],
    post: usize,
    pinion: usize,
    body: Vec<bool>,
}

/// The edge of `graph` that holds mechanism joint `j`.
fn edge_of<'a>(design: &Design, graph: &'a AssemblyGraph, j: usize) -> Option<&'a AssemblyEdge> {
    graph.edges.iter().find(|e| {
        design
            .connectors
            .get(e.connector)
            .and_then(|c| c.kind.mech_joint())
            == Some(j)
    })
}

/// The `rail_along` joint `j` is.
fn path_rail(design: &Design, j: usize) -> Option<&crate::path_rail::PathRailSpec> {
    match design.mech_joints.get(j)?.kind {
        MechKind::PathRail { rail } => design.path_rails.get(rail),
        _ => None,
    }
}

impl<'a> Run<'a> {
    fn new(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        now: &'a SolveResult,
        present: &[bool],
        (edge, joint): (&'a AssemblyEdge, usize),
        (lead, out): (usize, &'a [bool]),
    ) -> Result<Run<'a>, String> {
        let on = |m: usize| present.get(m).copied().unwrap_or(false);
        let frames_of = |e: &AssemblyEdge| {
            let c = design.connectors.get(e.connector)?;
            Some((
                world_interface_frame(design, graph, now, c.a, e.a)?,
                world_interface_frame(design, graph, now, c.b, e.b)?,
            ))
        };
        // Where a carriage sits on its path: the solver's coordinate, or (a joint that closed a
        // loop has none of its own) as far along as one that does.
        let coord = |j: usize| now.coords.get(j).and_then(|q| q.first().copied());
        let seat = |e: &AssemblyEdge, j: usize| {
            let (wa, wb) = frames_of(e)?;
            let guesses = [coord(j), coord(joint)].into_iter().flatten();
            let guesses = guesses.chain(crate::path_rail::range_grid(design, j));
            path_rail(design, j)?.coordinate_on(&wa.inverse().compose(&wb), guesses)
        };
        let (Some(frames), Some(u_b)) = (frames_of(edge), seat(edge, joint)) else {
            return Err("its place on the path could not be read".into());
        };
        let on_track = lead == edge.a;
        let mut sides: Vec<Side> = out
            .iter()
            .map(|&leaves| {
                if leaves == on_track {
                    Side::Track
                } else {
                    Side::Carriage
                }
            })
            .collect();
        let mut pinions: Vec<Rolled> = Vec::new();
        for (drive, sign) in crate::mechanism::rack_signs(design, graph) {
            let d = &design.rack_drives[drive];
            let rail = edge_of(design, graph, d.rail_joint);
            let pivot = edge_of(design, graph, d.pivot_joint);
            let (Some(rail), Some(pivot)) = (rail, pivot) else {
                continue;
            };
            let (post, pinion) = if d.pinion_is_hub {
                (pivot.a, pivot.b)
            } else {
                (pivot.b, pivot.a)
            };
            // (Without its post, or with the post left behind by its carriage, it is turned by
            // nothing and stands where it is, like any part whose holder is out.)
            if out[rail.a] == out[rail.b]
                || out[post] != out[rail.b]
                || out[pinion] != out[post]
                || ![rail.a, rail.b, post, pinion].map(on)[..]
                    .iter()
                    .all(|x| *x)
            {
                continue;
            }
            let body = joined(graph, pinion, &|k| on(k) && out[k] == out[pinion], &|e| {
                !std::ptr::eq(e, pivot)
            });
            let tied = body[post]
                || graph.edges.iter().any(|e| {
                    on(e.a) && on(e.b) && out[e.a] != out[e.b] && (body[e.a] || body[e.b])
                })
                || pinions
                    .iter()
                    .any(|p| p.body[post] || body[p.post] || body[p.pinion]);
            if tied {
                return Err(format!(
                    "it rolls the pinion #{pinion}, and what that turns is tied back to the parts \
                     that stand still"
                ));
            }
            let (Some((axis, _)), Some(at)) = (frames_of(pivot), seat(rail, d.rail_joint)) else {
                return Err(format!("the pinion #{pinion} it rolls could not be placed"));
            };
            for (side, _) in sides.iter_mut().zip(&body).filter(|(_, b)| **b) {
                *side = if d.rail_joint == joint {
                    Side::Pinion {
                        drive,
                        axis,
                        on_track: out[post] == on_track,
                    }
                } else {
                    Side::Loose
                };
            }
            pinions.push(Rolled {
                drive,
                sign,
                edge: rail,
                joint: d.rail_joint,
                u_b: at,
                pivot,
                axis: axis.trans,
                post,
                pinion,
                body,
            });
        }
        Ok(Run {
            design,
            graph,
            now,
            edge,
            joint,
            lead,
            out,
            u_b,
            frames,
            sides,
            pinions,
        })
    }

    /// Whether member `k` moves on the run: what leaves, a pinion it rolls and what hangs on that.
    fn moves(&self, k: usize) -> bool {
        self.out[k] || self.pinions.iter().any(|p| p.body[k])
    }

    /// The run as the sweeps read it, for `f`.
    fn seen<R>(
        &self,
        solved: &SolveResult,
        hardware: &[Fastener],
        f: impl FnOnce(RunView) -> R,
    ) -> R {
        let turning: Vec<_> = (0..self.out.len())
            .map(|k| self.pinions.iter().find(|p| p.body[k]).map(|p| p.axis))
            .collect();
        f(RunView::Leaving(&Leaving {
            base: &solved.placements,
            now: &self.now.placements,
            pose: &|u| self.pose(u),
            frames: self.frames,
            sides: &self.sides,
            turning: &turning,
            hardware,
        }))
    }

    /// Where the member across `edge` from `from` (placed as in `p`) is with joint `j` at `v`.
    fn across(
        &self,
        p: &[Option<Transform>],
        edge: &AssemblyEdge,
        from: usize,
        (j, v): (usize, f64),
    ) -> Option<Transform> {
        let conn = self.design.connectors.get(edge.connector)?;
        let mut coords = vec![Vec::new(); self.design.mech_joints.len()];
        *coords.get_mut(j)? = vec![v];
        let rel = located_relative(self.design, self.graph, edge, from, conn, &coords)?;
        Some(p.get(from).copied().flatten()?.compose(&rel)).filter(Transform::is_finite)
    }

    /// Every member's placement with the leaving part at coordinate `u`.
    fn pose(&self, u: f64) -> Option<Vec<Option<Transform>>> {
        let still = if self.lead == self.edge.a {
            self.edge.b
        } else {
            self.edge.a
        };
        let now = &self.now.placements;
        let lead = self.across(now, self.edge, still, (self.joint, u))?;
        let run = lead.compose(&self.now.placement(self.lead)?.inverse());
        let mut p = now.clone();
        for (t, _) in p.iter_mut().zip(self.out).filter(|(_, out)| **out) {
            *t = t.map(|t| run.compose(&t));
        }
        *p.get_mut(self.lead)? = Some(lead);
        for r in &self.pinions {
            let rail = path_rail(self.design, r.joint)?;
            // Along another `rail_along` than the run's: read off where the part is.
            let at = if r.joint == self.joint {
                u
            } else {
                let c = self.design.connectors.get(r.edge.connector)?;
                let frame = |iface: usize, m: usize| {
                    let shape = self.graph.parts.get(m)?.shape;
                    let f = crate::assembly::interface_member_frame(self.design, iface, shape);
                    Some(p.get(m).copied().flatten()?.compose(&f.ok()??))
                };
                let (wa, wb) = (frame(c.a, r.edge.a)?, frame(c.b, r.edge.b)?);
                rail.coordinate_on(&wa.inverse().compose(&wb), [r.u_b + (u - self.u_b)])?
            };
            let d = self.design.rack_drives.get(r.drive)?;
            let turn = (d.pivot_joint, d.turn(rail, at, r.sign));
            let pinion = self.across(&p, r.pivot, r.post, turn)?;
            let turned = pinion.compose(&self.now.placement(r.pinion)?.inverse());
            for ((t, now), _) in p.iter_mut().zip(now).zip(&r.body).filter(|(_, b)| **b) {
                *t = now.map(|now| turned.compose(&now));
            }
        }
        Some(p)
    }
}

/// The members joined to `from` through members that are `on`, by the edges that `count`.
fn joined(
    graph: &AssemblyGraph,
    from: usize,
    on: &dyn Fn(usize) -> bool,
    count: &dyn Fn(&AssemblyEdge) -> bool,
) -> Vec<bool> {
    let mut joined = vec![false; graph.parts.len()];
    let mut stack = vec![from];
    while let Some(m) = stack.pop() {
        if !on(m) || std::mem::replace(&mut joined[m], true) {
            continue;
        }
        for e in graph.edges.iter().filter(|e| count(e)) {
            if e.a == m {
                stack.push(e.b);
            } else if e.b == m {
                stack.push(e.a);
            }
        }
    }
    joined
}

/// Where the `movers` (one side of `rail_along` joint `joint` with what goes with it, as `view`
/// sees it move past the other), run out past the path's end `u_end` toward `dir`
/// (`±1`), are FREE: the first coordinate
/// from `u_out` on where the box of each is clear (by [`CLEAR_MM`]) of the box of every one of
/// the `others`. No part can hold or obstruct a body whose box is apart from it, so a carriage
/// there has left its guide whatever the guide does past the path's end. (A mover that turns on
/// the way is boxed whichever way it is turned; the hardware is boxed with its owner.) Past the end the
/// carriage's frame runs straight on along the end tangent: a mover's box only translates, along
/// the direction the poses at `u_end` and `u_out` show; each other box it meets is overlapped
/// over one interval of that run, and the free coordinate is the first point outside all of
/// them. The pose there is then solved and the boxes checked apart. `Err` why that could not be
/// shown (a box not measured, a pose not solved, a run past the end that is no straight
/// translation, the boxes not apart). The run-off proof ([`crate::retention`]) ends its search
/// for a stop there too.
pub(crate) fn run_clear(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    joint: usize,
    view: RunView,
    (movers, others): (&[usize], &[usize]),
    (u_end, u_out, dir): (f64, f64, f64),
) -> Result<f64, String> {
    let shown = |u: f64| crate::mechanism::shown_value(design, joint, u);
    let lowered = crate::geom::lower_with_placements_with_warnings(design, backend)
        .map_err(|_| "the geometry could not be built".to_string())?;
    let base = view.base(design, graph).placements;
    // The movers first, then the others, each with its hardware.
    let bodies_of = |members: &[usize]| -> Vec<(usize, Option<Handle>)> {
        let own = members.iter().map(|&k| {
            let part = graph.parts.get(k);
            (
                k,
                part.and_then(|p| crate::geom::placement_of(&lowered.placements, p.shape)),
            )
        });
        let hardware = view
            .hardware()
            .iter()
            .filter(|h| members.contains(&h.owner));
        own.chain(hardware.map(|h| (h.owner, Some(h.handle))))
            .collect()
    };
    let mut bodies = bodies_of(movers);
    let moving = bodies.len();
    bodies.extend(bodies_of(others));
    // Each one's box in its member's own frame, and how far it reaches past that whichever way it
    // is turned: a mover that turns is the point it turns about and all round it.
    let mut local: Vec<(BBox, f64)> = Vec::with_capacity(bodies.len());
    for (i, &(k, h)) in bodies.iter().enumerate() {
        let b = h
            .and_then(|h| backend.measure_bbox(h).ok())
            .zip(base.get(k).copied().flatten())
            .map(|(b, p)| crate::motion_check::moved_box(&b, &p.inverse()));
        let b = b.ok_or_else(|| format!("part #{k} could not be measured"))?;
        local.push(match view.turns_about(k).filter(|_| i < moving) {
            Some(c) => {
                let far = |i: usize| (b.min[i] - c[i]).abs().max((b.max[i] - c[i]).abs());
                (BBox { min: c, max: c }, far(0).hypot(far(1)).hypot(far(2)))
            }
            None => (b, 0.0),
        });
    }
    // Every body's world box with the carriage at coordinate `u`.
    let boxes_at = |u: f64| -> Result<Vec<BBox>, String> {
        view.pose(design, graph, &base, (joint, u))
            .and_then(|p| {
                bodies
                    .iter()
                    .zip(&local)
                    .map(|(&(k, _), (b, r))| {
                        let t = p.get(k).copied().flatten()?;
                        let b = crate::motion_check::moved_box(b, &t);
                        Some(BBox {
                            min: b.min.map(|x| x - r),
                            max: b.max.map(|x| x + r),
                        })
                    })
                    .collect::<Option<Vec<BBox>>>()
            })
            .ok_or_else(|| format!("the mechanism could not be posed at s = {:.4}mm", shown(u)))
    };
    let at_end = boxes_at(u_end)?;
    let at_out = boxes_at(u_out)?;
    // Each mover's box moves by `w` per mm of its run past the end.
    let run = (u_out - u_end).abs();
    // The stretches of the run (mm past `u_out`) over which a mover's box overlaps another's
    // (grown by the gap): an interval each, the intersection of the three axes' own.
    let mut over: Vec<(f64, f64)> = Vec::new();
    let (out_movers, out_others) = at_out.split_at(moving);
    for (end, b) in at_end.iter().zip(out_movers) {
        let w: [f64; 3] =
            std::array::from_fn(|i| (b.min[i] + b.max[i] - end.min[i] - end.max[i]) / (2.0 * run));
        let speed = w.iter().map(|x| x * x).sum::<f64>().sqrt();
        let rigid =
            (0..3).all(|i| ((b.max[i] - b.min[i]) - (end.max[i] - end.min[i])).abs() <= 1e-6);
        if !(run > 0.0 && speed.is_finite() && (speed - 1.0).abs() <= 1e-3 && rigid) {
            return Err(format!(
                "its run past the path's end at s = {:.4}mm is no straight translation",
                shown(u_end)
            ));
        }
        for c in out_others {
            let (mut enter, mut leave) = (0.0_f64, f64::INFINITY);
            for i in 0..3 {
                // Overlapping on axis `i` while `lo < x·w_i < hi`.
                let lo = c.min[i] - CLEAR_MM - b.max[i];
                let hi = c.max[i] + CLEAR_MM - b.min[i];
                if w[i].abs() <= 1e-9 {
                    if !(lo < 0.0 && 0.0 < hi) {
                        leave = f64::NEG_INFINITY;
                    }
                } else {
                    let (p, q) = (lo / w[i], hi / w[i]);
                    enter = enter.max(p.min(q));
                    leave = leave.min(p.max(q));
                }
            }
            if enter < leave {
                over.push((enter, leave));
            }
        }
    }
    over.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    // The first point of the run outside every interval.
    let mut x = 0.0_f64;
    for &(enter, leave) in &over {
        if enter > x {
            break;
        }
        x = x.max(leave);
    }
    if !x.is_finite() {
        return Err("its box is never clear of the other parts' boxes".into());
    }
    let u_free = u_out + dir * x;
    // Checked at its pose.
    let at = boxes_at(u_free)?;
    let apart = |a: &BBox, c: &BBox| (0..3).any(|i| a.min[i] > c.max[i] || c.min[i] > a.max[i]);
    let (free, still) = at.split_at(moving);
    if let Some(k) = still.iter().position(|c| free.iter().any(|b| !apart(b, c))) {
        return Err(format!(
            "at s = {:.4}mm, past the path's end, its box still meets part #{}'s",
            shown(u_free),
            bodies[moving + k].0
        ));
    }
    Ok(u_free)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::build_graph;
    use crate::insertion::Maneuver;

    fn design_of(src: &str) -> Design {
        let r = crate::pipeline::compile(src);
        assert!(r.accepted(), "{:#?}", r.diagnostics);
        r.design.expect("a design")
    }

    fn close(a: &Transform, b: &Transform) -> bool {
        let off = a.inverse().compose(b);
        off.distance_from_origin() < 1e-6 && off.axis_angle().is_some_and(|(_, t)| t < 1e-6)
    }

    #[test]
    fn a_run_carries_what_is_on_the_leaving_part_along() {
        // Value: protects=the poses and the bound a loaded carriage is threaded on: what it carries
        // goes with it, and the pinion on it rolls on the standing rack with what is fixed to it, on
        // the whole way out and past the path's end; fails_when=a carried part stays behind, the
        // pinion turns about where its post was before the run, or a point of two parts of the unit
        // moves further past the other than their interval is certified for; why_new=only one part
        // ever left; seam=Run; no_claim=the clearance of the run
        // (The carriage #1 leaves the track #0 with the pinion #2 on it, a flag #3 on that.)
        let d = design_of(
            &crate::motion_check::MACHINE.replace("ORDER", "track, carriage, pinion, flag"),
        );
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let edge = g
            .edges
            .iter()
            .find(|e| (e.a, e.b) == (0, 1))
            .expect("the rail_along");
        let (all, group) = ([true; 4], [false, true, true, true]);
        let run = Run::new(&d, &g, &solved, &all, (edge, 0), (1, &group)).expect("a run");
        for u in [-70.0, -40.0, -7.5, 0.0, 13.0, 110.0] {
            let got = run.pose(u).expect("a pose");
            let sol = crate::mechanism::solve_pose(&d, &g, &[(0, 0, u)]);
            assert!(sol.converged);
            let (want, _) = crate::assembly::walk_with(&d, &g, &sol.coords);
            for (k, (a, b)) in got.iter().zip(&want.placements).enumerate() {
                let (a, b) = (a.expect("placed"), b.expect("placed"));
                assert!(close(&a, &b), "#{k} at {u}: {a:?} for {b:?}");
            }
        }
        let bounded = |run: &Run, what: &str| {
            run.seen(&solved, &[], |view| {
                let RunView::Leaving(leaving) = view else {
                    unreachable!("a run")
                };
                crate::motion_check::a_run_is_bounded(&d, leaving, (-70.0, 110.0), what);
            })
        };
        bounded(&run, "the carriage");
        // The pinion left behind while its post leaves: nothing turns it.
        let alone = [false, true, false, false];
        let run = Run::new(&d, &g, &solved, &all, (edge, 0), (1, &alone)).expect("a run");
        let p = run.pose(-40.0).expect("a pose");
        assert_eq!(p[2..], solved.placements[2..]);
        // What the pinion turns is held to the carriage as well (a gear train): not posed.
        let glue = *g
            .edges
            .iter()
            .find(|e| (e.a, e.b) == (2, 3))
            .expect("the flag's glue");
        let mut tied = build_graph(&d);
        tied.edges.push(AssemblyEdge { a: 1, ..glue });
        let rail = tied
            .edges
            .iter()
            .find(|e| (e.a, e.b) == (0, 1))
            .expect("the rail_along");
        let why = Run::new(&d, &tied, &solved, &all, (rail, 0), (1, &group)).err();
        assert!(why.is_some_and(|w| w.contains("tied back")));
    }

    /// A track with a carriage on it (`rail_along` #0), a second pair of the same on that (#1), and
    /// a plate; `MORE` joins them further.
    const PAIR: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let at = rotate(m, 0, 1, 0, 90deg);
    let low = point_path([(0mm,0mm,0mm),(60mm,0mm,0mm)],(0,0,1));
    let high = point_path([(0mm,0mm,20mm),(60mm,0mm,20mm)],(0,0,1));
    let track = move(box(60mm, 10mm, 2mm), 0mm, -5mm, -4mm);
    let carriage = move(box(10mm, 10mm, 4mm), 25mm, -5mm, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, on_path(m, low, 30mm)), low, 20mm, 40mm);
    let upper = move(box(60mm, 10mm, 2mm), 0mm, -5mm, 16mm);
    let rider = move(box(10mm, 10mm, 4mm), 25mm, -5mm, 20mm);
    rail_along(upper, provide(rider.rail, Seat { d: 1mm }, on_path(m, high, 30mm)), high, 20mm, 40mm);
    let plate = move(box(4mm, 4mm, 4mm), 28mm, -2mm, 4mm);
    let a = move(m, 30mm, 0mm, 4mm);
    let b = move(m, 30mm, 0mm, 16mm);
    let c = move(m, 2mm, 0mm, -2mm);
    pivot(provide(carriage.a, Seat { d: 1mm }, a), provide(plate.a, Seat { d: 1.2mm }, a));
    MORE
    emit assembly(track, carriage, plate, upper, rider);
}
"#;

    #[test]
    fn what_leaves_with_a_carriage_is_all_that_would_be_left_hanging_on_it() {
        // Value: protects=which parts are threaded as one: all that hangs on the leaving part by any
        // connector, a carriage riding on it included, and none where it is held to the standing
        // side; fails_when=a part is left hanging in the air (swept as if it stood), or a unit
        // glued to the base is threaded off it; why_new=only a bare part was ever threaded;
        // seam=leaving
        let group = |more: &str, present: [bool; 5], (m, other): (usize, usize), loaded: bool| {
            let d = design_of(&PAIR.replace("MORE", more));
            let g = build_graph(&d);
            leaving(&d, &g, &|k| present[k], 0, (m, other), loaded)
        };
        let all = [true; 5];
        const ON: &str =
            "glue(provide(plate.b, Seat { d: 1mm }, a), provide(upper.b, Seat { d: 1mm }, b));";
        // The plate turns on the carriage: it is no bare one, and takes the plate along.
        assert_eq!(group("", all, (1, 0), false), None);
        let with_the_plate = Some(vec![false, true, true, false, false]);
        assert_eq!(group("", all, (1, 0), true), with_the_plate);
        // Bare once the plate is out.
        let bare = Some(vec![false, true, false, false, false]);
        let out = [true, true, false, true, true];
        assert_eq!(group("", out, (1, 0), false), bare);
        assert_eq!(group("", out, (1, 0), true), None);
        // The upper track on the plate, its own carriage on that: they come along. The upper track
        // leaves that one with all it stands on, off the first track as well.
        let on = ON.replace("a), provide(upper", "b), provide(upper");
        let the_lot = Some(vec![false, true, true, true, true]);
        assert_eq!(group(&on, all, (1, 0), true), the_lot);
        assert_eq!(
            group(&on, all, (4, 3), false),
            Some(vec![false, false, false, false, true])
        );
        assert_eq!(
            group(&on, all, (3, 4), true),
            Some(vec![false, true, true, true, false])
        );
        // Glued to the track as well: held.
        let tied = format!("{on} glue(provide(track.c, Seat {{ d: 1mm }}, c), provide(upper.c, Seat {{ d: 1mm }}, c));");
        for (m, other) in [(1, 0), (3, 4)] {
            assert_eq!(group(&tied, all, (m, other), true), None, "#{m}");
        }
    }

    #[test]
    fn a_run_moves_what_leaves_and_the_pinion_it_rolls_and_nothing_else() {
        // Value: protects=the poses a threading is certified on: the leaving track goes where the
        // mechanism's solver has it relative to its carriage, its rack rolls the pinion there with
        // what is fixed to it, and every other part stays where it stands, moved aside by an
        // earlier maneuver or not; fails_when=a part standing displaced is certified against at
        // its old place, the pinion stands still under the moving rack, or a carriage that was
        // itself moved off its path is run along it; why_new=the poses came from the solver, which
        // knows neither what is out nor what was moved; seam=Run; no_claim=the clearance of the run
        // (The track #1 leaves the carriage #0 with the pinion #2 on it, a flag #3 on that.)
        let d = design_of(
            &crate::motion_check::MACHINE.replace("ORDER", "carriage, track, pinion, flag"),
        );
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let edge = g
            .edges
            .iter()
            .find(|e| (e.a, e.b) == (1, 0))
            .expect("the rail_along");
        let all = [true; 4];
        const ONE: [bool; 4] = [false, true, false, false];
        let run = Run::new(&d, &g, &solved, &all, (edge, 0), (1, &ONE)).expect("a run");
        for u in [-40.0, -7.5, 0.0, 13.0, 90.0] {
            let got = run.pose(u).expect("a pose");
            let sol = crate::mechanism::solve_pose(&d, &g, &[(0, 0, u)]);
            assert!(sol.converged);
            let (want, _) = crate::assembly::walk_with(&d, &g, &sol.coords);
            let want = crate::motion_check::seen_from(0, &solved.placements, want.placements)
                .expect("the carriage is placed");
            for (k, (a, b)) in got.iter().zip(&want).enumerate() {
                let (a, b) = (a.expect("placed"), b.expect("placed"));
                assert!(close(&a, &b), "#{k} at {u}: {a:?} for {b:?}");
            }
        }
        // The flag's own holder out: it stands where it is, moved aside or not.
        let lift = Maneuver {
            members: vec![3],
            axis: [0.0, 0.0, 1.0],
            distance: 5.0,
            ..Maneuver::default()
        };
        let now = moved_aside(&solved, std::slice::from_ref(&lift));
        let run = Run::new(
            &d,
            &g,
            &now,
            &[true, true, false, true],
            (edge, 0),
            (1, &ONE),
        )
        .expect("a run");
        let p = run.pose(30.0).expect("a pose");
        let lifted =
            Transform::translation(0.0, 0.0, 5.0).compose(&solved.placement(3).expect("placed"));
        assert!(close(&p[3].expect("placed"), &lifted));
        assert_eq!(p[0], solved.placement(0));
        assert!(!close(
            &p[1].expect("placed"),
            &solved.placement(1).expect("placed")
        ));
        // What the pinion turns is held to the standing carriage as well: neither may be posed.
        let glue = *g
            .edges
            .iter()
            .find(|e| (e.a, e.b) == (2, 3))
            .expect("the flag's glue");
        let mut tied = build_graph(&d);
        tied.edges.push(AssemblyEdge { a: 0, ..glue });
        let rail = tied.edges.iter().find(|e| (e.a, e.b) == (1, 0));
        let why = Run::new(
            &d,
            &tied,
            &solved,
            &all,
            (rail.expect("the rail_along"), 0),
            (1, &ONE),
        )
        .err()
        .expect("no run");
        assert!(why.contains("tied back"), "{why}");
        // The track lifted off its carriage is on no path of it.
        let off = Maneuver {
            members: vec![1],
            ..lift
        };
        let now = moved_aside(&solved, &[off]);
        let why = Run::new(&d, &g, &now, &all, (edge, 0), (1, &ONE))
            .err()
            .expect("no run");
        assert!(why.contains("could not be read"), "{why}");
    }
}
