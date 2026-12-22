//! THREADING a `rail_along` carriage in from an open end of its path: a carriage captured
//! in its guide (a round tenon in a keyhole groove) cannot leave it along any straight mate
//! axis, only along the path. When the straight search is stuck, a carriage whose only
//! present connector is its `rail_along` (everything it carries already out) is driven
//! along its path from its pose to an open end of the path and on, straight along the end
//! tangent, until it is FREE: its box clear of the box of every other part still present
//! ([`run_clear`] — a guide may run on past the path's end, the path a stretch of a longer
//! guide, and hold it there; a run that only stops being obstructed proves nothing). The run
//! is certified like the motion check certifies a sweep
//! ([`crate::motion_check::travel_clearance`]: refined samples, every interval certified,
//! contacts split at their plane), against every part still present. A run whose free end
//! cannot be shown is not certified (INDETERMINATE), never threaded. A collision while the
//! carriage's frame is still on the path blocks that end for good; one only past the path's end
//! blocks nothing but the straight run on from there — a guide may end in a loading pocket the
//! carriage is lifted out of — and decides nothing (INDETERMINATE). The nearer end is tried
//! first. Mounting reverses it: the carriage is threaded onto the track at that end and run
//! along the path to its seat.
//!
//! A TRACK that hangs on its carriage alone (the carriage fixed to the base, everything the track
//! carries already out) leaves it the same way: the same run, seen from the carriage — the
//! coordinate is still the carriage's, so the end it leaves by is the path's end the carriage
//! comes out of. Mounting threads the track over the carriage, that end first. Every carriage is
//! tried before any track.
//!
//! Only the part that leaves moves, and what its travel turns (a pinion on the carriage rolls on
//! the track's rack): a part still in whose holder is out stands where it is, wherever the
//! design's own connectors would carry it.
//!
//! Deterministic (edge order, a fixed end order) and bounded (the sweep's sample caps).

use crate::assembly::{AssemblyGraph, SolveResult};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend};
use crate::ir::{ConnectorKind, Design, MechKind};
use crate::motion_check::RunView;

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
    /// This member can be threaded out (in, when mounting).
    Out(usize, Threading),
    /// No carriage could be certified out; why one could not be decided.
    Unsure(String),
    /// No carriage can come out along its path.
    No,
}

/// The first part that can leave along a `rail_along`'s path with the `present` members: its
/// `rail_along` its only present connector, an open path, the nearer end first. The carriages
/// (in edge order), then the tracks.
pub(super) fn thread_out(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    present: &[bool],
) -> Thread {
    let on = |m: usize| present.get(m).copied().unwrap_or(false);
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
        if m == 0 || !on(m) || !on(other) {
            continue;
        }
        // Everything it carries is out already: no other present connector.
        let alone = graph
            .edges
            .iter()
            .all(|o| std::ptr::eq(o, e) || !((o.a == m && on(o.b)) || (o.b == m && on(o.a))));
        if !alone {
            continue;
        }
        let (who, how, from) = if takes_track {
            (
                format!("the track #{m}"),
                format!("over its carriage #{other} along its path"),
                "its carriage",
            )
        } else {
            (
                format!("the carriage #{m}"),
                "along its path".to_string(),
                "its guide",
            )
        };
        let Some(MechKind::PathRail { rail }) = design.mech_joints.get(joint).map(|j| j.kind)
        else {
            continue;
        };
        let Some(spec) = design.path_rails.get(rail) else {
            continue;
        };
        if spec.closed() {
            continue;
        }
        let u_b = solved
            .coords
            .get(joint)
            .and_then(|q| q.first().copied())
            .unwrap_or(0.0);
        let s_b = spec.shown(u_b);
        let len = spec.length();
        // The part's own reach: far enough past the end to be clear of the other side.
        let reach = match crate::geom::lower_with_placements_with_warnings(design, backend) {
            Ok(l) => graph
                .parts
                .get(m)
                .and_then(|p| crate::geom::placement_of(&l.placements, p.shape))
                .and_then(|h| backend.measure_bbox(h).ok())
                .map(|b| {
                    (0..3)
                        .map(|i| (b.max[i] - b.min[i]).powi(2))
                        .sum::<f64>()
                        .sqrt()
                }),
            Err(_) => None,
        };
        let Some(reach) = reach else {
            unsure = Some(format!("{who} could not be measured"));
            continue;
        };
        let mut ends = [(0.0, -1.0), (len, 1.0)];
        if len - s_b < s_b {
            ends.swap(0, 1);
        }
        let mut mine = present.to_vec();
        if let Some(x) = mine.get_mut(m) {
            *x = true;
        }
        let others: Vec<usize> = (0..graph.parts.len())
            .filter(|&k| k != m && on(k))
            .collect();
        // What nothing still in holds to the other side does not move with either.
        let joined = joined_without(graph, present, other, m);
        let parked: Vec<usize> = others.iter().copied().filter(|&k| !joined[k]).collect();
        let view = RunView {
            still: other,
            parked: &parked,
        };
        for (entry, dir) in ends {
            let u_end = entry - spec.home;
            // On past the end until it is free of every other present part (its guide too).
            let u_out = match run_clear(
                design,
                graph,
                backend,
                joint,
                view,
                (&[m], &others),
                (u_end, u_end + dir * (reach + 2.0), dir),
            ) {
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
            let mut run = |to: f64| {
                crate::motion_check::travel_clearance(
                    design,
                    graph,
                    backend,
                    joint,
                    (u_b, to),
                    view,
                    &mine,
                    &|_, _| true,
                )
            };
            let r = run(u_out);
            match r.status {
                Status::Pass => {
                    return Thread::Out(
                        m,
                        Threading {
                            connector: e.connector,
                            track: e.a,
                            entry,
                            seat: s_b,
                            samples: r.samples,
                        },
                    )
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
                    let first = r
                        .pairs
                        .iter()
                        .filter(|p| p.status == Status::Fail)
                        .filter_map(|p| Some((dir * (p.at? - entry), p)))
                        .min_by(|a, b| a.0.total_cmp(&b.0));
                    let Some((past, hit)) = first.filter(|(past, _)| *past > 1e-9) else {
                        continue;
                    };
                    let on_path = ((u_b - u_end).abs() > 1e-9).then(|| run(u_end));
                    let shown_to_the_end = match on_path.map(|r| r.status) {
                        Some(Status::Fail) => continue,
                        Some(Status::Indeterminate) => false,
                        Some(Status::Pass) | None => true,
                    };
                    let into = if hit.a == m { hit.b } else { hit.a };
                    unsure.get_or_insert_with(|| {
                        format!(
                            "{who}, run out {how} at s = {entry:.4}mm, {} and straight on from \
                             there runs into part #{into} {past:.4}mm past the path's end; another \
                             way out from there (a loading pocket) is not searched",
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
    }
    match unsure {
        Some(why) => Thread::Unsure(why),
        None => Thread::No,
    }
}

/// The members joined to `from` by the connectors between `present` members other than `out`.
fn joined_without(graph: &AssemblyGraph, present: &[bool], from: usize, out: usize) -> Vec<bool> {
    let on = |m: usize| m != out && present.get(m).copied().unwrap_or(false);
    let mut joined = vec![false; graph.parts.len()];
    let mut stack = vec![from];
    while let Some(m) = stack.pop() {
        if !on(m) || std::mem::replace(&mut joined[m], true) {
            continue;
        }
        for e in &graph.edges {
            if e.a == m {
                stack.push(e.b);
            } else if e.b == m {
                stack.push(e.a);
            }
        }
    }
    joined
}

/// Where the `movers` (one side of `rail_along` joint `joint` with what is rigidly fixed to it,
/// as `view` sees it move past the other), run out past the path's end `u_end` toward `dir`
/// (`±1`), are FREE: the first coordinate
/// from `u_out` on where the box of each is clear (by [`CLEAR_MM`]) of the box of every one of
/// the `others`. No part can hold or obstruct a body whose box is apart from it, so a carriage
/// there has left its guide whatever the guide does past the path's end. Past the end the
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
    let base_sol = crate::mechanism::solve_pose(design, graph, &[]);
    let (base, _) = crate::assembly::walk_with(design, graph, &base_sol.coords);
    // The movers first, then the others; each one's box in its own frame.
    let members: Vec<usize> = movers.iter().chain(others).copied().collect();
    let mut local: Vec<BBox> = Vec::with_capacity(members.len());
    for &k in &members {
        let b = graph
            .parts
            .get(k)
            .and_then(|p| crate::geom::placement_of(&lowered.placements, p.shape))
            .and_then(|h| backend.measure_bbox(h).ok())
            .zip(base.placement(k))
            .map(|(b, p)| crate::motion_check::moved_box(&b, &p.inverse()));
        local.push(b.ok_or_else(|| format!("part #{k} could not be measured"))?);
    }
    // Every member's world box with the carriage at coordinate `u`.
    let boxes_at = |u: f64| -> Result<Vec<BBox>, String> {
        let sol = crate::mechanism::solve_pose(design, graph, &[(joint, 0, u)]);
        let (placed, _) = crate::assembly::walk_with(design, graph, &sol.coords);
        sol.converged
            .then(|| {
                let seen = view.see(&base.placements, placed.placements)?;
                members
                    .iter()
                    .zip(&local)
                    .map(|(&k, b)| {
                        seen.get(k)
                            .copied()
                            .flatten()
                            .map(|t| crate::motion_check::moved_box(b, &t))
                    })
                    .collect::<Option<Vec<BBox>>>()
            })
            .flatten()
            .ok_or_else(|| format!("the mechanism could not be posed at s = {:.4}mm", shown(u)))
    };
    let at_end = boxes_at(u_end)?;
    let at_out = boxes_at(u_out)?;
    // Each mover's box moves by `w` per mm of its run past the end.
    let run = (u_out - u_end).abs();
    // The stretches of the run (mm past `u_out`) over which a mover's box overlaps another's
    // (grown by the gap): an interval each, the intersection of the three axes' own.
    let mut over: Vec<(f64, f64)> = Vec::new();
    let (out_movers, out_others) = at_out.split_at(movers.len());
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
    let (free, still) = at.split_at(movers.len());
    if let Some(k) = still.iter().position(|c| free.iter().any(|b| !apart(b, c))) {
        return Err(format!(
            "at s = {:.4}mm, past the path's end, its box still meets part #{}'s",
            shown(u_free),
            others[k]
        ));
    }
    Ok(u_free)
}
