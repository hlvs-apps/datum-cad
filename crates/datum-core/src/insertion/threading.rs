//! THREADING a `rail_along` carriage in from an open end of its path: a carriage captured
//! in its guide (a round tenon in a keyhole groove) cannot leave it along any straight mate
//! axis, only along the path. When the straight search is stuck, a carriage whose only
//! present connector is its `rail_along` (everything it carries already out) is driven
//! along its path from its pose to an open end of the path and on, straight along the end
//! tangent, until it is clear of the track — certified like the motion check certifies a
//! sweep ([`crate::motion_check::travel_clearance`]: refined samples, every interval
//! certified, contacts split at their plane), against every part still present. The nearer
//! end is tried first. Mounting reverses it: the carriage is threaded onto the track at that
//! end and run along the path to its seat.
//!
//! Deterministic (edge order, a fixed end order) and bounded (the sweep's sample caps).

use crate::assembly::{AssemblyGraph, SolveResult};
use crate::discharge::Status;
use crate::geom::GeometryBackend;
use crate::ir::{ConnectorKind, Design, MechKind};

/// How a carriage goes in along its path (see the module docs).
#[derive(Clone, Debug, PartialEq)]
pub struct Threading {
    /// The `rail_along` connector.
    pub connector: usize,
    /// The track's member.
    pub track: usize,
    /// The arc length of the path's end it goes in at (`0` or the path's length, mm).
    pub entry: f64,
    /// The arc length it runs to (its seat in the mounted pose, mm).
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

/// The first carriage (in edge order) that can leave along its path with the `present`
/// members: its `rail_along` its only present connector, an open path, the nearer end first.
pub(super) fn thread_out(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    present: &[bool],
) -> Thread {
    let on = |m: usize| present.get(m).copied().unwrap_or(false);
    let mut unsure: Option<String> = None;
    for e in &graph.edges {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        let ConnectorKind::PathRail { joint } = conn.kind else {
            continue;
        };
        let (m, track) = (e.b, e.a);
        if m == 0 || !on(m) || !on(track) {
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
        // The carriage's own reach: far enough past the end to be clear of the guide.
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
            unsure = Some(format!("the carriage #{m} could not be measured"));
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
        for (entry, dir) in ends {
            let u_out = entry - spec.home + dir * (reach + 2.0);
            let r = crate::motion_check::travel_clearance(
                design,
                graph,
                backend,
                joint,
                (u_b, u_out),
                &mine,
                &|_, _| true,
            );
            match r.status {
                Status::Pass => {
                    return Thread::Out(
                        m,
                        Threading {
                            connector: e.connector,
                            track,
                            entry,
                            seat: s_b,
                            samples: r.samples,
                        },
                    )
                }
                Status::Indeterminate => {
                    unsure.get_or_insert_with(|| {
                        format!(
                            "the carriage #{m}'s run out along its path at s = {entry:.4}mm is not \
                             certified ({})",
                            r.worst.map(|p| p.detail).unwrap_or_default()
                        )
                    });
                }
                Status::Fail => {}
            }
        }
    }
    match unsure {
        Some(why) => Thread::Unsure(why),
        None => Thread::No,
    }
}
