//! THREADING a `rail_along` carriage in from an open end of its path: a carriage captured
//! in its guide (a round tenon in a keyhole groove) cannot leave it along any straight mate
//! axis, only along the path. When the straight search is stuck, a carriage that nothing
//! but its `rail_along` still holds (everything it carries already out) is driven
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
//! A part may ride SEVERAL `rail_along`s (a track over two shoes, a carriage between two
//! tracks): it is then driven along the path of each in turn. Round a bend they are not the same
//! run: past the path's end the frame of the first shoe to come out runs straight on while the
//! track still turns round the other. Whichever run is certified past everything else is a way
//! out; it is measured, not assumed, that the others let it go.
//!
//! Only the part that leaves moves, and what its travel turns (a pinion on the carriage rolls on
//! the track's rack): everything else still in stands where it is ([`RunView::Leaving`]). The
//! design's own solver is not asked: it still knows the connectors of the parts that are out,
//! and a loop one of them closed makes it move the wrong side. A part an earlier maneuver of the
//! search moved aside stands where that left it.
//!
//! Deterministic (edge order, a fixed end order) and bounded (the sweep's sample caps).

use crate::assembly::{
    located_relative, world_interface_frame, AssemblyEdge, AssemblyGraph, SolveResult, Transform,
};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::{ConnectorKind, Design, MechKind};
use crate::motion_check::{Leaving, RunView, Side};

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
    /// How far (mm) past the path's end at `entry`, straight on along its tangent, the threaded
    /// part is clear of everything that was in: where its way in begins.
    pub clear: f64,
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

/// The first part that can leave along a `rail_along`'s path with the `present` members: nothing
/// but `rail_along`s between it and them, an open path, the nearer end first. The carriages
/// (in edge order), then the tracks.
pub(super) fn thread_out(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    present: &[bool],
    fittings: &[(Vec<usize>, Handle)],
    maneuvers: &[super::Maneuver],
) -> Thread {
    let on = |m: usize| present.get(m).copied().unwrap_or(false);
    let now = moved_aside(solved, maneuvers);
    let aside = (0..graph.parts.len()).any(|k| on(k) && now.placement(k) != solved.placement(k));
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
        // Everything it carries is out already: nothing else holds it to a present part.
        let guided = graph.edges.iter().all(|o| {
            !((o.a == m && on(o.b)) || (o.b == m && on(o.a)))
                || design
                    .connectors
                    .get(o.connector)
                    .is_some_and(|c| matches!(c.kind, ConnectorKind::PathRail { .. }))
        });
        if !guided {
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
        let run = match Run::new(design, graph, &now, present, (e, joint), m) {
            Ok(run) => run,
            Err(why) => {
                unsure.get_or_insert_with(|| format!("{who}'s run out {how}: {why}"));
                continue;
            }
        };
        let u_b = run.u_b;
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
            unsure.get_or_insert_with(|| format!("{who} could not be measured"));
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
        let pose = |u: f64| run.pose(u);
        let leaving = Leaving {
            base: &solved.placements,
            now: &now.placements,
            pose: &pose,
            frames: run.frames,
            sides: &run.sides,
        };
        let view = RunView::Leaving(&leaving);
        // The hardware in goes where the member it is fixed to goes (the leaving part's own
        // is out before it).
        let standing: Vec<crate::motion_check::Fitting> = fittings
            .iter()
            .filter(|(owners, _)| !owners.contains(&m))
            .filter_map(|(owners, h)| Some((*owners.first()?, *h)))
            .collect();
        for (entry, dir) in ends {
            let u_end = entry - spec.home;
            // On past the end until it is free of every other present part (its guide too).
            let u_out = match run_clear(
                design,
                graph,
                backend,
                joint,
                view,
                (&[m], &others, &standing),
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
            let mut sweep = |to: f64| {
                crate::motion_check::travel_clearance(
                    design,
                    graph,
                    backend,
                    joint,
                    (u_b, to),
                    view,
                    (&mine, &standing),
                    // (What stands still keeps the place it was found clear in.)
                    &|a, b| run.moves(a) || run.moves(b),
                )
            };
            let r = sweep(u_out);
            match r.status {
                Status::Pass => {
                    return Thread::Out(
                        m,
                        Threading {
                            connector: e.connector,
                            track: e.a,
                            entry,
                            seat: s_b,
                            clear: (u_out - u_end).abs(),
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
                    // (Blocked for good, unless a part moved aside could make way again.)
                    let mut blocked = || {
                        if aside {
                            unsure.get_or_insert_with(|| {
                                format!(
                                    "{who} is blocked {how} at s = {entry:.4}mm with other parts \
                                     moved aside; whether they could make way is not searched"
                                )
                            });
                        }
                    };
                    let Some((past, hit)) = first.filter(|(past, _)| *past > 1e-9) else {
                        blocked();
                        continue;
                    };
                    let on_path = ((u_b - u_end).abs() > 1e-9).then(|| sweep(u_end));
                    let shown_to_the_end = match on_path.map(|r| r.status) {
                        Some(Status::Fail) => {
                            blocked();
                            continue;
                        }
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

/// The solved pose with every member moved as the `maneuvers` made so far moved it.
pub(crate) fn moved_aside(solved: &SolveResult, maneuvers: &[super::Maneuver]) -> SolveResult {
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

/// One part's run along the path of `rail_along` joint `joint` (`edge`), everything else still in
/// standing still but the pinions it rolls.
struct Run<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    /// Where every member stands before the run ([`moved_aside`]).
    now: &'a SolveResult,
    edge: &'a AssemblyEdge,
    joint: usize,
    /// The part that leaves.
    out: usize,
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
    /// Its pivot, and the member that holds it.
    pivot: &'a AssemblyEdge,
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
        out: usize,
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
        let on_track = out == edge.a;
        let mut sides: Vec<Side> = (0..graph.parts.len())
            .map(|k| {
                if (k == out) == on_track {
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
            // (Without its post it is held by nothing and stands where it is, like any part
            // whose holder is out.)
            if !(rail.a == out || rail.b == out)
                || ![rail.a, rail.b, post, pinion].map(on)[..]
                    .iter()
                    .all(|x| *x)
            {
                continue;
            }
            let body = joined_without(graph, present, pinion, out, pivot);
            let tied = body[post]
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
                        on_track: !on_track,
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
            out,
            u_b,
            frames,
            sides,
            pinions,
        })
    }

    /// Whether member `k` moves on the run: the leaving part, a pinion it rolls and what hangs
    /// on that.
    fn moves(&self, k: usize) -> bool {
        k == self.out || self.pinions.iter().any(|p| p.body[k])
    }

    /// Where the member across `edge` from `from` (which stands still) is with joint `j` at `v`.
    fn across(&self, edge: &AssemblyEdge, from: usize, j: usize, v: f64) -> Option<Transform> {
        let conn = self.design.connectors.get(edge.connector)?;
        let mut coords = vec![Vec::new(); self.design.mech_joints.len()];
        *coords.get_mut(j)? = vec![v];
        let rel = located_relative(self.design, self.graph, edge, from, conn, &coords)?;
        Some(self.now.placement(from)?.compose(&rel)).filter(Transform::is_finite)
    }

    /// Every member's placement with the leaving part at coordinate `u`.
    fn pose(&self, u: f64) -> Option<Vec<Option<Transform>>> {
        let still = if self.out == self.edge.a {
            self.edge.b
        } else {
            self.edge.a
        };
        let out = self.across(self.edge, still, self.joint, u)?;
        let mut p = self.now.placements.clone();
        *p.get_mut(self.out)? = Some(out);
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
            let now = self.across(r.pivot, r.post, d.pivot_joint, d.turn(rail, at, r.sign))?;
            let turned = now.compose(&self.now.placement(r.pinion)?.inverse());
            for (t, _) in p.iter_mut().zip(&r.body).filter(|(_, b)| **b) {
                *t = t.map(|t| turned.compose(&t));
            }
        }
        Some(p)
    }
}

/// The run of a [`Threading`] once more, as it was certified, for who shows it.
pub(crate) struct Replay<'a> {
    run: Run<'a>,
    /// The coordinate where the part is clear of everything, and the one of its seat.
    pub(crate) from: f64,
    pub(crate) to: f64,
}

impl<'a> Replay<'a> {
    /// `now`: where the members stand ([`moved_aside`]), those that are `present` with the
    /// threaded member `m`.
    pub(crate) fn new(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        now: &'a SolveResult,
        present: &[bool],
        (m, th): (usize, &Threading),
    ) -> Option<Self> {
        let edge = graph.edges.iter().find(|e| e.connector == th.connector)?;
        let joint = design.connectors.get(th.connector)?.kind.mech_joint()?;
        let run = Run::new(design, graph, now, present, (edge, joint), m).ok()?;
        let end = th.entry - path_rail(design, joint)?.home;
        Some(Replay {
            from: end + if th.entry > 0.0 { th.clear } else { -th.clear },
            to: run.u_b,
            run,
        })
    }

    /// What moves as one, each with a point it turns about: the threaded part, then each
    /// pinion it rolls with what hangs on that.
    pub(crate) fn movers(&self) -> Vec<(Vec<usize>, [f64; 3])> {
        let run = &self.run;
        let own = match run.out == run.edge.a {
            true => run.frames.0,
            false => run.frames.1,
        };
        let rolled = run.pinions.iter().map(|p| {
            let c = run.design.connectors.get(p.pivot.connector);
            let axis = c.and_then(|c| {
                world_interface_frame(run.design, run.graph, run.now, c.a, p.pivot.a)
            });
            let members = (0..p.body.len()).filter(|&k| p.body[k]).collect();
            (members, axis.unwrap_or(own).trans)
        });
        std::iter::once((vec![run.out], own.trans))
            .chain(rolled)
            .collect()
    }

    /// Where every member stands with the threaded part at coordinate `u`.
    pub(crate) fn at(&self, u: f64) -> Option<Vec<Option<Transform>>> {
        self.run.pose(u)
    }
}

/// The members joined to `from` by the connectors between `present` members other than `out`,
/// but for the edge `but`.
fn joined_without(
    graph: &AssemblyGraph,
    present: &[bool],
    from: usize,
    out: usize,
    but: &AssemblyEdge,
) -> Vec<bool> {
    let on = |m: usize| m != out && present.get(m).copied().unwrap_or(false);
    let mut joined = vec![false; graph.parts.len()];
    let mut stack = vec![from];
    while let Some(m) = stack.pop() {
        if !on(m) || std::mem::replace(&mut joined[m], true) {
            continue;
        }
        for e in graph.edges.iter().filter(|e| !std::ptr::eq(*e, but)) {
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
    (movers, others, fittings): (&[usize], &[usize], &[crate::motion_check::Fitting]),
    (u_end, u_out, dir): (f64, f64, f64),
) -> Result<f64, String> {
    let shown = |u: f64| crate::mechanism::shown_value(design, joint, u);
    let lowered = crate::geom::lower_with_placements_with_warnings(design, backend)
        .map_err(|_| "the geometry could not be built".to_string())?;
    let base = view.base(design, graph).placements;
    // The movers first, then the others; each one's box in its own frame.
    let members: Vec<usize> = movers.iter().chain(others).copied().collect();
    let mut local: Vec<BBox> = Vec::with_capacity(members.len());
    for &k in &members {
        let b = graph
            .parts
            .get(k)
            .and_then(|p| crate::geom::placement_of(&lowered.placements, p.shape))
            .and_then(|h| {
                let mut bodies = vec![h];
                bodies.extend(fittings.iter().filter(|f| f.0 == k).map(|f| f.1));
                let boxes: Option<Vec<BBox>> = bodies
                    .into_iter()
                    .map(|h| backend.measure_bbox(h).ok())
                    .collect();
                boxes?.into_iter().reduce(|a, b| BBox {
                    min: std::array::from_fn(|i| a.min[i].min(b.min[i])),
                    max: std::array::from_fn(|i| a.max[i].max(b.max[i])),
                })
            })
            .zip(base.get(k).copied().flatten())
            .map(|(b, p)| crate::motion_check::moved_box(&b, &p.inverse()));
        local.push(b.ok_or_else(|| format!("part #{k} could not be measured"))?);
    }
    // Every member's world box with the carriage at coordinate `u`.
    let boxes_at = |u: f64| -> Result<Vec<BBox>, String> {
        view.pose(design, graph, &base, (joint, u))
            .and_then(|p| {
                members
                    .iter()
                    .zip(&local)
                    .map(|(&k, b)| {
                        let t = p.get(k).copied().flatten()?;
                        Some(crate::motion_check::moved_box(b, &t))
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
        let run = Run::new(&d, &g, &solved, &all, (edge, 0), 1).expect("a run");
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
        let run = Run::new(&d, &g, &now, &[true, true, false, true], (edge, 0), 1).expect("a run");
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
            1,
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
        let why = Run::new(&d, &g, &now, &all, (edge, 0), 1)
            .err()
            .expect("no run");
        assert!(why.contains("could not be read"), "{why}");
    }
}
