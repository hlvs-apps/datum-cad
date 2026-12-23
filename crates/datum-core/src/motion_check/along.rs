//! What a PATH says of a sweep along it, between the sweep's samples.
//!
//! A sweep reads its poses at samples and at the midpoints between them. A path can show one
//! and the same pose at all of them and still swing the carriage to and fro in between: a ripple
//! whose waves fall in step with the samples, a circle traced again and again. What the poses
//! show is then no bound on the motion. The path itself is: between two coordinates `L` mm apart,
//! over which its frame turns through `Θ` ([`crate::path_frame::Rail::turning`], every bend
//! added up), a point `r` mm from the frame's origin travels at most `L + Θ·r`, wherever the
//! frame comes out ([`PathSweep::between`]). That holds for every pair whose relative motion is
//! the path's own: a member rigid with the track and one rigid with the carriage, and the
//! pinions a `rack_drive` rolls on the way (their turn is bounded by the pitch point's travel over
//! the pitch radius).
//!
//! What hangs on the path through a LOOP (a link from the carriage to a slide), and a spring's
//! seats, has no such bound: it is read off the poses like any linkage, which is sound only while
//! the path does not bend back between two samples ([`PathSweep::unresolved`]); a sweep whose
//! samples leave that open is INDETERMINATE.

use super::{corner_travel, MOTION_STEP_MM, RESOLVED};
use crate::assembly::{interface_member_frame, AssemblyEdge, AssemblyGraph, Transform};
use crate::geom::BBox;
use crate::ir::{Design, MechKind};
use crate::path_rail::PathRailSpec;

/// How much more (relative) than [`crate::path_frame::Rail::turning`] a path is taken to turn: far
/// above what its stations can miss.
pub(crate) const TURN_SLACK: f64 = 1.01;
/// The turn (rad) of a pinion between two poses from which they no longer show it.
const SPIN_SEEN: f64 = 1.0;
/// The most intervals [`off_phase`] looks into.
const OFF_PHASE: usize = 16;

/// How two members move past each other between two coordinates, by the path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct PathTravel {
    /// No point of the moving one that meets the other anywhere on the way travels further past it
    /// (mm) — nor does any other point of it, where the other does not turn on a pinion's axis.
    pub travel: f64,
    /// At most how much of that the two end poses cannot show (mm): bends the path undoes on the
    /// way, turns of a pinion too far to be told from their ends.
    pub hidden: f64,
}

/// A stretch of the driven path between two coordinates ([`PathSweep::span`]).
#[derive(Clone, Copy, Debug)]
pub(super) struct Span {
    /// Its length (mm).
    run: f64,
    /// How far the path is taken to turn over it, and how much of that its ends do not show (rad).
    turning: f64,
    back: f64,
    /// The path frame's origin at its ends, in the path's coordinates.
    ends: Option<[[f64; 3]; 2]>,
}

/// Which part of a sweep along a path a member belongs to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Side {
    /// Rigid with the track, with the carriage.
    Track,
    Carriage,
    /// Turned by a `rack_drive` (index into [`Design::rack_drives`]) about the pivot frame
    /// `axis` (world, build pose), which is rigid with the track or the carriage.
    Pinion {
        drive: usize,
        axis: Transform,
        on_track: bool,
    },
    /// Anything else: only the poses tell how it moves.
    Loose,
}

/// A member's part in the path's motion.
#[derive(Clone, Debug)]
struct Rider {
    on_track: bool,
    /// The pinion it turns with, if it does.
    drive: Option<usize>,
    /// The points that bound it, on the track's side in the path's coordinates, on the
    /// carriage's from the path frame's origin; every point of it lies within `grow` of their hull.
    points: Vec<[f64; 3]>,
    grow: f64,
    /// A pinion's: its farthest point from its axis, its pitch radius, the pitch point's distance
    /// from the frame's origin (mm).
    spin: Option<[f64; 3]>,
}

/// The `rail_along` a sweep drives and how each member rides on it.
struct Driven<'a> {
    rail: &'a PathRailSpec,
    riders: Vec<Option<Rider>>,
    /// The farthest point of anything off the track's body from the frame's origin, at the
    /// build pose.
    reach: f64,
}

/// Another `rail_along` the sweep may move along with its driver (through a loop).
struct Dependent<'a> {
    joint: usize,
    rail: &'a PathRailSpec,
    edge: AssemblyEdge,
    f_track: Transform,
    f_carriage: Transform,
    reach: f64,
    /// Its coordinate at the build pose, when it can be read.
    start: Option<f64>,
}

/// What the paths of a design say of one sweep (see the module docs).
#[derive(Default)]
pub(super) struct PathSweep<'a> {
    driven: Option<Driven<'a>>,
    dependents: Vec<Dependent<'a>>,
    /// Some member's motion has no bound from the path.
    pub loose: bool,
    /// Its samples leave open how a path runs between them ([`PathSweep::unresolved`]).
    pub open: bool,
    /// The driven path's frames could not be read.
    unread: bool,
    /// Which rigid body each member is of (its lowest member; empty: not asked).
    body: Vec<usize>,
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|k| a[k] - b[k])
}

fn norm(a: [f64; 3]) -> f64 {
    a.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn corners(b: &BBox) -> [[f64; 3]; 8] {
    std::array::from_fn(|c| {
        std::array::from_fn(|k| if c >> k & 1 == 0 { b.min[k] } else { b.max[k] })
    })
}

/// The bends of `rail` between coordinates `u0` and `u1` that its two frames there do not show
/// (rad): how far it turns more than the angle between them. Infinite where it cannot be read.
fn bends_back(rail: &PathRailSpec, u0: f64, u1: f64) -> f64 {
    let (s0, s1) = (rail.shown(u0), rail.shown(u1));
    match (rail.frames.0.turning(s0, s1), rail.frames.0.angle(s0, s1)) {
        (Some(turning), Some(angle)) => (turning - angle).max(0.0),
        _ => f64::INFINITY,
    }
}

impl Rider {
    /// The farthest any point of it is from the path frame's origin on the stretch `span`.
    fn reach(&self, span: &Span) -> f64 {
        let far = |o: [f64; 3]| {
            self.points
                .iter()
                .map(|p| norm(sub(*p, o)))
                .fold(0.0, f64::max)
        };
        self.grow
            + match (self.on_track, span.ends) {
                (false, _) => far([0.0; 3]),
                // Seen from the track the frame's origin runs along the path: no farther from
                // it, anywhere between, than half the way past the farther of its two ends.
                (true, Some([a, b])) => far(a).max(far(b)) + 0.5 * span.run,
                (true, None) => f64::INFINITY,
            }
    }
}

/// How far (mm) a turn of `turn` rad carries a point `reach` mm out: none when nothing turns,
/// however far out that is.
fn swing(turn: f64, reach: f64) -> f64 {
    if turn <= 0.0 {
        0.0
    } else if turn.is_finite() && reach.is_finite() {
        turn * reach
    } else {
        f64::INFINITY
    }
}

impl<'a> Driven<'a> {
    /// The `rail_along` with its track's and its carriage's mate frames `(wa, wb)` and the
    /// members' boxes, all in the world at the build pose; `sides` says how each member moves.
    fn new(
        design: &Design,
        rail: &'a PathRailSpec,
        (wa, wb): (Transform, Transform),
        boxes: &[Option<BBox>],
        sides: &[Side],
    ) -> Driven<'a> {
        // World points of the build pose in the path's coordinates.
        let to_path = rail.home_frame.compose(&wa.inverse());
        let riders: Vec<Option<Rider>> = sides
            .iter()
            .zip(boxes)
            .map(|(side, b)| {
                let corners = corners(b.as_ref()?);
                let place = |on_track: bool, p: [f64; 3]| {
                    if on_track {
                        to_path.apply(p)
                    } else {
                        sub(p, wb.trans)
                    }
                };
                match *side {
                    Side::Track | Side::Carriage => Some(Rider {
                        on_track: *side == Side::Track,
                        drive: None,
                        points: corners
                            .iter()
                            .map(|&p| place(*side == Side::Track, p))
                            .collect(),
                        grow: 0.0,
                        spin: None,
                    }),
                    Side::Pinion {
                        drive,
                        axis,
                        on_track,
                    } => {
                        let d = design.rack_drives.get(drive)?;
                        let own = axis.inverse();
                        let from_axis = |p: &[f64; 3]| {
                            let q = own.apply(*p);
                            q[0].hypot(q[1])
                        };
                        Some(Rider {
                            on_track,
                            drive: Some(drive),
                            points: vec![place(on_track, axis.trans)],
                            grow: corners
                                .iter()
                                .map(|p| norm(sub(*p, axis.trans)))
                                .fold(0.0, f64::max),
                            spin: Some([
                                corners.iter().map(from_axis).fold(0.0, f64::max),
                                d.pitch_radius(),
                                norm([d.pitch_point.0, d.pitch_point.1, d.pitch_z]),
                            ]),
                        })
                    }
                    Side::Loose => None,
                }
            })
            .collect();
        let reach = sides
            .iter()
            .zip(boxes)
            .filter(|(side, _)| !matches!(side, Side::Track | Side::Pinion { on_track: true, .. }))
            .filter_map(|(_, b)| b.as_ref())
            .flat_map(corners)
            .map(|p| norm(sub(p, wb.trans)))
            .fold(0.0, f64::max);
        Driven {
            rail,
            riders,
            reach,
        }
    }

    fn between(&self, m: &Rider, other: &Rider, span: &Span) -> PathTravel {
        let mut out = PathTravel {
            travel: 0.0,
            hidden: 0.0,
        };
        if (m.on_track, m.drive) == (other.on_track, other.drive) {
            return out;
        }
        if m.on_track != other.on_track {
            let reach = m.reach(span);
            out.travel = span.run + swing(span.turning, reach);
            out.hidden = swing(span.back, reach);
        }
        // Either one's own turn about its pinion's axis carries it past the other. Seen from a
        // turning body everything swings about its axis: a point that meets it is no farther
        // from that axis, anywhere on the way, than its own farthest one and how far the two
        // move otherwise.
        for (spin, met) in [(m.spin, false), (other.spin, true)] {
            let Some([arm, radius, offset]) = spin else {
                continue;
            };
            let turn = (span.run + swing(span.turning, offset)) / radius;
            let swung = swing(turn, if met { arm + out.travel } else { arm });
            out.travel += swung;
            if turn > SPIN_SEEN {
                out.hidden += swung;
            }
        }
        out
    }
}

/// The `rail_along` a mechanism joint is.
pub(super) fn path_rail(design: &Design, j: usize) -> Option<&PathRailSpec> {
    match design.mech_joints.get(j)?.kind {
        MechKind::PathRail { rail } => design.path_rails.get(rail),
        _ => None,
    }
}

/// Whether the members of edge `e` are joined by the other edges too: a joint on a loop.
fn on_a_loop(graph: &AssemblyGraph, e: usize) -> bool {
    let (from, to) = (graph.edges[e].a, graph.edges[e].b);
    let mut seen = vec![false; graph.parts.len()];
    let mut stack = vec![from];
    while let Some(m) = stack.pop() {
        if m == to {
            return true;
        }
        if std::mem::replace(&mut seen[m], true) {
            continue;
        }
        for (_, o) in graph.edges.iter().enumerate().filter(|&(k, _)| k != e) {
            if o.a == m {
                stack.push(o.b);
            } else if o.b == m {
                stack.push(o.a);
            }
        }
    }
    false
}

impl<'a> PathSweep<'a> {
    /// The sweep of joint `j` as the SOLVER poses it: the joints `held` stay at their
    /// coordinate, and of the others only one on a loop can move with `j` (or any, where the
    /// poses are `settled` on springs), and the pivot of a `rack_drive`. `base` and `boxes`: the
    /// members' placements and world boxes at the build pose.
    pub(super) fn of_mechanism(
        design: &'a Design,
        graph: &AssemblyGraph,
        (base, boxes): (&[Option<Transform>], &[Option<BBox>]),
        coords: &[Vec<f64>],
        j: usize,
        held: &dyn Fn(usize) -> bool,
        settled: bool,
    ) -> PathSweep<'a> {
        let joint = |e: &AssemblyEdge| design.connectors.get(e.connector)?.kind.mech_joint();
        // (Every other design's sweeps have nothing to ask a path.)
        if !graph
            .edges
            .iter()
            .any(|e| joint(e).is_some_and(|k| path_rail(design, k).is_some()))
        {
            return PathSweep::default();
        }
        let n = graph.parts.len();
        let moves: Vec<bool> = graph
            .edges
            .iter()
            .enumerate()
            .map(|(i, e)| {
                joint(e).is_some_and(|k| {
                    k == j
                        || design.rack_drives.iter().any(|d| d.pivot_joint == k)
                        || (!held(k) && (settled || on_a_loop(graph, i)))
                })
            })
            .collect();
        // The bodies: members joined by edges that do not move.
        let mut body: Vec<usize> = (0..n).collect();
        for _ in 0..n {
            let mut changed = false;
            for (e, _) in graph.edges.iter().zip(&moves).filter(|(_, m)| !**m) {
                let (Some(&a), Some(&b)) = (body.get(e.a), body.get(e.b)) else {
                    continue;
                };
                if a != b {
                    let low = a.min(b);
                    body[e.a] = low;
                    body[e.b] = low;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        let world = |iface: usize, m: usize| -> Option<Transform> {
            let f = interface_member_frame(design, iface, graph.parts.get(m)?.shape).ok()??;
            Some(base.get(m).copied().flatten()?.compose(&f))
        };
        let edge_of = |k: usize| graph.edges.iter().find(|e| joint(e) == Some(k));
        let frames = |e: &AssemblyEdge| {
            let c = design.connectors.get(e.connector)?;
            Some((world(c.a, e.a)?, world(c.b, e.b)?))
        };
        let mut out = PathSweep::default();
        let driven = path_rail(design, j).zip(edge_of(j)).and_then(|(rail, e)| {
            let (track, carriage) = (body[e.a], body[e.b]);
            if track == carriage {
                return None;
            }
            let mut sides: Vec<Side> = body
                .iter()
                .map(|&b| match b {
                    b if b == track => Side::Track,
                    b if b == carriage => Side::Carriage,
                    _ => Side::Loose,
                })
                .collect();
            for (k, d) in design.rack_drives.iter().enumerate() {
                let Some(pe) = edge_of(d.pivot_joint).filter(|_| d.rail_joint == j) else {
                    continue;
                };
                let (pinion, post) = if d.pinion_is_hub {
                    (pe.b, pe.a)
                } else {
                    (pe.a, pe.b)
                };
                let (pinion, post) = (body[pinion], body[post]);
                if pinion == track || pinion == carriage || (post != track && post != carriage) {
                    continue;
                }
                let Some((axis, _)) = frames(pe) else {
                    continue;
                };
                for (side, _) in sides.iter_mut().zip(&body).filter(|(_, b)| **b == pinion) {
                    // (Two drives that turn one body: the poses alone tell.)
                    *side = if *side == Side::Loose {
                        Side::Pinion {
                            drive: k,
                            axis,
                            on_track: post == track,
                        }
                    } else {
                        Side::Loose
                    };
                }
            }
            Some((Driven::new(design, rail, frames(e)?, boxes, &sides), sides))
        });
        out.loose = match &driven {
            Some((_, sides)) => sides.contains(&Side::Loose),
            None => true,
        };
        out.driven = driven.map(|(d, _)| d);
        out.unread = out.driven.is_none() && path_rail(design, j).is_some();
        for (e, moves) in graph.edges.iter().zip(&moves) {
            let Some((k, rail)) = joint(e)
                .filter(|&k| k != j && *moves)
                .and_then(|k| Some((k, path_rail(design, k)?)))
            else {
                continue;
            };
            let Some(c) = design.connectors.get(e.connector) else {
                continue;
            };
            let frame = |iface: usize, m: usize| {
                interface_member_frame(design, iface, graph.parts.get(m)?.shape).ok()?
            };
            let (Some(f_track), Some(f_carriage), Some((_, wb))) =
                (frame(c.a, e.a), frame(c.b, e.b), frames(e))
            else {
                continue;
            };
            let mut dependent = Dependent {
                joint: k,
                rail,
                edge: *e,
                f_track,
                f_carriage,
                reach: (0..n)
                    .filter(|&m| body[m] != body[e.a])
                    .filter_map(|m| boxes.get(m)?.as_ref())
                    .flat_map(corners)
                    .map(|p| norm(sub(p, wb.trans)))
                    .fold(0.0, f64::max),
                start: None,
            };
            // Its coordinate at the build pose: the solver's own, or (a joint that closes the
            // loop has none) as far along as the driver, or anywhere on its range.
            let of = |k: usize| {
                coords
                    .get(k)
                    .and_then(|q| q.first().copied())
                    .unwrap_or(0.0)
            };
            dependent.start = [of(k), of(j)]
                .into_iter()
                .chain(crate::path_rail::range_grid(design, k))
                .find_map(|guess| dependent.coordinate(base, guess));
            out.dependents.push(dependent);
        }
        out.body = body;
        out
    }

    /// The run of a part along a path while everything else stands still: `sides` says which
    /// members do, `frames` the two mate frames at the build pose.
    pub(super) fn of_run(
        design: &Design,
        rail: &'a PathRailSpec,
        frames: (Transform, Transform),
        boxes: &[Option<BBox>],
        sides: &[Side],
    ) -> PathSweep<'a> {
        PathSweep {
            driven: Some(Driven::new(design, rail, frames, boxes, sides)),
            dependents: Vec::new(),
            loose: sides.contains(&Side::Loose),
            ..PathSweep::default()
        }
    }

    /// The stretch of the driven path between coordinates `u0` and `u1`.
    pub(super) fn span(&self, u0: f64, u1: f64) -> Option<Span> {
        let rail = self.driven.as_ref()?.rail;
        let (s0, s1) = (rail.shown(u0), rail.shown(u1));
        Some(Span {
            run: (u1 - u0).abs(),
            turning: rail
                .frames
                .0
                .turning(s0, s1)
                .map_or(f64::INFINITY, |t| t * TURN_SLACK),
            back: bends_back(rail, u0, u1),
            ends: rail
                .frame(s0)
                .zip(rail.frame(s1))
                .map(|(a, b)| [a.trans, b.trans]),
        })
    }

    /// How member `m` moves past `other` on the stretch `span` of the driven path; `None` where the
    /// path does not bound it.
    pub(super) fn between(
        &self,
        m: usize,
        other: usize,
        span: Option<&Span>,
    ) -> Option<PathTravel> {
        let (driven, span) = self.driven.as_ref().zip(span)?;
        let rider = |m: usize| driven.riders.get(m)?.as_ref();
        Some(driven.between(rider(m)?, rider(other)?, span))
    }

    /// Whether the path bounds how `m` and `other` move past each other ([`PathSweep::between`]).
    pub(super) fn bounds(&self, m: usize, other: usize) -> bool {
        self.driven.as_ref().is_some_and(|d| {
            [m, other]
                .iter()
                .all(|&m| d.riders.get(m).is_some_and(Option::is_some))
        })
    }

    /// Whether `m` and `other` may move past each other between samples that do not show it: the
    /// samples leave a path [`PathSweep::open`], and only the poses tell of the two.
    pub(super) fn may_move(&self, m: usize, other: usize) -> bool {
        self.open && !self.bounds(m, other) && self.body.get(m) != self.body.get(other)
    }

    /// How far (mm) what rides the driven path may swing between two samples `seen` mm apart
    /// without their poses showing it; `0` where that is no more than the samples resolve
    /// anyway ([`MOTION_STEP_MM`], [`RESOLVED`] of what is seen).
    pub(super) fn unseen(&self, u0: f64, u1: f64, seen: f64) -> f64 {
        let Some(d) = &self.driven else { return 0.0 };
        unseen(d.rail, d.reach, u0, u1, seen)
    }

    /// Why the samples `qs` with the members' placements `poses` leave open how a path runs
    /// between two of them, if they do (see the module docs).
    pub(super) fn unresolved(
        &self,
        qs: &[f64],
        poses: &[Option<&Vec<Option<Transform>>>],
        boxes: &[Option<BBox>],
    ) -> Option<String> {
        let seen = |i: usize| -> f64 {
            let (Some(Some(a)), Some(Some(b))) = (poses.get(i), poses.get(i + 1)) else {
                return 0.0;
            };
            boxes
                .iter()
                .enumerate()
                .filter_map(|(m, lb)| {
                    let at = |p: &Vec<Option<Transform>>| p.get(m).copied().flatten();
                    Some(corner_travel(lb.as_ref()?, &at(a)?, &at(b)?))
                })
                .fold(0.0, f64::max)
        };
        if self.unread {
            return Some(
                "the path between the samples could not be read; left indeterminate, not \
                 reported clear"
                    .into(),
            );
        }
        let why = |rail: &PathRailSpec, u0: f64, u1: f64| {
            format!(
                "the path bends to and fro between the samples at s = {:.4}mm and {:.4}mm (it turns \
                 {:.2}° further than the two poses show), and what a loop or a spring ties to it \
                 is not bounded there; left indeterminate, not reported clear",
                rail.shown(u0),
                rail.shown(u1),
                bends_back(rail, u0, u1).to_degrees()
            )
        };
        if let Some(d) = &self.driven {
            for (i, w) in qs.windows(2).enumerate() {
                if unseen(d.rail, d.reach, w[0], w[1], seen(i)) > 0.0 {
                    return Some(why(d.rail, w[0], w[1]));
                }
            }
        }
        for d in &self.dependents {
            let unread = || {
                Some(format!(
                    "how far the carriage of rail_along #{} travels with it could not be read, so \
                     its path between the samples is not bounded; left indeterminate, not \
                     reported clear",
                    d.joint
                ))
            };
            let Some(start) = d.start else {
                return unread();
            };
            // From the sample nearest the build pose outward, each read from its neighbour's.
            let mut u: Vec<Option<f64>> = vec![None; qs.len()];
            let anchor = (0..qs.len())
                .filter(|&i| poses.get(i).is_some_and(Option::is_some))
                .filter_map(|i| Some((i, d.coordinate(poses[i]?, start)?)))
                .min_by(|a, b| (a.1 - start).abs().total_cmp(&(b.1 - start).abs()));
            let Some((anchor, at)) = anchor else {
                return unread();
            };
            u[anchor] = Some(at);
            for order in [
                (anchor + 1..qs.len()).collect::<Vec<_>>(),
                (0..anchor).rev().collect(),
            ] {
                let mut last = at;
                for i in order {
                    let Some(Some(p)) = poses.get(i) else {
                        continue;
                    };
                    let Some(x) = d.coordinate(p, last) else {
                        return unread();
                    };
                    u[i] = Some(x);
                    last = x;
                }
            }
            for (i, w) in u.windows(2).enumerate() {
                if let [Some(a), Some(b)] = *w {
                    if unseen(d.rail, d.reach, a, b, seen(i)) > 0.0 {
                        return Some(why(d.rail, a, b));
                    }
                }
            }
        }
        None
    }
}

/// [`PathSweep::unseen`] of one path and what reaches `reach` mm from its frame.
fn unseen(rail: &PathRailSpec, reach: f64, u0: f64, u1: f64, seen: f64) -> f64 {
    let hidden = swing(bends_back(rail, u0, u1), reach);
    if hidden > MOTION_STEP_MM.max(RESOLVED * seen) {
        hidden
    } else {
        0.0
    }
}

impl Dependent<'_> {
    /// Its coordinate in the pose `p`, near `guess`; `None` where the carriage's frame does not
    /// lie on the path there.
    fn coordinate(&self, p: &[Option<Transform>], guess: f64) -> Option<f64> {
        let at = |m: usize| p.get(m).copied().flatten();
        let track = at(self.edge.a)?.compose(&self.f_track);
        let e = track
            .inverse()
            .compose(&at(self.edge.b)?.compose(&self.f_carriage));
        self.rail.coordinate_on(&e, [guess])
    }
}

/// Coordinates of `rail` between samples `qs` where its frame is furthest from what the
/// neighbouring samples show, in the (at most [`OFF_PHASE`]) intervals it bends back in: a joint
/// that moves with the path only between the samples is caught moving there.
pub(super) fn off_phase(rail: &PathRailSpec, qs: &[f64]) -> Vec<f64> {
    let angle = |a: f64, b: f64| {
        rail.frames
            .0
            .angle(rail.shown(a), rail.shown(b))
            .unwrap_or(0.0)
    };
    let mut found: Vec<(f64, f64)> = qs
        .windows(2)
        .filter(|w| bends_back(rail, w[0], w[1]) > 1e-6)
        .filter_map(|w| {
            (1..9)
                .map(|k| {
                    let q = w[0] + (w[1] - w[0]) * f64::from(k) / 9.0;
                    (angle(w[0], q) + angle(q, w[1]), q)
                })
                .max_by(|a, b| a.0.total_cmp(&b.0))
        })
        .collect();
    found.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.total_cmp(&b.1)));
    found.truncate(OFF_PHASE);
    found.into_iter().map(|(_, q)| q).collect()
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::assembly::build_graph;

    fn design_of(src: &str) -> Design {
        let r = crate::pipeline::compile(src);
        assert!(r.accepted(), "{:#?}", r.diagnostics);
        r.design.expect("a design")
    }

    /// Every member's placement at `overrides`, and the solver's coordinates.
    fn posed(
        d: &Design,
        g: &AssemblyGraph,
        overrides: &[crate::mechanism::CoordOverride],
    ) -> (Vec<Option<Transform>>, Vec<Vec<f64>>) {
        let sol = crate::mechanism::solve_pose(d, g, overrides);
        assert!(sol.converged, "{overrides:?}");
        let (p, _) = crate::assembly::walk_with(d, g, &sol.coords);
        (p.placements, sol.coords)
    }

    fn block(lo: [f64; 3], hi: [f64; 3]) -> Option<BBox> {
        Some(BBox { min: lo, max: hi })
    }

    /// The machine of `tests/path_rail_review_fixes.rs`: a carriage (#1) on a climbing S of the
    /// track (#0), a pinion (#2) on it rolled by the track's rack, which a flag (#3) is glued to;
    /// `ORDER` the parts, the first one the ground.
    pub(crate) const MACHINE: &str = r#"
struct Seat { d: Length }
fn smooth(t: Dimensionless) -> Dimensionless { return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t); }
fn marker(x: Length, y: Length) -> Solid {
    return move(rotate(cylinder(0.1mm, 0.1mm, datum_z()), 1, 0, 0, -90deg), x, y, 0mm);
}
fn main() {
    process fdm;
    let path = point_path([(100.0mm * i / 20, 20.0mm * smooth(i / 20), 10.0mm * smooth(i / 20)) for i in 0..21], (0, 0, 1));
    let st = rolling_stations(path, (8.0mm, 6.0mm, 0mm), 3.14159265358979mm, 5.0mm, 95.0mm);
    let rack = rack_along(path, 1.0mm, 20deg, 4.0mm, (8.0mm, 6.0mm), (-1, 0), 5.0mm, 95.0mm);
    let track = fuse(sweep(polygon_profile([(-12.0mm, -3.0mm), (12.0mm, -3.0mm), (12.0mm, 10.0mm), (10.0mm, 10.0mm), (10.0mm, 0.0mm), (-12.0mm, 0.0mm)]), path), rack);
    let home = st[8];
    let carriage = on_path(move(box(10.0mm, 3.0mm, 10.0mm), -5.0mm, 0.5mm, -5.0mm), path, home);
    let frame = on_path(cylinder(0.1mm, 0.1mm, datum_z()), path, home);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, frame), path, 20.0mm, 80.0mm);
    let gear = move(rotate(rotate(spur_gear(1.0mm, 10, 20deg, 4.0mm), 0, 0, 1, 18deg), 1, 0, 0, -90deg), 2.75mm, 4.0mm, 0mm);
    let pinion = on_path(gear, path, home);
    let seat = on_path(marker(2.75mm, 4.0mm), path, home);
    pivot(provide(carriage.post, Seat { d: 1mm }, seat), provide(pinion.bore, Seat { d: 1.2mm }, seat));
    rack_drive(rack, pinion);
    let flag = on_path(move(box(1mm, 1mm, 9mm), 2.25mm, 8.0mm, 0mm), path, home);
    let top = on_path(marker(2.75mm, 8.0mm), path, home);
    glue(provide(pinion.top, Seat { d: 1mm }, top), provide(flag.foot, Seat { d: 1mm }, top));
    let demo = assembly(ORDER);
    emit demo;
}
"#;

    /// Boxes where the parts of [`MACHINE`] are about, the kernel's place taken.
    pub(crate) fn machine_boxes() -> [Option<BBox>; 4] {
        [
            block([-10.0, -15.0, -5.0], [110.0, 35.0, 20.0]),
            block([20.0, -5.0, 0.0], [40.0, 15.0, 8.0]),
            block([20.0, -5.0, 4.0], [40.0, 15.0, 12.0]),
            block([25.0, -5.0, 8.0], [45.0, 8.0, 12.0]),
        ]
    }

    /// Asserts that no point of a member travels further past another one than `path` says, over
    /// twelve stretches of `[lo, hi]` posed by `at`. `turns`: the members on the pinion.
    fn holds(
        path: &PathSweep,
        (base, boxes): (&[Option<Transform>], &[Option<BBox>]),
        at: &dyn Fn(f64) -> Vec<Option<Transform>>,
        (lo, hi): (f64, f64),
        turns: &dyn Fn(usize) -> bool,
        what: &str,
    ) {
        const STEPS: usize = 60;
        for k in 0..12 {
            let u = |i: usize| lo + (hi - lo) * (k as f64 + i as f64 / STEPS as f64) / 12.0;
            let poses: Vec<_> = (0..=STEPS).map(|i| at(u(i))).collect();
            let span = path.span(u(0), u(STEPS));
            for m in 0..4 {
                for other in (0..4).filter(|&o| o != m) {
                    let t = path.between(m, other, span.as_ref()).expect("bounded");
                    let rel: Vec<Transform> = poses
                        .iter()
                        .map(|p| super::super::relative(base, p, other, m).expect("placed"))
                        .collect();
                    // Its corners, and its points that meet a corner of the other one on
                    // the way (only these, past a pinion that turns under them).
                    let own = boxes[m].expect("a box");
                    let inside =
                        |p: &[f64; 3]| (0..3).all(|k| own.min[k] <= p[k] && p[k] <= own.max[k]);
                    let theirs = corners(&boxes[other].expect("a box"));
                    let turns_under = turns(other) && !turns(m);
                    let travelled = rel
                        .iter()
                        .step_by(6)
                        .flat_map(|t| theirs.map(|c| t.inverse().apply(c)))
                        .filter(inside)
                        .chain(corners(&own).into_iter().filter(|_| !turns_under))
                        .map(|c| {
                            rel.windows(2)
                                .map(|w| norm(sub(w[0].apply(c), w[1].apply(c))))
                                .sum::<f64>()
                        })
                        .fold(0.0, f64::max);
                    assert!(
                        travelled <= t.travel + 1e-6,
                        "{what}: #{m} past #{other}: {travelled} > {t:?}"
                    );
                    assert!(
                        turns_under || t.travel <= 4.0 * travelled + 1e-6,
                        "{what}: #{m} past #{other}: {t:?} for {travelled}"
                    );
                }
            }
        }
    }

    /// [`holds`] of a run along the path of [`MACHINE`]'s `rail_along`.
    pub(crate) fn a_run_is_bounded(
        design: &Design,
        run: &super::super::Leaving,
        range: (f64, f64),
        what: &str,
    ) {
        let boxes = machine_boxes();
        let rail = path_rail(design, 0).expect("the path");
        let path = PathSweep::of_run(design, rail, run.frames, &boxes, run.sides);
        assert!(!path.loose);
        let at = |u: f64| (run.pose)(u).expect("a pose");
        holds(&path, (run.base, &boxes), &at, range, &|m| m >= 2, what);
    }

    #[test]
    fn no_point_travels_further_than_its_path_says() {
        // Value: protects=the bound a certified interval rests on: no point of a member moves
        // further past another one between two driver values than the path says, whichever of the
        // two is the track's, the carriage's or on the pinion it rolls, and whichever the solver
        // moves; fails_when=a turn, an arm or the pinion's own spin is left out, or the reach is
        // taken from the wrong frame; why_new=the bound was read off the poses; seam=
        // PathSweep::between; no_claim=the turning itself (path_frame's tests)
        for (order, names) in [
            ("track, carriage, pinion, flag", [0, 1, 2, 3]),
            ("carriage, track, pinion, flag", [1, 0, 2, 3]),
        ] {
            let d = design_of(&MACHINE.replace("ORDER", order));
            let g = build_graph(&d);
            let (base, coords) = posed(&d, &g, &[]);
            let all = machine_boxes();
            let boxes: Vec<Option<BBox>> = names.iter().map(|&k: &usize| all[k]).collect();
            let held = |k: usize| d.mech_joints[k].at.is_some();
            let path = PathSweep::of_mechanism(&d, &g, (&base, &boxes), &coords, 0, &held, false);
            assert!(!path.loose && path.dependents.is_empty());
            let (lo, hi) = d.mech_joints[0].range.expect("a range");
            let at = |u: f64| posed(&d, &g, &[(0, 0, u)]).0;
            let turns = |m: usize| names[m] >= 2;
            holds(&path, (&base, &boxes), &at, (lo, hi), &turns, order);
        }
    }

    /// 768 mm of 2 mm waves whose heading swings 11.1 degrees either way: a block with an arm
    /// 100 mm ahead (#1), a link (#2) from the arm's tip to a slide (#3) that runs along the
    /// line. `LINK` leaves the link out or puts it in.
    const TOWED: &str = r#"
struct Seat { d: Length }
fn at(i: Count) -> (Length, Length, Length) {
    return (0.25mm * i, 0.062449917mm * cos(i * 45deg), 0mm);
}
fn main() {
    process fdm;
    let path = point_path([at(i) for i in 0..3073], (0, 0, 1));
    let track = move(box(900mm, 10mm, 5mm), 0mm, -5mm, -30mm);
    let carriage = on_path(fuse(move(box(4mm, 4mm, 4mm), -2mm, -2mm, -2mm), move(box(4mm, 4mm, 100mm), -2mm, -2mm, 0mm)), path, 0mm);
    let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), path, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 0mm, path_length(path));
    let link = move(box(58mm, 4mm, 2mm), 94mm, -2mm, 3mm);
    let slider = move(box(6mm, 6mm, 4mm), 145mm, -3mm, -2mm);
    let tip = move(cylinder(1mm, 1mm, datum_z()), 98mm, 0mm, 3mm);
    let end = move(cylinder(1mm, 1mm, datum_z()), 148mm, 0mm, 3mm);
    pivot(provide(carriage.tip, Seat { d: 1mm }, tip), provide(link.tip, Seat { d: 1.2mm }, tip));
    pivot(provide(slider.end, Seat { d: 1mm }, end), provide(link.end, Seat { d: 1.2mm }, end));
    let way = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 148mm, 0mm, 0mm);
    slide(provide(track.way, Seat { d: 1mm }, way), provide(slider.way, Seat { d: 1.2mm }, way), -5mm, 800mm);
    let demo = assembly(track, carriage, link, slider);
    emit demo;
}
"#;

    #[test]
    fn what_a_loop_ties_to_a_path_is_not_read_off_samples_in_step_with_its_waves() {
        // Value: protects=a part the path moves through a loop, which only the poses tell of, is
        // never certified on samples that all see the path at one phase of its waves; fails_when=
        // such a sweep is taken as resolved (the link that swings 19 mm in every wave stands
        // straight at each of them), or every sweep with a loop is called unresolved, its samples
        // close enough or not; why_new=the samples along a path were only spread by its turning;
        // seam=PathSweep::unresolved
        let d = design_of(TOWED);
        let g = build_graph(&d);
        let (base, coords) = posed(&d, &g, &[]);
        let boxes = [
            block([0.0, -5.0, -30.0], [900.0, 5.0, -25.0]),
            block([-2.0, -2.0, -2.0], [100.0, 2.0, 2.0]),
            block([94.0, -2.0, 3.0], [152.0, 2.0, 5.0]),
            block([145.0, -3.0, -2.0], [151.0, 3.0, 2.0]),
        ];
        let held = |_: usize| false;
        let path = PathSweep::of_mechanism(&d, &g, (&base, &boxes), &coords, 0, &held, false);
        assert!(path.loose);
        assert!(path.bounds(0, 1) && !path.bounds(0, 2) && !path.bounds(0, 3));
        let at = |qs: &[f64]| {
            let poses: Vec<_> = qs.iter().map(|&q| posed(&d, &g, &[(0, 0, q)]).0).collect();
            path.unresolved(qs, &poses.iter().map(Some).collect::<Vec<_>>(), &boxes)
        };
        let wave = d.path_rails[0].length() / 384.0;
        // A wave apart, on the crests: nothing swings.
        let crests: Vec<f64> = (0..5).map(|i| wave * f64::from(i)).collect();
        let why = at(&crests).expect("not resolved");
        assert!(why.contains("bends to and fro"), "{why}");
        // The same stretch in steps that show every wave.
        let fine: Vec<f64> = (0..=256).map(|i| wave * f64::from(i) / 64.0).collect();
        assert_eq!(at(&fine), None);
        // And what the joints that move with it are looked for at: a pose off the crests.
        let rail = &d.path_rails[0];
        let off = off_phase(rail, &crests);
        assert_eq!(off.len(), 4, "{off:?}");
        for u in off {
            let turned = rail.frames.0.angle(rail.shown(0.0), rail.shown(u)).unwrap();
            assert!(turned > 0.1, "{u}: {turned}");
        }
        // The slide driven, the carriage towed along the path by the link: the path is no
        // driver's own then, and the same waves are read off where the carriage sits on it.
        let path = PathSweep::of_mechanism(&d, &g, (&base, &boxes), &coords, 3, &held, false);
        assert!(path.loose && path.driven.is_none() && path.dependents.len() == 1);
        let at = |us: &[f64]| {
            let poses: Vec<_> = us.iter().map(|&u| posed(&d, &g, &[(0, 0, u)]).0).collect();
            path.unresolved(us, &poses.iter().map(Some).collect::<Vec<_>>(), &boxes)
        };
        let why = at(&crests).expect("not resolved");
        assert!(why.contains("bends to and fro"), "{why}");
        assert_eq!(at(&fine), None);
    }
}
