//! # `ride_motion` — the on-demand MOTION check of a ride (W6b, `datum simulate --motion`)
//!
//! `datum check` validates a ride at its BUILD phase only ([`crate::ride::ride_diagnostics`]).
//! This module sweeps the chain over a COMPLETE CIRCULATION — or over the link pattern's
//! period, but ONLY where that is a proven period of everything checked (plan OV6) — and
//! reports:
//!
//!  - **Joint ranges** — every joint's tilt / twist (ball) or turn / off-axis bend (hinge)
//!    in its OWN frame against the joint's operating range ([`crate::route::JointRangeLimit`]),
//!    sampled AND certified between samples ([`Ride::simulate`]: Lipschitz split on proven
//!    rate bounds, no monotone motion assumed). A sample outside the range is `E0757`
//!    naming the link pair, the DOF, the phase and the angle vs the range.
//!  - **The tensioner envelope** — the certified range of the closing travel `t` over the
//!    span and the travel left at either end; a loop that cannot close at some phase is
//!    `E0758`.
//!  - **Chord deviation** — per link kind, how far a link's chord strays from the path.
//!  - **Clearance** — every MOVING body (each link, and every part placed through a link or
//!    through the tensioner's idler) against every body it moves relative to (the track and
//!    the rest of the structure, the idler, the other links — except a joint's own parts (its
//!    two links and its lock collar: the free-motion proof certifies them clear over the
//!    joint's whole operating range, `E0734`, and this check certifies the joint stays in it,
//!    `E0757`), and two members joined directly by another connector, which touch by design). A
//!    located bolt with its washer and a panel nut are part of the member they are on
//!    ([`crate::insertion::hardware::on_members`]). The span is first
//!    PARTITIONED until every interval has certified motion bounds ([`Ride::motion_between`]:
//!    closure solves only, no kernel); the bounds are prefix-summed (total variation adds),
//!    so `D_ij` — how far the two bodies' points can move between partition samples `i` and
//!    `j` (a point at radius `r` from its link's chord midpoint moves at most
//!    `(travel_k + travel_(k+1)) / 2 + turn · r`; the idler at most the tensioner's
//!    variation) — is a sum. Each pair is then certified greedily, `(c_i + c_j − D_ij) / 2 > 0`
//!    (the Lipschitz split), with `c` a distance LOWER bound: the bodies' boxes' gap —
//!    axis-aligned, and oriented in each part's own frame (a separating-axis gap) — while it
//!    is at least [`CHEAP_ACCEPT`], else the kernel SEPARATION (0 also for a body wholly
//!    inside the other — the boundary gap alone reads it as apart; queried on the shared geometry
//!    under a location, the relative pose only — never a copy). A sampled contact or overlap is `E0759`; a pair that cannot
//!    be certified at the partition's resolution is INDETERMINATE (`W0750`).
//!
//! ## Link kinds and the pattern period
//!
//! Links are grouped into KINDS by an exact structural key: the link member's canonical
//! geometry ([`crate::joint::Canon`] — the construction, never the arena ids), its derived
//! link frame, both joints' specs + frames + sides, and every part it carries (canonical
//! geometry + its placement relative to the link COMPOSED ALONG ITS CONNECTORS — the closed
//! forms the solve places it by — so links carrying identical but distinct collar / paddle
//! parts are one kind, bit-exactly, wherever they sit; never the rounded world placements), and
//! the bolts and nuts between them, each with the two parts it holds. The kind sequence's minimal
//! period `m` is used as the span
//! ([`MotionSpan::PatternPeriod`]: joint 0 advances to where joint `m` was) only when it is
//! a proper divisor of the link count — then every configuration of the span repeats (the
//! same kinds at the same places, the tensioner at the same travel, the static structure
//! unchanged) and route.rs checks the tensioner returns to its start. Otherwise the span is
//! the full circulation.

use std::time::Instant;

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::Diagnostic;
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::Design;
use crate::ride::{self, RideSetup};
use crate::route::{
    self, LinkPattern, MotionReport, MotionSpan, MotionSpec, Ride, RideSample, RouteError, Verdict,
};

/// Whether `DATUM_MOTION_PROFILE=1`: per-pair costs on stderr (never the report).
fn profiling() -> bool {
    std::env::var("DATUM_MOTION_PROFILE").is_ok_and(|v| v == "1")
}

/// A box (cheap) distance lower bound at least this large (mm) is used by the clearance
/// sweep's greedy steps as it is (steps then shrink to it, each one cheap); only a closer
/// approach asks the kernel. Sound either way — every value used is a lower bound.
pub const CHEAP_ACCEPT: f64 = 1.0;

/// A sampled distance at or below this (mm) is a CONTACT (or overlap): a collision.
pub const CONTACT_TOL: f64 = 1e-6;

/// The clearance sweep's sample budget (each sample is one closure solve + kernel calls).
pub const CLEARANCE_MAX_SAMPLES: usize = 20_000;

/// The clearance sweep's bisection depth cap.
pub const CLEARANCE_MAX_DEPTH: u32 = 16;

/// A path span the tensioner moves by at most this (mm) over its whole travel counts as
/// FIXED for the threading ([`check_threading`]).
pub const SHARED_PATH_EPS: f64 = 1e-7;

/// How far (mm) a threaded link on the fixed path may sit from the circulation's pose
/// (the path within [`SHARED_PATH_EPS`], with chord and frame conditioning
/// checked for each skipped interval).
pub const SHARED_POSE_TOL: f64 = 1e-4;

/// The certified clearance (mm) every link-against-structure pair must keep over the
/// CIRCULATION for it to stand for the threaded chain on the fixed path (more than
/// [`SHARED_POSE_TOL`]): the pre-write gate requires it of a ride design's motion verdict.
pub const SHARED_CLEARANCE_MARGIN: f64 = 2.0 * SHARED_POSE_TOL;

/// The THREADING partition's sample budget over its whole window — streamed in chunks of
/// [`CLEARANCE_MAX_SAMPLES`] (a long open chain pulled round a whole loop needs tens of
/// thousands of closure samples: its head joints' rates are enclosed only over short
/// intervals). As the motion check's own budget ([`route::DEFAULT_MAX_SAMPLES`]).
pub const THREAD_MAX_SAMPLES: usize = route::DEFAULT_MAX_SAMPLES;

/// Which way a member moves along the circulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Carrier {
    /// Fixed relative to the track (the structure).
    Static,
    /// Rigidly with link `k` (the link itself or a part placed through it).
    Link(usize),
    /// With the tensioner's idler (a pure translation `t · direction`).
    Idler,
    /// Turning with ride wheel `w` (the wheel itself or a part placed through it) — and
    /// sliding with the idler when the wheel is (or hangs on) the tensioner's idler.
    Wheel(usize),
}

/// One link kind.
#[derive(Clone, Debug, PartialEq)]
pub struct KindInfo {
    /// Its display name (`K1`, `K2`, … in first-occurrence order).
    pub name: String,
    /// The links of this kind (chain positions).
    pub links: Vec<usize>,
}

/// One clearance pair's result.
#[derive(Clone, Debug, PartialEq)]
pub struct ClearancePair {
    /// The moving member (a link, or a part a link / the idler carries).
    pub a: usize,
    /// The other member.
    pub b: usize,
    /// The smallest sampled lower bound of the distance (mm) and where (phase, mm).
    pub min_sampled: f64,
    /// The phase of `min_sampled`.
    pub phase: f64,
    /// A certified lower bound of the distance over the whole span (mm; `-inf` when the
    /// sweep could not certify it).
    pub bound: f64,
    /// Pass (certified clear) / Fail (a sampled contact) / Indeterminate.
    pub status: Status,
    /// A DESIGNED CONTACT: the idler or a wheel against the part its seat connector joins
    /// it to — they touch by design and slide / turn against each other, so the pair is
    /// checked by its INTERFERENCE volume along the motion (`max_overlap`, mm³) instead of a
    /// distance; `min_sampled` / `bound` are then 0.
    pub contact: Option<f64>,
}

/// The clearance sweep's result.
#[derive(Clone, Debug, PartialEq)]
pub struct ClearanceReport {
    /// Every checked pair, ordered by `(a, b)`.
    pub pairs: Vec<ClearancePair>,
    /// Phases sampled.
    pub samples: usize,
    /// Kernel distance calls made (the rest were decided by bounding boxes).
    pub kernel_calls: usize,
    /// Whether refinement stopped at the budget / depth somewhere.
    pub capped: bool,
    /// Why the sweep could not run at all (no kernel geometry), if so.
    pub unavailable: Option<String>,
    /// The ride's wheels and how their pairs were covered.
    pub wheels: Vec<WheelNote>,
}

/// How one wheel was checked.
#[derive(Clone, Debug, PartialEq)]
pub struct WheelNote {
    /// The wheel member.
    pub member: usize,
    /// Its tooth angle (rad per pitch of chain).
    pub tooth: f64,
    /// Its turning sense about `+axis`.
    pub sign: f64,
    /// Its turn over the checked span (rad).
    pub period_turn: f64,
    /// Over a pattern period: whether every body it turns is symmetric under that turn;
    /// `None` over a complete circulation (no symmetry needed).
    pub symmetric: Option<bool>,
    /// Each body it turns that is NOT symmetric under the period's turn, and how it was
    /// covered (member order).
    pub parts: Vec<(usize, WheelCover)>,
}

/// How a wheel part that is not symmetric under the pattern period's turn is checked.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WheelCover {
    /// By its body outside a core of this radius (mm) about the axis (symmetric there) and
    /// the core's cylinder, over the period.
    Outside {
        /// The core's radius (mm).
        core: f64,
    },
    /// By its turning envelope, over the period.
    Envelope,
    /// Over the complete circulation with its real body (its stand-in was not certified
    /// clear, or none could be built).
    Full,
}

impl ClearanceReport {
    /// The worst status over the pairs (an unavailable sweep is Indeterminate).
    pub fn status(&self) -> Status {
        if self.unavailable.is_some() {
            return Status::Indeterminate;
        }
        self.pairs
            .iter()
            .map(|p| p.status)
            .fold(Status::Pass, crate::joint::worst)
    }
}

/// Wall-clock timings (seconds; NOT part of the deterministic report).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotionTimings {
    /// The joint / tensioner / deviation sweep.
    pub motion: f64,
    /// The clearance sweep (geometry lowering included).
    pub clearance: f64,
}

/// One ride's motion check.
#[derive(Clone, Debug)]
pub struct RideMotion {
    /// The ride (index into [`Design::rides`]).
    pub ride: usize,
    /// The resolved ride.
    pub setup: RideSetup,
    /// The link kinds.
    pub kinds: Vec<KindInfo>,
    /// The span checked (full circulation or the proven pattern period).
    pub span: MotionSpan,
    /// The joint-range / tensioner / deviation sweep.
    pub motion: Result<MotionReport, RouteError>,
    /// The clearance sweep (`None` when the motion sweep failed: no poses to check).
    pub clearance: Option<ClearanceReport>,
    /// Timings.
    pub timings: MotionTimings,
}

impl RideMotion {
    /// The worst verdict: Fail / Indeterminate / Pass.
    pub fn status(&self) -> Status {
        let m = match &self.motion {
            Err(_) => Status::Fail,
            Ok(r) => match r.verdict() {
                Verdict::Pass => Status::Pass,
                Verdict::Indeterminate => Status::Indeterminate,
                Verdict::Fail => Status::Fail,
            },
        };
        let c = self
            .clearance
            .as_ref()
            .map(|c| c.status())
            .unwrap_or(Status::Pass);
        crate::joint::worst(m, c)
    }
}

/// The motion check of every ride, or the diagnostic that stops a ride before it starts
/// (its setup / build-phase errors, already reported by `datum check`).
pub fn check_rides(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> Vec<Result<RideMotion, Diagnostic>> {
    if design.rides.is_empty() {
        return Vec::new();
    }
    let (solved, _) = crate::assembly::solve_walk(design, graph);
    let setups = ride::setups(design, graph);
    // The geometry once, at the build pose (lazily: only if some ride gets that far).
    let mut lowered: Option<Result<crate::geom::Placements, String>> = None;
    let mut out = Vec::new();
    for (r, s) in setups.into_iter().enumerate() {
        let setup = match s {
            Ok(s) => s,
            Err(d) => {
                out.push(Err(d));
                continue;
            }
        };
        let spec = &design.rides[r];
        let groups = ride_groups(design, graph, &setup);
        let carriers = groups.carriers.clone();
        let canon = crate::joint::Canon::new(design);
        let (kinds, sequence) = link_kinds(design, graph, &setup, &carriers, &canon);
        let names: Vec<String> = kinds.iter().map(|k| k.name.clone()).collect();
        let pattern = match LinkPattern::new(names, sequence) {
            Ok(p) => p,
            Err(e) => {
                out.push(Err(ride::route_error_diag(&e, spec, spec.span, "")));
                continue;
            }
        };
        let n = setup.links.len();
        let m = pattern.period();
        let span = if m < n && n % m == 0 {
            MotionSpan::PatternPeriod
        } else {
            MotionSpan::FullCirculation
        };
        let ride_obj = match setup.ride(pattern.clone()) {
            Ok(r) => r,
            Err(e) => {
                let tspan = spec.tensioner.as_ref().map(|t| t.span).unwrap_or(spec.span);
                out.push(Err(ride::route_error_diag(&e, spec, tspan, "")));
                continue;
            }
        };
        let mut joint_ranges: Vec<route::JointRangeLimit> = Vec::new();
        for j in 0..n {
            let (kp, kn) = (pattern.kind_of((j + n - 1) % n), pattern.kind_of(j));
            if joint_ranges.iter().any(|l| (l.prev, l.next) == (kp, kn)) {
                continue;
            }
            if let Some(l) = setup.joint_range(design, j, kp, kn) {
                joint_ranges.push(l);
            }
        }
        let mspec = MotionSpec {
            span,
            joint_ranges,
            ..MotionSpec::full_circulation(spec.phase)
        };
        let t0 = Instant::now();
        let motion = ride_obj.simulate(&mspec);
        let t_motion = t0.elapsed().as_secs_f64();
        let t1 = Instant::now();
        let clearance = match &motion {
            Err(_) => None,
            Ok(_) => {
                let placements = lowered.get_or_insert_with(|| {
                    crate::geom::lower_with_placements(design, backend)
                        .map_err(|d| {
                            d.first()
                                .map(|d| d.message.clone())
                                .unwrap_or_else(|| "the geometry could not be built".into())
                        })
                        .and_then(|(_, p)| with_hardware(design, graph, &solved, p, backend))
                });
                Some(match placements {
                    Ok(p) => {
                        let p = p.clone();
                        let shared_ride =
                            matches!(spec.assembly, crate::ir::RideAssembly::Thread { .. })
                                .then(|| ride_obj.clone().for_threading_clearance());
                        clearance_sweep(
                            design,
                            graph,
                            &solved,
                            &setup,
                            shared_ride.as_ref().unwrap_or(&ride_obj),
                            &groups,
                            &p,
                            span,
                            spec.phase,
                            backend,
                        )
                    }
                    Err(why) => ClearanceReport {
                        pairs: Vec::new(),
                        samples: 0,
                        kernel_calls: 0,
                        capped: false,
                        unavailable: Some(why.clone()),
                        wheels: Vec::new(),
                    },
                })
            }
        };
        let t_clear = t1.elapsed().as_secs_f64();
        out.push(Ok(RideMotion {
            ride: r,
            setup: setup.clone(),
            kinds,
            span,
            motion,
            clearance,
            timings: MotionTimings {
                motion: t_motion,
                clearance: t_clear,
            },
        }));
    }
    out
}

/// `placements` with every bolt, washer and nut that has a position on the member that carries
/// it. `Err`: one of them could not be placed, so nobody knows what it runs into.
fn with_hardware(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placements: crate::geom::Placements,
    backend: &mut impl GeometryBackend,
) -> Result<crate::geom::Placements, String> {
    use crate::insertion::hardware::{hardware, on_members};
    let handles: Vec<_> = graph
        .parts
        .iter()
        .map(|p| crate::geom::placement_of(&placements, p.shape))
        .collect();
    let mut bodies = Vec::new();
    for h in hardware(design, graph, solved, &handles, backend) {
        for piece in h.pieces.iter().filter(|_| h.located) {
            let (solid, _) = piece
                .solid
                .ok_or_else(|| format!("`{}` could not be placed or measured", piece.name))?;
            bodies.push((h.members.to_vec(), solid));
        }
    }
    on_members(design, graph, placements, &bodies, backend).map_err(|e| e.message)
}

/// The RIGID GROUPS of a ride (W6b): what moves with what, from the connector graph alone
/// (never the placement walk's direction, never a connector's argument order).
///
/// The MOVERS are the links, the wheels and the tensioner's idler; the track is the
/// structure. Leaving out the ride's own connectors and the joints between consecutive
/// links, each connector of a mover `X` leads either to parts that reach nothing but `X`
/// — they HANG on `X` and move with it (a paddle on a link, the crank arm on a sprocket) —
/// or to a SUPPORT (the track or another mover). A wheel turns on exactly ONE connector to
/// what carries it — the structure, or the idler for a wheel on the tensioner's carriage —
/// its BEARING; the idler slides on exactly ONE connector to the structure, its SLIDE SEAT.
/// Everything else on a support side is not part of the mover: a part glued between the
/// frame and a wheel is FRAME (the wheel turns on its own connector to it) — to make such
/// a part turn too, name IT as the wheel. A wheel / idler held by two connectors (or by
/// none) is reported in `locked` (`E0760` at check); any other connector between two
/// groups that move differently is `E0760` too.
#[derive(Clone, Debug, PartialEq)]
pub struct RideGroups {
    /// Per member: how it moves.
    pub carriers: Vec<Carrier>,
    /// Per wheel: its bearing (index into the graph's edges), when it has exactly one.
    pub bearings: Vec<Option<usize>>,
    /// Per wheel: whether it rides on the idler (its bearing leads to the idler).
    pub wheel_idler: Vec<bool>,
    /// The idler's slide seat (index into the graph's edges), when it has exactly one.
    pub slide_seat: Option<usize>,
    /// A wheel or the idler not held by exactly one connector: its support connectors
    /// (graph edge indices; empty = none at all).
    pub locked: Vec<(Carrier, Vec<usize>)>,
}

impl RideGroups {
    /// Whether graph edge `e` is a wheel's bearing or the idler's slide seat — the DESIGNED
    /// turning / sliding contacts.
    pub fn is_seat(&self, e: usize) -> bool {
        self.slide_seat == Some(e) || self.bearings.contains(&Some(e))
    }
}

/// The ride's rigid groups (see [`RideGroups`]).
pub fn ride_groups(design: &Design, graph: &AssemblyGraph, setup: &RideSetup) -> RideGroups {
    let n = graph.parts.len();
    let chain_joints: Vec<usize> = setup.joints.iter().map(|j| j.connector).collect();
    let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
    for (i, e) in graph.edges.iter().enumerate() {
        let usable = design
            .connectors
            .get(e.connector)
            .is_some_and(|c| c.kind.ride().is_none())
            && !chain_joints.contains(&e.connector);
        if usable && e.a < n && e.b < n && e.a != e.b {
            adj[e.a].push((i, e.b));
            adj[e.b].push((i, e.a));
        }
    }
    let mut movers: Vec<(usize, Carrier)> = Vec::new();
    for (k, &l) in setup.links.iter().enumerate() {
        movers.push((l, Carrier::Link(k)));
    }
    for (w, ws) in setup.wheels.iter().enumerate() {
        movers.push((ws.member, Carrier::Wheel(w)));
    }
    // The idler, unless it IS a wheel (a sprocket on the sliding end): then that wheel's
    // one connector to the structure is both its bearing and the slide seat.
    let idler_wheel = setup
        .idler_member
        .and_then(|i| setup.wheels.iter().position(|w| w.member == i));
    if let (Some(i), None) = (setup.idler_member, idler_wheel) {
        movers.push((i, Carrier::Idler));
    }
    let special = |m: usize| m == setup.track_member || movers.iter().any(|&(x, _)| x == m);
    // From `y`, never entering `x`, stopping at every special member: the plain members
    // reached and the special ones met (both sorted).
    let explore = |x: usize, y: usize| -> (Vec<usize>, Vec<usize>) {
        if special(y) {
            return (Vec::new(), vec![y]);
        }
        let mut seen = vec![false; n];
        seen[x] = true;
        seen[y] = true;
        let mut plain = vec![y];
        let mut met = Vec::new();
        let mut queue = std::collections::VecDeque::from([y]);
        while let Some(m) = queue.pop_front() {
            for &(_, z) in &adj[m] {
                if seen[z] {
                    continue;
                }
                seen[z] = true;
                if special(z) {
                    met.push(z);
                } else {
                    plain.push(z);
                    queue.push_back(z);
                }
            }
        }
        plain.sort_unstable();
        met.sort_unstable();
        (plain, met)
    };
    let mut out = RideGroups {
        carriers: vec![Carrier::Static; n],
        bearings: vec![None; setup.wheels.len()],
        wheel_idler: vec![false; setup.wheels.len()],
        slide_seat: None,
        locked: Vec::new(),
    };
    let is_wheel = |m: usize| setup.wheels.iter().any(|w| w.member == m);
    for &(x, c) in &movers {
        if x >= n {
            continue;
        }
        out.carriers[x] = c;
        let mut supports: Vec<(usize, Vec<usize>)> = Vec::new();
        for &(e, y) in &adj[x] {
            let (plain, met) = explore(x, y);
            if met.is_empty() {
                for v in plain {
                    out.carriers[v] = c;
                }
            } else {
                supports.push((e, met));
            }
        }
        let carries = |met: &[usize], m: Option<usize>| m.is_some_and(|m| met.contains(&m));
        match c {
            Carrier::Wheel(w) => {
                let seats: Vec<&(usize, Vec<usize>)> = supports
                    .iter()
                    .filter(|(_, met)| {
                        met.contains(&setup.track_member) || carries(met, setup.idler_member)
                    })
                    .collect();
                if let [(e, met)] = seats.as_slice() {
                    out.bearings[w] = Some(*e);
                    if idler_wheel == Some(w) {
                        out.wheel_idler[w] = true;
                        out.slide_seat = Some(*e);
                    } else {
                        out.wheel_idler[w] =
                            carries(met, setup.idler_member) && !met.contains(&setup.track_member);
                    }
                } else {
                    out.locked
                        .push((c, seats.iter().map(|(e, _)| *e).collect()));
                }
            }
            Carrier::Idler => {
                // A connector to wheels only is THEIR bearing (a wheel on the carriage).
                let seats: Vec<usize> = supports
                    .iter()
                    .filter(|(_, met)| !met.iter().all(|&m| is_wheel(m)))
                    .filter(|(_, met)| met.contains(&setup.track_member))
                    .map(|(e, _)| *e)
                    .collect();
                if let [e] = seats.as_slice() {
                    out.slide_seat = Some(*e);
                } else {
                    out.locked.push((c, seats));
                }
            }
            Carrier::Link(_) | Carrier::Static => {}
        }
    }
    out
}

/// Per chain joint `j`: its own parts — the two link members and the member of its lock
/// collar (a locked joint's third operand), if any.
pub fn joint_parts(design: &Design, graph: &AssemblyGraph, setup: &RideSetup) -> Vec<Vec<usize>> {
    let n = setup.links.len();
    (0..n)
        .map(|j| {
            let rj = &setup.joints[j];
            let mut v = vec![setup.links[(j + n - 1) % n], setup.links[j]];
            if let Some(c) = design.connectors.get(rj.connector) {
                for e in &graph.edges {
                    let Some(l) = design.connectors.get(e.connector) else {
                        continue;
                    };
                    if matches!(l.kind, crate::ir::ConnectorKind::Lock { .. }) && l.a == c.a {
                        for m in [e.a, e.b] {
                            if !v.contains(&m) {
                                v.push(m);
                            }
                        }
                    }
                }
            }
            v
        })
        .collect()
}

/// Per wheel: whether it also slides with the tensioner's idler (its bearing leads to the
/// idler, [`ride_groups`]).
pub fn wheel_with_idler(design: &Design, graph: &AssemblyGraph, setup: &RideSetup) -> Vec<bool> {
    ride_groups(design, graph, setup).wheel_idler
}

/// Per member: how it moves along the ride's circulation ([`ride_groups`]).
pub fn carriers(design: &Design, graph: &AssemblyGraph, setup: &RideSetup) -> Vec<Carrier> {
    ride_groups(design, graph, setup).carriers
}

/// The parts carried by link `k` (its rigid group), each with its placement relative to the
/// link member composed along the group's connectors (a spanning tree in connector order,
/// [`crate::assembly::relative_transform`] per connector).
fn group_relatives(
    design: &Design,
    graph: &AssemblyGraph,
    setup: &RideSetup,
    carriers: &[Carrier],
    k: usize,
) -> Vec<(usize, Transform)> {
    let n = graph.parts.len();
    let root = setup.links[k];
    let chain_joints: Vec<usize> = setup.joints.iter().map(|j| j.connector).collect();
    let mut rel: Vec<Option<Transform>> = vec![None; n];
    rel[root] = Some(Transform::IDENTITY);
    let mut queue = std::collections::VecDeque::from([root]);
    while let Some(cur) = queue.pop_front() {
        let Some(tc) = rel[cur] else { continue };
        for e in &graph.edges {
            let other = if e.a == cur {
                e.b
            } else if e.b == cur {
                e.a
            } else {
                continue;
            };
            if other >= n || rel[other].is_some() || carriers[other] != Carrier::Link(k) {
                continue;
            }
            let usable = design
                .connectors
                .get(e.connector)
                .is_some_and(|c| c.kind.ride().is_none())
                && !chain_joints.contains(&e.connector);
            if !usable {
                continue;
            }
            rel[other] = Some(tc.compose(&crate::assembly::relative_transform(
                design,
                graph,
                e,
                cur,
                other,
                &[],
            )));
            queue.push_back(other);
        }
    }
    rel.into_iter()
        .enumerate()
        .filter_map(|(m, t)| t.map(|t| (m, t)))
        .collect()
}

/// What the bolt, washer or nut of `connector` is, whichever connector it is on. `None`: it
/// has none.
fn hardware_key(design: &Design, canon: &crate::joint::Canon, connector: usize) -> Option<String> {
    let conn = design.connectors.get(connector)?;
    let part = |i: usize| {
        let p = design.standard_parts.get(i);
        p.map(|p| (p.kind, &p.designation))
    };
    if let Some(screw) = conn.fastener() {
        return Some(format!("{:?}+{:?}", part(screw), conn.washer().map(part)));
    }
    if conn.kind != crate::ir::ConnectorKind::PanelMount {
        return None;
    }
    let nut = conn.panel_nut?;
    Some(
        match nut.nut {
            crate::ir::NutRef::Standard(i) => format!("{:?}", part(i)),
            crate::ir::NutRef::Solid(shape) => format!("nut {:?}", canon.id(shape)),
        } + &format!(" under {}", nut.panel_t.to_bits()),
    )
}

/// The link kinds (see the module docs) and the per-link kind sequence.
pub(crate) fn link_kinds(
    design: &Design,
    graph: &AssemblyGraph,
    setup: &RideSetup,
    carriers: &[Carrier],
    canon: &crate::joint::Canon,
) -> (Vec<KindInfo>, Vec<usize>) {
    let n = setup.links.len();
    let bits = |t: &Transform| -> Vec<u64> {
        t.rot
            .iter()
            .flatten()
            .chain(t.trans.iter())
            .map(|v| v.to_bits())
            .collect()
    };
    let joint_key = |j: usize, on_next: bool| -> String {
        let rj = &setup.joints[j];
        let spec = design.joints.get(rj.joint);
        let local = if on_next {
            setup.link_frames[j]
                .inverse()
                .compose(&rj.next_member_frame)
        } else {
            setup.link_frames[(j + n - 1) % n]
                .inverse()
                .compose(&rj.prev_member_frame)
        };
        format!(
            "{:?}|{:?}|{:?}|{:?}|{}|{:?}",
            spec.map(|s| s.kind),
            spec.map(|s| s.style),
            spec.map(|s| s.range),
            spec.map(|s| s.dims),
            rj.mover_next,
            bits(&local)
        )
    };
    let mut keys: Vec<String> = Vec::new();
    let mut seq = Vec::with_capacity(n);
    let mut kinds: Vec<KindInfo> = Vec::new();
    for k in 0..n {
        let m = setup.links[k];
        let shape = graph.parts[m].shape;
        let unique = format!("#unique-link-{k}");
        let Some(cid) = canon.id(shape) else {
            keys.push(unique);
            continue;
        };
        let mut carried: Vec<String> = Vec::new();
        let mut ok = true;
        // Each carried part's placement relative to the link, STRUCTURALLY: composed
        // along its connectors from the link (the closed forms the solve places it by), so
        // identical constructions give bit-identical keys wherever the links sit (never
        // the rounded world placements).
        let rels = group_relatives(design, graph, setup, carriers, k);
        let part = |m: usize| -> Option<String> {
            let (_, rel) = rels.iter().find(|(x, _)| *x == m)?;
            Some(format!(
                "{}@{:?}",
                canon.id(graph.parts[m].shape)?,
                bits(rel)
            ))
        };
        for (o, c) in carriers.iter().enumerate() {
            if *c != Carrier::Link(k) || o == m {
                continue;
            }
            match part(o) {
                Some(p) => carried.push(p),
                None => {
                    ok = false;
                    break;
                }
            }
        }
        // The bolts and nuts on it: parts alike but fastened otherwise are no longer alike. Both
        // members count: a bolt's head bears on the one it clamps, wherever its thread is, and a
        // bolt into a reference is not in yet when the chain is put in.
        for e in &graph.edges {
            let on_link = |m: usize| carriers.get(m) == Some(&Carrier::Link(k));
            if !(on_link(e.a) && on_link(e.b)) {
                continue;
            }
            let Some(hardware) = hardware_key(design, canon, e.connector) else {
                continue;
            };
            let conn = &design.connectors[e.connector];
            let frame =
                crate::assembly::interface_member_frame(design, conn.a, graph.parts[e.a].shape);
            // (The ground is there from the start, whatever it is.)
            let late = [e.a, e.b].map(|m| m != 0 && design.is_environment(graph.parts[m].shape));
            match (part(e.a), part(e.b), frame) {
                (Some(a), Some(b), Ok(Some(f))) => carried.push(format!(
                    "{hardware}@{:?} of {a} on {b}, late {late:?}",
                    bits(&f)
                )),
                _ => ok = false,
            }
        }
        carried.sort();
        let key = if ok {
            format!(
                "{cid}|{:?}|rear:{}|front:{}|carries:{:?}",
                bits(&setup.link_frames[k]),
                joint_key(k, true),
                joint_key((k + 1) % n, false),
                carried
            )
        } else {
            unique
        };
        keys.push(key);
    }
    for (k, key) in keys.iter().enumerate() {
        let kind = match keys[..k].iter().position(|x| x == key) {
            Some(first) => seq[first],
            None => {
                kinds.push(KindInfo {
                    name: format!("K{}", kinds.len() + 1),
                    links: Vec::new(),
                });
                kinds.len() - 1
            }
        };
        kinds[kind].links.push(k);
        seq.push(kind);
    }
    (kinds, seq)
}

/// The ride sampled finely enough that every interval has CERTIFIED motion bounds
/// ([`Ride::motion_between`]) — closure solves only, no kernel — with prefix sums so the
/// motion bound over any run of consecutive intervals is a sum (total variation adds).
struct Partition {
    /// The sampled phases, ascending (`samples[0]` = the span start, the last = its end).
    samples: Vec<RideSample>,
    /// Per link: the prefix sums of the origin travel bounds (`len = samples.len()`).
    travel: Vec<Vec<f64>>,
    /// Per threading interval: each joint's certified parameter variation, when enclosed.
    thread_travel: Vec<Option<Vec<f64>>>,
    /// Per link: the prefix sums of the frame turn bounds.
    turn: Vec<Vec<f64>>,
    /// The prefix sums of the tensioner variation bounds.
    tension: Vec<f64>,
    /// Per sample: the chain placed (member placements rel. the track member).
    placed: Vec<ride::RidePlacement>,
    /// Per wheel, per sample: its turn `θ` from the build pose (rad, about its `+axis`).
    wheel_theta: Vec<Vec<f64>>,
    /// Per wheel, per sample: the chain's material coordinate at its reference station.
    wheel_mu: Vec<Vec<f64>>,
    /// Per wheel: the prefix sums of its turn bounds (rad).
    wheel_turn: Vec<Vec<f64>>,
    /// Per wheel: whether it also slides with the tensioner's idler.
    wheel_idler: Vec<bool>,
    /// How the wheels' turns follow the chain.
    mode: WheelMode,
    /// Whether some interval could not be enclosed even at the finest split (its bounds are
    /// infinite: nothing across it is certified).
    capped: bool,
    /// Whether the last sample is the span's end (a chunk of [`for_chunks`] may stop short).
    complete: bool,
}

/// How a wheel's turn follows the chain ([`ride::WheelSetup`]).
#[derive(Clone, Debug, PartialEq)]
enum WheelMode {
    /// The closed chain circulating from the build pose: the turn accumulates the change
    /// of the material coordinate at the wheel (modulo one lap of chain).
    Circulation,
    /// The open chain THREADED from `entry`: the turn is absolute,
    /// `sign·δ·(μ_build − μ)/p`, with `μ` the material coordinate the chain has at the
    /// wheel's station ([`thread_material`]): read off the chain once it covers the station;
    /// while the head is on the wrap short of the station, that of the chain continued
    /// beyond the head along the pitch circle (the wheel turns with the head, rolling); and
    /// before the head reaches the wrap, parked at the angle the head meets it at.
    Thread {
        /// The entry station (base-route arc length).
        entry: f64,
        /// Per wheel: the material coordinate at its station in the build pose.
        mu_build: Vec<f64>,
    },
}

/// The material coordinate at base-route arc length `sigma` of an OPEN chain threaded from
/// `entry` (`k·p` at joint `k`, linear in arc length along each link): the first link
/// covering the station on the lap that starts at the entry; a station the head has not
/// reached yet reads the head's end (`n·p`).
fn material_in_track(
    pose: &route::ChainPose,
    pitch: f64,
    route_len: f64,
    entry: f64,
    sigma: f64,
) -> f64 {
    let nj = pose.joints.len();
    if nj < 2 || route_len.is_nan() || route_len <= 0.0 {
        return 0.0;
    }
    let sg = entry + (sigma - entry).rem_euclid(route_len);
    for k in 0..nj - 1 {
        let (a, b) = (pose.joints[k].arc, pose.joints[k + 1].arc);
        if sg >= a && sg < b {
            return k as f64 * pitch + pitch * (sg - a) / (b - a).max(1e-12);
        }
    }
    if sg >= pose.joints[nj - 1].arc {
        (nj - 1) as f64 * pitch
    } else {
        0.0
    }
}

/// The material coordinate at wheel `ws`'s station of an open chain threaded from `entry`
/// ([`WheelMode::Thread`]): continuous in the motion. With `σ_in ≤ σ_st` the wrap's start
/// and the station on the lap from the entry and `h` the head's (joint `n`'s) arc:
/// `h ≥ σ_st` — the chain covers the station ([`material_in_track`]); `σ_in ≤ h < σ_st` —
/// `n·p + (σ_st − h)·p / (R·δ)` (on the pitch circle one pitch of chain spans `R·δ` of arc:
/// the chain continued beyond the head, seated); `h < σ_in` — parked at its value for
/// `h = σ_in`. (An entry ON the wrap is refused by the caller.)
fn thread_material(
    pose: &route::ChainPose,
    pitch: f64,
    route_len: f64,
    entry: f64,
    ws: &ride::WheelSetup,
) -> f64 {
    let nj = pose.joints.len();
    if nj < 2 || route_len.is_nan() || route_len <= 0.0 {
        return 0.0;
    }
    let lap = |x: f64| entry + (x - entry).rem_euclid(route_len);
    let st = lap(ws.station);
    let head = pose.joints[nj - 1].arc;
    if head >= st {
        return material_in_track(pose, pitch, route_len, entry, ws.station);
    }
    let win = lap(ws.wrap.0).min(st);
    let per_arc = pitch / (ws.radius * ws.tooth).max(1e-12);
    (nj - 1) as f64 * pitch + (st - head.max(win)) * per_arc
}

impl WheelMode {
    /// The turns of an open chain threaded from `entry`, from the `build` placement.
    fn thread(setup: &RideSetup, build: &ride::RidePlacement, entry: f64) -> Self {
        let route_len = setup.route.length();
        let mu_build = setup
            .wheels
            .iter()
            .map(|w| ride::material_at(&build.pose, setup.chain.pitch, route_len, w.station))
            .collect();
        WheelMode::Thread { entry, mu_build }
    }

    /// Wheel `w`'s `(μ, θ)` with the chain at `pose`, given its previous `(μ, θ)` (the
    /// circulation accumulates from it; `None` = the build pose, θ = 0).
    fn state(
        &self,
        setup: &RideSetup,
        w: usize,
        pose: &route::ChainPose,
        prev: Option<(f64, f64)>,
    ) -> (f64, f64) {
        let ws = &setup.wheels[w];
        let p = setup.chain.pitch;
        let route_len = setup.route.length();
        match self {
            WheelMode::Circulation => {
                let mu = ride::material_at(pose, p, route_len, ws.station);
                let theta = match prev {
                    None => 0.0,
                    Some((pm, pt)) => {
                        let lap = setup.chain.links as f64 * p;
                        let mut d = mu - pm;
                        d -= lap * (d / lap).round();
                        pt - ws.sign * ws.tooth * d / p
                    }
                };
                (mu, theta)
            }
            WheelMode::Thread { entry, mu_build } => {
                let mu = thread_material(pose, p, route_len, *entry, ws);
                let mb = mu_build.get(w).copied().unwrap_or(mu);
                (mu, ws.sign * ws.tooth * (mb - mu) / p)
            }
        }
    }
}

impl Partition {
    #[cfg(test)]
    fn build(
        ride: &Ride<'_>,
        setup: &RideSetup,
        wheel_idler: &[bool],
        start: &RideSample,
        end: f64,
        pitch: f64,
        mode: WheelMode,
    ) -> Result<Partition, RouteError> {
        Self::build_upto(
            ride,
            setup,
            wheel_idler,
            start,
            end,
            pitch,
            mode,
            None,
            |_| true,
        )
    }

    /// Build the partition. With `stop` it ENDS EARLY — at the first step boundary that
    /// has at least `stop` samples — instead of capping the refinement there: the
    /// partition then stops short of `end` (`complete` false) and the caller goes on from
    /// its last sample ([`for_chunks`]). Only a THREADING partition is chunked: its wheel
    /// turns are absolute ([`WheelMode::Thread`]), so a chunk needs nothing of the one
    /// before (a circulation's accumulate from the build pose — never chunked).
    #[allow(clippy::too_many_arguments)]
    fn build_upto(
        ride: &Ride<'_>,
        setup: &RideSetup,
        wheel_idler: &[bool],
        start: &RideSample,
        end: f64,
        pitch: f64,
        mode: WheelMode,
        stop: Option<usize>,
        within_step: impl Fn(&route::LinkMotion) -> bool,
    ) -> Result<Partition, RouteError> {
        let stop = stop.filter(|_| matches!(mode, WheelMode::Thread { .. }));
        // A chunk refines up to a whole cap of samples past its stop (one step never needs
        // more unless an interval is irregular at the finest split anyway).
        let cap = stop.map_or(CLEARANCE_MAX_SAMPLES, |k| {
            k.saturating_add(CLEARANCE_MAX_SAMPLES)
        });
        // Per JOINT travel (an open chain has one more joint than links).
        let n = ride.joint_count();
        let s0 = start.pose().phase;
        let steps = (((end - s0) / (pitch / 8.0)).ceil() as usize).clamp(4, 4096);
        let mut samples = vec![start.clone()];
        let mut motions: Vec<Option<route::LinkMotion>> = Vec::new();
        let mut capped = false;
        let mut complete = true;
        for i in 1..=steps {
            if stop.is_some_and(|k| samples.len() >= k) {
                complete = false;
                break;
            }
            let phase = if i == steps {
                end
            } else {
                s0 + (end - s0) * i as f64 / steps as f64
            };
            let prev = samples.last().cloned().ok_or(RouteError::InvalidMotion {
                reason: "empty partition".into(),
            })?;
            let next = ride.sample_at(phase, Some(prev.pose().tension))?;
            // Depth-first, left first: the samples stay in phase order.
            let mut stack = vec![(prev, next, 0u32)];
            while let Some((a, b, depth)) = stack.pop() {
                match ride.motion_between(&a, &b) {
                    Some(m) if within_step(&m) => {
                        samples.push(b);
                        motions.push(Some(m));
                    }
                    _ if depth < CLEARANCE_MAX_DEPTH && samples.len() < cap => {
                        let mid = 0.5 * (a.pose().phase + b.pose().phase);
                        let hint = 0.5 * (a.pose().tension + b.pose().tension);
                        let m = ride.sample_at(mid, Some(hint))?;
                        stack.push((m.clone(), b, depth + 1));
                        stack.push((a, m, depth + 1));
                    }
                    motion => {
                        capped = true;
                        samples.push(b);
                        motions.push(motion);
                    }
                }
            }
        }
        let len = samples.len();
        let mut travel = vec![vec![0.0; len]; n];
        let mut turn = vec![vec![0.0; len]; n];
        let mut tension = vec![0.0; len];
        for (i, m) in motions.iter().enumerate() {
            for k in 0..n {
                let (dt, dr) = match m {
                    Some(m) => (
                        m.travel.get(k).copied().unwrap_or(f64::INFINITY),
                        m.turn.get(k).copied().unwrap_or(f64::INFINITY),
                    ),
                    None => (f64::INFINITY, f64::INFINITY),
                };
                travel[k][i + 1] = travel[k][i] + dt;
                turn[k][i + 1] = turn[k][i] + dr;
            }
            tension[i + 1] = tension[i] + m.as_ref().map(|m| m.tension).unwrap_or(f64::INFINITY);
        }
        let placed = samples.iter().map(|s| setup.place(s.pose())).collect();
        // The wheels: each turns one tooth angle per pitch of chain passing its reference
        // station (`ride::WheelSetup`). The material coordinate there moves at most as far
        // as the farthest joint along the path (a convex combination of two joints' arc
        // speeds, scaled by p / arc ≤ 1), so the turn over an interval is at most
        // `tooth / p · max_k travel_k`.
        let p = setup.chain.pitch;
        let mut wheel_theta = Vec::with_capacity(setup.wheels.len());
        let mut wheel_turn = Vec::with_capacity(setup.wheels.len());
        let mut wheel_mu = Vec::with_capacity(setup.wheels.len());
        for (wi, w) in setup.wheels.iter().enumerate() {
            let mut theta = Vec::with_capacity(len);
            let mut mus = Vec::with_capacity(len);
            let mut prev: Option<(f64, f64)> = None;
            for s in &samples {
                let (mu, th) = mode.state(setup, wi, s.pose(), prev);
                mus.push(mu);
                theta.push(th);
                prev = Some((mu, th));
            }
            let mut tv = vec![0.0; len];
            for (i, m) in motions.iter().enumerate() {
                let step = match m {
                    Some(m) => w.tooth / p * m.travel.iter().copied().fold(0.0_f64, f64::max),
                    None => f64::INFINITY,
                };
                tv[i + 1] = tv[i] + step;
            }
            wheel_theta.push(theta);
            wheel_turn.push(tv);
            wheel_mu.push(mus);
        }
        let thread_travel = if ride.is_open() {
            motions
                .into_iter()
                .map(|m| m.map(|m| m.param_travel))
                .collect()
        } else {
            Vec::new()
        };
        Ok(Partition {
            samples,
            travel,
            thread_travel,
            turn,
            tension,
            placed,
            wheel_theta,
            wheel_turn,
            wheel_mu,
            wheel_idler: wheel_idler.to_vec(),
            mode,
            capped,
            complete,
        })
    }

    /// The motion bound (mm) of a body carried by `c` at radius `r` over samples `i..j`.
    fn displacement(&self, c: Carrier, r: f64, i: usize, j: usize) -> f64 {
        let n = self.travel.len().max(1);
        let span = |v: &[f64]| v[j] - v[i];
        match c {
            Carrier::Static => 0.0,
            Carrier::Link(k) => {
                0.5 * (span(&self.travel[k]) + span(&self.travel[(k + 1) % n]))
                    + span(&self.turn[k]) * r
            }
            Carrier::Idler => span(&self.tension),
            Carrier::Wheel(w) => {
                span(&self.wheel_turn[w]) * r
                    + if self.wheel_idler.get(w).copied().unwrap_or(false) {
                        span(&self.tension)
                    } else {
                        0.0
                    }
            }
        }
    }
}

/// The clearance sweep's working set (per member).
struct ClearCtx<'r, 'a, B: GeometryBackend> {
    ride: &'r Ride<'a>,
    setup: &'r RideSetup,
    /// Per body: how it moves.
    carriers: Vec<Carrier>,
    /// Per member: its placed handle at the build pose and its build-pose bbox.
    bodies: Vec<Option<(Handle, BBox)>>,
    /// Per member: the max distance of its points from its carrying link's chord midpoint.
    radius: Vec<f64>,
    /// Per body: its parts' build-pose boxes and oriented boxes (one part for a member).
    parts: Vec<Vec<(BBox, Option<Obb>)>>,
    /// The track member's world placement.
    track_world: Transform,
    /// The build-phase placement.
    build: ride::RidePlacement,
    backend: &'r mut B,
    kernel_calls: usize,
    /// Whether the last [`Self::lower_at`] value was a kernel distance (a real sample) rather
    /// than a box bound.
    last_exact: bool,
    /// Wall-clock spent moving bodies / in kernel distances (`DATUM_MOTION_PROFILE=1`).
    prof: (std::time::Duration, std::time::Duration),
}

/// A wheel's axis (world): a point on it with the idler at `placed` and the direction.
fn wheel_axis_of(
    setup: &RideSetup,
    track_world: &Transform,
    w: usize,
    placed: &ride::RidePlacement,
    idler: bool,
) -> ([f64; 3], [f64; 3]) {
    let ws = &setup.wheels[w];
    let mut c = setup.track_frame.apply(ws.center);
    if idler {
        for (ck, ok) in c.iter_mut().zip(placed.idler_offset) {
            *ck += ok;
        }
    }
    let dir = track_world.apply_dir(setup.track_frame.apply_dir(ws.axis));
    (track_world.apply(c), dir)
}

/// The motion (world) of member `m`, carried by `carrier`, from the `build` placement to the
/// chain `placed` with the wheels turned by `thetas` (`wheel_idler`: which wheels slide with
/// the idler).
#[allow(clippy::too_many_arguments)]
pub(crate) fn member_motion(
    setup: &RideSetup,
    track_world: &Transform,
    build: &ride::RidePlacement,
    carrier: Carrier,
    placed: &ride::RidePlacement,
    thetas: &[f64],
    wheel_idler: &[bool],
) -> Transform {
    match carrier {
        Carrier::Wheel(w) => {
            let idler = wheel_idler.get(w).copied().unwrap_or(false);
            let (c0, dir) = wheel_axis_of(setup, track_world, w, build, idler);
            let (c1, _) = wheel_axis_of(setup, track_world, w, placed, idler);
            let theta = thetas.get(w).copied().unwrap_or(0.0);
            let rot =
                Transform::rotation(dir[0], dir[1], dir[2], theta).unwrap_or(Transform::IDENTITY);
            Transform::translation(c1[0], c1[1], c1[2])
                .compose(&rot)
                .compose(&Transform::translation(-c0[0], -c0[1], -c0[2]))
        }
        Carrier::Static => Transform::IDENTITY,
        Carrier::Link(k) => {
            let now = track_world.compose(&placed.links[k]);
            let then = track_world.compose(&build.links[k]);
            now.compose(&then.inverse())
        }
        Carrier::Idler => {
            let d0 = track_world.apply_dir(build.idler_offset);
            let d1 = track_world.apply_dir(placed.idler_offset);
            Transform::translation(d1[0] - d0[0], d1[1] - d0[1], d1[2] - d0[2])
        }
    }
}

/// The wheels' turns (rad, from the build pose) with the CLOSED chain at `pose` (the
/// circulation coupling, [`ride::WheelSetup`]).
pub(crate) fn circulation_turns(
    setup: &RideSetup,
    build: &route::ChainPose,
    pose: &route::ChainPose,
) -> Vec<f64> {
    (0..setup.wheels.len())
        .map(|w| {
            let (mb, _) = WheelMode::Circulation.state(setup, w, build, None);
            WheelMode::Circulation
                .state(setup, w, pose, Some((mb, 0.0)))
                .1
        })
        .collect()
}

impl<B: GeometryBackend> ClearCtx<'_, '_, B> {
    /// A wheel's axis (world): a point on it with the idler at `placed` and the direction.
    fn wheel_axis(
        &self,
        w: usize,
        placed: &ride::RidePlacement,
        idler: bool,
    ) -> ([f64; 3], [f64; 3]) {
        wheel_axis_of(self.setup, &self.track_world, w, placed, idler)
    }

    /// The motion of member `m` from the build pose to sample `i` of `part` (world).
    fn delta(&self, m: usize, part: &Partition, i: usize) -> Transform {
        let thetas: Vec<f64> = part.wheel_theta.iter().map(|t| t[i]).collect();
        self.delta_at(m, &part.placed[i], &thetas, &part.wheel_idler)
    }

    /// The motion of member `m` from the build pose to the chain `placed` with the wheels
    /// turned by `thetas` (world).
    fn delta_at(
        &self,
        m: usize,
        placed: &ride::RidePlacement,
        thetas: &[f64],
        wheel_idler: &[bool],
    ) -> Transform {
        member_motion(
            self.setup,
            &self.track_world,
            &self.build,
            self.carriers[m],
            placed,
            thetas,
            wheel_idler,
        )
    }

    /// Whether body `m` (turned by a wheel) is unchanged by its motion to sample `i`: the
    /// common volume of the body and its moved copy equals the body's volume (within
    /// `1e-6` of it + 0.001 mm³ — kernel round-off). A body or boolean the kernel cannot
    /// measure is NOT symmetric (the caller then takes the complete circulation).
    fn symmetric_under(&mut self, m: usize, part: &Partition, i: usize) -> bool {
        let Some((h, _)) = self.bodies[m] else {
            return false;
        };
        let d = self.delta(m, part, i);
        self.same_volume_after(h, &d)
    }

    fn same_volume_after(&mut self, h: Handle, d: &Transform) -> bool {
        let mark = self.backend.arena_mark();
        let same = (|| {
            let moved = crate::joint::apply_transform(self.backend, h, d).ok()?;
            // (The upper of its bounds: a body that may have changed is not unchanged.)
            let (_, v) = crate::discharge::body_volume(self.backend, h).ok()?;
            let c = self.backend.common_volume(h, moved).ok()?;
            Some(v.is_finite() && c.is_finite() && v - c <= 1e-6 * v + 1e-3)
        })();
        let _ = self.backend.arena_truncate(mark);
        same.unwrap_or(false)
    }

    /// A lower bound of the distance (mm) between members `a` and `b` with the chain at
    /// `pose`: the bounding-box gap when it alone is at least `enough`, else the kernel
    /// distance (never below the box gap). `None`: unmeasurable.
    fn lower(
        &mut self,
        a: usize,
        b: usize,
        part: &Partition,
        i: usize,
        enough: f64,
    ) -> Option<f64> {
        let thetas: Vec<f64> = part.wheel_theta.iter().map(|t| t[i]).collect();
        // The greedy sweep needs only a LOWER bound: a cheap (box) one of at least
        // `CHEAP_ACCEPT` mm is good enough to step on — the kernel is asked only when the
        // boxes come closer than that (or the caller wants more than they show).
        // (Never a smaller cheap bound just because it suffices for one step: values that
        // small would shrink every following step.)
        let _ = enough;
        self.lower_at(
            a,
            b,
            &part.placed[i],
            &thetas,
            &part.wheel_idler,
            CHEAP_ACCEPT,
        )
    }

    /// [`Self::lower`] at an arbitrary posed chain (`placed`, wheel turns `thetas`).
    fn lower_at(
        &mut self,
        a: usize,
        b: usize,
        placed: &ride::RidePlacement,
        thetas: &[f64],
        wheel_idler: &[bool],
        enough: f64,
    ) -> Option<f64> {
        self.last_exact = false;
        let (Some((ha, ba)), Some((hb, bb))) = (self.bodies[a], self.bodies[b]) else {
            return None;
        };
        let (da, db) = (
            self.delta_at(a, placed, thetas, wheel_idler),
            self.delta_at(b, placed, thetas, wheel_idler),
        );
        let mut gap = box_gap(&moved_box(&ba, &da), &moved_box(&bb, &db));
        if gap >= enough {
            return Some(gap);
        }
        // The parts' own boxes: the smallest over the part pairs of the better of the
        // moved boxes' gap and the oriented boxes' separating-axis gap (both sound).
        let mut parts_gap = f64::INFINITY;
        for (pa, oa) in &self.parts[a] {
            for (pb, ob) in &self.parts[b] {
                let mut g = box_gap(&moved_box(pa, &da), &moved_box(pb, &db));
                if let (Some(oa), Some(ob)) = (oa, ob) {
                    g = g.max(obb_gap(oa, &da, ob, &db));
                }
                parts_gap = parts_gap.min(g);
            }
        }
        if parts_gap.is_finite() {
            gap = gap.max(parts_gap);
        }
        if gap >= enough {
            return Some(gap);
        }
        let mark = self.backend.arena_mark();
        // Only the RELATIVE motion matters: `a` moved into `b`'s build-relative pose.
        let rel = db.inverse().compose(&da);
        let t0 = Instant::now();
        let mx = if rel.rot_is_identity_within(0.0) && rel.trans == [0.0; 3] {
            Some(ha)
        } else {
            locate_rigid(self.backend, ha, &rel)
        };
        let my = Some(hb);
        self.prof.0 += t0.elapsed();
        let out = match (mx, my) {
            (Some(x), Some(y)) => {
                self.kernel_calls += 1;
                let t1 = Instant::now();
                // The SEPARATION (0 also for a body wholly inside the other), never the
                // boundary gap: a positive value certifies the pair apart.
                let d = self
                    .backend
                    .separation(x, y)
                    .ok()
                    .filter(|v| v.is_finite())
                    .map(|d| d.max(gap));
                self.prof.1 += t1.elapsed();
                self.last_exact = d.is_some();
                d
            }
            _ => None,
        };
        let _ = self.backend.arena_truncate(mark);
        out
    }
}

/// One pair's certification over the partition: greedy steps from sample to sample, each
/// certified by `(c_i + c_j − D_ij) / 2 > 0` (the Lipschitz split: the two bodies' points
/// move at most `D_ij` in total over the run), halving the step when it is not.
struct PairResult {
    bound: f64,
    min_sampled: (f64, f64),
    status: Status,
}

fn certify_pair<B: GeometryBackend>(
    ctx: &mut ClearCtx<'_, '_, B>,
    part: &Partition,
    a: usize,
    b: usize,
) -> PairResult {
    certify_pair_from(ctx, part, a, b, 0)
}

/// [`certify_pair`] over the partition's samples `from …` only (a threaded link is in the
/// track from there on).
fn certify_pair_from<B: GeometryBackend>(
    ctx: &mut ClearCtx<'_, '_, B>,
    part: &Partition,
    a: usize,
    b: usize,
    from: usize,
) -> PairResult {
    certify_pair_range(ctx, part, a, b, from, part.samples.len() - 1)
}

/// [`certify_pair`] over the partition's samples `from ..= to` only.
fn certify_pair_range<B: GeometryBackend>(
    ctx: &mut ClearCtx<'_, '_, B>,
    part: &Partition,
    a: usize,
    b: usize,
    from: usize,
    to: usize,
) -> PairResult {
    let last = to.min(part.samples.len() - 1);
    let from = from.min(last);
    let (ca, cb) = (ctx.carriers[a], ctx.carriers[b]);
    let (ra, rb) = (ctx.radius[a], ctx.radius[b]);
    let d = |i: usize, j: usize| part.displacement(ca, ra, i, j) + part.displacement(cb, rb, i, j);
    let mut res = PairResult {
        bound: f64::INFINITY,
        min_sampled: (f64::INFINITY, part.samples[from].pose().phase),
        status: Status::Pass,
    };
    let mut memo: Vec<Option<Option<f64>>> = vec![None; last - from + 1];
    let mut eval = |ctx: &mut ClearCtx<'_, '_, B>,
                    i: usize,
                    enough: f64,
                    res: &mut PairResult|
     -> Option<f64> {
        if let Some(v) = memo[i - from] {
            return v;
        }
        let v = ctx.lower(a, b, part, i, enough);
        if let Some(x) = v.filter(|_| ctx.last_exact) {
            if x < res.min_sampled.0 {
                res.min_sampled = (x, part.samples[i].pose().phase);
            }
        }
        memo[i - from] = Some(v);
        v
    };
    // A box gap of twice the whole span's motion certifies everything at once.
    let whole = d(from, last);
    let mut i = from;
    let Some(mut ci) = eval(ctx, from, whole + 1e-9, &mut res) else {
        res.status = Status::Indeterminate;
        res.bound = f64::NEG_INFINITY;
        return res;
    };
    if ci <= CONTACT_TOL {
        res.status = Status::Fail;
        res.bound = ci;
        return res;
    }
    if i == last {
        res.bound = ci;
        return res;
    }
    let (t_pair, mut t_note) = (Instant::now(), Instant::now());
    let k_pair = ctx.kernel_calls;
    while i < last {
        // Profiling: the progress of a long pair.
        if crate::ride_assembly::profiling() && t_note.elapsed().as_secs_f64() > 30.0 {
            t_note = Instant::now();
            eprintln!(
                "[assembly-profile]       pair {a} vs {b}: sample {i}/{last} (from {from}), c = {ci:.4} mm, {} kernel calls, {:.0} s",
                ctx.kernel_calls - k_pair,
                t_pair.elapsed().as_secs_f64()
            );
        }
        // The farthest j whose motion stays under ~1.9 c_i (a guess at c_j ≈ c_i).
        let mut lo = i + 1;
        let mut hi = last;
        while lo < hi {
            let mid = (lo + hi).div_ceil(2);
            if d(i, mid) < 1.9 * ci {
                lo = mid;
            } else {
                hi = mid - 1;
            }
        }
        let mut j = lo;
        loop {
            let dij = d(i, j);
            // Enough for the box gap at j to certify the run by itself.
            let Some(cj) = eval(ctx, j, (dij - ci).max(0.0) + 1e-9, &mut res) else {
                res.status = Status::Indeterminate;
                res.bound = f64::NEG_INFINITY;
                return res;
            };
            if cj <= CONTACT_TOL {
                res.status = Status::Fail;
                res.bound = res.bound.min(cj);
                return res;
            }
            let cert = 0.5 * (ci + cj - dij);
            if cert > 0.0 {
                res.bound = res.bound.min(cert);
                i = j;
                ci = cj;
                break;
            }
            if j == i + 1 {
                // Not certifiable at the partition's resolution: split this interval with
                // fresh samples (closure solves + kernel distances) until it is — unless the
                // pair is already INDETERMINATE: it can no longer pass, so the rest of the
                // run only looks for a contact at the samples (a pair sliding along a face
                // would spend the refinement's whole budget on every interval).
                if res.status == Status::Indeterminate {
                    i = j;
                    ci = cj;
                    break;
                }
                let pa = Pt::of(part, i);
                let pb = Pt::of(part, j);
                let mut budget = 2 * CLEARANCE_MAX_DEPTH as usize * 8;
                match refine(ctx, part, a, b, &pa, ci, &pb, cj, 0, &mut budget, &mut res) {
                    Status::Pass => {}
                    Status::Fail => return res,
                    Status::Indeterminate => {
                        res.status = crate::joint::worst(res.status, Status::Indeterminate);
                        res.bound = f64::NEG_INFINITY;
                    }
                }
                i = j;
                ci = cj;
                break;
            }
            j = i + (j - i) / 2;
        }
    }
    res
}

impl PairResult {
    /// This run followed by the next one (they share their boundary sample).
    fn then(self, next: PairResult) -> PairResult {
        PairResult {
            bound: self.bound.min(next.bound),
            min_sampled: if next.min_sampled.0 < self.min_sampled.0 {
                next.min_sampled
            } else {
                self.min_sampled
            },
            status: crate::joint::worst(self.status, next.status),
        }
    }
}

/// The partition from `start` to `end` STREAMED in chunks of about `chunk` samples
/// ([`Partition::build_upto`]; consecutive chunks share their boundary sample), each handed
/// to `f` in phase order — the memory of one chunk, whatever the window's length. At most
/// [`THREAD_MAX_SAMPLES`] samples in all. Returns the samples, whether an interval was
/// irregular at the finest split (`capped`: its bounds are infinite) and whether the
/// partition is COMPLETE (a budget spent before `end` leaves the rest uncovered: nothing
/// there is certified).
#[allow(clippy::too_many_arguments)]
fn for_chunks(
    ride: &Ride<'_>,
    setup: &RideSetup,
    wheel_idler: &[bool],
    start: &RideSample,
    end: f64,
    pitch: f64,
    mode: &WheelMode,
    chunk: usize,
    mut f: impl FnMut(&Partition),
) -> Result<(usize, bool, bool), RouteError> {
    let mut from = start.clone();
    let (mut total, mut capped) = (1usize, false);
    loop {
        let part = Partition::build_upto(
            ride,
            setup,
            wheel_idler,
            &from,
            end,
            pitch,
            mode.clone(),
            Some(chunk.max(2)),
            |_| true,
        )?;
        total += part.samples.len().saturating_sub(1);
        capped |= part.capped;
        f(&part);
        if part.complete {
            return Ok((total, capped, true));
        }
        if total >= THREAD_MAX_SAMPLES {
            return Ok((total, capped, false));
        }
        from = match part.samples.last() {
            Some(s) => s.clone(),
            None => return Ok((total, capped, false)),
        };
    }
}

/// Runs that need direct static clearance checks. An interval can borrow the circulating
/// link's verdict only if both joint parameters stay within the pitch pad and the resulting
/// body displacement is bounded. An unenclosed interval must be checked directly.
#[allow(clippy::too_many_arguments)]
fn shared_runs(
    ride: &Ride<'_>,
    part: &Partition,
    link: usize,
    from: usize,
    moved: &[(f64, f64)],
    pitch: f64,
    reach: f64,
    radius: f64,
) -> Vec<(usize, usize)> {
    let last = part.samples.len() - 1;
    let route = ride.route();
    let route_len = route.length();
    let skip = |i: usize| -> bool {
        let Some(Some(travel)) = part.thread_travel.get(i) else {
            return false;
        };
        let du = [travel[link], travel[link + 1]];
        let sample = &part.samples[i];
        let joints = &sample.pose().joints;
        let (a, b) = (joints[link], joints[link + 1]);
        let lo = a.arc - pitch;
        let hi = b.arc + pitch;
        if !du.iter().all(|d| d.is_finite())
            || route.arc_at_param(a.param - du[0]) < lo
            || route.arc_at_param(b.param + du[1]) > hi
        {
            return false;
        }
        let base = lo.div_euclid(route_len) * route_len;
        if hi - lo >= route_len
            || moved.iter().any(|&(s0, s1)| {
                [base, base + route_len]
                    .iter()
                    .any(|off| s1 + off >= lo && s0 + off <= hi)
            })
        {
            return false;
        }
        ride.shared_pose_bound(sample, link, du, reach, radius, SHARED_PATH_EPS)
            .is_some_and(|bound| bound <= SHARED_POSE_TOL)
    };
    if from >= last {
        return vec![(last, last)];
    }
    let mut runs: Vec<(usize, usize)> = Vec::new();
    for i in from..last {
        if skip(i) {
            continue;
        }
        match runs.last_mut() {
            Some(run) if run.1 == i => run.1 += 1,
            _ => runs.push((i, i + 1)),
        }
    }
    runs
}

/// A posed chain for the refinement (see [`refine`]).
struct Pt {
    sample: RideSample,
    thetas: Vec<f64>,
    mus: Vec<f64>,
}

impl Pt {
    fn of(part: &Partition, i: usize) -> Pt {
        Pt {
            sample: part.samples[i].clone(),
            thetas: part.wheel_theta.iter().map(|t| t[i]).collect(),
            mus: part.wheel_mu.iter().map(|m| m[i]).collect(),
        }
    }
}

/// A body's motion bound (mm) over one interval with motion bounds `m` (see
/// [`Partition::displacement`]).
fn displacement_from(
    setup: &RideSetup,
    wheel_idler: &[bool],
    c: Carrier,
    r: f64,
    m: &route::LinkMotion,
) -> f64 {
    let n = m.travel.len().max(1);
    match c {
        Carrier::Static => 0.0,
        Carrier::Link(k) => {
            0.5 * (m.travel.get(k).copied().unwrap_or(f64::INFINITY)
                + m.travel.get((k + 1) % n).copied().unwrap_or(f64::INFINITY))
                + m.turn.get(k).copied().unwrap_or(f64::INFINITY) * r
        }
        Carrier::Idler => m.tension,
        Carrier::Wheel(w) => {
            let ws = &setup.wheels[w];
            r * ws.tooth / setup.chain.pitch * m.travel.iter().copied().fold(0.0_f64, f64::max)
                + if wheel_idler.get(w).copied().unwrap_or(false) {
                    m.tension
                } else {
                    0.0
                }
        }
    }
}

/// Certify pair `(a, b)` over the interval between `pa` and `pb` (lower bounds `ca` / `cb`)
/// by bisection with fresh samples: the Lipschitz split `(c_a + c_b − D) / 2 > 0` on each
/// piece (the motion bound of the piece from [`Ride::motion_between`]), the kernel distance
/// at each new sample. `budget` caps the new samples.
#[allow(clippy::too_many_arguments)]
fn refine<B: GeometryBackend>(
    ctx: &mut ClearCtx<'_, '_, B>,
    part: &Partition,
    a: usize,
    b: usize,
    pa: &Pt,
    ca: f64,
    pb: &Pt,
    cb: f64,
    depth: u32,
    budget: &mut usize,
    res: &mut PairResult,
) -> Status {
    let (cra, crb) = (ctx.carriers[a], ctx.carriers[b]);
    let (ra, rb) = (ctx.radius[a], ctx.radius[b]);
    if let Some(m) = ctx.ride.motion_between(&pa.sample, &pb.sample) {
        let d = displacement_from(ctx.setup, &part.wheel_idler, cra, ra, &m)
            + displacement_from(ctx.setup, &part.wheel_idler, crb, rb, &m);
        let cert = 0.5 * (ca + cb - d);
        if cert > 0.0 {
            res.bound = res.bound.min(cert);
            return Status::Pass;
        }
    }
    if depth >= CLEARANCE_MAX_DEPTH || *budget == 0 {
        return Status::Indeterminate;
    }
    *budget -= 1;
    let (fa, fb) = (pa.sample.pose(), pb.sample.pose());
    let mid = 0.5 * (fa.phase + fb.phase);
    let Ok(sample) = ctx
        .ride
        .sample_at(mid, Some(0.5 * (fa.tension + fb.tension)))
    else {
        return Status::Indeterminate;
    };
    let placed = ctx.setup.place(sample.pose());
    let mut thetas = Vec::with_capacity(ctx.setup.wheels.len());
    let mut mus = Vec::with_capacity(ctx.setup.wheels.len());
    for w in 0..ctx.setup.wheels.len() {
        let (mu, th) =
            part.mode
                .state(ctx.setup, w, sample.pose(), Some((pa.mus[w], pa.thetas[w])));
        thetas.push(th);
        mus.push(mu);
    }
    // A cheap (box) bound of at least `CHEAP_ACCEPT` mm is a sound lower bound to split on,
    // as in the greedy sweep: the kernel only when the boxes come closer than that.
    let Some(cm) = ctx.lower_at(a, b, &placed, &thetas, &part.wheel_idler, CHEAP_ACCEPT) else {
        return Status::Indeterminate;
    };
    if ctx.last_exact && cm < res.min_sampled.0 {
        res.min_sampled = (cm, mid);
    }
    if cm <= CONTACT_TOL {
        res.status = Status::Fail;
        res.bound = res.bound.min(cm);
        return Status::Fail;
    }
    let pm = Pt {
        sample,
        thetas,
        mus,
    };
    let left = refine(ctx, part, a, b, pa, ca, &pm, cm, depth + 1, budget, res);
    if left == Status::Fail {
        return left;
    }
    let right = refine(ctx, part, a, b, &pm, cm, pb, cb, depth + 1, budget, res);
    crate::joint::worst(left, right)
}

/// The motion step (mm of the bodies' motion bound) between two interference samples of
/// a designed contact: translations (the idler sliding) finely, rotations (a wheel turning
/// on its seat) coarser.
const CONTACT_STEP_SLIDE: f64 = 0.05;
const CONTACT_STEP_TURN: f64 = 0.5;

fn contact_spacing(ca: Carrier, cb: Carrier) -> f64 {
    let turning = matches!(ca, Carrier::Wheel(_)) || matches!(cb, Carrier::Wheel(_));
    if turning {
        CONTACT_STEP_TURN
    } else {
        CONTACT_STEP_SLIDE
    }
}

/// The common volume (mm³) a DESIGNED contact may show at a sample: the kernel's round-off
/// for two bodies that only touch (as [`ClearCtx::symmetric_under`]'s), nothing more. The
/// check is on the NOMINAL geometry, and a sliding / turning contact touches at a face (a
/// common volume of exactly 0): any real overlap is the design running into its support.
/// The print tolerance is NOT a licence for it — 1 mm³ (the press-fit allowance of the
/// static checks) is a Ø14 post pressed 0.1 mm into an end stop, the very scale of an FDM
/// print's tolerance, so a rub that size could print as a jam. (A feature thinner than the
/// sampling step, ≤ 0.05 mm of sliding / 0.5 mm of turning, could still slip between
/// samples, as in the insertion sweep.)
pub const CONTACT_ALLOWANCE: f64 = 1e-3;

/// A designed contact's check (see [`ClearancePair::contact`]): the common volume of the two
/// bodies at partition samples no farther apart than the contact step (by the certified
/// motion bound), FAIL above [`CONTACT_ALLOWANCE`] — the
/// idler running into an end stop, a wheel turning into its support. Sampled like the
/// insertion sweep (a feature thinner than the step could slip between samples).
fn contact_pair<B: GeometryBackend>(
    ctx: &mut ClearCtx<'_, '_, B>,
    part: &Partition,
    a: usize,
    b: usize,
) -> ClearancePair {
    let last = part.samples.len() - 1;
    let (ca, cb) = (ctx.carriers[a], ctx.carriers[b]);
    let (ra, rb) = (ctx.radius[a], ctx.radius[b]);
    let step = contact_spacing(ca, cb);
    let mut worst = (0.0_f64, part.samples[0].pose().phase);
    let mut status = Status::Pass;
    let mut kept = 0usize;
    let mut i = 0usize;
    loop {
        let measured = (|| -> Option<f64> {
            let (Some((ha, _)), Some((hb, _))) = (ctx.bodies[a], ctx.bodies[b]) else {
                return None;
            };
            let (da, db) = (ctx.delta(a, part, i), ctx.delta(b, part, i));
            let mark = ctx.backend.arena_mark();
            let v = (|| {
                let x = crate::joint::apply_transform(ctx.backend, ha, &da).ok()?;
                let y = crate::joint::apply_transform(ctx.backend, hb, &db).ok()?;
                ctx.kernel_calls += 1;
                ctx.backend
                    .common_volume(x, y)
                    .ok()
                    .filter(|v| v.is_finite())
            })();
            let _ = ctx.backend.arena_truncate(mark);
            v
        })();
        kept += 1;
        match measured {
            Some(v) => {
                if v > worst.0 {
                    worst = (v, part.samples[i].pose().phase);
                }
                if v > CONTACT_ALLOWANCE {
                    status = Status::Fail;
                    break;
                }
            }
            None => status = crate::joint::worst(status, Status::Indeterminate),
        }
        if i >= last || kept > CLEARANCE_MAX_SAMPLES {
            if i < last {
                status = crate::joint::worst(status, Status::Indeterminate);
            }
            break;
        }
        let displacement = |j| part.displacement(ca, ra, i, j) + part.displacement(cb, rb, i, j);
        let (next, enclosed) = contact_step(i, last, step, displacement);
        if !enclosed {
            status = crate::joint::worst(status, Status::Indeterminate);
        }
        i = next;
    }
    ClearancePair {
        a,
        b,
        min_sampled: 0.0,
        phase: worst.1,
        bound: 0.0,
        status,
        contact: Some(worst.0),
    }
}

/// Keep sampling after an unenclosed interval so a measured interference can still fail.
fn contact_step(
    i: usize,
    last: usize,
    step: f64,
    displacement: impl Fn(usize) -> f64,
) -> (usize, bool) {
    let mut next = i + 1;
    let first = displacement(next);
    if !first.is_finite() || first > step {
        return (next, false);
    }
    while next < last {
        let d = displacement(next + 1);
        if !d.is_finite() || d > step {
            break;
        }
        next += 1;
    }
    (next, true)
}

/// The axis-aligned box of `b` moved rigidly by `t` (conservative: the moved corners'
/// box).
fn moved_box(b: &BBox, t: &Transform) -> BBox {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &x in &[b.min[0], b.max[0]] {
        for &y in &[b.min[1], b.max[1]] {
            for &z in &[b.min[2], b.max[2]] {
                let p = t.apply([x, y, z]);
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
    }
    BBox { min: lo, max: hi }
}

/// A lower bound of the distance between two boxes (0 when they touch / overlap): the
/// Euclidean gap of the per-axis separations.
fn box_gap(a: &BBox, b: &BBox) -> f64 {
    let mut s = 0.0;
    for k in 0..3 {
        let g = (a.min[k] - b.max[k]).max(b.min[k] - a.max[k]).max(0.0);
        s += g * g;
    }
    s.sqrt()
}

/// Every member's placed body at the build pose (handle + box) and its radius about what
/// carries it: a link's members about the link's chord midpoint, a wheel's about its axis
/// LINE (the farthest box corner); 0 otherwise.
#[allow(clippy::too_many_arguments)]
#[allow(clippy::type_complexity)]
fn bodies_and_radii(
    graph: &AssemblyGraph,
    solved: &SolveResult,
    setup: &RideSetup,
    carriers: &[Carrier],
    wheel_idler: &[bool],
    placements: &crate::geom::Placements,
    track_world: &Transform,
    build: &ride::RidePlacement,
    backend: &mut impl GeometryBackend,
) -> (Vec<Option<(Handle, BBox)>>, Vec<f64>, Vec<Option<Obb>>) {
    let n = graph.parts.len();
    let mut bodies = Vec::with_capacity(n);
    let finite = |b: &BBox| {
        (0..3).all(|k| b.min[k].is_finite() && b.max[k].is_finite() && b.min[k] <= b.max[k])
    };
    for p in &graph.parts {
        let h = crate::geom::placement_of(placements, p.shape);
        let b = h.and_then(|h| backend.measure_bbox(h).ok().map(|b| (h, b)));
        bodies.push(b.filter(|(_, b)| finite(b)));
    }
    // Each body's box in its own member's frame (tight for a turned link), as an oriented
    // box at the build pose: a cheap, sound distance lower bound once moved.
    let obbs: Vec<Option<Obb>> = (0..n)
        .map(|m| {
            let (h, _) = bodies[m]?;
            let frame = solved.placement(m)?;
            let mark = backend.arena_mark();
            let local = locate_rigid(backend, h, &frame.inverse())
                .and_then(|l| backend.measure_bbox(l).ok());
            let _ = backend.arena_truncate(mark);
            let b = local.filter(finite)?;
            Some(Obb {
                frame,
                center: [
                    0.5 * (b.min[0] + b.max[0]),
                    0.5 * (b.min[1] + b.max[1]),
                    0.5 * (b.min[2] + b.max[2]),
                ],
                half: [
                    0.5 * (b.max[0] - b.min[0]),
                    0.5 * (b.max[1] - b.min[1]),
                    0.5 * (b.max[2] - b.min[2]),
                ],
            })
        })
        .collect();
    let radius: Vec<f64> = (0..n)
        .map(|m| match (carriers[m], bodies[m]) {
            (Carrier::Link(k), Some((_, b))) => {
                let f = track_world
                    .compose(&build.links[k])
                    .compose(&setup.link_frames[k]);
                let mid = f.apply([0.5 * setup.chain.pitch, 0.0, 0.0]);
                crate::joint::reach_from(mid, &b)
            }
            // A wheel's bodies: the farthest box corner from its axis LINE.
            (Carrier::Wheel(w), Some((_, b))) => {
                let ws = &setup.wheels[w];
                let mut c = setup.track_frame.apply(ws.center);
                if wheel_idler.get(w).copied().unwrap_or(false) {
                    for (ck, ok) in c.iter_mut().zip(build.idler_offset) {
                        *ck += ok;
                    }
                }
                let c = track_world.apply(c);
                let d = track_world.apply_dir(setup.track_frame.apply_dir(ws.axis));
                let mut r: f64 = 0.0;
                for &x in &[b.min[0], b.max[0]] {
                    for &y in &[b.min[1], b.max[1]] {
                        for &z in &[b.min[2], b.max[2]] {
                            let v = [x - c[0], y - c[1], z - c[2]];
                            let a = v[0] * d[0] + v[1] * d[1] + v[2] * d[2];
                            let q = [v[0] - a * d[0], v[1] - a * d[1], v[2] - a * d[2]];
                            r = r.max((q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt());
                        }
                    }
                }
                r
            }
            _ => 0.0,
        })
        .collect();
    (bodies, radius, obbs)
}

/// A body's ORIENTED box: `half` extents about `center`, both in the coordinates of
/// `frame` (its member's world placement at the build pose).
#[derive(Clone, Copy, Debug)]
struct Obb {
    frame: Transform,
    center: [f64; 3],
    half: [f64; 3],
}

/// `h` moved rigidly by `t` for a query (the backend's cheap [`GeometryBackend::locate`]).
fn locate_rigid(backend: &mut impl GeometryBackend, h: Handle, t: &Transform) -> Option<Handle> {
    let (axis, angle) = t.axis_angle()?;
    let angle = if angle.abs() < 1e-15 { 0.0 } else { angle };
    backend.locate(h, axis, angle, t.trans).ok()
}

/// A lower bound of the distance between two oriented boxes, each moved by its own `d`
/// (from the build pose): the largest gap of their projections on the separating-axis
/// candidates (the 3 + 3 face normals and their 9 cross products). Projection on a unit
/// axis is 1-Lipschitz, so every gap is a lower bound; 0 when no axis separates them.
fn obb_gap(a: &Obb, da: &Transform, b: &Obb, db: &Transform) -> f64 {
    let fa = da.compose(&a.frame);
    let fb = db.compose(&b.frame);
    let ca = fa.apply(a.center);
    let cb = fb.apply(b.center);
    let col = |t: &Transform, i: usize| [t.rot[0][i], t.rot[1][i], t.rot[2][i]];
    let ax: [[f64; 3]; 3] = [col(&fa, 0), col(&fa, 1), col(&fa, 2)];
    let bx: [[f64; 3]; 3] = [col(&fb, 0), col(&fb, 1), col(&fb, 2)];
    let dot = |u: [f64; 3], v: [f64; 3]| u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let d = [cb[0] - ca[0], cb[1] - ca[1], cb[2] - ca[2]];
    let gap_on = |l: [f64; 3]| {
        let m = dot(l, l).sqrt();
        if m < 1e-9 {
            return 0.0;
        }
        let l = [l[0] / m, l[1] / m, l[2] / m];
        let ra: f64 = (0..3).map(|i| a.half[i] * dot(l, ax[i]).abs()).sum();
        let rb: f64 = (0..3).map(|i| b.half[i] * dot(l, bx[i]).abs()).sum();
        dot(l, d).abs() - ra - rb
    };
    let mut best: f64 = 0.0;
    for i in 0..3 {
        best = best.max(gap_on(ax[i])).max(gap_on(bx[i]));
        for v in bx {
            let u = ax[i];
            best = best.max(gap_on([
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ]));
        }
    }
    // A rounding margin: the boxes are exact up to the kernel's box tolerance only.
    (best - 1e-6).max(0.0)
}

/// The clearance sweep of one ride (see the module docs).
#[allow(clippy::too_many_arguments)]
fn clearance_sweep(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    setup: &RideSetup,
    ride_obj: &Ride<'_>,
    groups: &RideGroups,
    placements: &crate::geom::Placements,
    span: MotionSpan,
    start: f64,
    backend: &mut impl GeometryBackend,
) -> ClearanceReport {
    let n = graph.parts.len();
    let carriers = &groups.carriers[..];
    let wheel_idler = &groups.wheel_idler[..];
    let unavailable = |why: String| ClearanceReport {
        pairs: Vec::new(),
        samples: 0,
        kernel_calls: 0,
        capped: false,
        unavailable: Some(why),
        wheels: Vec::new(),
    };
    let Some(track_world) = solved.placement(setup.track_member) else {
        return unavailable("the track member is not placed".into());
    };
    let build = match setup.place_at(start) {
        Ok(p) => p,
        Err(e) => return unavailable(format!("the build pose cannot be solved: {e}")),
    };
    let (bodies, radius, obbs) = bodies_and_radii(
        graph,
        solved,
        setup,
        carriers,
        wheel_idler,
        placements,
        &track_world,
        &build,
        backend,
    );
    // The pairs: every moving body against every body it moves relative to, except a
    // link against its own joint partners (the joint proofs' business) and two members
    // joined directly by a connector other than the ride (the idler on its seat, a paddle
    // on its link: they touch by design — the contact is the mate).
    // A chain joint's own parts (its two links and its lock collar): their relative motion
    // is the joint's, inside its certified operating range (E0757), and the joint proofs
    // certify them clear over that whole range (the free-motion proof, the mover against
    // the receiver and against the lock collar's part) — E0734.
    let parts = joint_parts(design, graph, setup);
    let adjacent = |a: usize, b: usize| parts.iter().any(|p| p.contains(&a) && p.contains(&b));
    let mated = |a: usize, b: usize| {
        graph.edges.iter().any(|e| {
            ((e.a == a && e.b == b) || (e.a == b && e.b == a))
                && design
                    .connectors
                    .get(e.connector)
                    .is_some_and(|c| c.kind.ride().is_none())
        })
    };
    // The designed contacts: exactly the wheels' bearings and the idler's slide seat.
    let seat =
        |a: usize, b: usize| {
            graph.edges.iter().enumerate().any(|(i, e)| {
                ((e.a == a && e.b == b) || (e.a == b && e.b == a)) && groups.is_seat(i)
            })
        };
    let mut pairs = Vec::new();
    let mut contacts = Vec::new();
    for a in 0..n {
        for b in (a + 1)..n {
            let (ca, cb) = (carriers[a], carriers[b]);
            if ca == cb || adjacent(a, b) {
                continue;
            }
            // Order: the moving one first.
            let (x, y) = if ca == Carrier::Static {
                (b, a)
            } else {
                (a, b)
            };
            if mated(a, b) {
                // A wheel on its bearing / the idler on its slide seat: a designed turning /
                // sliding contact (every other mated pair on different carriers is E0760 at
                // check).
                if seat(a, b) {
                    contacts.push((x, y));
                }
                continue;
            }
            pairs.push((x, y));
        }
    }
    pairs.sort_unstable();
    contacts.sort_unstable();
    if pairs.is_empty() && contacts.is_empty() {
        return ClearanceReport {
            pairs: Vec::new(),
            samples: 0,
            kernel_calls: 0,
            capped: false,
            unavailable: None,
            wheels: Vec::new(),
        };
    }
    // The partition (closure solves only), then each pair over it.
    let first = match ride_obj.sample_at(start, None) {
        Ok(f) => f,
        Err(e) => return unavailable(format!("the chain could not be posed: {e}")),
    };
    // A closure enclosure may still move a large wheel farther than its bearing's
    // sampling step. Refine both circulation partitions against the actual seat radii.
    let seats: Vec<_> = contacts
        .iter()
        .map(|&(a, b)| (carriers[a], radius[a], carriers[b], radius[b]))
        .collect();
    let partition_at = |end| {
        Partition::build_upto(
            ride_obj,
            setup,
            wheel_idler,
            &first,
            end,
            setup.chain.pitch,
            WheelMode::Circulation,
            None,
            |m| {
                seats.iter().all(|&(a, ra, b, rb)| {
                    let travel = displacement_from(setup, wheel_idler, a, ra, m)
                        + displacement_from(setup, wheel_idler, b, rb, m);
                    travel <= contact_spacing(a, b)
                })
            },
        )
    };
    let part = match ride_obj
        .span_from(span, &first)
        .and_then(|(end, _)| partition_at(end))
    {
        Ok(p) => p,
        Err(e) => return unavailable(format!("the chain could not be posed: {e}")),
    };
    let body_parts: Vec<Vec<(BBox, Option<Obb>)>> = (0..n)
        .map(|m| {
            bodies[m]
                .map(|(_, b)| vec![(b, obbs[m])])
                .unwrap_or_default()
        })
        .collect();
    let mut ctx = ClearCtx {
        ride: ride_obj,
        setup,
        carriers: carriers.to_vec(),
        bodies,
        radius,
        parts: body_parts,
        track_world,
        build,
        backend,
        kernel_calls: 0,
        last_exact: false,
        prof: Default::default(),
    };
    // WHEELS over a pattern period: after it the wheel has turned by exactly m tooth
    // angles, so the period covers every configuration of a body it turns only if that
    // body is SYMMETRIC under the rotation — checked with the kernel (common volume of the
    // body and its rotated copy equals its volume). PER PART, as the threading does: a part
    // symmetric only OUTSIDE a core about the axis (half the pitch radius: a cross-pin hole
    // in a shaft) is checked by that outside and the core's cylinder; any other unsymmetric
    // part (a crank arm, a knob) by its TURNING ENVELOPE (a solid of revolution holding
    // every turn of it). Both stand-ins are rotation-invariant where they replace the part,
    // so the period covers them. A part whose stand-in is not certified clear of everything
    // (or that has none) takes the complete circulation with its real body — ALL its pairs:
    // a link of a kind meets it at another turn on every pass, so one pair's lap is not
    // enough. A designed contact (a wheel on its bearing) of an unsymmetric part always
    // takes the complete circulation (a stand-in would sit in its seat).
    let mut notes = Vec::new();
    // Per member: the bodies standing in for it over the period (`None`: itself).
    let mut subst: Vec<Option<Vec<usize>>> = vec![None; n];
    // Per member: how an unsymmetric wheel part is covered (for the report).
    let mut covers: Vec<Option<WheelCover>> = vec![None; n];
    for (w, ws) in setup.wheels.iter().enumerate() {
        let last = part.samples.len() - 1;
        let turn = part.wheel_theta[w][last];
        let symmetric = if span == MotionSpan::FullCirculation {
            None
        } else {
            let turned: Vec<usize> = (0..n)
                .filter(|&m| carriers[m] == Carrier::Wheel(w))
                .collect();
            let mut all = true;
            for m in turned {
                if ctx.symmetric_under(m, &part, last) {
                    continue;
                }
                all = false;
                let rho = 0.5 * ws.radius;
                let split = ctx
                    .wheel_core(m, w, wheel_idler, rho)
                    .filter(|&(nb, _)| ctx.symmetric_under(nb, &part, last));
                let cover = match split {
                    Some((nb, core)) => {
                        subst[m] = Some(vec![nb, core]);
                        WheelCover::Outside { core: rho }
                    }
                    None => match ctx.turning_envelope(m, wheel_idler) {
                        Some(e) => {
                            subst[m] = Some(vec![e]);
                            WheelCover::Envelope
                        }
                        None => WheelCover::Full,
                    },
                };
                if profiling() {
                    eprintln!("[motion-profile] wheel #{w} part {m}: {cover:?}");
                }
                covers[m] = Some(cover);
            }
            Some(all)
        };
        notes.push(WheelNote {
            member: ws.member,
            tooth: ws.tooth,
            sign: ws.sign,
            period_turn: turn,
            symmetric,
            parts: Vec::new(),
        });
    }
    let record = |calls: usize, a: usize, b: usize, r: &PairResult, t0: Instant| {
        if profiling() {
            eprintln!(
                "[motion-profile] pair {a}/{b} ({:?}/{:?}): {calls} kernel calls, {:.2} s, min {:.3} mm, {:?}",
                carriers[a],
                carriers[b],
                t0.elapsed().as_secs_f64(),
                r.min_sampled.0,
                r.status
            );
        }
    };
    // Pass 1: every pair over the period, an unsymmetric part by its stand-in.
    let mut results = Vec::with_capacity(pairs.len());
    for &(a, b) in &pairs {
        if [a, b]
            .iter()
            .any(|&m| matches!(covers[m], Some(WheelCover::Full)))
        {
            results.push(None);
            continue; // the complete circulation, below
        }
        let (k0, t0) = (ctx.kernel_calls, Instant::now());
        let xs = subst[a].as_deref().unwrap_or(std::slice::from_ref(&a));
        let ys = subst[b].as_deref().unwrap_or(std::slice::from_ref(&b));
        let mut r: Option<PairResult> = None;
        'stand: for &x in xs {
            for &y in ys {
                let ri = certify_pair(&mut ctx, &part, x, y);
                let failed = ri.status == Status::Fail;
                r = Some(match r.take() {
                    Some(p) => p.then(ri),
                    None => ri,
                });
                if failed {
                    break 'stand;
                }
            }
        }
        let r = r.expect("each member has a body index or a nonempty substitute");
        record(ctx.kernel_calls - k0, a, b, &r, t0);
        if r.status != Status::Pass {
            // A stand-in not certified clear: its part takes the complete circulation.
            for m in [a, b] {
                if subst[m].is_some() {
                    covers[m] = Some(WheelCover::Full);
                }
            }
        }
        results.push(Some(r));
    }
    let on_full = |m: usize| matches!(covers[m], Some(WheelCover::Full));
    let unsymmetric = |m: usize| covers[m].is_some();
    let full = if (0..n).any(on_full)
        || contacts
            .iter()
            .any(|&(a, b)| unsymmetric(a) || unsymmetric(b))
    {
        let end = first.pose().phase + setup.route.length();
        match partition_at(end) {
            Ok(p) => Some(p),
            Err(e) => return unavailable(format!("the chain could not be posed: {e}")),
        }
    } else {
        None
    };
    // Pass 2: every pair of a part on the complete circulation, with the real bodies.
    let mut report_pairs: Vec<ClearancePair> = Vec::with_capacity(pairs.len());
    for ((a, b), period_result) in pairs.iter().copied().zip(results) {
        let r = match (&full, on_full(a) || on_full(b)) {
            (Some(f), true) => {
                let (k0, t0) = (ctx.kernel_calls, Instant::now());
                let r = certify_pair(&mut ctx, f, a, b);
                record(ctx.kernel_calls - k0, a, b, &r, t0);
                r
            }
            _ => period_result.expect("each pair outside the full lap was checked in the period"),
        };
        report_pairs.push(ClearancePair {
            a,
            b,
            min_sampled: r.min_sampled.0,
            phase: r.min_sampled.1,
            bound: r.bound.min(r.min_sampled.0),
            status: r.status,
            contact: None,
        });
    }
    for &(a, b) in &contacts {
        let which = match &full {
            Some(f) if unsymmetric(a) || unsymmetric(b) => f,
            _ => &part,
        };
        report_pairs.push(contact_pair(&mut ctx, which, a, b));
    }
    // The report: how each unsymmetric part of a wheel was covered.
    for (w, note) in notes.iter_mut().enumerate() {
        note.parts = (0..n)
            .filter(|&m| carriers[m] == Carrier::Wheel(w))
            .filter_map(|m| covers[m].map(|c| (m, c)))
            .collect();
    }
    report_pairs.sort_by_key(|p| (p.a, p.b));
    if profiling() {
        eprintln!(
            "[motion-profile] clearance: {} pairs, {} contacts, {} samples, {} kernel calls, moving {:.2} s, distance {:.2} s",
            pairs.len(),
            contacts.len(),
            part.samples.len(),
            ctx.kernel_calls,
            ctx.prof.0.as_secs_f64(),
            ctx.prof.1.as_secs_f64()
        );
    }
    ClearanceReport {
        pairs: report_pairs,
        samples: part.samples.len() + full.as_ref().map(|f| f.samples.len()).unwrap_or(0),
        kernel_calls: ctx.kernel_calls,
        capped: part.capped || full.as_ref().is_some_and(|f| f.capped),
        unavailable: None,
        wheels: notes,
    }
}

// ---------------------------------------------------------------------------------------
// Threading (W6b, `thread_from(entry [, direction])`)
// ---------------------------------------------------------------------------------------

/// The THREADING of a ride's open chain through an ENCLOSED channel (W6b,
/// `thread_from(entry [, direction])`, [`crate::ride_assembly`]). The chain, snapped
/// together open, is fed in at the ENTRY station head first (the head is link `n − 1`'s
/// front end) and pulled along the path until the head is back at the entry; the
/// tensioner is held at the slack end of its travel (where the closing snap is made,
/// [`ride::closing_check`]). The motion is the OPEN chain's ([`Ride::threading`]): joint 0
/// at phase `φ`, the rest walked forward on the route tensioned there; a link is IN the
/// track once its rear joint is past the entry.
///
///  - **Entry** — each checked link at the entry (its rear joint at the entry station)
///    swept in along the entry direction (declared, track frame; else its own `up`, from
///    above) against the structure: the channel must be open there.
///  - **Along the path** — each checked link's bodies (the link + the parts it carries)
///    against every body of the STRUCTURE (the track and every static part, the idler at
///    the held travel, the wheels — turning, meshed with the chain in the track), certified
///    over the phases the link is in the track ([`Partition`] + the greedy Lipschitz split
///    of [`certify_pair_from`]). Static pairs may reuse the circulation verdict where the
///    threaded pose is within [`SHARED_POSE_TOL`] of the circulating pose of the same kind.
///    The caller must certify that circulation with at least [`SHARED_CLEARANCE_MARGIN`].
///    The circulation also checks the link-vs-link pairs.
///  - **Joint ranges** — every joint between two links (not the free ends) over the whole
///    window, certified ([`Ride::simulate`] over [`MotionSpan::Thread`]).
///
/// **The wheels.** A wheel turns with the chain on it: its angle is the circulation's
/// coupling `sign·δ·(μ_build − μ)/p` with `μ` the material coordinate at its station (the
/// middle of its wrap) of the chain SEATED on its pitch circle — the real chain once it
/// covers the station, the chain continued beyond the head along the pitch circle while the
/// head is on the wrap short of it (the wheel turns with the head), and parked at the
/// head's meshing angle before the head reaches the wrap ([`WheelMode::Thread`]). It does
/// not depend on where the path's points start (the wrap is found geometrically). An entry
/// on a wrap is not modelled (INDETERMINATE).
///
/// **Which links.** A link of kind `K` occupies, while threaded, the stations from the
/// entry to its final one; the HEAD-MOST link of each kind (its highest chain position)
/// goes farthest, so it covers every other link of that kind — the kinds are congruent
/// (same geometry, same carried parts). With the wheels: the wheel's angle is a function of
/// the seated chain alone, which on the wrap is the same chord walk whoever leads (the
/// virtual continuation beyond the head is exactly where real seated links would be), so a
/// link of kind `K` at a station sees a wheel exactly as a link of kind `K` further on saw
/// it there, turned by the whole number of teeth between them. Each wheel part is therefore
/// checked for symmetry under a STEP of `t` teeth (`t = 1 …` the link pattern's period; the
/// kernel: the common volume of the part and its turned copy equals its volume), the steps
/// combined (`s = lcm`), and the head-most link is taken per kind AND per chain position
/// modulo `s` — links of one class differ by multiples of `s` teeth, so they meet every
/// wheel alike. A part symmetric only OUTSIDE a core about the axis (half the pitch radius:
/// a cross-pin hole in a shaft) counts by its outside, its core checked by the core's
/// cylinder. A wheel part symmetric under no such step (a crank arm, a knob) is set apart:
/// every link's ENTRY is checked against it at its real turn (small parts, cheap), and along
/// the path the representatives are checked against its TURNING ENVELOPE — a stepped solid
/// of revolution about the axis holding every turn of it, the same whichever link meets it —
/// or, when that is not clear, every link against the real part. Only the very head sees a PARKED wheel
/// (any other link reaches the wrap after the head did), and the head is always checked.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadCheck {
    /// The ride (index into [`Design::rides`]).
    pub ride: usize,
    /// The tensioner travel the chain is threaded at (mm).
    pub travel: f64,
    /// The entry station (base-route arc length, mm).
    pub entry: f64,
    /// Joint 0's phase window `(start, end)` (mm).
    pub window: (f64, f64),
    /// The links checked (chain positions).
    pub links: Vec<usize>,
    /// Whether every link was checked (a wheel not symmetric under any step of teeth up to the
    /// link pattern's period, and not certified far from the chain).
    pub every_link: bool,
    /// The wheels' symmetry step (teeth): the head-most link is taken per kind AND per chain
    /// position modulo this step (1: one tooth).
    pub step: usize,
    /// Wheel parts that are not symmetric under that step but were certified clear by their
    /// TURNING ENVELOPE (the solid of revolution containing every turn of them) — or, with
    /// `every_link`, checked against every link at their real turn.
    pub envelopes: Vec<usize>,
    /// Wheel parts symmetric under the step only OUTSIDE a core about the axis (a pin hole in
    /// a shaft): (part, core radius) — their core certified clear by its cylinder.
    pub cores: Vec<(usize, f64)>,
    /// Per checked link: its entry check.
    pub entries: Vec<(usize, Status)>,
    /// Per blocked entry: the part in the way (link, member).
    pub entry_hits: Vec<(usize, usize)>,
    /// The path check was not run: an entry is blocked (fix the entry first).
    pub path_skipped: bool,
    /// Per checked link: its bodies against the structure along the path.
    pub pairs: Vec<(usize, ClearancePair)>,
    /// The joint ranges along the threading (`None`: not reached).
    pub ranges: Option<Result<MotionReport, RouteError>>,
    /// Phases sampled (the partition).
    pub samples: usize,
    /// Kernel distance calls.
    pub kernel_calls: usize,
    /// Whether refinement stopped at the budget / depth somewhere.
    pub capped: bool,
    /// Why the threading could not be checked at all, if so.
    pub unavailable: Option<String>,
}

impl ThreadCheck {
    /// The worst status of the direct checks (an unchecked threading is Indeterminate).
    /// A pass also needs the circulation clearance documented on [`check_threading`].
    pub fn status(&self) -> Status {
        if self.unavailable.is_some() {
            return Status::Indeterminate;
        }
        let ranges = match &self.ranges {
            None | Some(Err(_)) => Status::Indeterminate,
            Some(Ok(r)) => match r.verdict() {
                Verdict::Pass => Status::Pass,
                Verdict::Indeterminate => Status::Indeterminate,
                Verdict::Fail => Status::Fail,
            },
        };
        self.entries
            .iter()
            .map(|e| e.1)
            .chain(self.pairs.iter().map(|p| p.1.status))
            .fold(ranges, crate::joint::worst)
    }
}

/// The phase that puts joint `j` of the open chain at base-route arc length `target`
/// (bracketed bisection; `below`: the bracket end at or before the target).
fn phase_at(ride: &Ride<'_>, pitch: f64, j: usize, target: f64, below: bool) -> Option<f64> {
    let arc = |phi: f64| -> Option<f64> {
        let at = ride.sample_at(phi, None).ok()?;
        Some(at.pose().joints.get(j)?.arc)
    };
    let guess = target - (arc(target)? - target);
    let (mut lo, mut hi) = (guess - pitch, guess + pitch);
    for _ in 0..64 {
        if arc(lo)? <= target {
            break;
        }
        lo -= pitch;
    }
    for _ in 0..64 {
        if arc(hi)? >= target {
            break;
        }
        hi += pitch;
    }
    if arc(lo)? > target || arc(hi)? < target {
        return None;
    }
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if arc(mid)? <= target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(if below { lo } else { hi })
}

/// The open chain pulled along its track once more, as [`check_threading`] poses it, for who
/// shows it.
pub(crate) struct ThreadedChain<'a> {
    setup: &'a RideSetup,
    ride: Ride<'a>,
    carriers: Vec<Carrier>,
    wheel_idler: Vec<bool>,
    track_world: Transform,
    build: ride::RidePlacement,
    mode: WheelMode,
    entry: f64,
}

impl<'a> ThreadedChain<'a> {
    /// `travel`: where the tensioner is held.
    pub(crate) fn new(
        design: &Design,
        graph: &AssemblyGraph,
        solved: &SolveResult,
        setup: &'a RideSetup,
        (entry, travel): (f64, f64),
    ) -> Option<Self> {
        let build = setup.place_at(design.rides.get(setup.ride)?.phase).ok()?;
        let chain = route::ChainSpec {
            links: setup.links.len(),
            pitch: setup.chain.pitch,
            closed: false,
        };
        let pattern = LinkPattern::uniform("link");
        let ride = Ride::threading(&setup.route, &setup.tensioner, travel, chain, pattern).ok()?;
        Some(ThreadedChain {
            ride,
            carriers: carriers(design, graph, setup),
            wheel_idler: wheel_with_idler(design, graph, setup),
            track_world: solved.placement(setup.track_member)?,
            mode: WheelMode::thread(setup, &build, entry),
            build,
            setup,
            entry,
        })
    }

    /// Joint 0's phase when link `k` is put in at the entry.
    pub(crate) fn enters(&self, k: usize) -> Option<f64> {
        phase_at(&self.ride, self.setup.chain.pitch, k, self.entry, true)
    }

    /// The motion (world) of every member from its place in the assembly to joint 0's
    /// `phase`: the links, the wheels they turn, the idler.
    pub(crate) fn at(&self, phase: f64) -> Option<Vec<Transform>> {
        let sample = self.ride.sample_at(phase, None).ok()?;
        let thetas: Vec<f64> = (0..self.setup.wheels.len())
            .map(|w| self.mode.state(self.setup, w, sample.pose(), None).1)
            .collect();
        Some(self.motions(&self.setup.place(sample.pose()), &thetas))
    }

    /// The same once the chain is closed and tensioned, at joint 0's station `phase`.
    pub(crate) fn closed(&self, phase: f64) -> Option<Vec<Transform>> {
        let placed = self.setup.place_at(phase).ok()?;
        let thetas = circulation_turns(self.setup, &self.build.pose, &placed.pose);
        Some(self.motions(&placed, &thetas))
    }

    /// The stations the closed chain runs between from where it was closed to its place, the
    /// shorter way round.
    pub(crate) fn on(&self) -> (f64, f64) {
        let lap = self.setup.route.length();
        let to = self.build.pose.phase - self.entry;
        (self.entry, self.entry + to - lap * (to / lap).round())
    }

    fn motions(&self, placed: &ride::RidePlacement, thetas: &[f64]) -> Vec<Transform> {
        let motion = |&c: &Carrier| {
            member_motion(
                self.setup,
                &self.track_world,
                &self.build,
                c,
                placed,
                thetas,
                &self.wheel_idler,
            )
        };
        self.carriers.iter().map(motion).collect()
    }

    /// What moves as one, each with a point it turns about: link by link, then the wheels and
    /// the idler.
    pub(crate) fn movers(&self) -> Vec<(Carrier, Vec<usize>, [f64; 3])> {
        let mut out: Vec<(Carrier, Vec<usize>, [f64; 3])> = Vec::new();
        let links = (0..self.setup.links.len()).map(Carrier::Link);
        let wheels = (0..self.setup.wheels.len()).map(Carrier::Wheel);
        for c in links.chain(wheels).chain([Carrier::Idler]) {
            let members: Vec<usize> = (0..self.carriers.len())
                .filter(|&m| self.carriers[m] == c)
                .collect();
            let pivot = match c {
                Carrier::Link(k) => self.track_world.compose(&self.build.links[k]).trans,
                Carrier::Wheel(w) => {
                    let idler = self.wheel_idler.get(w).copied().unwrap_or(false);
                    wheel_axis_of(self.setup, &self.track_world, w, &self.build, idler).0
                }
                Carrier::Static | Carrier::Idler => self.track_world.trans,
            };
            if !members.is_empty() {
                out.push((c, members, pivot));
            }
        }
        out
    }
}

/// Check the threading of ride `setup`'s open chain from `entry` (see [`ThreadCheck`]).
/// `placements`: the members' placed handles at the build pose.
#[allow(clippy::too_many_arguments)]
pub fn check_threading<B: GeometryBackend>(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    setup: &RideSetup,
    carriers: &[Carrier],
    placements: &crate::geom::Placements,
    entry: f64,
    direction: Option<[f64; 3]>,
    backend: &mut B,
) -> ThreadCheck {
    let spec = &design.rides[setup.ride];
    let n = setup.links.len();
    let nm = graph.parts.len();
    let pitch = setup.chain.pitch;
    let mut out = ThreadCheck {
        ride: setup.ride,
        travel: f64::NAN,
        entry,
        window: (entry, entry),
        links: Vec::new(),
        every_link: false,
        step: 1,
        envelopes: Vec::new(),
        cores: Vec::new(),
        entries: Vec::new(),
        entry_hits: Vec::new(),
        path_skipped: false,
        pairs: Vec::new(),
        ranges: None,
        samples: 0,
        kernel_calls: 0,
        capped: false,
        unavailable: None,
    };
    let unavailable = |mut out: ThreadCheck, why: String| {
        out.unavailable = Some(why);
        out
    };
    let Some(track_world) = solved.placement(setup.track_member) else {
        return unavailable(out, "the track member is not placed".into());
    };
    let build = match setup.place_at(spec.phase) {
        Ok(p) => p,
        Err(e) => return unavailable(out, format!("the build pose cannot be solved: {e}")),
    };
    let t_build = build.pose.tension;
    let t = ride::closing_check(design, setup, spec, t_build)
        .map(|c| c.slack_t)
        .unwrap_or(t_build);
    out.travel = t;
    let canon = crate::joint::Canon::new(design);
    let (kinds, sequence) = link_kinds(design, graph, setup, carriers, &canon);
    let pattern = match LinkPattern::new(kinds.iter().map(|k| k.name.clone()).collect(), sequence) {
        Ok(p) => p,
        Err(e) => return unavailable(out, format!("the link kinds: {e}")),
    };
    let chain = route::ChainSpec {
        links: n,
        pitch,
        closed: false,
    };
    let t_threading = Instant::now();
    let ride_obj = match Ride::threading(&setup.route, &setup.tensioner, t, chain, pattern.clone())
    {
        Ok(r) => r,
        Err(e) => return unavailable(out, format!("the open chain cannot be threaded: {e}")),
    };
    let route_len = setup.route.length();
    let solve = |j: usize, target: f64, below: bool| phase_at(&ride_obj, pitch, j, target, below);
    let wheel_idler = wheel_with_idler(design, graph, setup);
    let (bodies, radius, obbs) = bodies_and_radii(
        graph,
        solved,
        setup,
        carriers,
        &wheel_idler,
        placements,
        &track_world,
        &build,
        backend,
    );
    let mode = WheelMode::thread(setup, &build, entry);
    let parts_b: Vec<Vec<(BBox, Option<Obb>)>> = (0..nm)
        .map(|m| {
            bodies[m]
                .map(|(_, b)| vec![(b, obbs[m])])
                .unwrap_or_default()
        })
        .collect();
    let mut ctx = ClearCtx {
        ride: &ride_obj,
        setup,
        carriers: carriers.to_vec(),
        bodies,
        radius,
        parts: parts_b,
        track_world,
        build,
        backend,
        kernel_calls: 0,
        last_exact: false,
        prof: Default::default(),
    };
    // The links checked: the head-most of each kind per chain position modulo the wheels'
    // SYMMETRY STEP — the fewest teeth (1 ..= the link pattern's period) each wheel part is
    // symmetric under (kernel-checked), combined (lcm): two links of a kind whose positions
    // differ by a multiple of it meet every wheel turned by whole steps, so identically. A
    // wheel part symmetric under no such step (a crank arm) is checked by its TURNING
    // ENVELOPE instead (rotation-invariant: whichever link meets it, it is the same); if a
    // representative cannot be certified clear of an envelope, every link is checked against
    // the real parts.
    let period = pattern.period().max(1);
    let mut step = 1usize;
    let mut far: Vec<usize> = Vec::new();
    // Parts symmetric only OUTSIDE a core about the axis (a pin hole in a sprocket's shaft):
    // (member, its body without the core, the core's cylinder).
    let mut split: Vec<(usize, usize, usize)> = Vec::new();
    for (m, &c) in carriers.iter().enumerate().take(nm) {
        let Carrier::Wheel(w) = c else {
            continue;
        };
        let h = ctx.bodies[m].map(|b| b.0);
        let found =
            h.and_then(|h| (1..=period).find(|&t| ctx.turned_is_same(h, w, &wheel_idler, t)));
        let mut how = format!("symmetric under {found:?} teeth (tried 1..={period})");
        match found {
            Some(t) => step = lcm(step, t),
            None => {
                // The part outside a core of half the pitch radius — the chain's side of it.
                let rho = 0.5 * setup.wheels[w].radius;
                let cut = ctx.wheel_core(m, w, &wheel_idler, rho);
                let t = cut.and_then(|(nb, _)| {
                    let h = ctx.bodies[nb]?.0;
                    (1..=period).find(|&t| ctx.turned_is_same(h, w, &wheel_idler, t))
                });
                match (cut, t) {
                    (Some((nb, core)), Some(t)) => {
                        step = lcm(step, t);
                        split.push((m, nb, core));
                        how.push_str(&format!(
                            "; outside a {} mm core: symmetric under {t} teeth",
                            crate::joint::num(rho)
                        ));
                    }
                    _ => far.push(m),
                }
            }
        }
        if crate::ride_assembly::profiling() {
            eprintln!("[assembly-profile]   threading: wheel #{w} part {m}: {how}");
        }
    }
    let reps = |step: usize| -> Vec<usize> {
        let mut best: std::collections::BTreeMap<(usize, usize), usize> = Default::default();
        for k in 0..n {
            let e = best.entry((pattern.kind_of(k), k % step)).or_insert(k);
            *e = (*e).max(k);
        }
        let mut v: Vec<usize> = best.into_values().collect();
        v.sort_unstable();
        v
    };
    let links = reps(step);
    // What a representative is checked against instead of a part: a split part's outside
    // and its core's cylinder; an unsymmetric part's turning envelope.
    let mut subst: Vec<Vec<usize>> = vec![Vec::new(); nm];
    let mut envelope_bodies: Vec<usize> = Vec::new();
    for &(m, nb, core) in &split {
        subst[m] = vec![nb, core];
        envelope_bodies.push(core);
    }
    let mut built = true;
    for &m in &far {
        match ctx.turning_envelope(m, &wheel_idler) {
            Some(e) => {
                subst[m] = vec![e];
                envelope_bodies.push(e);
            }
            None => built = false,
        }
    }
    out.step = step;
    out.envelopes = far.clone();
    out.cores = split
        .iter()
        .map(|&(m, _, _)| {
            let r = match carriers[m] {
                Carrier::Wheel(w) => 0.5 * setup.wheels[w].radius,
                _ => 0.0,
            };
            (m, r)
        })
        .collect();
    out.links = links.clone();
    // An entry ON a wheel's wrap would feed the links onto its teeth: not modelled.
    for ws in &setup.wheels {
        let into = (entry - ws.wrap.0).rem_euclid(route_len);
        if into > 1e-9 && into < ws.wrap.1 - 1e-9 {
            let names = crate::assembly::member_display_names(design, graph);
            return unavailable(
                out,
                format!(
                    "the entry (s = {} mm) lies on the wrap of wheel {} (s = {} … {} mm): put \
                     it where the chain runs free of the wheels",
                    crate::joint::num(entry),
                    names
                        .get(ws.member)
                        .cloned()
                        .unwrap_or_else(|| format!("part #{}", ws.member)),
                    crate::joint::num(ws.wrap.0),
                    crate::joint::num((ws.wrap.0 + ws.wrap.1).rem_euclid(route_len))
                ),
            );
        }
    }
    let Some(&head_most) = links.last() else {
        return unavailable(out, "the chain has no links".into());
    };
    let (Some(phi_a), Some(phi_b)) = (
        solve(head_most, entry, true),
        solve(n, entry + route_len, false),
    ) else {
        return unavailable(
            out,
            "the open chain cannot be walked to the entry (the route is irregular there)".into(),
        );
    };
    if phi_b <= phi_a {
        return unavailable(out, "the chain is too short to be threaded round".into());
    }
    out.window = (phi_a, phi_b);
    let first = match ride_obj.sample_at(phi_a, None) {
        Ok(f) => f,
        Err(e) => return unavailable(out, format!("the open chain could not be posed: {e}")),
    };
    let mated = |a: usize, b: usize| {
        graph.edges.iter().any(|e| {
            ((e.a == a && e.b == b) || (e.a == b && e.b == a))
                && design
                    .connectors
                    .get(e.connector)
                    .is_some_and(|c| c.kind.ride().is_none())
        })
    };
    let structure: Vec<usize> = (0..nm)
        .filter(|&m| {
            matches!(
                carriers[m],
                Carrier::Static | Carrier::Idler | Carrier::Wheel(_)
            )
        })
        .collect();
    // The partition's size over the path passes (the largest) and whether one was capped,
    // or why the chain could not be posed along the path.
    // Where the tensioner moves the path (see [`SHARED_PATH_EPS`]).
    let reach = (setup.tensioner.travel.1 - setup.tensioner.travel.0).abs();
    let moved = ride_obj.tensioner_arcs(reach, SHARED_PATH_EPS);
    let mut sampled: (usize, bool) = (0, false);
    let mut posing: Option<String> = None;
    // One pass: the entries and the pairs along the path of `links`, each wheel part `m`
    // replaced by `subst[m]` (its turning envelope) where given.
    #[allow(clippy::type_complexity)]
    let mut pass = |ctx: &mut ClearCtx<'_, '_, B>,
                    links: &[usize],
                    targets: &[usize],
                    subst: &[Vec<usize>],
                    with: (bool, bool)|
     -> (
        Vec<(usize, Status)>,
        Vec<(usize, ClearancePair, usize)>,
        Vec<(usize, usize)>,
    ) {
        let mut entries = Vec::new();
        let mut pairs_out = Vec::new();
        let mut hits = Vec::new();
        // The pairs along the path: (link, its body, the target, the target's body).
        let mut jobs: Vec<(usize, usize, usize, usize)> = Vec::new();
        for &r in links {
            let group: Vec<usize> = (0..nm)
                .filter(|&m| carriers[m] == Carrier::Link(r))
                .collect();
            if with.0 {
                let t_entry = Instant::now();
                // ENTRY: link r with its rear joint at the entry, swept in along the entry
                // direction against the structure (at the held travel, the wheels meshed).
                let status = (|| -> Option<(Status, Option<usize>)> {
                    let phi_in = solve(r, entry, true)?;
                    let s = ride_obj.sample_at(phi_in, None).ok()?;
                    let placed = setup.place(s.pose());
                    let thetas: Vec<f64> = (0..setup.wheels.len())
                        .map(|w| mode.state(setup, w, s.pose(), None).1)
                        .collect();
                    let withdraw = match direction {
                        Some(d) => {
                            let w = track_world.apply_dir(setup.track_frame.apply_dir(d));
                            [-w[0], -w[1], -w[2]]
                        }
                        None => track_world
                            .compose(&placed.links[r])
                            .compose(&setup.link_frames[r])
                            .z_axis(),
                    };
                    let has_body: Vec<bool> = ctx.bodies.iter().map(|b| b.is_some()).collect();
                    let ctx = &mut *ctx;
                    let mark = ctx.backend.arena_mark();
                    let st = (|| -> Option<(Status, Option<usize>)> {
                        let mut body_at = |m: usize| -> Option<(Handle, Option<BBox>)> {
                            let (h, _) = ctx.bodies[m]?;
                            let d = ctx.delta_at(m, &placed, &thetas, &wheel_idler);
                            let moved = crate::joint::apply_transform(ctx.backend, h, &d).ok()?;
                            let b = ctx
                                .backend
                                .measure_bbox(moved)
                                .ok()
                                .and_then(|b| crate::assembly_collision::trusted_box(&b));
                            Some((moved, b))
                        };
                        let mut moving = Vec::new();
                        for &m in &group {
                            moving.push(body_at(m)?);
                        }
                        let mut statics = Vec::new();
                        let mut who = Vec::new();
                        for &m in targets {
                            if group.iter().any(|&g| mated(g, m)) || !has_body[m] {
                                continue;
                            }
                            let of: Vec<usize> = if subst[m].is_empty() {
                                vec![m]
                            } else {
                                subst[m].clone()
                            };
                            for x in of {
                                statics.push(body_at(x)?);
                                who.push(m);
                            }
                        }
                        let st =
                            crate::ride_assembly::sweep(ctx.backend, &moving, &statics, withdraw);
                        // A blocked entry names the part in the way.
                        let mut hit = None;
                        if st == Status::Fail {
                            for (i, x) in statics.iter().enumerate() {
                                let one = crate::ride_assembly::sweep(
                                    ctx.backend,
                                    &moving,
                                    std::slice::from_ref(x),
                                    withdraw,
                                );
                                if one == Status::Fail {
                                    hit = Some(who[i]);
                                    break;
                                }
                            }
                        }
                        Some((st, hit))
                    })();
                    let _ = ctx.backend.arena_truncate(mark);
                    st
                })()
                .unwrap_or((Status::Indeterminate, None));
                if t_entry.elapsed().as_secs_f64() > 1.0 {
                    crate::ride_assembly::note(
                        &format!("    threading: entry of link {r} ({:?})", status.0),
                        t_entry,
                    );
                }
                entries.push((r, status.0));
                if let Some(m) = status.1 {
                    hits.push((r, m));
                }
            }
            if !with.1 {
                continue;
            }
            for &a in &group {
                for &b in targets {
                    if mated(a, b) {
                        continue;
                    }
                    let of: Vec<usize> = if subst[b].is_empty() {
                        vec![b]
                    } else {
                        subst[b].clone()
                    };
                    for x in of {
                        jobs.push((r, a, b, x));
                    }
                }
            }
        }
        if jobs.is_empty() {
            return (entries, pairs_out, hits);
        }
        // ALONG THE PATH, chunk by chunk: each link from the last sample before its rear
        // joint passes the entry (a pair that collided is done). Against a STATIC part only
        // where the tensioner moves the path or the pose cannot be matched to the
        // circulation within the shared tolerance. The gate requires certified circulation
        // clearance for the remaining poses. The idler and wheels are checked all the way.
        let t_path = Instant::now();
        let mut acc: Vec<Option<PairResult>> = jobs.iter().map(|_| None).collect();
        let mut spent: Vec<(f64, usize)> = vec![(0.0, 0); jobs.len()];
        let mut radii = vec![0.0_f64; n];
        for &(r, a, b, _) in &jobs {
            if carriers[b] == Carrier::Static {
                radii[r] = radii[r].max(ctx.radius[a]);
            }
        }
        let mut chunks = 0usize;
        let streamed = for_chunks(
            &ride_obj,
            setup,
            &wheel_idler,
            &first,
            phi_b,
            pitch,
            &mode,
            CLEARANCE_MAX_SAMPLES,
            |part| {
                chunks += 1;
                let last = part.samples.len() - 1;
                let mut from = vec![None; n];
                let mut static_runs = vec![None; n];
                for (k, &(r, a, b, x)) in jobs.iter().enumerate() {
                    if acc[k].as_ref().is_some_and(|p| p.status == Status::Fail) {
                        continue;
                    }
                    let from = *from[r].get_or_insert_with(|| {
                        part.samples
                            .iter()
                            .position(|s| s.pose().joints[r].arc > entry)
                            .map(|i| i.saturating_sub(1))
                    });
                    let Some(from) = from else { continue };
                    let full = [(from, last)];
                    let runs = if carriers[b] == Carrier::Static
                        && ctx.bodies[a].is_some()
                        && ctx.bodies[x].is_some()
                    {
                        static_runs[r].get_or_insert_with(|| {
                            shared_runs(&ride_obj, part, r, from, &moved, pitch, reach, radii[r])
                        })
                    } else {
                        &full[..]
                    };
                    let (k0, t0) = (ctx.kernel_calls, Instant::now());
                    for &(i0, i1) in runs {
                        let res = certify_pair_range(ctx, part, a, x, i0, i1);
                        acc[k] = Some(match acc[k].take() {
                            Some(p) => p.then(res),
                            None => res,
                        });
                        if acc[k].as_ref().is_some_and(|p| p.status == Status::Fail) {
                            break;
                        }
                    }
                    if acc[k].is_none() {
                        // Nothing of this chunk differs from the circulation.
                        acc[k] = Some(PairResult {
                            bound: f64::INFINITY,
                            min_sampled: (f64::INFINITY, f64::NAN),
                            status: Status::Pass,
                        });
                    }
                    spent[k].0 += t0.elapsed().as_secs_f64();
                    spent[k].1 += ctx.kernel_calls - k0;
                }
            },
        );
        let complete = match streamed {
            Ok((total, capped, complete)) => {
                sampled = (sampled.0.max(total), sampled.1 || capped || !complete);
                crate::ride_assembly::note(
                    &format!(
                        "    threading: {} pairs along the path ({total} samples in {chunks} chunks{})",
                        jobs.len(),
                        if complete { "" } else { ", the budget spent" }
                    ),
                    t_path,
                );
                complete
            }
            Err(e) => {
                posing.get_or_insert_with(|| e.to_string());
                false
            }
        };
        for (k, &(r, a, b, x)) in jobs.iter().enumerate() {
            // A pair no chunk reached, or a window not covered to its end: not certified.
            let res = match acc[k].take() {
                Some(p) if complete || p.status == Status::Fail => p,
                _ => PairResult {
                    bound: f64::NEG_INFINITY,
                    min_sampled: (f64::INFINITY, f64::NAN),
                    status: Status::Indeterminate,
                },
            };
            if crate::ride_assembly::profiling() && spent[k].0 > 1.0 {
                eprintln!(
                    "[assembly-profile]     threading pair link {r}: {a} vs {b} (body {x}): {} kernel calls, {:.1} s, {:?}",
                    spent[k].1, spent[k].0, res.status
                );
            }
            pairs_out.push((
                r,
                ClearancePair {
                    a,
                    b,
                    min_sampled: res.min_sampled.0,
                    phase: res.min_sampled.1,
                    bound: res.bound.min(res.min_sampled.0),
                    status: res.status,
                    contact: None,
                },
                x,
            ));
        }
        (entries, pairs_out, hits)
    };
    // The structure but the unsymmetric wheel parts: the representatives (split parts
    // through their outside and their core's cylinder).
    let none = vec![Vec::new(); nm];
    let near: Vec<usize> = structure
        .iter()
        .copied()
        .filter(|m| !far.contains(m))
        .collect();
    let all: Vec<usize> = (0..n).collect();
    // ENTRIES first: the representatives against the structure, every link against the
    // unsymmetric wheel parts at their real turn. A blocked entry stops the threading there
    // (the path check waits for a clear entry: no point pulling a chain that cannot go in).
    let (mut entries, _, mut hits) = pass(&mut ctx, &links, &near, &subst, (true, false));
    if !far.is_empty() {
        let (e_far, _, h_far) = pass(&mut ctx, &all, &far, &none, (true, false));
        hits.extend(h_far);
        for (k, st) in e_far {
            match entries.iter_mut().find(|e| e.0 == k) {
                Some(e) => e.1 = crate::joint::worst(e.1, st),
                None => entries.push((k, st)),
            }
        }
    }
    let blocked = entries.iter().any(|e| e.1 == Status::Fail);
    let mut pairs_out: Vec<(usize, ClearancePair, usize)> = Vec::new();
    let mut real: Vec<usize> = Vec::new();
    if blocked {
        out.path_skipped = true;
    } else {
        let (_, pairs_a, _) = pass(&mut ctx, &links, &near, &subst, (false, true));
        let core_ok = pairs_a
            .iter()
            .filter(|x| envelope_bodies.contains(&x.2))
            .all(|x| x.1.status == Status::Pass)
            && entries.iter().all(|e| e.1 == Status::Pass);
        pairs_out = pairs_a;
        if !core_ok && !split.is_empty() {
            // A core was not certified clear: those parts against every link, real.
            let ms: Vec<usize> = split.iter().map(|x| x.0).collect();
            pairs_out.retain(|x| !ms.contains(&x.1.b));
            let (e, p, h) = pass(&mut ctx, &all, &ms, &none, (true, true));
            for (k, st) in e {
                match entries.iter_mut().find(|x| x.0 == k) {
                    Some(x) => x.1 = crate::joint::worst(x.1, st),
                    None => entries.push((k, st)),
                }
            }
            pairs_out.extend(p);
            hits.extend(h);
            real.extend(ms);
        }
        if !far.is_empty() {
            // Along the path: the representatives against their turning envelopes, else
            // every link against the real parts.
            let env = if built {
                let (_, p, _) = pass(&mut ctx, &links, &far, &subst, (false, true));
                p.iter().all(|x| x.1.status == Status::Pass).then_some(p)
            } else {
                None
            };
            if crate::ride_assembly::profiling() {
                eprintln!(
                    "[assembly-profile]   threading: turning envelopes of {far:?}: {}",
                    if !built {
                        "not built"
                    } else if env.is_some() {
                        "certified clear"
                    } else {
                        "NOT clear: every link against the real parts"
                    }
                );
            }
            match env {
                Some(p) => pairs_out.extend(p),
                None => {
                    let (_, p, _) = pass(&mut ctx, &all, &far, &none, (false, true));
                    pairs_out.extend(p);
                    real.extend(far.iter().copied());
                }
            }
        }
    }
    if let Some(e) = posing {
        return unavailable(out, format!("the open chain could not be posed: {e}"));
    }
    out.samples = sampled.0;
    out.capped = sampled.1;
    if !real.is_empty() {
        out.every_link = true;
        out.cores.retain(|c| !real.contains(&c.0));
        for m in real {
            if !out.envelopes.contains(&m) {
                out.envelopes.push(m);
            }
        }
        out.envelopes.sort_unstable();
    }
    let pairs_out: Vec<(usize, ClearancePair)> =
        pairs_out.into_iter().map(|(k, p, _)| (k, p)).collect();
    entries.sort_by_key(|e| e.0);
    hits.sort_unstable();
    out.entry_hits = hits;
    out.entries = entries;
    out.pairs = pairs_out;
    out.kernel_calls = ctx.kernel_calls;
    crate::ride_assembly::note(
        &format!(
            "  threading: {} entries + {} pairs along the path ({} kernel calls, distance {:.1} s)",
            out.entries.len(),
            out.pairs.len(),
            ctx.kernel_calls,
            ctx.prof.1.as_secs_f64()
        ),
        t_threading,
    );
    // JOINT RANGES over the whole window (every joint between two links).
    let mut joint_ranges: Vec<route::JointRangeLimit> = Vec::new();
    for j in 1..n {
        let (kp, kn) = (pattern.kind_of(j - 1), pattern.kind_of(j));
        if joint_ranges.iter().any(|l| (l.prev, l.next) == (kp, kn)) {
            continue;
        }
        if let Some(l) = setup.joint_range(design, j, kp, kn) {
            joint_ranges.push(l);
        }
    }
    let mspec = MotionSpec {
        span: MotionSpan::Thread { end: phi_b },
        joint_ranges,
        ..MotionSpec::full_circulation(phi_a)
    };
    out.ranges = Some(ride_obj.simulate(&mspec));
    out
}

impl<B: GeometryBackend> ClearCtx<'_, '_, B> {
    /// Whether wheel `w`'s body `m` is unchanged by one tooth's turn about its axis (at
    /// the build pose): its common volume with the turned copy equals its volume (as
    /// [`Self::symmetric_under`]).
    fn turned_is_same(&mut self, h: Handle, w: usize, wheel_idler: &[bool], teeth: usize) -> bool {
        let idler = wheel_idler.get(w).copied().unwrap_or(false);
        let (c, dir) = self.wheel_axis(w, &self.build, idler);
        let Some(rot) = Transform::rotation(
            dir[0],
            dir[1],
            dir[2],
            teeth as f64 * self.setup.wheels[w].tooth,
        ) else {
            return false;
        };
        let d = Transform::translation(c[0], c[1], c[2])
            .compose(&rot)
            .compose(&Transform::translation(-c[0], -c[1], -c[2]));
        self.same_volume_after(h, &d)
    }

    /// Wheel part `m` split at radius `rho` about its axis: (its body OUTSIDE that core —
    /// moving with the wheel —, the core's cylinder spanning it along the axis — fixed like
    /// the part's slide), both as bodies of the context.
    fn wheel_core(
        &mut self,
        m: usize,
        w: usize,
        wheel_idler: &[bool],
        rho: f64,
    ) -> Option<(usize, usize)> {
        let (h, b) = self.bodies[m]?;
        let idler = wheel_idler.get(w).copied().unwrap_or(false);
        let core = self.cylinder_about(w, idler, rho, &b)?;
        let (ch, _) = self.bodies[core]?;
        let outside = self.backend.cut(h, ch).ok()?;
        let ob = self
            .backend
            .measure_bbox(outside)
            .ok()
            .and_then(|x| crate::assembly_collision::trusted_box(&x))?;
        let i = self.bodies.len();
        self.bodies.push(Some((outside, ob)));
        self.radius.push(self.radius[m]);
        self.parts.push(vec![(ob, None)]);
        self.carriers.push(Carrier::Wheel(w));
        Some((i, core))
    }

    /// The axial span `(lo, hi)` of box `b` along wheel `w`'s axis (from its axis point), and
    /// the farthest distance of its corners from the axis line.
    fn axial_span(&self, w: usize, idler: bool, b: &BBox) -> ((f64, f64), f64) {
        let (c, dir) = self.wheel_axis(w, &self.build, idler);
        let (mut lo, mut hi, mut r) = (f64::INFINITY, f64::NEG_INFINITY, 0.0_f64);
        for &x in &[b.min[0], b.max[0]] {
            for &y in &[b.min[1], b.max[1]] {
                for &z in &[b.min[2], b.max[2]] {
                    let v = [x - c[0], y - c[1], z - c[2]];
                    let a = v[0] * dir[0] + v[1] * dir[1] + v[2] * dir[2];
                    lo = lo.min(a);
                    hi = hi.max(a);
                    let q = [v[0] - a * dir[0], v[1] - a * dir[1], v[2] - a * dir[2]];
                    r = r.max((q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt());
                }
            }
        }
        ((lo, hi), r)
    }

    /// A cylinder (kernel handle) about wheel `w`'s axis of radius `r` from `lo` to `hi`
    /// along it.
    fn cylinder_span(&mut self, w: usize, idler: bool, r: f64, lo: f64, hi: f64) -> Option<Handle> {
        if !(r.is_finite() && r > 0.0 && lo.is_finite() && hi > lo) {
            return None;
        }
        let (c, dir) = self.wheel_axis(w, &self.build, idler);
        let cyl = self.backend.cylinder(2.0 * r, hi - lo).ok()?;
        // +Z onto the axis (about z × dir), then to the axis point at `lo` along it.
        let ax = [-dir[1], dir[0], 0.0];
        let sn = (ax[0] * ax[0] + ax[1] * ax[1]).sqrt();
        let cosine = dir[2].clamp(-1.0, 1.0);
        let rot = if sn < 1e-12 {
            if cosine > 0.0 {
                Transform::IDENTITY
            } else {
                Transform::rotation(1.0, 0.0, 0.0, std::f64::consts::PI)?
            }
        } else {
            Transform::rotation(ax[0], ax[1], ax[2], sn.atan2(cosine))?
        };
        let o = [c[0] + lo * dir[0], c[1] + lo * dir[1], c[2] + lo * dir[2]];
        let t = Transform::translation(o[0], o[1], o[2]).compose(&rot);
        crate::joint::apply_transform(self.backend, cyl, &t).ok()
    }

    /// Push `h` as a fixed body of the context (fixed like the wheel's slide: the idler's for
    /// a wheel on it): its index.
    fn push_fixed(&mut self, h: Handle, idler: bool) -> Option<usize> {
        let bb = self
            .backend
            .measure_bbox(h)
            .ok()
            .and_then(|x| crate::assembly_collision::trusted_box(&x))?;
        let i = self.bodies.len();
        self.bodies.push(Some((h, bb)));
        self.radius.push(0.0);
        self.parts.push(vec![(bb, None)]);
        self.carriers.push(if idler {
            Carrier::Idler
        } else {
            Carrier::Static
        });
        Some(i)
    }

    /// A cylinder about wheel `w`'s axis of radius `r`, spanning box `b` along the axis (±
    /// 0.1 mm), as a body of the context fixed like the wheel's slide: its index.
    fn cylinder_about(&mut self, w: usize, idler: bool, r: f64, b: &BBox) -> Option<usize> {
        let ((lo, hi), _) = self.axial_span(w, idler, b);
        let h = self.cylinder_span(w, idler, r, lo - 0.1, hi + 0.1)?;
        self.push_fixed(h, idler)
    }

    /// Wheel part `m`'s TURNING ENVELOPE as a body of the context (its index): the cylinder
    /// about the wheel's axis through its farthest box corner, spanning its box along the
    /// axis — every turn of the part lies inside it, so it is the same whichever link meets
    /// the wheel. It moves like the part's slide (the idler's, for a wheel on the idler).
    fn turning_envelope(&mut self, m: usize, wheel_idler: &[bool]) -> Option<usize> {
        let Carrier::Wheel(w) = *self.carriers.get(m)? else {
            return None;
        };
        let (h, b) = self.bodies[m]?;
        let idler = wheel_idler.get(w).copied().unwrap_or(false);
        let ((lo, hi), r_all) = self.axial_span(w, idler, &b);
        // STEPPED: per axial slice, a cylinder through the farthest corner of the part's
        // piece in it (a shaft on the axis under an arm stays thin) — still a solid of
        // revolution holding every turn of the part.
        const SLICES: usize = 6;
        let (lo, hi) = (lo - 0.1, hi + 0.1);
        let dz = (hi - lo) / SLICES as f64;
        let mut env: Option<Handle> = None;
        for i in 0..SLICES {
            let (a0, a1) = (lo + i as f64 * dz, lo + (i + 1) as f64 * dz);
            let Some(slab) = self.cylinder_span(w, idler, r_all + 1.0, a0, a1) else {
                return self.cylinder_about(w, idler, r_all + 0.1, &b);
            };
            let piece = match self.backend.intersect(h, slab) {
                Ok(p) => p,
                Err(_) => return self.cylinder_about(w, idler, r_all + 0.1, &b),
            };
            let Some(pb) = self
                .backend
                .measure_bbox(piece)
                .ok()
                .and_then(|x| crate::assembly_collision::trusted_box(&x))
            else {
                return self.cylinder_about(w, idler, r_all + 0.1, &b);
            };
            let (_, ri) = self.axial_span(w, idler, &pb);
            let Some(cyl) = self.cylinder_span(w, idler, ri + 0.1, a0 - 0.05, a1 + 0.05) else {
                return self.cylinder_about(w, idler, r_all + 0.1, &b);
            };
            env = Some(match env {
                None => cyl,
                Some(e) => match self.backend.fuse(e, cyl) {
                    Ok(f) => f,
                    Err(_) => return self.cylinder_about(w, idler, r_all + 0.1, &b),
                },
            });
        }
        match env {
            Some(e) => self.push_fixed(e, idler),
            None => self.cylinder_about(w, idler, r_all + 0.1, &b),
        }
    }
}

/// The least common multiple.
fn lcm(a: usize, b: usize) -> usize {
    fn gcd(a: usize, b: usize) -> usize {
        if b == 0 {
            a
        } else {
            gcd(b, a % b)
        }
    }
    if a == 0 || b == 0 {
        a.max(b)
    } else {
        a / gcd(a, b) * b
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contact_steps_keep_unenclosed_intervals_for_measurement() {
        assert_eq!(contact_step(0, 1, 0.5, |_| 2.0), (1, false));
        let travel = [0.0, 0.1, f64::INFINITY, f64::INFINITY];
        let displacement = |i, j| travel[j] - travel[i];
        assert_eq!(contact_step(0, 3, 0.5, |j| displacement(0, j)), (1, true));
        assert_eq!(contact_step(1, 3, 0.5, |j| displacement(1, j)), (2, false));
        assert_eq!(contact_step(2, 3, 0.5, |j| displacement(2, j)), (3, false));
    }

    #[test]
    fn unmeasured_wheel_slice_uses_the_whole_part_cylinder() {
        use crate::geom::{GeometryError, GeometryResult};

        #[derive(Default)]
        struct EnvelopeBackend {
            cylinders: Vec<BBox>,
            slices: usize,
        }
        impl GeometryBackend for EnvelopeBackend {
            fn cylinder(&mut self, diameter: f64, height: f64) -> GeometryResult<Handle> {
                let r = diameter / 2.0;
                let id = self.cylinders.len();
                self.cylinders.push(BBox {
                    min: [-r, -r, 0.0],
                    max: [r, r, height],
                });
                Ok(Handle(id))
            }
            fn translate(
                &mut self,
                h: Handle,
                dx: f64,
                dy: f64,
                dz: f64,
            ) -> GeometryResult<Handle> {
                for (i, d) in [dx, dy, dz].into_iter().enumerate() {
                    self.cylinders[h.0].min[i] += d;
                    self.cylinders[h.0].max[i] += d;
                }
                Ok(h)
            }
            fn measure_bbox(&mut self, h: Handle) -> GeometryResult<BBox> {
                self.cylinders
                    .get(h.0)
                    .copied()
                    .ok_or_else(|| GeometryError::new("unmeasured slice"))
            }
            fn intersect(&mut self, _: Handle, slab: Handle) -> GeometryResult<Handle> {
                self.slices += 1;
                if self.slices == 2 {
                    return Ok(Handle(usize::MAX));
                }
                self.cylinders[slab.0].min[..2].copy_from_slice(&[-1.0; 2]);
                self.cylinders[slab.0].max[..2].copy_from_slice(&[1.0; 2]);
                Ok(slab)
            }
            fn cone(&mut self, _: f64, _: f64, _: f64) -> GeometryResult<Handle> {
                unreachable!()
            }
            fn box3(&mut self, _: f64, _: f64, _: f64) -> GeometryResult<Handle> {
                unreachable!()
            }
            fn cut(&mut self, _: Handle, _: Handle) -> GeometryResult<Handle> {
                unreachable!()
            }
            fn fuse(&mut self, a: Handle, _: Handle) -> GeometryResult<Handle> {
                Ok(a)
            }
            fn compound(&mut self, _: &[Handle]) -> GeometryResult<Handle> {
                unreachable!()
            }
            fn distance(&mut self, _: Handle, _: Handle) -> GeometryResult<f64> {
                unreachable!()
            }
            fn common_volume(&mut self, _: Handle, _: Handle) -> GeometryResult<f64> {
                unreachable!()
            }
            fn volume(&mut self, _: Handle) -> GeometryResult<f64> {
                unreachable!()
            }
            fn bounding_extent(
                &mut self,
                _: Handle,
                _: f64,
                _: f64,
                _: f64,
            ) -> GeometryResult<f64> {
                unreachable!()
            }
            fn write_stl(
                &mut self,
                _: Handle,
                _: &std::path::Path,
                _: f64,
            ) -> GeometryResult<usize> {
                unreachable!()
            }
            fn write_step(&mut self, _: Handle, _: &std::path::Path) -> GeometryResult<()> {
                unreachable!()
            }
        }

        let compiled =
            crate::pipeline::compile(include_str!("../../../examples/stand_in_chain.datum"));
        let design = compiled.design.as_ref().unwrap();
        let graph = crate::assembly::build_graph(design);
        let mut setup = ride::setups(design, &graph).pop().unwrap().unwrap();
        setup.track_frame = Transform::IDENTITY;
        setup.wheels.push(ride::WheelSetup {
            wheel: 0,
            member: 0,
            center: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            radius: 25.0,
            sign: 1.0,
            tooth: 1.0,
            station: 0.0,
            wrap: (0.0, 10.0),
        });
        let ride_obj = setup.ride(LinkPattern::uniform("link")).unwrap();
        let mut backend = EnvelopeBackend::default();
        let body = BBox {
            min: [-3.0, -4.0, -6.0],
            max: [3.0, 4.0, 6.0],
        };
        let mut ctx = ClearCtx {
            ride: &ride_obj,
            setup: &setup,
            carriers: vec![Carrier::Wheel(0)],
            bodies: vec![Some((Handle(usize::MAX), body))],
            radius: vec![5.0],
            parts: vec![vec![(body, None)]],
            track_world: Transform::IDENTITY,
            build: setup.place_at(0.0).unwrap(),
            backend: &mut backend,
            kernel_calls: 0,
            last_exact: false,
            prof: Default::default(),
        };
        let envelope = ctx.turning_envelope(0, &[false]).unwrap();
        let (_, b) = ctx.bodies[envelope].unwrap();
        assert_eq!(ctx.backend.slices, 2);
        assert!(b.min[0] <= -5.0 && b.max[0] >= 5.0);
        assert!(b.min[2] <= -6.0 && b.max[2] >= 6.0);
    }

    /// The oriented boxes' separating-axis gap never exceeds their real distance (dense
    /// point sampling of both boxes gives an upper bound of it), for boxes turned and
    /// moved every which way.
    #[test]
    fn the_oriented_box_gap_is_a_lower_bound_of_the_distance() {
        let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut tight = 0;
        for _ in 0..300 {
            let make = |rnd: &mut dyn FnMut() -> f64| {
                let axis = [rnd() - 0.5, rnd() - 0.5, rnd() - 0.5];
                let rot = Transform::rotation(axis[0], axis[1], axis[2], 6.0 * rnd())
                    .unwrap_or(Transform::IDENTITY);
                let t =
                    Transform::translation(40.0 * rnd(), 40.0 * rnd(), 40.0 * rnd()).compose(&rot);
                Obb {
                    frame: t,
                    center: [rnd() - 0.5, rnd() - 0.5, rnd() - 0.5],
                    half: [1.0 + 6.0 * rnd(), 1.0 + 3.0 * rnd(), 0.5 + 2.0 * rnd()],
                }
            };
            let a = make(&mut rnd);
            let b = make(&mut rnd);
            let da = Transform::rotation(0.0, 0.0, 1.0, rnd()).unwrap();
            let db = Transform::translation(rnd(), rnd(), rnd());
            let gap = obb_gap(&a, &da, &b, &db);
            // Points on (and in) each box, placed.
            let pts = |o: &Obb, d: &Transform| {
                let f = d.compose(&o.frame);
                let mut v = Vec::new();
                let k = 9;
                for i in 0..=k {
                    for j in 0..=k {
                        for l in 0..=k {
                            let u = |q: usize, h: f64| -h + 2.0 * h * q as f64 / k as f64;
                            v.push(f.apply([
                                o.center[0] + u(i, o.half[0]),
                                o.center[1] + u(j, o.half[1]),
                                o.center[2] + u(l, o.half[2]),
                            ]));
                        }
                    }
                }
                v
            };
            let (pa, pb) = (pts(&a, &da), pts(&b, &db));
            let mut best = f64::INFINITY;
            for p in &pa {
                for q in &pb {
                    let d = ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2))
                        .sqrt();
                    best = best.min(d);
                }
            }
            assert!(gap <= best + 1e-9, "gap {gap} > sampled distance {best}");
            if gap > 0.5 * best && best > 1.0 {
                tight += 1;
            }
        }
        // And it is a USEFUL bound, not a vacuous 0.
        assert!(tight > 50, "only {tight} tight cases");
    }

    #[test]
    fn shared_runs_check_wrapped_moved_spans_and_unenclosed_travel() {
        let src = include_str!("../../../examples/stand_in_chain.datum");
        let compiled = crate::pipeline::compile(src);
        let design = compiled.design.as_ref().unwrap();
        let graph = crate::assembly::build_graph(design);
        let setups = ride::setups(design, &graph);
        let setup = setups[0].as_ref().unwrap();
        let route = route::Route::from_point_path(&crate::geom::PointPathSpec {
            points: (0..24)
                .map(|i| {
                    let a = i as f64 * std::f64::consts::TAU / 24.0;
                    (100.0 * a.cos(), 100.0 * a.sin(), 0.0)
                })
                .collect(),
            closed: true,
            up: crate::geom::PathUp::Fixed((0.0, 0.0, 1.0)),
        })
        .unwrap();
        let pitch = 5.0;
        let chain = route::ChainSpec {
            links: setup.links.len(),
            pitch,
            closed: false,
        };
        let open = Ride::threading(
            &route,
            &route::Tensioner::fixed(24),
            0.0,
            chain,
            LinkPattern::uniform("link"),
        )
        .unwrap();
        let first = open.sample_at(-1.0, None).unwrap();
        let mode = WheelMode::Thread {
            entry: 0.0,
            mu_build: vec![0.0; setup.wheels.len()],
        };
        let idler = vec![false; setup.wheels.len()];
        let mut part = Partition::build(&open, setup, &idler, &first, 1.0, pitch, mode).unwrap();
        let last = part.samples.len() - 1;
        let check = |part: &Partition, moved: &[(f64, f64)], radius: f64| {
            shared_runs(&open, part, 0, 0, moved, pitch, 0.0, radius)
        };
        assert!(!part.capped);
        assert!(check(&part, &[], 10.0).is_empty());
        assert_eq!(check(&part, &[], 1e5), vec![(0, last)]);
        assert_eq!(
            check(&part, &[(route.length() - 1.0, route.length())], 10.0),
            vec![(0, last)]
        );
        assert!(check(&part, &[(20.0, 40.0)], 10.0).is_empty());
        part.thread_travel[0] = None;
        part.thread_travel[2].as_mut().unwrap()[1] = 2.0 * pitch;
        assert_eq!(check(&part, &[], 10.0), vec![(0, 1), (2, 3)]);
    }

    /// A threading partition STREAMED in chunks ([`for_chunks`]) tiles its window like the
    /// whole one: consecutive chunks share their boundary sample, the last ends at the
    /// window's end, every interval is enclosed (finite motion bounds from the chunk's own
    /// first sample), and a chunk stops at its size, not later than one step past it.
    #[test]
    fn a_threading_partition_streams_in_chunks_that_tile_its_window() {
        let src = include_str!("../../../examples/stand_in_chain.datum");
        let r = crate::pipeline::compile(src);
        let design = r.design.as_ref().expect("a design");
        let graph = crate::assembly::build_graph(design);
        let setups = ride::setups(design, &graph);
        let setup = setups[0].as_ref().expect("the ride resolves");
        let n = setup.links.len();
        let pitch = setup.chain.pitch;
        let pattern = LinkPattern::new(vec!["link".into()], vec![0; n]).expect("a pattern");
        let chain = route::ChainSpec {
            links: n,
            pitch,
            closed: false,
        };
        let ride_obj = Ride::threading(&setup.route, &setup.tensioner, 0.0, chain, pattern)
            .expect("an open chain");
        let first = ride_obj.sample_at(0.0, None).expect("posed");
        let end = setup.route.length();
        let mode = WheelMode::Thread {
            entry: 0.0,
            mu_build: vec![0.0; setup.wheels.len()],
        };
        let idler = vec![false; setup.wheels.len()];
        let whole = Partition::build(&ride_obj, setup, &idler, &first, end, pitch, mode.clone())
            .expect("the whole partition");
        assert!(whole.complete && !whole.capped);
        let mut chunks: Vec<(f64, f64, usize)> = Vec::new();
        let (total, capped, complete) = for_chunks(
            &ride_obj,
            setup,
            &idler,
            &first,
            end,
            pitch,
            &mode,
            16,
            |p| {
                let last = p.samples.len() - 1;
                for k in 0..n {
                    assert!(p.travel[k][0] == 0.0 && p.travel[k][last].is_finite());
                    assert!(p.turn[k][last].is_finite());
                }
                chunks.push((
                    p.samples[0].pose().phase,
                    p.samples[last].pose().phase,
                    p.samples.len(),
                ));
            },
        )
        .expect("streamed");
        assert!(complete && !capped);
        assert!(chunks.len() > 3, "{chunks:?}");
        for w in chunks.windows(2) {
            assert_eq!(w[0].1, w[1].0, "chunks share their boundary sample");
        }
        assert_eq!(chunks[0].0, 0.0);
        assert_eq!(chunks.last().map(|c| c.1), Some(end));
        let sum: usize = chunks.iter().map(|c| c.2 - 1).sum();
        assert_eq!(total, sum + 1);
        // The streamed partition is about as fine as the whole one (its own step grid).
        assert!(
            total <= 2 * whole.samples.len() + 4 * chunks.len(),
            "{total}"
        );
    }
}
