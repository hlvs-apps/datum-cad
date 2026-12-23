//! The RUN-OFF proof of a `rail_along` ([`ClaimKind::Travel`]): a carriage that travels along a
//! path is held only if it cannot leave its guide — neither off the end of the path nor out of
//! the guide sideways on the way there.
//!
//! - **Stop.** From the end of its range, the carriage's coordinate is driven on toward
//!   the path's end and past it, straight on along the end tangent until the carriage's rigid body
//!   (the carriage and what is fixed to it) is clear of the track's: the box of each of its
//!   members apart from the box of every member of the
//!   track's ([`crate::insertion::threading::run_clear`]; a guide may carry on
//!   past the path, to a stop further out). The solver places every part at every sample, certified
//!   like a motion sweep ([`crate::motion_check::travel_clearance`], the pairs of a member of one
//!   body and one of the other only: a part that hangs on a joint, a rack-driven pinion, is no
//!   stop). The first collision along the run is the STOP. A stop
//!   met while the carriage's frame is still on the path holds it; one met only past the
//!   path's end is not proven to hold it before it leaves its guide (INDETERMINATE); no
//!   collision at all is a run-off (`E0366`); a pair left uncertified, or a run not shown to
//!   end clear of the track, INDETERMINATE. A pair already overlapping at the range's end is
//!   no stop. On a closed path there is no end: no stop is searched — so nothing holds the
//!   carriage at its range's ends, it may travel the whole loop — and the capture below is
//!   required over one WHOLE lap (from the range's start), whatever the range.
//! - **Capture.** In the path frame's section at stations along the range and up to the
//!   stop, or over the whole lap of a closed path (at most [`STATION_MM`] apart, at most
//!   [`MAX_STATIONS`]), the carriage's tenon
//!   must be CAPTURED in its guide: exact kernel rays in the section, chained into the plane
//!   certificate of [`super::groove`] (the carriage cannot translate out of the guide in
//!   that plane). A rigidly joined guide can change members only at a pose where
//!   each independently captures the carriage. A station without that certificate leaves
//!   the claim INDETERMINATE: a stop proves nothing for a carriage that may lift out
//!   of its guide before it gets there.
//! - **The track's side.** A carriage that holds without its track (fixed to the base) stands still
//!   and the TRACK travels over it: the claim is then the track's. Stop and capture are statements
//!   about the two bodies' RELATIVE motion, so the proof is the same one, every pose read with the
//!   track standing ([`Posed`]; which body the solver moves follows from the ground and the walk,
//!   never assumed here). Two things differ. The track moving one way is its carriage moving the
//!   other way in it, so each claim's direction names the opposite end of the path; and the part
//!   that stops the track is the one it meets on the carriage's rigid body, the base included. What
//!   is proven is that the two stay together: the track is retained only where that body is held
//!   itself ([`super::prove_retention`]).
//!
//! Deterministic (fixed sample order, `Vec`s / `BTreeMap`), bounded (sample and station
//! caps), and a measurement that cannot be made taints the claim — never a pass.

use std::collections::BTreeMap;
use std::rc::Rc;

use super::follow::{
    directions, follow, read_fans, Fan, Fans, Lost, Stretch, Wanted, Way, Witness, MAX_RAYS,
};
use super::{
    crossings, material_hits, scale2, Probe, GROOVE_CENTRE_DEPTH_MM, GROOVE_MARGIN_MM, GROOVE_RAYS,
};
use crate::assembly::{AssemblyGraph, ClaimKind, RetentionClaim, SolveResult, Transform};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::{Design, MechKind};
use crate::motion_check::{seen_from, RunView};

/// The largest spacing (mm of travel) of the capture stations.
pub(super) const STATION_MM: f64 = 25.0;
/// The most regular stations on the range and on each overrun.
pub(super) const MAX_STATIONS: usize = 128;
/// The widest gap (mm) between the carriage and its guide a second fan of candidate centres
/// starts in, and how many such gaps per section.
const GAP_MM: f64 = 2.0;
const GAP_SEEDS: usize = 8;
/// How far apart (mm) those gap seeds lie at least.
const GAP_SPREAD_MM: f64 = 2.5;
/// Section planes tried per station (the frame's own and the middles of the carriage's
/// stretches along its +Z, nearest first, or beside a single centre), and as many more this far
/// (mm) inside the stretches' ends (a tenon that bridges an opening in the guide is held there
/// alone).
const SECTIONS_PER_STATION: usize = 4;
const SECTION_END_MM: f64 = 0.25;
/// Centres that captured the carriage at one station and are tried first at the others.
const KNOWN_CENTRES: usize = 8;
/// How far (mm, rad) the carriage's solved frame may lie off the path where it is measured.
const OFF_WAY_MM: f64 = 1e-4;
const OFF_WAY_RAD: f64 = 1e-5;
/// Candidate centres tried per section.
const STATION_CANDIDATES: usize = 24;

/// A search's answer at one coordinate: `Some(None)` where nothing captures the carriage, `None`
/// where that cannot be told.
type Found = Option<Option<Witness>>;

/// Which sections of the carriage a station is searched in: the usual ones, then, where they show
/// nothing on any member of the guide, those near the ends of its stretches.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Sections {
    Usual,
    Ends,
}

/// What the run-off proofs of one assembly share.
#[derive(Default)]
pub(super) struct TravelShared {
    /// Each connector's capture verdicts by guide member, station and [`Sections`].
    capture: BTreeMap<(usize, usize, u64, Sections), Found>,
    /// The centres that captured, by connector and guide member, the first found first.
    known: BTreeMap<(usize, usize), Vec<Witness>>,
    /// Each connector's exact fans of its guide ([`super::follow`]).
    fans: BTreeMap<usize, Fans>,
    /// The exact rays its stations and searches took.
    rays: usize,
    /// Each connector's stretches between two stations, followed from one to the other.
    followed: BTreeMap<(usize, u64, u64), Result<(), Lost>>,
}

/// A box moved rigidly by `t` (the box of its eight moved corners).
fn moved_box(b: &BBox, t: &Transform) -> BBox {
    let mut out = BBox {
        min: [f64::INFINITY; 3],
        max: [f64::NEG_INFINITY; 3],
    };
    for k in 0..8 {
        let p = [
            if k & 1 == 0 { b.min[0] } else { b.max[0] },
            if k & 2 == 0 { b.min[1] } else { b.max[1] },
            if k & 4 == 0 { b.min[2] } else { b.max[2] },
        ];
        let q = t.apply(p);
        for i in 0..3 {
            out.min[i] = out.min[i].min(q[i]);
            out.max[i] = out.max[i].max(q[i]);
        }
    }
    out
}

/// Every pose of a `rail_along` as this proof reads it: the TRACK standing where it does in the
/// solved pose, the carriage travelling along it — whichever of the two the solver moves.
struct Posed<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    solved: &'a SolveResult,
    /// The `rail_along`'s mechanism joint.
    j: usize,
    track: usize,
}

impl Posed<'_> {
    fn view(&self) -> RunView<'static> {
        RunView::Mechanism(self.track)
    }

    /// The placements with the carriage at coordinate `u` (`None`: not solved, not placed).
    fn at(&self, u: f64) -> Option<SolveResult> {
        let sol = crate::mechanism::solve_pose(self.design, self.graph, &[(self.j, 0, u)]);
        if !sol.converged {
            return None;
        }
        let (mut placed, _) = crate::assembly::walk_with(self.design, self.graph, &sol.coords);
        placed.placements = seen_from(self.track, &self.solved.placements, placed.placements)?;
        Some(placed)
    }
}

/// The run-off probe of `claim` (a [`ClaimKind::Travel`] of `member`, one side of a
/// `rail_along`, with its rigid body `own`) against `theirs` (the other side's). See the module
/// docs.
#[allow(clippy::too_many_arguments)]
pub(super) fn probe_travel(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    (handles, bboxes): (&[Option<Handle>], &[Option<BBox>]),
    (member, claim): (usize, &RetentionClaim),
    (own, theirs): (&[usize], &[usize]),
    shared: &mut TravelShared,
    untraced: &[crate::mechanism::UntracedTurn],
) -> Probe {
    let mut probe = Probe {
        member,
        claim: *claim,
        symmetric: false,
        hits: Vec::new(),
        tainted: false,
        unproven: None,
        held: None,
    };
    let taint = |p: &mut Probe, why: String| {
        p.tainted = true;
        p.unproven = Some(why);
    };
    debug_assert_eq!(claim.kind, ClaimKind::Travel);
    let conn = design.connectors.get(claim.connector);
    let edge = graph.edges.iter().find(|e| e.connector == claim.connector);
    let joint = conn.and_then(|c| c.kind.mech_joint());
    let spec = joint
        .and_then(|j| design.mech_joints.get(j))
        .and_then(|m| match m.kind {
            MechKind::PathRail { rail } => design.path_rails.get(rail).map(|r| (m, r)),
            _ => None,
        });
    let (Some(conn), Some(edge), Some(j), Some((mj, rail))) = (conn, edge, joint, spec) else {
        taint(&mut probe, "its `rail_along` could not be read".into());
        return probe;
    };
    // The carriage's rigid body and the track's: the claim is made by the side that hangs on the
    // other, the run and the capture are the carriage's in its track either way.
    let on_track = member == edge.a;
    let (carriages, tracks) = if on_track {
        (theirs, own)
    } else {
        (own, theirs)
    };
    let posed = Posed {
        design,
        graph,
        solved,
        j,
        track: edge.a,
    };
    let (lo, hi) = mj.range.unwrap_or((0.0, 0.0));
    let grid = |a: f64, b: f64| -> Vec<f64> {
        let count = (((b - a) / STATION_MM).ceil() as usize + 1).max(2);
        (0..count)
            .map(|k| a + (b - a) * k as f64 / (count - 1) as f64)
            .collect()
    };
    if rail.closed() {
        // No end to run off, but the carriage must still be shown captured in its guide. No
        // stop is searched, so nothing is shown to hold it at its range's ends: it may travel
        // the whole loop, and the capture is required over one WHOLE lap from `lo` (the loop
        // repeats), whatever the range. The lap is taken within a lap of the modeled pose
        // (`%` is exact): far out, `lo + lap` is `lo` again and every station the same pose.
        let lo = lo % rail.length();
        let hi = lo + rail.length();
        if hi - lo > STATION_MM * (MAX_STATIONS - 1) as f64 {
            taint(&mut probe, format!(
                "capture would require more than {MAX_STATIONS} stations at {STATION_MM}mm spacing; not reported retained"
            ));
            return probe;
        }
        let stations = grid(lo, hi);
        let spacing = (hi - lo) / (stations.len() - 1) as f64;
        match capture_along(
            &posed,
            backend,
            (handles, bboxes),
            (conn, edge),
            (claim, rail, on_track),
            (tracks, untraced),
            shared,
            &stations,
            None,
        ) {
            Ok(transfers) => {
                // (A track is held by its carriage: only as well as that is held itself.)
                if on_track {
                    probe.hits = vec![edge.b];
                } else {
                    probe.symmetric = true;
                }
                let it = if on_track {
                    format!("its carriage, part #{}, is", edge.b)
                } else {
                    "it is".to_string()
                };
                probe.held = Some(format!(
                    "a closed path has no end to run off, and {it} captured in its guide over \
                     the whole loop (nothing stops it at its range's ends; sections every \
                     {spacing:.1}mm, the guide's walls followed from each to the next){transfers}"
                ));
            }
            Err(why) => taint(&mut probe, why),
        }
        return probe;
    }
    let Some(wb) = crate::assembly::world_interface_frame(design, graph, solved, conn.b, edge.b)
    else {
        taint(&mut probe, "the carriage's frame is not placed".into());
        return probe;
    };
    // Which end of the path the carriage comes to when `member` moves along the claim's axis
    // (the tangent at the carriage's pose, either way): a track moving one way is its carriage
    // moving the other way in it.
    let z = wb.z_axis();
    let along = z[0] * claim.axis[0] + z[1] * claim.axis[1] + z[2] * claim.axis[2];
    if along.is_nan() || along.abs() < 0.5 {
        taint(
            &mut probe,
            "its direction could not be read along its path".into(),
        );
        return probe;
    }
    let dir = if (along > 0.0) != on_track { 1.0 } else { -1.0 };
    let len = rail.length();
    let u_start = if dir > 0.0 { hi } else { lo };
    let u_end = if dir > 0.0 {
        len - rail.home
    } else {
        -rail.home
    };
    if posed.at(u_end).is_none() {
        taint(
            &mut probe,
            "the mechanism could not be posed at the path's end".into(),
        );
        return probe;
    }
    // The carriage moves with everything rigidly fixed to it (as a hub's slide-off does): a
    // part it only carries on a joint (a rack-driven pinion) is no part of its stop — the
    // motion check measures that one over the range.
    let mut reach = 0.0_f64;
    for &m in carriages {
        if let Some(b) = bboxes.get(m).copied().flatten() {
            let d: f64 = (0..3)
                .map(|i| (b.max[i] - b.min[i]).powi(2))
                .sum::<f64>()
                .sqrt();
            reach = reach.max(d);
        }
    }
    // The run on past the range, certified like a motion sweep ([`crate::motion_check::
    // travel_clearance`]: samples refined until nothing moves more than 0.25 mm between two,
    // every interval certified) for the pairs of a part of the carriage's body and one of the
    // track's: the first collision along the run is the stop.
    let t_sweep = std::time::Instant::now();
    let mover = |m: usize| carriages.contains(&m);
    let still = |m: usize| tracks.contains(&m);
    // Only these parts' motion refines the samples.
    let present: Vec<bool> = (0..graph.parts.len())
        .map(|m| mover(m) || still(m))
        .collect();
    // A real end stop usually lies just beyond the operating range. First
    // certify only the approach to the path end. A collision there already
    // prevents run-off, so poses beyond the path are unreachable. Without a
    // stop, retry the full interval, on past the end until the moving parts are
    // clear of the track (including its original start, so an overlap there can
    // never become a stop).
    let mut n = 0;
    let mut hit: Option<(f64, usize)> = None;
    // Why the run past the end is not shown to end clear of the track, if so.
    let mut not_clear: Option<String> = None;
    for past_end in [false, true] {
        let to = if past_end {
            let u_out = u_end + dir * (reach + 2.0);
            crate::insertion::threading::run_clear(
                design,
                graph,
                backend,
                j,
                posed.view(),
                (carriages, tracks, &[]),
                (u_end, u_out, dir),
            )
            .unwrap_or_else(|why| {
                not_clear = Some(why);
                u_out
            })
        } else {
            u_end
        };
        if !past_end && (u_end - u_start).abs() <= 1e-9 {
            continue;
        }
        let run = crate::motion_check::travel_clearance(
            design,
            graph,
            backend,
            j,
            (u_start, to),
            posed.view(),
            (&present, &[]),
            &|a, b| (mover(a) && still(b)) || (mover(b) && still(a)),
        );
        n += run.samples;
        let mut uncertain = run.status == Status::Indeterminate;
        for p in &run.pairs {
            match (p.status, p.at) {
                (Status::Fail, Some(at)) => {
                    let u = at - rail.home;
                    // The part met, on the other side.
                    let c = if theirs.contains(&p.a) { p.a } else { p.b };
                    if (u - u_start).abs() <= 1e-9 {
                        uncertain = true;
                        continue;
                    }
                    if hit.is_none_or(|(h, _)| dir * u < dir * h) {
                        hit = Some((u, c));
                    }
                }
                (Status::Pass, _) => {}
                _ => uncertain = true,
            }
        }
        if hit.is_some() || past_end {
            probe.tainted |= uncertain;
            break;
        }
    }
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]     path run-off sweep of #{member}: {n} samples, stop {hit:?}: {:.3} s",
            t_sweep.elapsed().as_secs_f64()
        );
    }
    let shown_end = rail.shown(u_end);
    let c = edge.b;
    let Some((u_hit, stop)) = hit else {
        // Nothing in the way: it runs off (unless a sample was unmeasured).
        let from = rail.shown(u_start);
        let why = if on_track {
            format!(
                "nothing stops it from running off its carriage this way: from the end of its \
                 range, where the carriage, part #{c}, is at s = {from:.4}mm, on past the path's \
                 end s = {shown_end:.4}mm until the two are clear of each other, no part of the \
                 carriage's body is in the way"
            )
        } else {
            format!(
                "nothing stops it from running off the end of its path this way: from the end of \
                 its range s = {from:.4}mm on past the path's end s = {shown_end:.4}mm until it is \
                 clear of the track, no part of the track's body is in the way"
            )
        };
        if let Some(why) = not_clear {
            let far = if on_track {
                format!(
                    "with its carriage, part #{c}, up to the path's end s = {shown_end:.4}mm and \
                     some way past it, but where the two would be clear of each other"
                )
            } else {
                format!(
                    "up to the path's end s = {shown_end:.4}mm and a length of its own past it, but \
                     where it would be clear of the track"
                )
            };
            taint(
                &mut probe,
                format!(
                    "nothing stops it {far} is not shown ({why}), so a stop further on may have \
                     been missed; not reported retained"
                ),
            );
        } else if probe.tainted {
            probe.unproven = Some(
                "a sample of its run past its range could not be measured, so a stop may have been \
                 missed; not reported retained"
                    .to_string(),
            );
        } else {
            probe.unproven = Some(why);
        }
        return probe;
    };
    let s_hit = rail.shown(u_hit);
    // (What stops a track, for its lines: the carriage itself or a part fixed to it.)
    let met = if stop == c {
        format!("its carriage, part #{c}, where that")
    } else {
        format!("part #{stop} where its carriage, part #{c},")
    };
    let on_path = if dir > 0.0 {
        u_hit <= u_end + 1e-9
    } else {
        u_hit >= u_end - 1e-9
    };
    if !on_path {
        let why = if on_track {
            format!(
                "it only runs into {met} is at s = {s_hit:.4}mm, after the carriage's frame has left \
                 the path (its end is s = {shown_end:.4}mm): the carriage may leave its guide before \
                 that stop holds the two together; not reported retained"
            )
        } else {
            format!(
                "it runs into part #{stop} only at s = {s_hit:.4}mm, after its frame has left the \
                 path (its end is s = {shown_end:.4}mm): it may leave its guide before that stop \
                 holds it; not reported retained"
            )
        };
        taint(&mut probe, why);
        return probe;
    }
    // Captured in its guide over the range (one grid of stations, shared by both claims)
    // and on to the stop.
    if (hi - lo).max((u_hit - u_start).abs()) > STATION_MM * (MAX_STATIONS - 1) as f64 {
        taint(&mut probe, format!(
            "capture would require more than {MAX_STATIONS} stations at {STATION_MM}mm spacing; not reported retained"
        ));
        return probe;
    }
    let mut stations = grid(lo, hi);
    let spacing = (hi - lo) / (stations.len() - 1) as f64;
    let over = if dir > 0.0 {
        grid(hi, u_hit)
    } else {
        grid(u_hit, lo)
    };
    stations.extend(
        over.into_iter()
            .filter(|u| (u - hi).abs() > 1e-9 && (u - lo).abs() > 1e-9),
    );
    stations.sort_by(f64::total_cmp);
    match capture_along(
        &posed,
        backend,
        (handles, bboxes),
        (conn, edge),
        (claim, rail, on_track),
        (tracks, untraced),
        shared,
        &stations,
        Some((stop, s_hit)),
    ) {
        Ok(transfers) => {
            probe.hits = vec![stop];
            let what = if on_track {
                format!(
                    "stopped by {met} is at s = {s_hit:.4}mm, before the carriage leaves the path \
                     (its end s = {shown_end:.4}mm), with the carriage"
                )
            } else {
                format!(
                    "stopped by part #{stop} at s = {s_hit:.4}mm, before it leaves its path (its end \
                     s = {shown_end:.4}mm), and"
                )
            };
            probe.held = Some(format!(
                "{what} captured in its guide on the way (sections every {spacing:.1}mm over its \
                 range and on to the stop, the guide's walls followed from each to the next){transfers}"
            ));
        }
        Err(why) => taint(&mut probe, why),
    }
    probe
}

/// The carriage's CAPTURE in its guide along the driven path: what its stations and the way
/// between them are read with.
struct Capture<'a> {
    posed: &'a Posed<'a>,
    way: Way<'a>,
    handles: &'a [Option<Handle>],
    bboxes: &'a [Option<BBox>],
    conn: &'a crate::ir::Connector,
    edge: &'a crate::assembly::AssemblyEdge,
    connector: usize,
    /// The members of the track's rigid body, the carriage's own track first. Crossings or
    /// walls of different solids are never merged into a single fan.
    guides: Vec<usize>,
    dirs: Vec<[f64; 2]>,
}

impl Capture<'_> {
    /// Whether member `guide` captures the carriage at each coordinate of `us`, and by what. A
    /// centre that did elsewhere is tried first: that takes one exact fan, a search dozens.
    fn by_guide(
        &self,
        backend: &mut impl GeometryBackend,
        shared: &mut TravelShared,
        (guide, sections): (usize, Sections),
        us: &[f64],
    ) -> Vec<Found> {
        let key = |u: f64| (self.connector, guide, u.to_bits(), sections);
        // One searched, the others by what it found, then what is still open searched at once.
        for most in [1, usize::MAX] {
            self.by_known(backend, shared, (guide, sections), us);
            let mut todo: Vec<f64> = Vec::new();
            for &u in us {
                if todo.len() < most && !shared.capture.contains_key(&key(u)) && !todo.contains(&u)
                {
                    todo.push(u);
                }
            }
            if todo.is_empty() {
                break;
            }
            let search = (guide, sections, false);
            let found = capture_stations(self, backend, search, &todo, &mut shared.rays);
            for (u, found) in todo.into_iter().zip(found) {
                let found = found.map(|by| by.into_iter().next());
                if let Some(Some(w)) = &found {
                    let known = shared.known.entry((self.connector, guide)).or_default();
                    if known.len() < KNOWN_CENTRES {
                        known.push(w.clone());
                    }
                }
                shared.capture.insert(key(u), found);
            }
        }
        us.iter()
            .map(|&u| shared.capture[&key(u)].clone())
            .collect()
    }

    /// Settles the coordinates of `us` at which a centre of `guide` found elsewhere captures.
    fn by_known(
        &self,
        backend: &mut impl GeometryBackend,
        shared: &mut TravelShared,
        (guide, sections): (usize, Sections),
        us: &[f64],
    ) {
        let known = shared.known.get(&(self.connector, guide)).cloned();
        for w in known.unwrap_or_default() {
            let todo: Vec<(&Witness, f64)> = us
                .iter()
                .filter(|u| {
                    !shared
                        .capture
                        .contains_key(&(self.connector, guide, u.to_bits(), sections))
                        && self.placed(**u).is_some()
                })
                .map(|&u| (&w, u))
                .collect();
            let fans = shared.fans.entry(self.connector).or_default();
            let rays = &mut shared.rays;
            // (A fan that cannot be read settles nothing: the search says so.)
            if todo.is_empty()
                || read_fans(
                    &self.way,
                    backend,
                    self.handles,
                    fans,
                    &self.dirs,
                    &todo,
                    rays,
                )
                .is_none()
            {
                continue;
            }
            for (_, u) in todo {
                if matches!(fans.get(&w.at(u)), Some(Some(f)) if f.captures(&w.spokes, &self.dirs))
                {
                    let key = (self.connector, guide, u.to_bits(), sections);
                    shared.capture.insert(key, Some(Some(w.clone())));
                }
            }
        }
    }

    /// The assembly posed with the carriage at `u`, and the carriage's frame there; `None` where
    /// it is not solved or not on its path.
    fn placed(&self, u: f64) -> Option<(SolveResult, Transform)> {
        let p = self.posed;
        let placed = p.at(u)?;
        let frame = crate::assembly::world_interface_frame(
            p.design,
            p.graph,
            &placed,
            self.conn.b,
            self.edge.b,
        )?;
        let off = self.way.frame(u)?.inverse().compose(&frame);
        (off.distance_from_origin() <= OFF_WAY_MM && off.axis_angle()?.1 <= OFF_WAY_RAD)
            .then_some((placed, frame))
    }

    /// What captures the carriage at each coordinate of `us`: its own track, or where that does
    /// not the next member of the track's body.
    fn by_any(
        &self,
        backend: &mut impl GeometryBackend,
        shared: &mut TravelShared,
        us: &[f64],
    ) -> Vec<Found> {
        let mut out: Vec<Found> = vec![Some(None); us.len()];
        for sections in [Sections::Usual, Sections::Ends] {
            for &guide in &self.guides {
                let open: Vec<usize> = (0..us.len())
                    .filter(|&i| !matches!(out[i], Some(Some(_))))
                    .collect();
                if open.is_empty() {
                    return out;
                }
                let at: Vec<f64> = open.iter().map(|&i| us[i]).collect();
                let found = self.by_guide(backend, shared, (guide, sections), &at);
                for (i, found) in open.into_iter().zip(found) {
                    // (Not measured on one member and not captured by the others: not told.)
                    if !matches!(found, Some(None)) {
                        out[i] = found;
                    }
                }
            }
        }
        out
    }

    /// Everything that captures the carriage at `u`: on every member of the guide, in every
    /// section.
    fn every(
        &self,
        backend: &mut impl GeometryBackend,
        shared: &mut TravelShared,
        u: f64,
    ) -> Vec<Witness> {
        let mut out = Vec::new();
        for &guide in &self.guides {
            for sections in [Sections::Usual, Sections::Ends] {
                let search = (guide, sections, true);
                let found = capture_stations(self, backend, search, &[u], &mut shared.rays);
                out.extend(found.into_iter().flatten().flatten());
            }
        }
        out
    }

    /// Shows the capture between the ends of each stretch, given what captures there
    /// ([`super::follow`]); what one claim has shown the other need not.
    fn between(
        &self,
        backend: &mut impl GeometryBackend,
        shared: &mut TravelShared,
        stretches: Vec<Stretch>,
    ) -> Result<(), Lost> {
        let key = |(from, to): (f64, f64)| (self.connector, from.to_bits(), to.to_bits());
        let mut todo = Vec::with_capacity(stretches.len());
        for s in stretches {
            match shared.followed.get(&key((s.from, s.to))) {
                Some(Ok(())) => {}
                Some(lost) => return lost.clone(),
                None => todo.push(s),
            }
        }
        let ends: Vec<(f64, f64)> = todo.iter().map(|s| (s.from, s.to)).collect();
        let mut fans = shared.fans.remove(&self.connector).unwrap_or_default();
        let result = follow(
            &self.way,
            backend,
            self.handles,
            &mut fans,
            todo,
            MAX_RAYS,
            &mut |backend, fans, wanted: &[Wanted], spent| {
                let before = shared.rays;
                shared.fans.insert(self.connector, std::mem::take(fans));
                let us: Vec<f64> = wanted.iter().map(|w| w.u).collect();
                let found = self.by_any(backend, shared, &us);
                let all = found.into_iter().zip(wanted).map(|(found, w)| {
                    let mut by: Vec<Witness> = found?.into_iter().collect();
                    if w.every && !by.is_empty() {
                        by.extend(self.every(backend, shared, w.u));
                    }
                    Some(by)
                });
                let all = all.collect();
                *fans = shared.fans.remove(&self.connector).unwrap_or_default();
                *spent += shared.rays - before;
                all
            },
        );
        shared.fans.insert(self.connector, fans);
        match &result {
            Ok(()) => {
                for &e in &ends {
                    shared.followed.insert(key(e), Ok(()));
                }
            }
            Err(lost) => {
                // (Filed under the stretch it lies in; one that names no place is asked again.)
                if let Some(&e) = ends.iter().find(|&&e| lost.lies_in(e)) {
                    shared.followed.insert(key(e), result.clone());
                }
            }
        }
        result
    }
}

/// The carriage's CAPTURE in its guide over `stations` (sorted coordinates) and everywhere
/// between them: each station tried on the carriage's own track first, then on the other members
/// of the track's rigid body `tracks`; at every change of member between two stations a pose where
/// BOTH capture it; then the walls that hold it followed from each pose to the next.
/// `Ok` with the transfers shown (for the claim's line), `Err` why it is not reported retained
/// (`on_track`: said of the track that hangs on the carriage).
/// `stop`: the part and the shown `s` that stop it (an open path), `None` on a closed path.
#[allow(clippy::too_many_arguments)]
fn capture_along(
    posed: &Posed,
    backend: &mut impl GeometryBackend,
    (handles, bboxes): (&[Option<Handle>], &[Option<BBox>]),
    (conn, edge): (&crate::ir::Connector, &crate::assembly::AssemblyEdge),
    (claim, rail, on_track): (&RetentionClaim, &crate::path_rail::PathRailSpec, bool),
    (tracks, untraced): (&[usize], &[crate::mechanism::UntracedTurn]),
    shared: &mut TravelShared,
    stations: &[f64],
    stop: Option<(usize, f64)>,
) -> Result<String, String> {
    let t_capture = std::time::Instant::now();
    let Some(track) = crate::assembly::world_interface_frame(
        posed.design,
        posed.graph,
        posed.solved,
        conn.a,
        edge.a,
    ) else {
        return Err("its track's frame is not placed; not reported retained".into());
    };
    // Keep the original track first. Try the other members of its rigid
    // body only for stations where the track did not prove capture.
    let guides = tracks
        .iter()
        .copied()
        .filter(|&m| m == edge.a)
        .chain(tracks.iter().copied().filter(|&m| m != edge.a))
        .filter(|m| !untraced.iter().any(|u| u.member == *m));
    let capture = Capture {
        posed,
        way: Way {
            rail,
            base: track.compose(&rail.home_frame.inverse()),
        },
        handles,
        bboxes,
        conn,
        edge,
        connector: claim.connector,
        guides: guides.collect(),
        dirs: directions(),
    };
    let witnesses = capture.by_any(backend, shared, stations);
    let (whose, it) = if on_track {
        ("its carriage's", "the carriage")
    } else {
        ("its", "it")
    };
    let (before, after) = match stop {
        Some((stop, s_hit)) => (
            format!("it is stopped by part #{stop} at s = {s_hit:.4}mm, but "),
            " before the stop holds it",
        ),
        None => (String::new(), ""),
    };
    let not_shown = |u: f64| {
        format!(
            "{before}{whose} capture in its guide across the path is not shown at s = {:.4}mm \
             (exact rays in the path's section there find no neck it cannot pass sideways), so \
             {it} may leave its guide{after}; not reported retained",
            rail.shown(u)
        )
    };
    let not_measured = |u: f64| {
        format!(
            "{whose} capture in its guide across the path could not be measured at s = {:.4}mm; \
             not reported retained",
            rail.shown(u)
        )
    };
    let mut held: Vec<Witness> = Vec::with_capacity(stations.len());
    for (&u, found) in stations.iter().zip(witnesses) {
        match found {
            Some(Some(w)) => held.push(w),
            Some(None) => return Err(not_shown(u)),
            None => return Err(not_measured(u)),
        }
    }
    // At a change of guide require an actual transfer pose: e.g. one pin in each half. Bisect
    // only to find a witness. No shared pose found (even if both endpoints pass separately)
    // is inconclusive, never evidence of a safe transfer.
    let mut transfers = String::new();
    let stretch = |from, to, by| Stretch {
        from,
        to,
        by,
        searched: false,
    };
    let mut stretches = Vec::with_capacity(stations.len());
    for (us, pair) in stations.windows(2).zip(held.windows(2)) {
        let (a, b) = (pair[0].guide, pair[1].guide);
        if a == b {
            stretches.push(stretch(us[0], us[1], pair.to_vec()));
            continue;
        }
        let (mut lo, mut hi) = (us[0], us[1]);
        let mut transferred = false;
        for _ in 0..10 {
            let mid = 0.5 * (lo + hi);
            let mut by = |sections| {
                [a, b].map(|guide| {
                    let at = capture.by_guide(backend, shared, (guide, sections), &[mid]);
                    at.into_iter().next().flatten()
                })
            };
            let mut found = by(Sections::Usual);
            if matches!(found, [Some(None), Some(None)]) {
                found = by(Sections::Ends);
            }
            match found.into() {
                (Some(Some(wa)), Some(Some(wb))) => {
                    transferred = true;
                    transfers.push_str(&format!(
                        ", captured by both #{a} and #{b} at s = {:.4}mm",
                        rail.shown(mid)
                    ));
                    stretches.push(stretch(us[0], mid, vec![pair[0].clone(), wa]));
                    stretches.push(stretch(mid, us[1], vec![wb, pair[1].clone()]));
                    break;
                }
                (Some(Some(_)), Some(None)) => lo = mid,
                (Some(None), Some(Some(_))) => hi = mid,
                _ => break,
            }
        }
        if !transferred {
            return Err(format!(
                "no pose is shown captured by both guide parts #{a} and #{b} at the transfer \
                 between s = {:.4}mm and {:.4}mm; not reported retained",
                rail.shown(lo),
                rail.shown(hi)
            ));
        }
    }
    let t_between = std::time::Instant::now();
    let between = capture.between(backend, shared, stretches);
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]     path capture of connector {}: {:.3} s, of it between the stations {:.3} s ({between:?})",
            claim.connector,
            t_capture.elapsed().as_secs_f64(),
            t_between.elapsed().as_secs_f64()
        );
    }
    match between {
        Ok(()) => Ok(transfers),
        Err(Lost::At { u, measured: true }) => Err(not_shown(u)),
        Err(Lost::At { u, measured: false }) => Err(not_measured(u)),
        Err(Lost::Between { from, to }) => Err(format!(
            "{before}{whose} capture in its guide across the path is not shown between s = \
             {:.4}mm and {:.4}mm (the walls that hold it at the one do not carry on to the \
             other), so {it} may leave its guide{after}; not reported retained",
            rail.shown(from),
            rail.shown(to)
        )),
        Err(Lost::TooMany) => Err(format!(
            "{whose} capture in its guide between the stations changes too often to be shown; \
             not reported retained"
        )),
        Err(Lost::Unmeasured) => Err(format!(
            "{whose} capture in its guide between the stations could not be measured; not \
             reported retained"
        )),
    }
}

/// Whether the carriage of a `rail_along` is CAPTURED in guide member `guide_member` in the
/// path frame's section at each coordinate of `stations`, and by what: the carriage member placed
/// there, the track member still, exact rays in the plane of the carriage's frame, chained into the
/// [`super::groove::capture`] certificate around a centre in the carriage and outside the track —
/// the middle of each stretch of carriage a ray from the frame's origin crosses before the
/// guide, then the origin, then points just inside the carriage where it faces the guide
/// (as [`super::groove_engagement`] finds them), each kept only when its own fan's parity
/// shows it inside the carriage and outside the guide. The first centre that proves a
/// capture there is the answer (`every`: the first of every section), none when none does, `None`
/// when the kernel cannot answer. The kernel's queries on the guide are batched over every station (its ray intersector
/// is prepared once per batch, not once per centre).
fn capture_stations(
    capture: &Capture,
    backend: &mut impl GeometryBackend,
    (guide_member, sections, every): (usize, Sections, bool),
    stations: &[f64],
    spent: &mut usize,
) -> Vec<Option<Vec<Witness>>> {
    let none = vec![None; stations.len()];
    let member = capture.edge.b;
    let (Some(guide), Some(carriage0), Some(base)) = (
        capture.handles.get(guide_member).copied().flatten(),
        capture.handles.get(member).copied().flatten(),
        capture.posed.solved.placement(member),
    ) else {
        return none;
    };
    let mark = backend.arena_mark();
    let t0 = std::time::Instant::now();
    let out = capture_batched(
        capture,
        backend,
        (guide_member, guide, carriage0, base),
        (sections, every),
        capture.bboxes[guide_member].zip(capture.bboxes[member]),
        stations,
        spent,
    );
    let _ = backend.arena_truncate(mark);
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]       capture of {} station(s): {:?} in {:.3} s",
            stations.len(),
            out.as_ref().map(|v| v
                .iter()
                .filter(|x| matches!(x, Some(by) if !by.is_empty()))
                .count()),
            t0.elapsed().as_secs_f64()
        );
    }
    out.unwrap_or(none)
}

/// One station of [`capture_stations`]: the carriage placed there and the section's frame.
#[derive(Clone, Copy)]
struct Section {
    carriage: Handle,
    /// Its place along the frame's +Z (mm).
    dz: f64,
    o: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
}

impl Section {
    fn at(&self, p: [f64; 2]) -> [f64; 3] {
        std::array::from_fn(|i| self.o[i] + self.x[i] * p[0] + self.y[i] * p[1])
    }

    fn fan(&self, p: [f64; 2], dirs: &[[f64; 2]]) -> Vec<[f64; 6]> {
        let q = self.at(p);
        dirs.iter()
            .map(|d| {
                let v: [f64; 3] = std::array::from_fn(|i| self.x[i] * d[0] + self.y[i] * d[1]);
                [q[0], q[1], q[2], v[0], v[1], v[2]]
            })
            .collect()
    }
}

/// [`capture_stations`]' kernel work (the arena is the caller's to release); `None` when the
/// kernel cannot answer a batch.
fn capture_batched(
    capture: &Capture,
    backend: &mut impl GeometryBackend,
    (guide_member, guide, carriage0, base): (usize, Handle, Handle, Transform),
    (sections, every): (Sections, bool),
    bounds: Option<(BBox, BBox)>,
    stations: &[f64],
    spent: &mut usize,
) -> Option<Vec<Option<Vec<Witness>>>> {
    let (dirs, edge) = (&capture.dirs, capture.edge);
    // Every station's carriage and its sections: the plane through its frame's origin, and
    // the planes through the middles of the stretches of carriage an exact ray along the
    // frame's +Z through the origin crosses (a tenon of short pins on the guide's line, the
    // frame between them), nearest first, at most [`SECTIONS_PER_STATION`]; or those near the
    // stretches' ends.
    let mut secs: Vec<Option<Section>> = Vec::new();
    let mut owner: Vec<usize> = Vec::new();
    for (k, &u) in stations.iter().enumerate() {
        let Some((placed, wb)) = capture.placed(u) else {
            secs.push(None);
            owner.push(k);
            continue;
        };
        if let (Some((g, c)), Some(w)) = (bounds, placed.placement(edge.b)) {
            let moved = moved_box(&c, &w.compose(&base.inverse()));
            if (0..3).any(|i| g.max[i] < moved.min[i] || moved.max[i] < g.min[i]) {
                // A disjoint box cannot enclose a tenon of the carriage.
                continue;
            }
        }
        let placed_carriage = (|| {
            let t = placed.placement(edge.b)?.compose(&base.inverse());
            let (axis, angle) = t.axis_angle()?;
            backend.locate(carriage0, axis, angle, t.trans).ok()
        })();
        let Some(carriage) = placed_carriage else {
            secs.push(None);
            owner.push(k);
            continue;
        };
        let z = wb.z_axis();
        let reach = 1000.0;
        let from: [f64; 3] = std::array::from_fn(|i| wb.trans[i] - z[i] * reach);
        let ray = [from[0], from[1], from[2], z[0], z[1], z[2]];
        let along = carriage_hits(backend, carriage, &[ray], spent)?;
        let mut offsets = vec![0.0_f64];
        let mut ends: Vec<f64> = Vec::new();
        if let Some(hits) = along.first() {
            let t = crossings(hits);
            if t.len().is_multiple_of(2) {
                ends = t
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .flat_map(|iv| [iv[0] + SECTION_END_MM, iv[1] - SECTION_END_MM])
                    .map(|t| t - reach)
                    .collect();
                let mut mids: Vec<f64> = t
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|iv| 0.5 * (iv[0] + iv[1]) - reach)
                    .collect();
                mids.sort_by(|a, b| a.abs().total_cmp(&b.abs()).then(a.total_cmp(b)));
                for m in mids {
                    if offsets.len() < SECTIONS_PER_STATION
                        && offsets.iter().all(|o| (o - m).abs() > 0.25)
                    {
                        offsets.push(m);
                    }
                }
            }
        }
        // The middle of a pin is usually its own capture centre. Try
        // these sections before the frame in the empty gap between pins.
        offsets.rotate_left(1);
        // A single continuous tenon also spans two members at a seam.
        // Look on both sides of its middle (including off-axis tenons).
        if offsets.len() == 1 {
            offsets.extend([-1.0, 1.0]);
        }
        if sections == Sections::Ends {
            // (The farthest first: they reach furthest past an opening.)
            offsets = ends;
            offsets.sort_by(|a, b| b.abs().total_cmp(&a.abs()).then(a.total_cmp(b)));
            offsets.truncate(SECTIONS_PER_STATION);
        }
        for dz in offsets {
            secs.push(Some(Section {
                carriage,
                dz,
                o: std::array::from_fn(|i| wb.trans[i] + z[i] * dz),
                x: wb.apply_dir([1.0, 0.0, 0.0]),
                y: wb.apply_dir([0.0, 1.0, 0.0]),
            }));
            owner.push(k);
        }
    }
    // Round by round, the stations' next section — only where no earlier one captured.
    let mut per_station: Vec<Vec<usize>> = vec![Vec::new(); stations.len()];
    for (n, &k) in owner.iter().enumerate() {
        per_station[k].push(n);
    }
    let mut by_station: Vec<Option<Vec<Witness>>> = vec![Some(Vec::new()); stations.len()];
    for round in 0..SECTIONS_PER_STATION {
        let picked: Vec<(usize, usize)> = (0..stations.len())
            .filter(|&k| matches!(&by_station[k], Some(by) if every || by.is_empty()))
            .filter_map(|k| per_station[k].get(round).map(|&n| (k, n)))
            .collect();
        if picked.is_empty() {
            break;
        }
        let these: Vec<Option<Section>> = picked.iter().map(|&(_, n)| secs[n]).collect();
        let got = capture_sections(backend, (guide_member, guide), &these, dirs, spent)?;
        for ((k, _), found) in picked.into_iter().zip(got) {
            match (found, &mut by_station[k]) {
                (Some(w), Some(by)) => by.extend(w),
                (_, station) => *station = None,
            }
        }
    }
    Some(by_station)
}

/// [`material_hits`] of the carriage: a ray that cannot be read shows none of it.
fn carriage_hits(
    backend: &mut impl GeometryBackend,
    carriage: Handle,
    rays: &[[f64; 6]],
    spent: &mut usize,
) -> Option<Vec<Vec<f64>>> {
    let hits = material_hits(backend, carriage, rays, spent)?;
    Some(hits.into_iter().map(Option::unwrap_or_default).collect())
}

/// The plane capture certificate of each section ([`capture_stations`]): its candidate
/// centres from the seeds, their fans, the chain. `None`: the kernel could not answer.
fn capture_sections(
    backend: &mut impl GeometryBackend,
    (guide_member, guide): (usize, Handle),
    secs: &[Option<Section>],
    dirs: &[[f64; 2]],
    spent: &mut usize,
) -> Option<Vec<Found>> {
    let witness = |sec: &Section, centre: [f64; 2], spokes: Spokes| Witness {
        guide: guide_member,
        dz: sec.dz,
        centre,
        spokes: Rc::new(spokes),
    };
    // The seeds: rays from each frame's origin, the carriage's per station, the guide's in
    // one batch.
    let mut carriage_seeds: Vec<Option<Vec<Vec<f64>>>> = Vec::with_capacity(secs.len());
    for sec in secs {
        carriage_seeds.push(match sec {
            Some(sec) => {
                let fan = sec.fan([0.0, 0.0], dirs);
                Some(carriage_hits(backend, sec.carriage, &fan, spent)?)
            }
            None => None,
        });
    }
    let seed_rays: Vec<[f64; 6]> = secs
        .iter()
        .flatten()
        .flat_map(|sec| sec.fan([0.0, 0.0], dirs))
        .collect();
    let guide_seed_hits = material_hits(backend, guide, &seed_rays, spent)?;
    if guide_seed_hits.len() != seed_rays.len() {
        return None;
    }
    let mut guide_seeds = guide_seed_hits.chunks(GROOVE_RAYS);
    // The candidate centres per station.
    let mut cands: Vec<Vec<[f64; 2]>> = Vec::with_capacity(secs.len());
    let mut at_origin: Vec<Option<Witness>> = vec![None; secs.len()];
    for (i, (sec, ch)) in secs.iter().zip(&carriage_seeds).enumerate() {
        let (Some(sec), Some(ch)) = (sec, ch) else {
            cands.push(Vec::new());
            continue;
        };
        let gh = guide_seeds.next()?;
        if ch.len() != GROOVE_RAYS || gh.len() != GROOVE_RAYS {
            return None;
        }
        // Test the seed itself first. On a centred pin this avoids up to
        // STATION_CANDIDATES more fans of exact rays on a swept guide.
        if let Some(spokes) = captured_at(sec, ch, gh, dirs, false) {
            at_origin[i] = Some(witness(sec, [0.0, 0.0], spokes));
            cands.push(Vec::new());
            continue;
        }
        let (mut deep, mut clear, mut touching) = (Vec::new(), vec![[0.0, 0.0]], Vec::new());
        // The gaps between the carriage and the guide (a tenon in its groove): their middles,
        // narrowest first — a second fan from there finds the tenon's inside wherever it is
        // in the section, not only on the frame's origin.
        let mut gaps: Vec<(f64, usize, [f64; 2])> = Vec::new();
        for k in 0..GROOVE_RAYS {
            let c = crossings(&ch[k]);
            let g = gh[k].clone().unwrap_or_default();
            let mut bounds = if c.len() % 2 == 1 {
                vec![0.0]
            } else {
                Vec::new()
            };
            bounds.extend(c.iter().copied());
            for iv in bounds.as_chunks::<2>().0 {
                let (a, b) = (iv[0], iv[1]);
                let Some(&next) = g.iter().find(|&&t| t >= b - 1e-9) else {
                    continue;
                };
                deep.push((next - b, k, scale2(dirs[k], 0.5 * (a + b))));
                if next - b > 1e-3 && next - b <= GAP_MM {
                    gaps.push((next - b, k, scale2(dirs[k], 0.5 * (b + next))));
                }
                let p = scale2(dirs[k], b - GROOVE_CENTRE_DEPTH_MM.min(0.5 * (b - a)));
                if next - b > 1e-6 {
                    clear.push(p);
                } else {
                    touching.push(p);
                }
            }
        }
        gaps.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        let mut from: Vec<[f64; 2]> = Vec::new();
        for (_, _, g) in gaps {
            // (Spread out: every tenon of the section gets its seeds, not the first one alone.)
            if from.len() < GAP_SEEDS
                && from
                    .iter()
                    .all(|c| (c[0] - g[0]).hypot(c[1] - g[1]) >= GAP_SPREAD_MM)
            {
                from.push(g);
            }
        }
        // From each gap: the middle of the first stretch of carriage every ray crosses, the
        // longest chords first (the deepest points of the tenon).
        let mut chords: Vec<(f64, [f64; 2])> = Vec::new();
        if !from.is_empty() {
            let rays: Vec<[f64; 6]> = from.iter().flat_map(|&g| sec.fan(g, dirs)).collect();
            let hits = carriage_hits(backend, sec.carriage, &rays, spent)?;
            for (n, h) in hits.chunks(GROOVE_RAYS).enumerate() {
                for (k, hk) in h.iter().enumerate() {
                    let c = crossings(hk);
                    if c.len() >= 2 && c.len().is_multiple_of(2) {
                        let mid = 0.5 * (c[0] + c[1]);
                        let p = [from[n][0] + dirs[k][0] * mid, from[n][1] + dirs[k][1] * mid];
                        chords.push((c[1] - c[0], p));
                    }
                }
            }
        }
        chords.sort_by(|x, y| y.0.total_cmp(&x.0));
        let mut spread: Vec<[f64; 2]> = Vec::new();
        for (_, p) in chords {
            if spread.len() < STATION_CANDIDATES / 2
                && spread
                    .iter()
                    .all(|c| (c[0] - p[0]).hypot(c[1] - p[1]) >= 0.5)
            {
                spread.push(p);
            }
        }
        deep.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        let mut mine: Vec<[f64; 2]> = Vec::new();
        for p in spread
            .into_iter()
            .chain(deep.into_iter().map(|d| d.2))
            .chain(clear)
            .chain(touching)
        {
            if !mine.iter().any(|c| (c[0] - p[0]).hypot(c[1] - p[1]) < 0.25) {
                mine.push(p);
            }
        }
        mine.truncate(STATION_CANDIDATES);
        cands.push(mine);
    }
    // Every centre's fan: the guide's in one batch, the carriage's per station.
    let fan_rays: Vec<[f64; 6]> = secs
        .iter()
        .zip(&cands)
        .filter_map(|(sec, c)| sec.as_ref().map(|sec| (sec, c)))
        .flat_map(|(sec, c)| c.iter().flat_map(|&p| sec.fan(p, dirs)).collect::<Vec<_>>())
        .collect();
    let guide_hits = if fan_rays.is_empty() {
        Vec::new()
    } else {
        material_hits(backend, guide, &fan_rays, spent)?
    };
    if guide_hits.len() != fan_rays.len() {
        return None;
    }
    let mut guide_fans = guide_hits.chunks(GROOVE_RAYS);
    let debug = std::env::var("DATUM_CAPTURE_DEBUG").is_ok_and(|v| v == "1");
    let mut out = Vec::with_capacity(secs.len());
    for (i, (sec, c)) in secs.iter().zip(&cands).enumerate() {
        if let Some(w) = at_origin[i].take() {
            out.push(Some(Some(w)));
            continue;
        }
        let Some(sec) = sec else {
            out.push(None);
            continue;
        };
        let rays: Vec<[f64; 6]> = c.iter().flat_map(|&p| sec.fan(p, dirs)).collect();
        let hits = if rays.is_empty() {
            Vec::new()
        } else {
            carriage_hits(backend, sec.carriage, &rays, spent)?
        };
        if hits.len() != rays.len() {
            return None;
        }
        let mut captured: Option<Witness> = None;
        for (chh, &p) in hits.chunks(GROOVE_RAYS).zip(c) {
            let gh = guide_fans.next()?;
            if captured.is_none() {
                captured = captured_at(sec, chh, gh, dirs, debug).map(|s| witness(sec, p, s));
            }
        }
        if debug && captured.is_none() {
            eprintln!(
                "[capture-debug] section at {:?}: {} candidate centre(s), none captures",
                sec.o,
                c.len()
            );
        }
        out.push(Some(captured));
    }
    Some(out)
}

/// The carriage's material from a centre out along each direction of its fan.
type Spokes = Vec<([f64; 2], f64)>;

/// The carriage's spokes from a centre, when its fan `chh` and the guide's `gh` from there
/// certify the capture: both are needed from the same centre. This is also the fast path for a
/// pin on axis.
fn captured_at(
    sec: &Section,
    chh: &[Vec<f64>],
    gh: &[Option<Vec<f64>>],
    dirs: &[[f64; 2]],
    debug: bool,
) -> Option<Spokes> {
    // The centre must lie in the carriage and outside the guide: read from the exact
    // rays' parity — at least 7/8 of the fan crosses the carriage an odd number of
    // times and the guide an even number (a ray grazing an edge may count a touch).
    let quorum = GROOVE_RAYS * 7 / 8;
    if chh.iter().filter(|h| crossings(h).len() % 2 == 1).count() < quorum {
        return None;
    }
    let fan = Fan::read(gh)?;
    let spokes: Spokes = chh
        .iter()
        .zip(dirs)
        .map(|(cr, d)| {
            let cr = crossings(cr);
            let l = if cr.len() % 2 == 1 {
                (cr[0] - GROOVE_MARGIN_MM).max(0.0)
            } else {
                0.0
            };
            (*d, l)
        })
        .collect();
    let captured = fan.captures(&spokes, dirs);
    if debug && !captured {
        let odd: Vec<usize> = gh
            .iter()
            .enumerate()
            .filter(|(_, h)| h.as_ref().is_none_or(|h| h.len() % 2 == 1))
            .map(|(k, _)| k)
            .collect();
        let none: Vec<usize> = gh
            .iter()
            .enumerate()
            .filter(|(_, h)| h.as_ref().is_some_and(Vec::is_empty))
            .map(|(k, _)| k)
            .collect();
        eprintln!(
            "[capture-debug]   section {:?}: centre ok; rays odd on the guide {:?}, without guide {:?}; spokes {:?}",
            sec.o,
            odd,
            none,
            spokes.iter().map(|s| (s.1 * 100.0).round() / 100.0).collect::<Vec<_>>()
        );
    }
    captured.then_some(spokes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::retention::groove;

    /// A round pin head (r 1.82–1.85) with its neck block out along +x, in a Ø4.5 groove whose
    /// 3.4 neck opens toward +x, across a channel whose far wall (45 mm off) a ray through the
    /// neck still sees — measured on the real ramp's low groove.
    fn pin_in_keyhole(far_wall: bool) -> (Spokes, Vec<[f64; 2]>) {
        let spoke_len = [
            0.0, 9.04, 6.66, 4.48, 3.4, 2.76, 2.34, 2.05, 1.85, 1.82, 1.81, 1.82, 1.85, 1.82, 1.81,
            1.82, 1.85, 1.82, 1.81, 1.82, 1.85, 1.82, 1.81, 1.82, 1.85, 1.82, 1.81, 1.82, 1.85,
            1.82, 1.81, 1.82, 1.85, 1.82, 1.81, 1.82, 1.85, 1.82, 1.81, 1.82, 1.85, 1.82, 1.81,
            1.82, 1.85, 1.82, 1.81, 1.82, 1.85, 1.82, 1.81, 1.82, 1.85, 1.82, 1.81, 1.82, 1.85,
            2.05, 2.34, 2.76, 3.4, 4.48, 6.66, 40.81,
        ];
        let dir = |k: usize| {
            let (s, c) = (std::f64::consts::TAU * k as f64 / 64.0).sin_cos();
            [c, s]
        };
        let spokes = (0..64).map(|k| (dir(k), spoke_len[k])).collect();
        let mut walls = Vec::new();
        for k in 0..64 {
            let d = dir(k);
            let open = (1..=5).contains(&k) || (59..=63).contains(&k) || k == 0;
            if k == 0 {
                if far_wall {
                    walls.push(scale2(d, 45.0));
                }
                continue;
            }
            if open {
                continue;
            }
            // The neck's walls (y = ±1.7 out to x 6) where the ray meets them first, else
            // the round.
            let r = if d[0] > 0.0 && d[1].abs() > 1e-9 && (1.7 / d[1].abs()) * d[0] <= 6.0 {
                (1.7 / d[1].abs()).max(2.25)
            } else {
                2.25
            };
            walls.push(scale2(d, r + GROOVE_MARGIN_MM));
        }
        (spokes, walls)
    }

    #[test]
    fn a_far_wall_through_the_neck_does_not_hide_the_capture() {
        let (spokes, walls) = pin_in_keyhole(false);
        assert!(
            groove::capture(&spokes, &walls).is_some(),
            "the plain keyhole captures"
        );
        let (spokes, walls) = pin_in_keyhole(true);
        // With the far wall the chain cannot keep turning across the neck.
        assert!(groove::capture(&spokes, &walls).is_none());
        // The near walls alone (as `capture_batched` retries): captured.
        let mut d: Vec<f64> = walls.iter().map(|w| w[0].hypot(w[1])).collect();
        d.sort_by(f64::total_cmp);
        let cap = 4.0 * d[d.len() / 2];
        let near: Vec<[f64; 2]> = walls
            .iter()
            .copied()
            .filter(|w| w[0].hypot(w[1]) <= cap)
            .collect();
        assert!(near.len() < walls.len());
        assert!(groove::capture(&spokes, &near).is_some());
    }
}
