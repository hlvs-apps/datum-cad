//! The RUN-OFF proof of a `rail_along` carriage ([`ClaimKind::Travel`]): a carriage that
//! travels along a path is held only if it cannot leave its guide — neither off the end of
//! the path nor out of the guide sideways on the way there.
//!
//! - **Stop.** From the end of its range, the carriage's coordinate is driven on toward
//!   the path's end and past it, straight on along the end tangent until the moving parts
//!   are clear of the track (the solver places every part at every sample: a rack-driven
//!   pinion turns with it). The first sample at which a moving part overlaps a member of
//!   the track's rigid body (beyond the press-fit allowance) is the STOP. A stop met while
//!   the carriage's frame is still on the path holds it; one met only past the path's end
//!   is not proven to hold it before it leaves its guide (INDETERMINATE); no stop at all is
//!   a run-off (`E0366`). A pair already overlapping at the range's end is no stop. On a
//!   closed path there is no end: the claim holds outright. Samples are at most
//!   [`STEP_MM`] of travel apart, so a missed thin stop can only report the carriage loose
//!   (the safe direction).
//! - **Capture.** In the path frame's section at stations along the range and up to the
//!   stop (at most [`STATION_MM`] apart, at most [`MAX_STATIONS`]), the carriage's tenon
//!   must be CAPTURED in its guide: exact kernel rays in the section, chained into the plane
//!   certificate of [`super::groove`] (the carriage cannot translate out of the guide in
//!   that plane). A station without that certificate leaves the claim INDETERMINATE: a stop
//!   proves nothing for a carriage that may lift out of its guide before it gets there.
//!
//! Deterministic (fixed sample order, `Vec`s / `BTreeMap`), bounded (sample and station
//! caps), and a measurement that cannot be made taints the claim — never a pass.

use std::collections::BTreeMap;

use super::{
    crossings, decide_block, groove, scale2, Probe, GROOVE_CENTRE_DEPTH_MM, GROOVE_MARGIN_MM,
    GROOVE_RAYS,
};
use crate::assembly::{AssemblyGraph, ClaimKind, RetentionClaim, SolveResult, Transform};
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::{Design, MechKind};

/// The largest step of carriage travel (mm) between two samples of the stop sweep.
pub(super) const STEP_MM: f64 = 0.5;
/// The most samples one stop sweep takes (a bound; past it the step grows).
const MAX_SAMPLES: usize = 4000;
/// The largest spacing (mm of travel) of the capture stations.
pub(super) const STATION_MM: f64 = 25.0;
/// The most capture stations per claim.
pub(super) const MAX_STATIONS: usize = 24;
/// Candidate centres tried per station.
const STATION_CANDIDATES: usize = 24;

/// What the run-off proofs of one assembly share: each connector's capture verdicts by
/// station (`Some(true)` captured, `Some(false)` not shown, `None` unmeasurable).
#[derive(Default)]
pub(super) struct TravelShared {
    capture: BTreeMap<(usize, u64), Option<bool>>,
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

fn apart(a: &BBox, b: &BBox, margin: f64) -> bool {
    (0..3).any(|i| a.min[i] > b.max[i] + margin || b.min[i] > a.max[i] + margin)
}

/// Whether a rigid motion moves anything (a corner of a 1 mm box by more than 1e-6 mm).
fn moves(t: &Transform) -> bool {
    let unit = BBox {
        min: [-1.0; 3],
        max: [1.0; 3],
    };
    let m = moved_box(&unit, t);
    (0..3).any(|i| (m.min[i] + 1.0).abs() > 1e-6 || (m.max[i] - 1.0).abs() > 1e-6)
}

/// The run-off probe of `claim` (a [`ClaimKind::Travel`] of `member`, a `rail_along`'s
/// carriage) against `theirs` (its track's rigid body). See the module docs.
#[allow(clippy::too_many_arguments)]
pub(super) fn probe_travel(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    (handles, bboxes): (&[Option<Handle>], &[Option<BBox>]),
    (member, claim): (usize, &RetentionClaim),
    theirs: &[usize],
    shared: &mut TravelShared,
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
    if rail.closed() {
        // Holds outright (like an axisymmetric spin): no end to run off.
        probe.symmetric = true;
        probe.held = Some("a closed path has no end to run off".into());
        return probe;
    }
    let Some(wb) = crate::assembly::world_interface_frame(design, graph, solved, conn.b, edge.b)
    else {
        taint(&mut probe, "the carriage's frame is not placed".into());
        return probe;
    };
    let z = wb.z_axis();
    let dir = if z[0] * claim.axis[0] + z[1] * claim.axis[1] + z[2] * claim.axis[2] >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let (lo, hi) = mj.range.unwrap_or((0.0, 0.0));
    let len = rail.length();
    let u_start = if dir > 0.0 { hi } else { lo };
    let u_end = if dir > 0.0 {
        len - rail.home
    } else {
        -rail.home
    };
    // The poses at coordinate `u`: every part placed by the solver.
    let base = &solved.placements;
    let pose_at = |u: f64| -> Option<Vec<Option<Transform>>> {
        let sol = crate::mechanism::solve_pose(design, graph, &[(j, 0, u)]);
        if !sol.converged {
            return None;
        }
        let (s, _) = crate::assembly::walk_with(design, graph, &sol.coords);
        Some(s.placements)
    };
    let rel = |p: &[Option<Transform>], m: usize| -> Option<Transform> {
        Some(
            p.get(m)
                .copied()
                .flatten()?
                .compose(&base.get(m).copied().flatten()?.inverse()),
        )
    };
    // What moves with the carriage (the carriage and everything the travel carries or turns),
    // seen at the path's end; the track's body never does.
    let Some(at_end) = pose_at(u_end) else {
        taint(
            &mut probe,
            "the mechanism could not be posed at the path's end".into(),
        );
        return probe;
    };
    let moving: Vec<usize> = (0..graph.parts.len())
        .filter(|m| !theirs.contains(m))
        .filter(|&m| m == member || rel(&at_end, m).is_some_and(|t| moves(&t)))
        .collect();
    let mut reach = 0.0_f64;
    for &m in &moving {
        if let Some(b) = bboxes.get(m).copied().flatten() {
            let d: f64 = (0..3)
                .map(|i| (b.max[i] - b.min[i]).powi(2))
                .sum::<f64>()
                .sqrt();
            reach = reach.max(d);
        }
    }
    let u_far = u_end + dir * (reach + 2.0);
    let span = (u_far - u_start).abs();
    let n = ((span / STEP_MM).ceil() as usize).clamp(1, MAX_SAMPLES);
    // Every moving / still pair, its meshes fetched once.
    let mut meshes: BTreeMap<usize, Option<crate::collide::MeshInstance>> = BTreeMap::new();
    let mesh_of = |backend: &mut _,
                   meshes: &mut BTreeMap<usize, _>,
                   m: usize|
     -> Option<crate::collide::MeshInstance> {
        if !crate::collide::enabled() {
            return None;
        }
        meshes
            .entry(m)
            .or_insert_with(|| {
                handles
                    .get(m)
                    .copied()
                    .flatten()
                    .and_then(|h| GeometryBackend::collision_mesh(backend, h))
            })
            .clone()
    };
    let t_sweep = std::time::Instant::now();
    let mut excluded: Vec<(usize, usize)> = Vec::new();
    let mut hit: Option<(f64, usize)> = None;
    'samples: for i in 0..=n {
        let u = u_start + (u_far - u_start) * i as f64 / n as f64;
        let Some(pl) = pose_at(u) else {
            taint(
                &mut probe,
                format!(
                    "the mechanism could not be posed at s = {:.4}mm",
                    rail.shown(u)
                ),
            );
            return probe;
        };
        for &m in &moving {
            let (Some(t), Some(mh), Some(mb)) = (
                rel(&pl, m),
                handles.get(m).copied().flatten(),
                bboxes.get(m).copied().flatten(),
            ) else {
                probe.tainted = true;
                continue;
            };
            let mbox = moved_box(&mb, &t);
            for &c in theirs {
                if excluded.contains(&(m, c)) {
                    continue;
                }
                let (Some(ch), Some(cb)) = (
                    handles.get(c).copied().flatten(),
                    bboxes.get(c).copied().flatten(),
                ) else {
                    probe.tainted = true;
                    continue;
                };
                if apart(&mbox, &cb, 0.1) {
                    continue;
                }
                let verdict = match (
                    mesh_of(backend, &mut meshes, m),
                    mesh_of(backend, &mut meshes, c),
                ) {
                    (Some(a), Some(b)) => Some(crate::collide::judge_verdict(
                        &a.moved(&t),
                        &b,
                        PRESS_FIT_ALLOWANCE,
                        1.0,
                    )),
                    _ => None,
                };
                use crate::collide::Verdict;
                let status = match verdict {
                    Some(Verdict::Apart(_) | Verdict::Touch) => Status::Pass,
                    Some(Verdict::Collide) => Status::Fail,
                    Some(Verdict::Unsure) | None => match t.axis_angle() {
                        Some((axis, angle)) => {
                            let mark = backend.arena_mark();
                            let st = match backend.locate(mh, axis, angle, t.trans) {
                                Ok(placed) => backend
                                    .common_volume(placed, ch)
                                    .map(decide_block)
                                    .unwrap_or(Status::Indeterminate),
                                Err(_) => Status::Indeterminate,
                            };
                            let _ = backend.arena_truncate(mark);
                            st
                        }
                        None => Status::Indeterminate,
                    },
                };
                match status {
                    // Overlapping already at the range's end: no stop.
                    Status::Fail if i == 0 => excluded.push((m, c)),
                    Status::Fail => {
                        hit = Some((u, c));
                        break 'samples;
                    }
                    Status::Pass => {}
                    Status::Indeterminate => probe.tainted = true,
                }
            }
        }
    }
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]     path run-off sweep of #{member}: {n} samples, stop {hit:?}: {:.3} s",
            t_sweep.elapsed().as_secs_f64()
        );
    }
    let shown_end = rail.shown(u_end);
    let Some((u_hit, stop)) = hit else {
        // Nothing in the way: it runs off (unless a sample was unmeasured).
        let why = format!(
            "nothing stops it from running off the end of its path this way: from the end of \
             its range s = {:.4}mm on past the path's end s = {shown_end:.4}mm until it is \
             clear of the track, no part of the track's body is in the way",
            rail.shown(u_start)
        );
        if probe.tainted {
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
    let on_path = if dir > 0.0 {
        u_hit <= u_end + 1e-9
    } else {
        u_hit >= u_end - 1e-9
    };
    if !on_path {
        taint(
            &mut probe,
            format!(
                "it runs into part #{stop} only at s = {s_hit:.4}mm, after its frame has left the \
                 path (its end is s = {shown_end:.4}mm): it may leave its guide before that stop \
                 holds it; not reported retained"
            ),
        );
        return probe;
    }
    // Captured in its guide over the range (one grid of stations, shared by both claims)
    // and on to the stop.
    let grid = |a: f64, b: f64| -> Vec<f64> {
        let count = (((b - a) / STATION_MM).ceil() as usize + 1).clamp(2, MAX_STATIONS);
        (0..count)
            .map(|k| a + (b - a) * k as f64 / (count - 1) as f64)
            .collect()
    };
    let mut stations = grid(lo, hi);
    let over = if dir > 0.0 {
        grid(hi, u_hit)
    } else {
        grid(u_hit, lo)
    };
    stations.extend(
        over.into_iter()
            .filter(|u| (u - hi).abs() > 1e-9 && (u - lo).abs() > 1e-9),
    );
    let spacing = (hi - lo) / (grid(lo, hi).len() - 1) as f64;
    let t_capture = std::time::Instant::now();
    let todo: Vec<f64> = stations
        .iter()
        .copied()
        .filter(|u| !shared.capture.contains_key(&(claim.connector, u.to_bits())))
        .collect();
    if !todo.is_empty() {
        let got = capture_stations(
            design,
            graph,
            solved,
            backend,
            handles,
            (conn, edge),
            j,
            &todo,
        );
        for (u, v) in todo.iter().zip(got) {
            shared.capture.insert((claim.connector, u.to_bits()), v);
        }
    }
    for u in stations {
        let got = shared
            .capture
            .get(&(claim.connector, u.to_bits()))
            .copied()
            .flatten();
        match got {
            Some(true) => {}
            Some(false) => {
                taint(
                    &mut probe,
                    format!(
                        "it is stopped by part #{stop} at s = {s_hit:.4}mm, but its capture in \
                         its guide across the path is not shown at s = {:.4}mm (exact rays in the \
                         path's section there find no neck it cannot pass sideways), so it may \
                         leave its guide before the stop holds it; not reported retained",
                        rail.shown(u)
                    ),
                );
                return probe;
            }
            None => {
                taint(
                    &mut probe,
                    format!(
                        "its capture in its guide across the path could not be measured at s = \
                         {:.4}mm; not reported retained",
                        rail.shown(u)
                    ),
                );
                return probe;
            }
        }
    }
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]     path capture of connector {}: {:.3} s",
            claim.connector,
            t_capture.elapsed().as_secs_f64()
        );
    }
    probe.hits = vec![stop];
    probe.held = Some(format!(
        "stopped by part #{stop} at s = {s_hit:.4}mm, before it leaves its path (its end s = \
         {shown_end:.4}mm), and captured in its guide on the way (sections every {spacing:.1}mm \
         over its range and on to the stop)"
    ));
    probe
}

/// Whether the carriage of `rail_along` joint `j` is CAPTURED in its track's guide in the
/// path frame's section at each coordinate of `stations`: the carriage member placed there,
/// the track member still, exact rays in the plane of the carriage's frame, chained into the
/// [`groove::capture`] certificate around a centre in the carriage and outside the track —
/// the middle of each stretch of carriage a ray from the frame's origin crosses before the
/// guide, then the origin, then points just inside the carriage where it faces the guide
/// (as [`super::groove_engagement`] finds them), each kept only when its own fan's parity
/// shows it inside the carriage and outside the guide. `Some(true)` as soon as one centre proves a
/// capture there, `Some(false)` when none does, `None` when the kernel cannot answer. The
/// kernel's queries on the guide are batched over every station (its ray intersector is
/// prepared once per batch, not once per centre).
#[allow(clippy::too_many_arguments)]
fn capture_stations(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    (conn, edge): (&crate::ir::Connector, &crate::assembly::AssemblyEdge),
    j: usize,
    stations: &[f64],
) -> Vec<Option<bool>> {
    let none = vec![None; stations.len()];
    let (Some(guide), Some(carriage0), Some(base)) = (
        handles.get(edge.a).copied().flatten(),
        handles.get(edge.b).copied().flatten(),
        solved.placement(edge.b),
    ) else {
        return none;
    };
    let mark = backend.arena_mark();
    let out = capture_batched(
        design,
        graph,
        backend,
        (guide, carriage0, base),
        (conn, edge),
        j,
        stations,
    );
    let _ = backend.arena_truncate(mark);
    out.unwrap_or(none)
}

/// One station of [`capture_stations`]: the carriage placed there and the section's frame.
struct Section {
    carriage: Handle,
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
#[allow(clippy::too_many_arguments)]
fn capture_batched(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    (guide, carriage0, base): (Handle, Handle, Transform),
    (conn, edge): (&crate::ir::Connector, &crate::assembly::AssemblyEdge),
    j: usize,
    stations: &[f64],
) -> Option<Vec<Option<bool>>> {
    let dirs: Vec<[f64; 2]> = (0..GROOVE_RAYS)
        .map(|k| {
            let (s, c) = (std::f64::consts::TAU * k as f64 / GROOVE_RAYS as f64).sin_cos();
            [c, s]
        })
        .collect();
    // Every station's carriage and section frame.
    let mut secs: Vec<Option<Section>> = Vec::with_capacity(stations.len());
    for &u in stations {
        let sol = crate::mechanism::solve_pose(design, graph, &[(j, 0, u)]);
        let (placed, _) = crate::assembly::walk_with(design, graph, &sol.coords);
        let sec = (|| {
            let t = placed.placement(edge.b)?.compose(&base.inverse());
            let wb =
                crate::assembly::world_interface_frame(design, graph, &placed, conn.b, edge.b)?;
            let (axis, angle) = t.axis_angle()?;
            let carriage = backend.locate(carriage0, axis, angle, t.trans).ok()?;
            Some(Section {
                carriage,
                o: wb.trans,
                x: wb.apply_dir([1.0, 0.0, 0.0]),
                y: wb.apply_dir([0.0, 1.0, 0.0]),
            })
        })();
        secs.push(sec);
    }
    // The seeds: rays from each frame's origin, the carriage's per station, the guide's in
    // one batch.
    let mut carriage_seeds: Vec<Option<Vec<Vec<f64>>>> = Vec::with_capacity(secs.len());
    for sec in &secs {
        carriage_seeds.push(match sec {
            Some(sec) => Some(
                backend
                    .ray_hits(sec.carriage, &sec.fan([0.0, 0.0], &dirs))
                    .ok()?,
            ),
            None => None,
        });
    }
    let seed_rays: Vec<[f64; 6]> = secs
        .iter()
        .flatten()
        .flat_map(|sec| sec.fan([0.0, 0.0], &dirs))
        .collect();
    let guide_seed_hits = backend.ray_hits(guide, &seed_rays).ok()?;
    if guide_seed_hits.len() != seed_rays.len() {
        return None;
    }
    let mut guide_seeds = guide_seed_hits.chunks(GROOVE_RAYS);
    // The candidate centres per station.
    let mut cands: Vec<Vec<[f64; 2]>> = Vec::with_capacity(secs.len());
    for (sec, ch) in secs.iter().zip(&carriage_seeds) {
        let (Some(_), Some(ch)) = (sec, ch) else {
            cands.push(Vec::new());
            continue;
        };
        let gh = guide_seeds.next()?;
        if ch.len() != GROOVE_RAYS || gh.len() != GROOVE_RAYS {
            return None;
        }
        let (mut deep, mut clear, mut touching) = (Vec::new(), vec![[0.0, 0.0]], Vec::new());
        for k in 0..GROOVE_RAYS {
            let c = crossings(&ch[k]);
            let g = crossings(&gh[k]);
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
                let p = scale2(dirs[k], b - GROOVE_CENTRE_DEPTH_MM.min(0.5 * (b - a)));
                if next - b > 1e-6 {
                    clear.push(p);
                } else {
                    touching.push(p);
                }
            }
        }
        deep.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        let mut mine: Vec<[f64; 2]> = Vec::new();
        for p in deep.into_iter().map(|d| d.2).chain(clear).chain(touching) {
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
        .flat_map(|(sec, c)| {
            c.iter()
                .flat_map(|&p| sec.fan(p, &dirs))
                .collect::<Vec<_>>()
        })
        .collect();
    let guide_hits = if fan_rays.is_empty() {
        Vec::new()
    } else {
        backend.ray_hits(guide, &fan_rays).ok()?
    };
    if guide_hits.len() != fan_rays.len() {
        return None;
    }
    let mut guide_fans = guide_hits.chunks(GROOVE_RAYS);
    let mut out = Vec::with_capacity(secs.len());
    for (sec, c) in secs.iter().zip(&cands) {
        let Some(sec) = sec else {
            out.push(None);
            continue;
        };
        let rays: Vec<[f64; 6]> = c.iter().flat_map(|&p| sec.fan(p, &dirs)).collect();
        let carriage_hits = if rays.is_empty() {
            Vec::new()
        } else {
            backend.ray_hits(sec.carriage, &rays).ok()?
        };
        if carriage_hits.len() != rays.len() {
            return None;
        }
        let mut captured = false;
        for chh in carriage_hits.chunks(GROOVE_RAYS) {
            let gh = guide_fans.next()?;
            if captured {
                continue;
            }
            // The centre must lie in the carriage and outside the guide: read from the exact
            // rays' parity — at least 7/8 of the fan crosses the carriage an odd number of
            // times and the guide an even number (a ray grazing an edge may count a touch).
            let quorum = GROOVE_RAYS * 7 / 8;
            let inside = chh.iter().filter(|h| crossings(h).len() % 2 == 1).count() >= quorum;
            let outside = gh
                .iter()
                .filter(|h| crossings(h).len().is_multiple_of(2))
                .count()
                >= quorum;
            if !(inside && outside) {
                continue;
            }
            let mut walls = Vec::new();
            let mut spokes = Vec::with_capacity(GROOVE_RAYS);
            for (k, (g, cr)) in gh.iter().zip(chh).enumerate() {
                let g = crossings(g);
                if g.len().is_multiple_of(2) && g.len() >= 2 && g[1] - g[0] > 2.0 * GROOVE_MARGIN_MM
                {
                    walls.push(scale2(dirs[k], g[0] + GROOVE_MARGIN_MM));
                }
                let cr = crossings(cr);
                let l = if cr.len() % 2 == 1 {
                    (cr[0] - GROOVE_MARGIN_MM).max(0.0)
                } else {
                    0.0
                };
                spokes.push((dirs[k], l));
            }
            captured = groove::capture(&spokes, &walls).is_some();
        }
        out.push(Some(captured));
    }
    Some(out)
}
