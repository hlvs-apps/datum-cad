//! The MOTION CHECK: a mechanism is swept over every declared range, and no two parts may
//! collide anywhere along it, nor may a joint leave its range.
//!
//! ## What is swept
//!
//! Every RANGED joint coordinate (a `slide` / `rail`, a `pivot` with `lo, hi`) is a
//! motion the design declares. Each is swept over its range with the loop solver
//! ([`crate::mechanism::solve_pose`]) placing every other part at every sample. A ranged
//! joint that moves WITH an earlier one (the second and third slide of a yoke on three
//! legs) is covered by that sweep and not swept again. The other ranged joints stay at
//! their pose. Several INDEPENDENT motions are each swept with the others at their pose;
//! their combinations are not (the report says so). A FREE (unranged) pivot is never swept
//! on its own: one a sweep turns (driven through a loop) is checked with that sweep; one no
//! sweep turns is listed ([`MotionReport::unswept_free`], a note each).
//!
//! ## Samples
//!
//! The samples start evenly spaced and are refined until no part moves more than
//! [`MOTION_STEP_MM`] between two neighbours (measured on the corners of its box), at most
//! [`MAX_SAMPLES`] of them. At every sample every ranged joint is checked against its range
//! (`E0777`). A long motion can reach the cap with steps still above [`MOTION_STEP_MM`]: such
//! an interval is COARSE for a pair one of whose members moves more than the step across it.
//!
//! ## Pairs
//!
//! Only pairs whose relative pose CHANGES are checked (two parts screwed together never
//! are). A pair whose boxes never come near over the whole sweep is proven clear without
//! the kernel.
//!
//! For the rest, the larger body is held still in its own frame and the smaller one is
//! placed at every sample. With collision meshes ([`crate::collide`]) every pair's samples are
//! judged on the meshes, all pairs in parallel (the separation is the meshes' distance, a
//! contact within the band reads `0`), and only a sample the meshes leave undecided — or a
//! collision, to report its measured volume — goes to the kernel. Without meshes the larger
//! body is clipped to the space the smaller one sweeps through it (so a threaded yoke is cut
//! down to one fork) and every sample is measured by the kernel:
//!
//! - **PASS (certified):** at each sample the pair's separation is positive and covers
//!   the largest relative displacement to the next sample, so no contact can hide in
//!   between.
//! - **PASS (sampled):** the parts touch or come closer than the step, but no sample
//!   overlaps beyond the press-fit allowance (sliding contact, a carriage on its stop) — only
//!   where the step is the fine one: a pair not certified across a COARSE interval could hide
//!   a contact between its samples and is INDETERMINATE (naming the sample cap).
//! - **FAIL:** a sample overlaps (`E0779`, naming both parts and the driver value).
//! - **INDETERMINATE:** a sample could not be measured — or a member of a moving pair could
//!   not be built, boxed or placed at its build pose (the stub backend boxes nothing): its
//!   pairs are never dropped, each moving one reads INDETERMINATE, naming the member.
//!
//! Generic over [`GeometryBackend`]; deterministic (`Vec`s, fixed orders).

use crate::assembly::{AssemblyGraph, Transform};
use crate::discharge::Status;
use crate::geom::{lower_with_placements, placement_of, BBox, GeometryBackend, Handle};
use crate::ir::{Design, MechKind};

/// The largest displacement (mm) of any part between two neighbouring samples.
pub const MOTION_STEP_MM: f64 = 0.25;
/// The most samples one sweep may take (a bound, never a hang).
pub const MAX_SAMPLES: usize = 400;
/// Overlap above this (mm³) at a sample is a collision.
pub const MOTION_ALLOWANCE_MM3: f64 = 1.0e-2;

/// One pair's verdict over one sweep.
#[derive(Clone, Debug, PartialEq)]
pub struct PairMotion {
    pub a: usize,
    pub b: usize,
    pub status: Status,
    /// Whether the clearance is certified between the samples (not only at them).
    pub certified: bool,
    /// The smallest separation seen (mm), when measured.
    pub min_separation: Option<f64>,
    /// The driver value of the first collision.
    pub at: Option<f64>,
    pub detail: String,
}

/// One swept motion.
#[derive(Clone, Debug, PartialEq)]
pub struct Sweep {
    /// The driving joint (index into [`Design::mech_joints`]).
    pub joint: usize,
    pub lo: f64,
    pub hi: f64,
    /// The joints that moved with it (solved), including itself.
    pub moved_with: Vec<usize>,
    pub samples: usize,
    pub pairs: Vec<PairMotion>,
    /// `(joint, driver value, its coordinate)` for a ranged joint pushed out of range.
    pub out_of_range: Vec<(usize, f64, f64)>,
    /// The samples at which the loops did not close (driver values).
    pub unsolved: Vec<f64>,
}

impl Sweep {
    pub fn status(&self) -> Status {
        let mut st = Status::Pass;
        if !self.out_of_range.is_empty() || !self.unsolved.is_empty() {
            return Status::Fail;
        }
        for p in &self.pairs {
            match p.status {
                Status::Fail => return Status::Fail,
                Status::Indeterminate => st = Status::Indeterminate,
                Status::Pass => {}
            }
        }
        st
    }
}

/// The whole motion check.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MotionReport {
    pub sweeps: Vec<Sweep>,
    /// Several independent motions: each was swept with the others at their pose.
    pub independent: usize,
    /// Free (unranged) pivots that NO sweep turns — their angle is the same at every
    /// sample of every sweep (a pivot a loop drives with the swept joint, a link pivot
    /// of a swept yoke, is not one): their turn is not checked. Joint indices, ascending.
    pub unswept_free: Vec<usize>,
    /// A failure that prevented the check (geometry could not be built).
    pub error: Option<String>,
}

impl MotionReport {
    pub fn status(&self) -> Status {
        if self.error.is_some() {
            return Status::Indeterminate;
        }
        let mut st = Status::Pass;
        for s in &self.sweeps {
            match s.status() {
                Status::Fail => return Status::Fail,
                Status::Indeterminate => st = Status::Indeterminate,
                Status::Pass => {}
            }
        }
        st
    }
}

/// The placements of every member at the driver overrides (`None` when a loop does not
/// close there).
fn placements_at(
    design: &Design,
    graph: &AssemblyGraph,
    overrides: &[crate::mechanism::CoordOverride],
) -> (Option<Vec<Option<Transform>>>, crate::assembly::SolveResult) {
    let sol = crate::mechanism::solve_pose(design, graph, overrides);
    let (solved, _) = crate::assembly::walk_with(design, graph, &sol.coords);
    let ok = sol.converged;
    (ok.then(|| solved.placements.clone()), solved)
}

/// The world box of a member's local box `lb` placed at `tf ∘ base⁻¹` (`base` the
/// placement the handle was built at).
fn moved_box(lb: &BBox, m: &Transform) -> BBox {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &x in &[lb.min[0], lb.max[0]] {
        for &y in &[lb.min[1], lb.max[1]] {
            for &z in &[lb.min[2], lb.max[2]] {
                let p = m.apply([x, y, z]);
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
    }
    BBox { min: lo, max: hi }
}

/// The largest distance a corner of `b` moves between transforms `m0` and `m1`.
fn corner_travel(b: &BBox, m0: &Transform, m1: &Transform) -> f64 {
    let mut d: f64 = 0.0;
    for &x in &[b.min[0], b.max[0]] {
        for &y in &[b.min[1], b.max[1]] {
            for &z in &[b.min[2], b.max[2]] {
                let p = m0.apply([x, y, z]);
                let q = m1.apply([x, y, z]);
                d = d.max(((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt());
            }
        }
    }
    d
}

fn boxes_apart(a: &BBox, b: &BBox, margin: f64) -> bool {
    (0..3).any(|k| a.min[k] - b.max[k] > margin || b.min[k] - a.max[k] > margin)
}

fn union_box(a: &BBox, b: &BBox) -> BBox {
    BBox {
        min: std::array::from_fn(|k| a.min[k].min(b.min[k])),
        max: std::array::from_fn(|k| a.max[k].max(b.max[k])),
    }
}

/// Run the motion check on `design` (the assembly CHECK VIEW) — see the module docs.
pub fn check_motion(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> MotionReport {
    let mut report = MotionReport::default();
    if design.mech_joints.is_empty() || graph.parts.len() < 2 {
        return report;
    }
    let n = graph.parts.len();
    // The ranged joints, in joint order (rests and free pivots have no range).
    let ranged: Vec<usize> = (0..design.mech_joints.len())
        .filter(|&j| design.mech_joints[j].range.is_some() && design.mech_joints[j].kind != MechKind::Rest)
        .collect();
    report.unswept_free = (0..design.mech_joints.len())
        .filter(|&j| design.mech_joints[j].kind == MechKind::Pivot && design.mech_joints[j].range.is_none())
        .collect();
    // The build pose (the handles are lowered there).
    let base_sol = crate::mechanism::solve_pose(design, graph, &[]);
    let (base_solved, _) = crate::assembly::walk_with(design, graph, &base_sol.coords);
    let base_values = crate::mechanism::joint_values(design, graph, &base_solved);
    let lowered = match lower_with_placements(design, backend) {
        Ok((_, p)) => p,
        Err(d) => {
            report.error = Some(
                d.first()
                    .map(|d| format!("geometry could not be built: {}", d.message))
                    .unwrap_or_else(|| "geometry could not be built".into()),
            );
            return report;
        }
    };
    let handles: Vec<Option<Handle>> = graph
        .parts
        .iter()
        .map(|p| placement_of(&lowered, p.shape))
        .collect();
    // Each member's box at the build pose, and the same box in its own frame.
    let world_boxes: Vec<Option<BBox>> = handles
        .iter()
        .map(|h| h.and_then(|h| backend.measure_bbox(h).ok()))
        .collect();
    let base_pl: Vec<Option<Transform>> = base_solved.placements.clone();
    let local_boxes: Vec<Option<BBox>> = (0..n)
        .map(|m| match (world_boxes[m], base_pl[m]) {
            (Some(b), Some(p)) => Some(moved_box(&b, &p.inverse())),
            _ => None,
        })
        .collect();
    let mut covered: Vec<usize> = Vec::new();
    // The free pivots some sweep turns (their angle differs from the build pose's at a
    // sample): moved with a swept joint, so their turn is checked with it.
    let mut free_turned = vec![false; design.mech_joints.len()];
    let turned = |a: f64, b: f64| {
        let d = (a - b).rem_euclid(std::f64::consts::TAU);
        d.min(std::f64::consts::TAU - d) > 1e-6
    };
    for &j in &ranged {
        if covered.contains(&j) {
            continue;
        }
        let (lo, hi) = design.mech_joints[j].range.unwrap_or((0.0, 0.0));
        // Which ranged joints move with this one: probe the far end with the others free.
        let probe = |v: f64| placements_at(design, graph, &[(j, 0, v)]).1;
        let at_hi = probe(hi);
        let vals_hi = crate::mechanism::joint_values(design, graph, &at_hi);
        let at_lo = probe(lo);
        let vals_lo = crate::mechanism::joint_values(design, graph, &at_lo);
        let moved_with: Vec<usize> = ranged
            .iter()
            .copied()
            .filter(|&k| {
                k == j || {
                    let a = vals_hi.get(k).cloned().flatten().and_then(|v| v.first().copied());
                    let b = vals_lo.get(k).cloned().flatten().and_then(|v| v.first().copied());
                    matches!((a, b), (Some(a), Some(b)) if (a - b).abs() > 1e-6)
                }
            })
            .collect();
        covered.extend(moved_with.iter().copied());
        // The other ranged joints stay at their pose.
        let mut fixed: Vec<crate::mechanism::CoordOverride> = Vec::new();
        for &k in &ranged {
            if moved_with.contains(&k) {
                continue;
            }
            if let Some(v) = base_values.get(k).cloned().flatten().and_then(|v| v.first().copied()) {
                fixed.push((k, 0, v));
            }
        }
        let at = |v: f64| {
            let mut o = fixed.clone();
            o.push((j, 0, v));
            placements_at(design, graph, &o)
        };
        // Samples: 17 even, refined until no part moves more than the step.
        let mut qs: Vec<f64> = (0..=16).map(|i| lo + (hi - lo) * i as f64 / 16.0).collect();
        let mut poses: Vec<(Option<Vec<Option<Transform>>>, crate::assembly::SolveResult)> =
            qs.iter().map(|&q| at(q)).collect();
        let travel = |a: &Option<Vec<Option<Transform>>>, b: &Option<Vec<Option<Transform>>>| -> f64 {
            let (Some(a), Some(b)) = (a, b) else { return 0.0 };
            let mut d: f64 = 0.0;
            // A member without a box does not refine the samples: none of its moving pairs
            // is measured (each reads INDETERMINATE in `check_pairs`), so no verdict rests
            // on its sampling.
            for m in 0..n {
                if let (Some(lb), Some(ta), Some(tb)) = (local_boxes[m], a[m], b[m]) {
                    d = d.max(corner_travel(&lb, &ta, &tb));
                }
            }
            d
        };
        loop {
            if qs.len() >= MAX_SAMPLES {
                break;
            }
            let mut inserted = false;
            let mut k = 0;
            while k + 1 < qs.len() && qs.len() < MAX_SAMPLES {
                if travel(&poses[k].0, &poses[k + 1].0) > MOTION_STEP_MM {
                    let mid = 0.5 * (qs[k] + qs[k + 1]);
                    qs.insert(k + 1, mid);
                    poses.insert(k + 1, at(mid));
                    inserted = true;
                    k += 2;
                } else {
                    k += 1;
                }
            }
            if !inserted {
                break;
            }
        }
        let mut sweep = Sweep {
            joint: j,
            lo,
            hi,
            moved_with: moved_with.clone(),
            samples: qs.len(),
            pairs: Vec::new(),
            out_of_range: Vec::new(),
            unsolved: Vec::new(),
        };
        // Loops that did not close, joints out of range, free pivots this sweep turns.
        for (q, (pl, solved)) in qs.iter().zip(poses.iter()) {
            if pl.is_none() {
                sweep.unsolved.push(*q);
                continue;
            }
            for (k, v) in crate::mechanism::joint_values(design, graph, solved).into_iter().enumerate() {
                if let (Some(v), Some(b)) = (&v, base_values.get(k).cloned().flatten()) {
                    if report.unswept_free.contains(&k) && turned(v[0], b[0]) {
                        free_turned[k] = true;
                    }
                }
                let (Some(v), Some((lo_k, hi_k))) = (v, design.mech_joints[k].range) else {
                    continue;
                };
                let x = v[0];
                if (x < lo_k - 1e-6 || x > hi_k + 1e-6)
                    && !sweep.out_of_range.iter().any(|(kk, _, _)| *kk == k)
                {
                    sweep.out_of_range.push((k, *q, x));
                }
            }
        }
        let pls: Vec<&Vec<Option<Transform>>> = poses.iter().filter_map(|(p, _)| p.as_ref()).collect();
        let qv: Vec<f64> = qs
            .iter()
            .zip(poses.iter())
            .filter(|(_, (p, _))| p.is_some())
            .map(|(q, _)| *q)
            .collect();
        if pls.len() >= 2 {
            sweep.pairs = check_pairs(backend, &handles, &world_boxes, &local_boxes, &base_pl, &pls, &qv, design, graph);
        }
        report.sweeps.push(sweep);
    }
    // Only the free pivots no sweep turned stay unchecked.
    report.unswept_free.retain(|&k| !free_turned[k]);
    report.independent = report.sweeps.len();
    if crate::ride_assembly::profiling() {
        eprintln!("[assembly-profile] motion: {}", crate::collide::stats::summary());
    }
    report
}

/// The relative motion of `j` seen from `i`'s build pose at sample placements `p`:
/// `M = P_i(b)·P_i(k)⁻¹·P_j(k)·P_j(b)⁻¹` (applied to `j`'s build-pose handle).
fn relative(base: &[Option<Transform>], p: &[Option<Transform>], i: usize, j: usize) -> Option<Transform> {
    Some(
        base[i]?
            .compose(&p[i]?.inverse())
            .compose(&p[j]?)
            .compose(&base[j]?.inverse()),
    )
}

#[allow(clippy::too_many_arguments)]
fn check_pairs(
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    world_boxes: &[Option<BBox>],
    local_boxes: &[Option<BBox>],
    base: &[Option<Transform>],
    poses: &[&Vec<Option<Transform>>],
    qs: &[f64],
    design: &Design,
    graph: &AssemblyGraph,
) -> Vec<PairMotion> {
    let n = handles.len();
    let mut out = Vec::new();
    let mut tasks: Vec<PairTask> = Vec::new();
    // Each interval's COARSE flag for a pair: one of its members moves more than the step
    // across it (the refinement stopped at [`MAX_SAMPLES`] before it got there). Never set
    // when the refinement completed: then no member moves more than the step anywhere.
    let coarse = |i: usize, j: usize| -> Vec<bool> {
        poses
            .windows(2)
            .map(|w| {
                [i, j].iter().any(|&m| match (local_boxes[m], w[0][m], w[1][m]) {
                    (Some(lb), Some(a), Some(b)) => corner_travel(&lb, &a, &b) > MOTION_STEP_MM,
                    _ => false,
                })
            })
            .collect()
    };
    // Each pair's slot in `out`: a task (resolved below, in pair order) or a verdict fixed
    // here (a member that could not be measured).
    let mut slots: Vec<Result<usize, PairMotion>> = Vec::new();
    let names = crate::assembly::member_display_names(design, graph);
    let name = |m: usize| names.get(m).cloned().unwrap_or_else(|| format!("part #{m}"));
    // Why a member cannot be measured (no built geometry, no trusted box, no build pose),
    // or `None`. Its pairs are never dropped: a moving one is INDETERMINATE, never a pass.
    let unmeasured = |m: usize| -> Option<&'static str> {
        if handles[m].is_none() {
            Some("could not be resolved to built geometry")
        } else if world_boxes[m].is_none() {
            Some("could not be measured (no bounding box)")
        } else if base[m].is_none() {
            Some("has no build pose")
        } else {
            None
        }
    };
    let indeterminate = |i: usize, j: usize, detail: String| PairMotion {
        a: i,
        b: j,
        status: Status::Indeterminate,
        certified: false,
        min_separation: None,
        at: None,
        detail,
    };
    for i in 0..n {
        for j in (i + 1)..n {
            // The relative motion over the samples; skip a pair that never moves. Without
            // the moving member's box its corners are a unit box's (any rigid motion other
            // than the identity moves some corner of it).
            let rel: Vec<Option<Transform>> = poses.iter().map(|p| relative(base, p, i, j)).collect();
            let probe = world_boxes[j].unwrap_or(BBox {
                min: [-1.0; 3],
                max: [1.0; 3],
            });
            let moves = rel.windows(2).any(|w| match (w[0], w[1]) {
                (Some(a), Some(b)) => corner_travel(&probe, &a, &b) > 1e-6,
                _ => true,
            }) || rel.first().copied().flatten().is_some_and(|r| corner_travel(&probe, &r, &Transform::IDENTITY) > 1e-6);
            if !moves {
                continue;
            }
            if let Some(why) = unmeasured(i).map(|w| (i, w)).or_else(|| unmeasured(j).map(|w| (j, w))) {
                slots.push(Err(indeterminate(
                    i,
                    j,
                    format!(
                        "`{}` {}: this moving pair is not measured; left indeterminate, not reported clear",
                        name(why.0),
                        why.1
                    ),
                )));
                continue;
            }
            let (Some(hi), Some(hj), Some(bi), Some(bj)) = (handles[i], handles[j], world_boxes[i], world_boxes[j]) else {
                slots.push(Err(indeterminate(
                    i,
                    j,
                    "a member could not be measured: this moving pair is not measured; left indeterminate, not reported clear".into(),
                )));
                continue;
            };
            // Hold the larger one still (clipped), move the smaller one.
            let vol = |b: &BBox| (0..3).map(|k| (b.max[k] - b.min[k]).max(0.0)).product::<f64>();
            let (s, m, sbox, mbox, inv) = if vol(&bi) >= vol(&bj) {
                (hi, hj, bi, bj, false)
            } else {
                (hj, hi, bj, bi, true)
            };
            let rel_m: Vec<Option<Transform>> = rel
                .iter()
                .map(|r| r.map(|r| if inv { r.inverse() } else { r }))
                .collect();
            // The moving body's swept box (relative to the still one).
            let mut swept: Option<BBox> = None;
            for r in rel_m.iter().flatten() {
                let b = moved_box(&mbox, r);
                swept = Some(match swept {
                    Some(s) => union_box(&s, &b),
                    None => b,
                });
            }
            let Some(swept) = swept else {
                slots.push(Err(indeterminate(
                    i,
                    j,
                    "no relative pose at any sample: this moving pair is not measured; left indeterminate, not reported clear".into(),
                )));
                continue;
            };
            if boxes_apart(&swept, &sbox, 0.1) {
                continue; // provably apart over the whole sweep
            }
            slots.push(Ok(tasks.len()));
            tasks.push(PairTask {
                i,
                j,
                s,
                m,
                sbox,
                mbox,
                swept,
                rel: rel_m,
                coarse: coarse(i, j),
            });
        }
    }
    // The collision meshes (the backend: in pair order), then every pair's samples judged
    // on them IN PARALLEL (pure queries), then each pair resolved in pair order — the
    // kernel measures only the samples the meshes leave to it. Deterministic: the verdicts
    // are collected by pair index.
    let meshes: Vec<Option<(crate::collide::MeshInstance, crate::collide::MeshInstance)>> = tasks
        .iter()
        .map(|t| {
            if !crate::collide::enabled() {
                return None;
            }
            let mi = backend.collision_mesh(t.m)?;
            let si = backend.collision_mesh(t.s)?;
            Some((mi, si))
        })
        .collect();
    let judged: Vec<Option<Vec<MeshSample>>> = {
        use rayon::prelude::*;
        tasks
            .par_iter()
            .zip(meshes.par_iter())
            .map(|(t, m)| m.as_ref().map(|(mi, si)| mesh_samples(t, mi, si)))
            .collect()
    };
    let mut resolved: Vec<Option<PairMotion>> = Vec::with_capacity(tasks.len());
    for (t, j) in tasks.iter().zip(judged) {
        resolved.push(Some(match j {
            Some(samples) => resolve_mesh_samples(backend, t, &samples, qs, &names),
            None => sweep_one(backend, t, qs, &names),
        }));
    }
    // In pair order.
    for slot in slots {
        match slot {
            Ok(k) => out.extend(resolved.get_mut(k).and_then(Option::take)),
            Err(p) => out.push(p),
        }
    }
    out
}

fn sweep_one(backend: &mut impl GeometryBackend, t: &PairTask, qs: &[f64], names: &[String]) -> PairMotion {
    let (still, moving, sbox, mbox, swept, rel, i, j) = (t.s, t.m, &t.sbox, &t.mbox, &t.swept, &t.rel, t.i, t.j);
    let mark = backend.arena_mark();
    let mut result = PairMotion {
        a: i,
        b: j,
        status: Status::Pass,
        certified: true,
        min_separation: None,
        at: None,
        detail: String::new(),
    };
    // Clip the still body to the swept box (+1 mm).
    let mut still = still;
    let m = 1.0;
    let col = BBox {
        min: std::array::from_fn(|k| swept.min[k] - m),
        max: std::array::from_fn(|k| swept.max[k] + m),
    };
    let vol = |b: &BBox| (0..3).map(|k| (b.max[k] - b.min[k]).max(0.0)).product::<f64>();
    if vol(sbox) > 2.0 * vol(&col) {
        if let Ok(c) = backend
            .box3(col.max[0] - col.min[0], col.max[1] - col.min[1], col.max[2] - col.min[2])
            .and_then(|bx| backend.translate(bx, col.min[0], col.min[1], col.min[2]))
            .and_then(|bx| backend.intersect(still, bx))
        {
            if backend.volume(c).is_ok_and(|v| v == 0.0) {
                let _ = backend.arena_truncate(mark);
                return result; // nothing of the still body where the other one moves
            }
            still = c;
        }
    }
    let mut seps: Vec<Option<f64>> = Vec::with_capacity(rel.len());
    let mut indeterminate = false;
    for (k, r) in rel.iter().enumerate() {
        let Some(r) = r else {
            seps.push(None);
            indeterminate = true;
            continue;
        };
        let mb = moved_box(mbox, r);
        if boxes_apart(&mb, sbox, 0.1) {
            seps.push(Some(f64::INFINITY));
            continue;
        }
        let placed = match crate::mechanism::place(backend, moving, r) {
            Ok(h) => h,
            Err(_) => {
                indeterminate = true;
                seps.push(None);
                continue;
            }
        };
        let d = backend.separation(placed, still).ok().filter(|d| d.is_finite());
        match d {
            Some(d) if d > 1e-6 => seps.push(Some(d)),
            _ => match backend.common_volume(placed, still) {
                Ok(v) if v > MOTION_ALLOWANCE_MM3 => {
                    result.status = Status::Fail;
                    result.at = Some(qs[k]);
                    result.detail = format!(
                        "`{}` and `{}` collide at driver {:.4} ({:.4}mm³ overlap)",
                        names.get(i).cloned().unwrap_or_default(),
                        names.get(j).cloned().unwrap_or_default(),
                        qs[k],
                        v
                    );
                    let _ = backend.arena_truncate(mark);
                    result.certified = false;
                    return result;
                }
                Ok(_) => seps.push(Some(0.0)),
                Err(_) => {
                    indeterminate = true;
                    seps.push(None);
                }
            },
        }
    }
    let _ = backend.arena_truncate(mark);
    finish(result, mbox, rel, &t.coarse, qs, &seps, indeterminate)
}

/// The pair's verdict from its per-sample separations (`None` = unmeasured): certified
/// clear between samples when each interval's two separations cover the moving body's
/// largest corner travel across it. An interval left uncertified is a sampled pass only
/// where it is fine; a COARSE one (`coarse[k]`: a member moves more than the step across it,
/// the refinement having stopped at [`MAX_SAMPLES`]) could hide a contact between its
/// samples, so the pair is INDETERMINATE, never a pass.
fn finish(
    mut result: PairMotion,
    mbox: &BBox,
    rel: &[Option<Transform>],
    coarse: &[bool],
    qs: &[f64],
    seps: &[Option<f64>],
    indeterminate: bool,
) -> PairMotion {
    // Certification between samples: each interval's separations must cover the
    // relative travel of the moving body's box corners.
    let mut capped: Option<usize> = None;
    for k in 0..rel.len().saturating_sub(1) {
        let certified = match (rel[k], rel[k + 1], seps[k], seps[k + 1]) {
            (Some(a), Some(b), Some(x), Some(y)) => x + y > corner_travel(mbox, &a, &b),
            _ => false,
        };
        if !certified {
            result.certified = false;
            if capped.is_none() && coarse.get(k).copied().unwrap_or(true) {
                capped = Some(k);
            }
        }
    }
    result.min_separation = seps.iter().flatten().copied().filter(|d| d.is_finite()).fold(None, |m: Option<f64>, d| Some(m.map_or(d, |m| m.min(d))));
    if indeterminate {
        result.status = Status::Indeterminate;
        result.detail = "some samples could not be measured; not reported clear".into();
    } else if let Some(k) = capped {
        result.status = Status::Indeterminate;
        let at = |k: usize| qs.get(k).copied().unwrap_or(f64::NAN);
        result.detail = format!(
            "not certified clear between the samples at driver {:.4} and {:.4}: the sweep reached its {MAX_SAMPLES}-sample cap with a step there above {MOTION_STEP_MM}mm, so a contact between them is not ruled out; left indeterminate, not reported clear",
            at(k),
            at(k + 1)
        );
    } else if result.certified {
        result.detail = match result.min_separation {
            Some(d) if d >= MOTION_DISTANCE_CAP_MM => format!(
                "clear over the whole motion (certified; nearest beyond {MOTION_DISTANCE_CAP_MM:.3}mm)"
            ),
            Some(d) => format!("clear over the whole motion (certified; nearest {d:.3}mm)"),
            None => "clear over the whole motion (certified)".into(),
        };
    } else {
        result.detail = match result.min_separation {
            Some(d) => format!(
                "no overlap at any sample (they touch or pass within the step; nearest {d:.3}mm)"
            ),
            None => "no overlap at any sample".into(),
        };
    }
    result
}

/// One moving pair of a sweep: the still body `s` (the larger), the moving body `m`, their
/// boxes, the moving body's swept box and its relative pose at each sample.
struct PairTask {
    i: usize,
    j: usize,
    s: Handle,
    m: Handle,
    sbox: BBox,
    mbox: BBox,
    swept: BBox,
    rel: Vec<Option<Transform>>,
    /// Each interval's coarse flag (see [`finish`]).
    coarse: Vec<bool>,
}

/// One sample of a pair judged on the meshes.
#[derive(Clone, Copy, Debug)]
enum MeshSample {
    /// No relative pose at this sample (the loops did not close).
    Missing,
    /// The boxes are apart.
    BoxApart,
    /// The meshes are this far apart (mm; the cap when farther).
    Apart(f64),
    /// A contact within the band.
    Touch,
    /// A proven collision or an undecided sample: the kernel measures it.
    Kernel,
}

/// The mesh verdict of every sample of `t` (pure: runs in parallel over the pairs).
fn mesh_samples(
    t: &PairTask,
    mi: &crate::collide::MeshInstance,
    si: &crate::collide::MeshInstance,
) -> Vec<MeshSample> {
    use crate::collide::Verdict;
    t.rel
        .iter()
        .map(|r| {
            let Some(r) = r else {
                return MeshSample::Missing;
            };
            if boxes_apart(&moved_box(&t.mbox, r), &t.sbox, 0.1) {
                return MeshSample::BoxApart;
            }
            match crate::collide::judge(&mi.moved(r), si, MOTION_ALLOWANCE_MM3, MOTION_DISTANCE_CAP_MM) {
                Verdict::Apart(d) => MeshSample::Apart(d),
                Verdict::Touch => MeshSample::Touch,
                Verdict::Collide | Verdict::Unsure => MeshSample::Kernel,
            }
        })
        .collect()
}

/// A pair's verdict from its mesh samples: the separation at each sample is the meshes'
/// distance (`0` for a contact within the band); a proven collision is confirmed and
/// measured by the kernel (the report names its volume), and an undecided sample is
/// measured by the kernel as before.
fn resolve_mesh_samples(
    backend: &mut impl GeometryBackend,
    t: &PairTask,
    samples: &[MeshSample],
    qs: &[f64],
    names: &[String],
) -> PairMotion {
    let mark = backend.arena_mark();
    let mut result = PairMotion {
        a: t.i,
        b: t.j,
        status: Status::Pass,
        certified: true,
        min_separation: None,
        at: None,
        detail: String::new(),
    };
    let mut seps: Vec<Option<f64>> = Vec::with_capacity(samples.len());
    let mut indeterminate = false;
    for (k, ms) in samples.iter().enumerate() {
        match *ms {
            MeshSample::Missing => {
                seps.push(None);
                indeterminate = true;
                continue;
            }
            MeshSample::BoxApart => {
                seps.push(Some(f64::INFINITY));
                continue;
            }
            MeshSample::Apart(d) => {
                seps.push(Some(d));
                continue;
            }
            MeshSample::Touch => {
                seps.push(Some(0.0));
                continue;
            }
            MeshSample::Kernel => {}
        }
        let Some(r) = t.rel[k] else {
            seps.push(None);
            indeterminate = true;
            continue;
        };
        let placed = match crate::mechanism::place(backend, t.m, &r) {
            Ok(h) => h,
            Err(_) => {
                indeterminate = true;
                seps.push(None);
                continue;
            }
        };
        let d = backend.separation(placed, t.s).ok().filter(|d| d.is_finite());
        match d {
            Some(d) if d > 1e-6 => seps.push(Some(d)),
            _ => match backend.common_volume(placed, t.s) {
                Ok(v) if v > MOTION_ALLOWANCE_MM3 => {
                    result.status = Status::Fail;
                    result.at = Some(qs[k]);
                    result.detail = format!(
                        "`{}` and `{}` collide at driver {:.4} ({:.4}mm³ overlap)",
                        names.get(t.i).cloned().unwrap_or_default(),
                        names.get(t.j).cloned().unwrap_or_default(),
                        qs[k],
                        v
                    );
                    result.certified = false;
                    let _ = backend.arena_truncate(mark);
                    return result;
                }
                Ok(_) => seps.push(Some(0.0)),
                Err(_) => {
                    indeterminate = true;
                    seps.push(None);
                }
            },
        }
    }
    let _ = backend.arena_truncate(mark);
    finish(result, &t.mbox, &t.rel, &t.coarse, qs, &seps, indeterminate)
}

/// The largest separation (mm) a mesh query of the motion check measures: far above the
/// sampling step ([`MOTION_STEP_MM`]), so it still certifies every interval between two
/// samples; a farther pair is reported as "beyond" it.
pub const MOTION_DISTANCE_CAP_MM: f64 = 2.0;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::build_graph;
    use crate::geom::StubBackend;

    /// A parallelogram four-bar on a base, its first crank ranged −30°..60°.
    const FOURBAR: &str = r#"
struct Pin { d: Length }
fn crank() -> (Solid, Solid, Solid) {
    let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
    let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    return (fuse(bar, pin), bore, pin);
}
fn main() {
    process fdm;
    let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
    let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
    let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);
    let (k1, b1, p1) = crank();
    let (k2, b2, p2) = crank();
    let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let c2 = move(cylinder(6.4mm, 5mm, datum_z()), 40mm, 0mm, -0.5mm);
    let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
    pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1), -30deg, 60deg);
    pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2));
    pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
    pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
    let linkage = assembly(base, k1, k2, koppel);
    emit linkage;
}
"#;

    fn design_of(src: &str) -> Design {
        let r = crate::pipeline::compile(src);
        let errors: Vec<String> = r
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .map(|d| format!("{:?} {}", d.code, d.message))
            .collect();
        assert!(errors.is_empty(), "the design must compile: {errors:?}");
        r.design.expect("a design")
    }

    // Value: protects=a moving pair whose member cannot be boxed is never dropped from the sweep; fails_when=check_pairs skips members without a handle or a box, so the sweep reads PASS with no pair measured; why_new=no test ran the motion check without a kernel; seam=none; no_claim=does not check the OCCT verdicts
    #[test]
    fn unmeasured_members_make_the_sweep_indeterminate_not_a_pass() {
        let design = crate::mechanism::check_view(&design_of(FOURBAR));
        let graph = build_graph(&design);
        // The stub builds handles but boxes nothing: no member can be measured.
        let report = check_motion(&design, &graph, &mut StubBackend::new());
        assert!(report.error.is_none(), "{:?}", report.error);
        assert_eq!(report.sweeps.len(), 1);
        let sweep = &report.sweeps[0];
        // Every pair whose relative pose changes: base/k1, base/k2, base/koppel,
        // k1/k2, k1/koppel, k2/koppel (the coupler translates, the cranks turn).
        assert_eq!(sweep.pairs.len(), 6, "{:#?}", sweep.pairs);
        for p in &sweep.pairs {
            assert_eq!(p.status, Status::Indeterminate, "{p:?}");
            assert!(p.detail.contains("could not be measured"), "{p:?}");
            assert!(p.a < p.b);
        }
        assert_eq!(sweep.status(), Status::Indeterminate);
        assert_eq!(report.status(), Status::Indeterminate);
    }

    /// Which measurement [`Unmeasurable`] refuses.
    #[derive(Clone, Copy)]
    enum Refuse {
        /// `locate`: a member cannot be placed at a sample.
        Place,
        /// `separation` and `common_volume`: a placed sample cannot be measured.
        Measure,
    }

    /// The stub with a box for every solid (one big box around the whole four-bar, so every
    /// moving pair goes to the kernel at every sample), refusing one sample measurement.
    struct Unmeasurable(StubBackend, Refuse);
    impl GeometryBackend for Unmeasurable {
        fn cylinder(&mut self, d: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.0.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.0.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.0.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.0.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.0.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.0.translate(h, dx, dy, dz)
        }
        fn rotate(&mut self, h: Handle, ax: f64, ay: f64, az: f64, angle: f64) -> crate::geom::GeometryResult<Handle> {
            self.0.rotate(h, ax, ay, az, angle)
        }
        fn rotate_z(&mut self, h: Handle, angle: f64) -> crate::geom::GeometryResult<Handle> {
            self.0.rotate_z(h, angle)
        }
        fn locate(&mut self, h: Handle, axis: [f64; 3], angle: f64, trans: [f64; 3]) -> crate::geom::GeometryResult<Handle> {
            match self.1 {
                Refuse::Place => Err(crate::geom::GeometryError::new("scripted: the solid cannot be located")),
                Refuse::Measure => self.0.locate(h, axis, angle, trans),
            }
        }
        fn compound(&mut self, parts: &[Handle]) -> crate::geom::GeometryResult<Handle> {
            self.0.compound(parts)
        }
        fn measure_bbox(&mut self, _h: Handle) -> crate::geom::GeometryResult<BBox> {
            Ok(BBox {
                min: [-60.0; 3],
                max: [60.0; 3],
            })
        }
        fn distance(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Err(crate::geom::GeometryError::new("scripted: no distance"))
        }
        fn separation(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Err(crate::geom::GeometryError::new("scripted: no separation"))
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Err(crate::geom::GeometryError::new("scripted: no common volume"))
        }
        fn volume(&mut self, h: Handle) -> crate::geom::GeometryResult<f64> {
            self.0.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<f64> {
            self.0.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> crate::geom::GeometryResult<()> {
            self.0.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> crate::geom::GeometryResult<usize> {
            self.0.write_stl(h, p, d)
        }
    }

    // Value: protects=a sample of a moving pair that cannot be placed or measured (locate /
    // separation / common_volume Err) makes the pair and the sweep INDETERMINATE; fails_when=
    // sweep_one drops an unmeasured sample or reads the failed boolean as a contact (0 mm, a
    // pass), so the sweep passes with samples never measured; why_new=only members with no box
    // (fixed before any sample) were tested; seam=none; no_claim=the mesh path
    // (resolve_mesh_samples) and the OCCT verdicts
    #[test]
    fn a_sample_that_cannot_be_measured_makes_the_pair_indeterminate() {
        let design = crate::mechanism::check_view(&design_of(FOURBAR));
        let graph = build_graph(&design);
        for refuse in [Refuse::Place, Refuse::Measure] {
            let report = check_motion(&design, &graph, &mut Unmeasurable(StubBackend::new(), refuse));
            assert!(report.error.is_none(), "{:?}", report.error);
            assert_eq!(report.sweeps.len(), 1);
            let sweep = &report.sweeps[0];
            // Every member boxed: the same six moving pairs as without boxes, now each
            // swept sample by sample.
            assert_eq!(sweep.pairs.len(), 6, "{:#?}", sweep.pairs);
            for p in &sweep.pairs {
                assert_eq!(p.status, Status::Indeterminate, "{p:?}");
                assert_eq!(p.detail, "some samples could not be measured; not reported clear", "{p:?}");
                assert!(!p.certified, "{p:?}");
            }
            assert!(sweep.out_of_range.is_empty() && sweep.unsolved.is_empty(), "{sweep:?}");
            assert_eq!(sweep.status(), Status::Indeterminate);
            assert_eq!(report.status(), Status::Indeterminate);
        }
    }

    // Value: protects=only the free pivots no sweep turns are listed as unchecked; fails_when=unswept_free lists every unranged pivot, including the loop's pivots the swept crank drives; why_new=no test read unswept_free; seam=none; no_claim=does not check the CLI note text
    #[test]
    fn only_free_pivots_no_sweep_turns_are_unswept() {
        // The four-bar plus a flag turning freely on a third pin of the base, outside the
        // loop: the sweep of pivot #0 turns pivots #1, #2 and #3, never the flag's #4.
        let src = FOURBAR
            .replace(
                "let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);",
                "let pin3 = move(cylinder(6mm, 9mm, datum_z()), 20mm, -30mm, 0mm);\n    \
                 let base = fuse(move(box(60mm, 50mm, 3mm), -10mm, -40mm, -3mm), pin1, pin2, pin3);\n    \
                 let fbore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);\n    \
                 let flag = cut(move(box(20mm, 8mm, 4mm), -4mm, -4mm, 0mm), fbore);",
            )
            .replace(
                "    let linkage = assembly(base, k1, k2, koppel);",
                "    pivot(provide(base.pin3, Pin { d: 6mm }, pin3), provide(flag.bore, Pin { d: 6.4mm }, fbore));\n    \
                 let linkage = assembly(base, k1, k2, koppel, flag);",
            );
        let design = crate::mechanism::check_view(&design_of(&src));
        let graph = build_graph(&design);
        let report = check_motion(&design, &graph, &mut StubBackend::new());
        assert_eq!(report.sweeps.len(), 1);
        assert_eq!(report.sweeps[0].moved_with, vec![0]);
        assert_eq!(report.unswept_free, vec![4]);
        // Without it, every free pivot is turned by the sweep.
        let design = crate::mechanism::check_view(&design_of(FOURBAR));
        let graph = build_graph(&design);
        let report = check_motion(&design, &graph, &mut StubBackend::new());
        assert!(report.unswept_free.is_empty(), "{:?}", report.unswept_free);
    }
}
