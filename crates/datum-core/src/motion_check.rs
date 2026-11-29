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
//! A `panel_mount(hole, part, nut)`'s NUT is swept with its panel: the panel's body is the
//! panel with its nuts (a nut that cannot be placed leaves the panel's pairs INDETERMINATE).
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
//! down to one fork) and every sample is measured by the kernel. Each sample gives a FINITE
//! lower bound on the separation (the boxes' gap when they are apart, the meshes' distance
//! — capped —, the kernel's), and an interval is CERTIFIED clear when its two ends' bounds
//! together exceed the moving body's travel across it (its corners' chord stretched to the
//! arc of the screw motion between the two poses). An interval they do not cover is HALVED
//! for that pair (a new pose solved and measured) while it is coarse or both its ends are
//! apart — at most [`SUBDIVISION_DEPTH`] times, [`SUBDIVISION_BUDGET`] new samples a pair:
//!
//! - **PASS (certified):** every interval certified, so no contact can hide in between.
//! - **PASS (sampled):** the parts touch or come closer than the step, but no sample
//!   overlaps beyond the press-fit allowance (sliding contact, a carriage on its stop) — only
//!   where the step is the fine one: a pair still not certified across a COARSE interval
//!   (the subdivision bound reached) could hide a contact between its samples and is
//!   INDETERMINATE (naming the sample cap).
//! - **FAIL:** a sample — or a new one between two — overlaps (`E0779`, naming both parts
//!   and the driver value).
//! - **INDETERMINATE:** a sample could not be measured — or a member of a moving pair could
//!   not be built, boxed or placed at its build pose (the stub backend boxes nothing): its
//!   pairs are never dropped, each moving one reads INDETERMINATE, naming the member.
//!
//! Generic over [`GeometryBackend`]; deterministic (`Vec`s, fixed orders).

use crate::assembly::{AssemblyGraph, Transform};
use crate::discharge::Status;
use crate::geom::{lower_with_placements_with_warnings, placement_of, BBox, GeometryBackend, Handle};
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
    // A screwed part the view could not turn (W0771) stands at its modeled angle: none of
    // its moving pairs passes on it (folded in at the end).
    let (lowered, untraced) = match lower_with_placements_with_warnings(design, backend) {
        Ok(l) => (l.placements, l.untraced),
        Err(d) => {
            report.error = Some(
                d.first()
                    .map(|d| format!("geometry could not be built: {}", d.message))
                    .unwrap_or_else(|| "geometry could not be built".into()),
            );
            return report;
        }
    };
    let mut handles: Vec<Option<Handle>> = graph
        .parts
        .iter()
        .map(|p| placement_of(&lowered, p.shape))
        .collect();
    // A `panel_mount(hole, part, nut)`'s NUT is no member, but it moves with its panel: the
    // panel's body for the sweep is the panel with its nuts, placed at the build pose as the
    // collision check places them — so every moving pair of the panel measures its nuts too.
    // A nut that cannot be placed leaves its panel unmeasured (its moving pairs
    // INDETERMINATE), never swept without it.
    let mut nuts = PanelNuts {
        trouble: vec![None; n],
        carried: vec![false; n],
    };
    for site in crate::assembly_export::panel_nut_sites(design, graph) {
        let p = site.panel;
        let Some(Some(panel)) = handles.get(p).copied() else {
            continue; // the panel itself is unresolved: its pairs are unmeasured anyway
        };
        match crate::assembly_export::place_panel_nut(design, graph, &base_solved, &site, backend)
            .and_then(|nut| backend.compound(&[panel, nut]).map_err(|e| e.message))
        {
            Ok(c) => {
                handles[p] = Some(c);
                nuts.carried[p] = true;
            }
            Err(why) => nuts.trouble[p] = Some(why),
        }
    }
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
        // Which ranged joints move with this one: probe it at the sweep's 17 starting samples
        // with the others free — a joint that comes back to where it was at the far end (a
        // slider-crank's slide over a symmetric crank range, a pivot turned a full turn) still
        // moves with it in between. A pivot's turn is compared modulo a full turn.
        let probes: Vec<Vec<Option<Vec<f64>>>> = (0..=16)
            .map(|i| {
                let v = lo + (hi - lo) * i as f64 / 16.0;
                crate::mechanism::joint_values(design, graph, &placements_at(design, graph, &[(j, 0, v)]).1)
            })
            .collect();
        let moved_with: Vec<usize> = ranged
            .iter()
            .copied()
            .filter(|&k| {
                k == j || {
                    let at: Vec<f64> = probes
                        .iter()
                        .filter_map(|p| p.get(k).cloned().flatten().and_then(|v| v.first().copied()))
                        .collect();
                    let pivot = design.mech_joints[k].kind == MechKind::Pivot;
                    at.iter().any(|&b| at.first().is_some_and(|&a| if pivot { turned(a, b) } else { (a - b).abs() > 1e-6 }))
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
        // Samples: 17 even, refined until no part moves more than the step (widest first).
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
        refine(&mut qs, &mut poses, &mut |q| at(q), &|a, b| travel(&a.0, &b.0));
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
        let values: Vec<Option<Vec<Option<Vec<f64>>>>> = poses
            .iter()
            .map(|(pl, solved)| pl.as_ref().map(|_| crate::mechanism::joint_values(design, graph, solved)))
            .collect();
        let turns = continuous_turns(design, j, &qs, &values, &base_values);
        for (s, (q, v)) in qs.iter().zip(values).enumerate() {
            let Some(v) = v else {
                sweep.unsolved.push(*q);
                continue;
            };
            for (k, v) in v.into_iter().enumerate() {
                if let (Some(v), Some(b)) = (&v, base_values.get(k).cloned().flatten()) {
                    if report.unswept_free.contains(&k) && turned(v[0], b[0]) {
                        free_turned[k] = true;
                    }
                }
                let (Some(v), Some((lo_k, hi_k))) = (v, design.mech_joints[k].range) else {
                    continue;
                };
                // A pivot's turn as it runs along the sweep (not wrapped into ±180°).
                let x = turns.get(s).and_then(|t| t.get(k).copied().flatten()).unwrap_or(v[0]);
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
            // The placements at a driver value between two samples (a pair's subdivision),
            // each solved once.
            let mut solved_at: std::collections::BTreeMap<u64, Option<Vec<Option<Transform>>>> =
                std::collections::BTreeMap::new();
            let mut pose_at = |q: f64| solved_at.entry(q.to_bits()).or_insert_with(|| at(q).0).clone();
            sweep.pairs = check_pairs(
                backend,
                &handles,
                &world_boxes,
                &local_boxes,
                &base_pl,
                &pls,
                &qv,
                design,
                graph,
                &nuts,
                &mut pose_at,
            );
        }
        report.sweeps.push(sweep);
    }
    // Only the free pivots no sweep turned stay unchecked.
    report.unswept_free.retain(|&k| !free_turned[k]);
    report.independent = report.sweeps.len();
    for p in report.sweeps.iter_mut().flat_map(|s| s.pairs.iter_mut()) {
        if p.status != Status::Pass {
            continue;
        }
        if let Some(note) = crate::mechanism::untraced_note(&untraced, &[p.a, p.b]) {
            p.status = Status::Indeterminate;
            p.certified = false;
            p.detail = format!("{}; but {note}: not proven clear at every angle, left indeterminate", p.detail);
        }
    }
    if crate::ride_assembly::profiling() {
        use std::sync::atomic::Ordering;
        eprintln!(
            "[assembly-profile] motion: {}; {} motion kernel probes, {:.1} s",
            crate::collide::stats::summary(),
            KERNEL_PROBES.load(Ordering::Relaxed),
            KERNEL_PROBE_MICROS.load(Ordering::Relaxed) as f64 * 1e-6
        );
    }
    report
}

/// Profiling counters (`DATUM_ASSEMBLY_PROFILE=1` prints them): the motion sweep's kernel
/// probes ([`kernel_probe`]) and their time. Counters only — never read by a decision.
static KERNEL_PROBES: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static KERNEL_PROBE_MICROS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Refine a sweep's samples `qs` (with their `poses`, `pose_at` solving a new one) until no
/// interval's `travel` exceeds [`MOTION_STEP_MM`] or there are [`MAX_SAMPLES`] of them,
/// halving the WIDEST interval first (the first of those within a part in 10⁹ of it): a
/// sweep that reaches the cap spends its samples where the parts move furthest, never
/// from the start of the range on. Below the cap the order changes nothing (each interval
/// is halved until it is fine).
fn refine<P>(
    qs: &mut Vec<f64>,
    poses: &mut Vec<P>,
    pose_at: &mut dyn FnMut(f64) -> P,
    travel: &dyn Fn(&P, &P) -> f64,
) {
    let mut travels: Vec<f64> = poses.windows(2).map(|w| travel(&w[0], &w[1])).collect();
    while qs.len() < MAX_SAMPLES {
        let widest = travels.iter().copied().fold(0.0, f64::max);
        if widest <= MOTION_STEP_MM {
            break;
        }
        let Some(k) = travels.iter().position(|&t| t >= widest * (1.0 - 1e-9)) else {
            break;
        };
        let mid = 0.5 * (qs[k] + qs[k + 1]);
        let p = pose_at(mid);
        let (a, b) = (travel(&poses[k], &p), travel(&p, &poses[k + 1]));
        qs.insert(k + 1, mid);
        poses.insert(k + 1, p);
        travels.splice(k..=k, [a, b]);
    }
}

/// Every PIVOT's turn at each sample, CONTINUOUS along the sweep: the frames read a turn
/// back wrapped into (−180°, 180°], which a range past half a turn (`0°..270°`) would read
/// as out of range. The `driver`, when a pivot, is unwrapped to its driver value; every
/// other pivot starts from its build-pose turn — taken inside its range nearest its declared
/// pose (else nearest the range's middle, as the build-pose check `E0777` reads it) — at the
/// solved sample nearest the driver's build-pose value, then runs outward sample by sample,
/// each the turn nearest the last. `None`: not a pivot, or no turn at that sample.
fn continuous_turns(
    design: &Design,
    driver: usize,
    qs: &[f64],
    values: &[Option<Vec<Option<Vec<f64>>>>],
    base_values: &[Option<Vec<f64>>],
) -> Vec<Vec<Option<f64>>> {
    let tau = std::f64::consts::TAU;
    let wrap = |a: f64| a - tau * (a / tau).round();
    let nj = design.mech_joints.len();
    let pivot = |k: usize| design.mech_joints.get(k).is_some_and(|m| m.kind == MechKind::Pivot);
    let raw = |s: usize, k: usize| {
        values
            .get(s)
            .and_then(|v| v.as_ref())
            .and_then(|v| v.get(k).cloned().flatten())
            .and_then(|v| v.first().copied())
    };
    let first = |v: Option<Vec<f64>>| v.and_then(|v| v.first().copied());
    // A build-pose turn `b` of pivot `k`: inside its range nearest its declared pose, else
    // nearest the range's middle.
    let in_range = |k: usize, b: f64| -> f64 {
        let Some((lo, hi)) = design.mech_joints[k].range else {
            return b;
        };
        let pose = first(Some(crate::mechanism::pose_value(design, k))).unwrap_or(0.0);
        (-2..=2)
            .map(|n| b + tau * f64::from(n))
            .filter(|x| *x >= lo - 1e-9 && *x <= hi + 1e-9)
            .min_by(|a, c| (a - pose).abs().total_cmp(&(c - pose).abs()))
            .unwrap_or_else(|| {
                let mid = 0.5 * (lo + hi);
                mid + wrap(b - mid)
            })
    };
    let mut out = vec![vec![None; nj]; qs.len()];
    let q0 = first(base_values.get(driver).cloned().flatten()).map(|b| if pivot(driver) { in_range(driver, b) } else { b });
    let anchor = (0..qs.len())
        .filter(|&s| values.get(s).is_some_and(Option::is_some))
        .min_by(|&a, &b| match q0 {
            Some(q0) => (qs[a] - q0).abs().total_cmp(&(qs[b] - q0).abs()),
            None => a.cmp(&b),
        });
    for k in (0..nj).filter(|&k| pivot(k)) {
        if k == driver {
            for (s, row) in out.iter_mut().enumerate() {
                row[k] = raw(s, k).map(|x| qs[s] + wrap(x - qs[s]));
            }
            continue;
        }
        let Some(a) = anchor else { continue };
        let Some(xa) = raw(a, k) else { continue };
        let start = match first(base_values.get(k).cloned().flatten()) {
            Some(b) => {
                let r = in_range(k, b);
                r + wrap(xa - r)
            }
            None => in_range(k, xa),
        };
        out[a][k] = Some(start);
        for dir in [1isize, -1] {
            let mut prev = start;
            let mut s = a as isize + dir;
            while s >= 0 && (s as usize) < qs.len() {
                if let Some(x) = raw(s as usize, k) {
                    prev += wrap(x - prev);
                    out[s as usize][k] = Some(prev);
                }
                s += dir;
            }
        }
    }
    out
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
    nuts: &PanelNuts,
    pose_at: &mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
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
    let unmeasured = |m: usize| -> Option<String> {
        if let Some(why) = nuts.trouble.get(m).cloned().flatten() {
            Some(format!("carries a panel nut that could not be placed ({why})"))
        } else if handles[m].is_none() {
            Some("could not be resolved to built geometry".into())
        } else if world_boxes[m].is_none() {
            Some("could not be measured (no bounding box)".into())
        } else if base[m].is_none() {
            Some("has no build pose".into())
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
            // Between two COARSE samples the moving body may leave their swept box by up to
            // half its travel bound across them (none for a fine sweep).
            let slack = coarse(i, j)
                .iter()
                .enumerate()
                .filter(|(_, &c)| c)
                .filter_map(|(k, _)| match (rel_m[k], rel_m[k + 1]) {
                    (Some(a), Some(b)) => Some(0.5 * travel_bound(&mbox, &a, &b)),
                    _ => None,
                })
                .fold(0.0, f64::max);
            if boxes_apart(&swept, &sbox, 0.1 + slack) {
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
                inv,
                slack,
            });
        }
    }
    // The collision meshes (the backend: in pair order), then every pair's samples judged
    // on them IN PARALLEL (pure queries), then each pair resolved in pair order — the
    // kernel measures only the samples the meshes leave to it, and the intervals the
    // samples cannot certify are subdivided ([`certify`]). Deterministic: the verdicts are
    // collected by pair index, the subdivision runs in pair order.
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
    let ctx = PairContext {
        qs,
        poses,
        local_boxes,
        base,
        names: &names,
        carried: &nuts.carried,
    };
    let mut resolved: Vec<Option<PairMotion>> = Vec::with_capacity(tasks.len());
    for ((t, j), m) in tasks.iter().zip(judged).zip(&meshes) {
        resolved.push(Some(resolve_pair(backend, t, m.as_ref(), j, &ctx, pose_at)));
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

/// The most samples one pair's subdivision adds to a sweep ([`certify`]; a bound, never a
/// hang).
pub const SUBDIVISION_BUDGET: usize = 20_000;
/// The most times one sweep interval is halved for one pair ([`certify`]).
pub const SUBDIVISION_DEPTH: usize = 16;

/// What one sample tells of a pair.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Probe {
    /// Apart by at least `bound` mm (finite: the boxes' gap, the meshes' distance — the cap
    /// when farther —, the kernel's separation; `0` for a contact). `seen`: the separation the
    /// report quotes as the nearest (`None` for a box gap: only measured separations are).
    Clear { bound: f64, seen: Option<f64> },
    /// An overlap above the allowance (mm³): a collision.
    Collide(f64),
    /// Could not be measured.
    Unmeasured,
}

/// One sample of a pair: the driver value, the moving body's relative pose, the world
/// placements of the pair's two members (`[i, j]`) and what the sample tells.
#[derive(Clone, Copy, Debug)]
struct Pt {
    q: f64,
    rel: Option<Transform>,
    world: [Option<Transform>; 2],
    probe: Probe,
}

/// How a pair's intervals came out of [`certify`].
#[derive(Clone, Debug, Default, PartialEq)]
struct Certification {
    /// A collision found at a subdivision sample: `(driver, overlap mm³)`.
    collision: Option<(f64, f64)>,
    /// The first subdivision sample that could not be measured (its driver value).
    unmeasured: Option<f64>,
    /// The first interval left uncertified while still COARSE (one of the pair's members
    /// moves more than [`MOTION_STEP_MM`] across it): its ends' driver values.
    capped: Option<(f64, f64)>,
    /// Some fine interval left uncertified: the parts touch, or pass within the step.
    sampled: bool,
    /// The nearest separation measured at a subdivision sample.
    nearest: Option<f64>,
    /// The subdivision samples taken.
    added: usize,
}

/// A bound on how far any point of a body with box `b` (in its own frame) travels from pose
/// `m0` to pose `m1`: the largest corner displacement (the straight chord) stretched to the
/// ARC of the screw motion between the two poses — a point turning by `θ` about an axis
/// (and sliding along it) travels at most `(θ/2) / sin(θ/2)` times its chord. Exact for a
/// slide (`θ = 0`: the chord) and a pivot; the largest point travel is at a corner.
fn travel_bound(b: &BBox, m0: &Transform, m1: &Transform) -> f64 {
    let r = m1.compose(&m0.inverse()).rot;
    let sin = 0.5 * ((r[2][1] - r[1][2]).powi(2) + (r[0][2] - r[2][0]).powi(2) + (r[1][0] - r[0][1]).powi(2)).sqrt();
    let cos = 0.5 * (r[0][0] + r[1][1] + r[2][2] - 1.0);
    let half = 0.5 * sin.atan2(cos);
    let stretch = if half > 1e-12 { half / half.sin() } else { 1.0 };
    corner_travel(b, m0, m1) * stretch
}

/// The distance between two boxes (`0` when they meet): a lower bound on the distance of
/// any two solids inside them.
fn box_gap(a: &BBox, b: &BBox) -> f64 {
    (0..3)
        .map(|k| (a.min[k] - b.max[k]).max(b.min[k] - a.max[k]).max(0.0).powi(2))
        .sum::<f64>()
        .sqrt()
}

/// Certify a pair between its samples `pts` (each measured, none colliding): an interval is
/// CERTIFIED clear when its two ends' separation bounds together exceed the moving body's
/// [`travel_bound`] across it. An interval they do not cover is HALVED — a new sample
/// measured at its middle — while it is coarse (a member moves more than the step across
/// it) or both its ends are apart (a clearance that finer samples can still prove), at most
/// [`SUBDIVISION_DEPTH`] times and `budget` samples for the pair. Every interval of one
/// depth is halved at once: `sample` measures the new samples in the order given. A
/// collision at a new sample ends it (the first in interval order). Left uncertified: a
/// coarse interval is `capped` (never a pass), a fine one with a contact end (or at the
/// bound) is `sampled` — the parts touch or pass within the step. Deterministic.
fn certify(
    pts: &[Pt],
    mbox: &BBox,
    lb: [Option<BBox>; 2],
    budget: usize,
    sample: &mut dyn FnMut(&[f64]) -> Vec<Pt>,
) -> Certification {
    let mut out = Certification::default();
    let coarse = |a: &Pt, b: &Pt| {
        (0..2).any(|s| match (lb[s], a.world[s], b.world[s]) {
            (Some(l), Some(x), Some(y)) => corner_travel(&l, &x, &y) > MOTION_STEP_MM,
            _ => false,
        })
    };
    let mut open: Vec<(Pt, Pt)> = pts.windows(2).map(|w| (w[0], w[1])).collect();
    for depth in 0..=SUBDIVISION_DEPTH {
        // The intervals of this depth still to halve, in order.
        let mut halve: Vec<(Pt, Pt)> = Vec::new();
        for (a, b) in open.drain(..) {
            let (Some(ra), Some(rb), Probe::Clear { bound: x, .. }, Probe::Clear { bound: y, .. }) =
                (a.rel, b.rel, a.probe, b.probe)
            else {
                // An end without a measurement (never kept): nothing certifies it.
                out.unmeasured.get_or_insert(a.q);
                continue;
            };
            if x + y > travel_bound(mbox, &ra, &rb) {
                continue;
            }
            let is_coarse = coarse(&a, &b);
            if (is_coarse || (x > 0.0 && y > 0.0)) && depth < SUBDIVISION_DEPTH && out.added + halve.len() < budget {
                halve.push((a, b));
            } else if is_coarse {
                out.capped.get_or_insert((a.q, b.q));
            } else {
                out.sampled = true;
            }
        }
        if halve.is_empty() {
            break;
        }
        let mids: Vec<f64> = halve.iter().map(|(a, b)| 0.5 * (a.q + b.q)).collect();
        let measured = sample(&mids);
        out.added += halve.len();
        for ((a, b), m) in halve.into_iter().zip(measured) {
            match m.probe {
                Probe::Collide(v) => {
                    out.collision = Some((m.q, v));
                    return out;
                }
                Probe::Unmeasured => {
                    out.unmeasured.get_or_insert(m.q);
                    continue;
                }
                Probe::Clear { seen, .. } => {
                    if let Some(s) = seen.filter(|s| s.is_finite()) {
                        out.nearest = Some(out.nearest.map_or(s, |n: f64| n.min(s)));
                    }
                }
            }
            open.push((a, m));
            open.push((m, b));
        }
    }
    out
}

/// What [`resolve_pair`] reads besides the pair: the sweep's driver values, every member's
/// world placements at each of them, the members' boxes in their own frames, their build
/// placements and display names.
struct PairContext<'a> {
    qs: &'a [f64],
    poses: &'a [&'a Vec<Option<Transform>>],
    local_boxes: &'a [Option<BBox>],
    base: &'a [Option<Transform>],
    names: &'a [String],
    /// Whether a member is swept with its panel nuts ([`PanelNuts::carried`]).
    carried: &'a [bool],
}

/// The panel nuts the sweep carries with their panels (see [`check_motion`]), per member.
struct PanelNuts {
    /// Why a panel's nut could not be placed (its moving pairs are then unmeasured).
    trouble: Vec<Option<String>>,
    /// Whether the member's swept body includes its panel nuts.
    carried: Vec<bool>,
}

/// The pair's probe at the moving body's relative pose `r` when it needs no kernel: the
/// boxes' gap when they are apart, else the meshes' verdict when there are meshes and they
/// decide it (pure: runs in parallel). `None`: the kernel measures it ([`kernel_probe`]).
fn quick_probe(
    t: &PairTask,
    mesh: Option<&(crate::collide::MeshInstance, crate::collide::MeshInstance)>,
    r: &Transform,
) -> Option<Probe> {
    let mb = moved_box(&t.mbox, r);
    if boxes_apart(&mb, &t.sbox, 0.1) {
        return Some(Probe::Clear {
            bound: box_gap(&mb, &t.sbox),
            seen: None,
        });
    }
    let (mi, si) = mesh?;
    use crate::collide::Verdict;
    match crate::collide::judge(&mi.moved(r), si, MOTION_ALLOWANCE_MM3, MOTION_DISTANCE_CAP_MM) {
        Verdict::Apart(d) => Some(Probe::Clear { bound: d, seen: Some(d) }),
        Verdict::Touch => Some(Probe::Clear { bound: 0.0, seen: Some(0.0) }),
        Verdict::Collide | Verdict::Unsure => None,
    }
}

/// The kernel's measurement of `moving` placed at `r` against `still`: the separation when
/// positive, else the common volume (a collision above the allowance, else a contact).
fn kernel_probe(backend: &mut impl GeometryBackend, moving: Handle, still: Handle, r: &Transform) -> Probe {
    let started = std::time::Instant::now();
    let probe = kernel_probe_untimed(backend, moving, still, r);
    use std::sync::atomic::Ordering;
    KERNEL_PROBES.fetch_add(1, Ordering::Relaxed);
    KERNEL_PROBE_MICROS.fetch_add(started.elapsed().as_micros() as u64, Ordering::Relaxed);
    probe
}

/// [`kernel_probe`] without its profiling counters.
fn kernel_probe_untimed(backend: &mut impl GeometryBackend, moving: Handle, still: Handle, r: &Transform) -> Probe {
    let mark = backend.arena_mark();
    let out = match crate::mechanism::place(backend, moving, r) {
        Err(_) => Probe::Unmeasured,
        Ok(placed) => match backend.separation(placed, still).ok().filter(|d| d.is_finite()) {
            Some(d) if d > 1e-6 => Probe::Clear { bound: d, seen: Some(d) },
            _ => match backend.common_volume(placed, still) {
                Ok(v) => volume_probe(v),
                Err(_) => Probe::Unmeasured,
            },
        },
    };
    let _ = backend.arena_truncate(mark);
    out
}

/// A kernel common volume `v` (mm³) read as a probe, decided as the retention proof decides a
/// block: a value that is no measurement (not finite, or negative beyond round-off) or that
/// lies within [`crate::discharge::NEAR_BOUNDARY_EPSILON`] of the allowance (a knife-edge the
/// kernel's float noise could flip) is UNMEASURED — never a contact; above the allowance a
/// collision; else a contact (bound 0).
fn volume_probe(v: f64) -> Probe {
    let eps = crate::discharge::NEAR_BOUNDARY_EPSILON;
    if !v.is_finite() || v < -eps || (v - MOTION_ALLOWANCE_MM3).abs() <= eps {
        Probe::Unmeasured
    } else if v > MOTION_ALLOWANCE_MM3 {
        Probe::Collide(v)
    } else {
        Probe::Clear { bound: 0.0, seen: Some(0.0) }
    }
}

/// The still body `s` clipped to the box `col`, and whether nothing of it is left there;
/// `None` when the kernel could not cut it (the whole body is measured then).
fn clip_still(backend: &mut impl GeometryBackend, s: Handle, col: &BBox) -> Option<(Handle, bool)> {
    let c = backend
        .box3(col.max[0] - col.min[0], col.max[1] - col.min[1], col.max[2] - col.min[2])
        .and_then(|bx| backend.translate(bx, col.min[0], col.min[1], col.min[2]))
        .and_then(|bx| backend.intersect(s, bx))
        .ok()?;
    let empty = backend.volume(c).is_ok_and(|v| v == 0.0);
    Some((c, empty))
}

/// The kernel probe of `t`'s moving body at `r` against its still body — the `clip` of it
/// (the clipped solid and the box it was clipped to) when the moving body's box lies inside
/// that box at `r`, else the whole still body. A separation from the clip proves only what
/// the clip holds: still material outside the box is at least the gap from the moving body's
/// box to the clip box's nearest face (`reach`) away, so the bound is capped at `reach` and a
/// farther separation is no measured nearest one. (Any overlap lies inside the moving body's
/// box, so inside the clip: the common volume is the whole body's.)
fn still_probe(backend: &mut impl GeometryBackend, t: &PairTask, clip: Option<(Handle, BBox)>, r: &Transform) -> Probe {
    if let Some((c, col)) = clip {
        let mb = moved_box(&t.mbox, r);
        let reach = (0..3)
            .map(|k| (mb.min[k] - col.min[k]).min(col.max[k] - mb.max[k]))
            .fold(f64::INFINITY, f64::min);
        if reach > 0.0 {
            return match kernel_probe(backend, t.m, c, r) {
                Probe::Clear { bound, seen } => Probe::Clear {
                    bound: bound.min(reach),
                    seen: seen.filter(|&s| s <= reach),
                },
                p => p,
            };
        }
    }
    kernel_probe(backend, t.m, t.s, r)
}

/// One moving pair's verdict over the sweep: every sample measured (on the meshes when
/// there are some — `judged` — else by the kernel against the still body clipped to the
/// space the moving one sweeps), the first collision a FAIL, an unmeasured sample
/// INDETERMINATE, else the intervals [`certify`]d, subdividing with `pose_at`.
fn resolve_pair<B: GeometryBackend>(
    backend: &mut B,
    t: &PairTask,
    mesh: Option<&(crate::collide::MeshInstance, crate::collide::MeshInstance)>,
    judged: Option<Vec<MeshSample>>,
    ctx: &PairContext<'_>,
    pose_at: &mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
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
    let name = |m: usize| ctx.names.get(m).cloned().unwrap_or_default();
    let collide = |mut result: PairMotion, q: f64, v: f64| {
        result.status = Status::Fail;
        result.certified = false;
        result.at = Some(q);
        let with_nut: String = [t.i, t.j]
            .iter()
            .filter(|&&m| ctx.carried.get(m).copied().unwrap_or(false))
            .map(|&m| format!("; `{}` with its panel nut", name(m)))
            .collect();
        result.detail = format!(
            "`{}` and `{}` collide at driver {q:.4} ({v:.4}mm³ overlap{with_nut})",
            name(t.i),
            name(t.j)
        );
        result
    };
    // The kernel probes measure the still body clipped to the swept box (+1 mm, + a coarse
    // sweep's slack), capped at its margin ([`still_probe`]). Without meshes the clip is cut
    // here; with meshes only once a sample the meshes leave undecided needs the kernel (most
    // pairs never do).
    let m = 1.0 + t.slack;
    let col = BBox {
        min: std::array::from_fn(|k| t.swept.min[k] - m),
        max: std::array::from_fn(|k| t.swept.max[k] + m),
    };
    let vol = |b: &BBox| (0..3).map(|k| (b.max[k] - b.min[k]).max(0.0)).product::<f64>();
    let worth = vol(&t.sbox) > 2.0 * vol(&col);
    let mut clip: Option<(Handle, BBox)> = None;
    let mut clip_pending = worth && judged.is_some();
    if worth && judged.is_none() {
        if let Some((c, empty)) = clip_still(backend, t.s, &col) {
            if empty {
                let _ = backend.arena_truncate(mark);
                return result; // nothing of the still body where the other one moves
            }
            clip = Some((c, col));
        }
    }
    let mut kernel = |backend: &mut B, r: &Transform| -> Probe {
        if std::mem::take(&mut clip_pending) {
            // (An empty clip: the meshes judged the rest; the whole body is measured.)
            if let Some((c, false)) = clip_still(backend, t.s, &col) {
                clip = Some((c, col));
            }
        }
        still_probe(backend, t, clip, r)
    };
    let mut pts: Vec<Pt> = Vec::with_capacity(t.rel.len());
    let mut unmeasured = false;
    for (k, r) in t.rel.iter().enumerate() {
        let probe = match (r, judged.as_ref().and_then(|j| j.get(k).copied())) {
            (None, _) | (_, Some(MeshSample::Missing)) => Probe::Unmeasured,
            (Some(_), Some(MeshSample::BoxApart(g))) => Probe::Clear { bound: g, seen: None },
            (Some(_), Some(MeshSample::Apart(d))) => Probe::Clear { bound: d, seen: Some(d) },
            (Some(_), Some(MeshSample::Touch)) => Probe::Clear { bound: 0.0, seen: Some(0.0) },
            (Some(r), Some(MeshSample::Kernel)) => kernel(backend, r),
            (Some(r), None) => match quick_probe(t, None, r) {
                Some(p) => p,
                None => kernel(backend, r),
            },
        };
        if let Probe::Collide(v) = probe {
            let _ = backend.arena_truncate(mark);
            return collide(result, ctx.qs[k], v);
        }
        unmeasured |= probe == Probe::Unmeasured;
        let world = |m: usize| ctx.poses.get(k).and_then(|p| p.get(m).copied().flatten());
        pts.push(Pt {
            q: ctx.qs[k],
            rel: *r,
            world: [world(t.i), world(t.j)],
            probe,
        });
    }
    let seen: Option<f64> = pts
        .iter()
        .filter_map(|p| match p.probe {
            Probe::Clear { seen: Some(s), .. } if s.is_finite() => Some(s),
            _ => None,
        })
        .fold(None, |m: Option<f64>, d| Some(m.map_or(d, |m| m.min(d))));
    if unmeasured {
        let _ = backend.arena_truncate(mark);
        result.status = Status::Indeterminate;
        result.certified = false;
        result.min_separation = seen;
        result.detail = "some samples could not be measured; not reported clear".into();
        return result;
    }
    let lb = [ctx.local_boxes.get(t.i).copied().flatten(), ctx.local_boxes.get(t.j).copied().flatten()];
    // A batch of new samples: placed (each driver value solved once per sweep), judged on
    // the meshes in parallel, then the kernel for what they leave undecided, in order.
    let mut sample = |qs: &[f64]| -> Vec<Pt> {
        let mut pts: Vec<Pt> = qs
            .iter()
            .map(|&q| {
                let at = pose_at(q);
                let (rel, world) = match &at {
                    Some(p) => (
                        relative(ctx.base, p, t.i, t.j).map(|r| if t.inv { r.inverse() } else { r }),
                        [p.get(t.i).copied().flatten(), p.get(t.j).copied().flatten()],
                    ),
                    None => (None, [None, None]),
                };
                Pt {
                    q,
                    rel,
                    world,
                    probe: Probe::Unmeasured,
                }
            })
            .collect();
        let quick: Vec<Option<Probe>> = {
            use rayon::prelude::*;
            pts.par_iter().map(|p| p.rel.as_ref().and_then(|r| quick_probe(t, mesh, r))).collect()
        };
        for (p, quick) in pts.iter_mut().zip(quick) {
            if let Some(r) = p.rel {
                p.probe = quick.unwrap_or_else(|| kernel(backend, &r));
            }
        }
        pts
    };
    let c = certify(&pts, &t.mbox, lb, SUBDIVISION_BUDGET, &mut sample);
    let _ = backend.arena_truncate(mark);
    if let Some((q, v)) = c.collision {
        return collide(result, q, v);
    }
    result.min_separation = match (seen, c.nearest) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    };
    result.certified = c.capped.is_none() && !c.sampled && c.unmeasured.is_none();
    if let Some(q) = c.unmeasured {
        result.status = Status::Indeterminate;
        result.detail = format!(
            "the sample at driver {q:.4} (between two samples, to certify the interval) could not be measured; not reported clear"
        );
    } else if let Some((a, b)) = c.capped {
        result.status = Status::Indeterminate;
        result.detail = format!(
            "not certified clear between the samples at driver {a:.4} and {b:.4}: the sweep reached its {MAX_SAMPLES}-sample cap and the pair's subdivision ({SUBDIVISION_BUDGET} samples, {SUBDIVISION_DEPTH} halvings) still leaves a step there above {MOTION_STEP_MM}mm, so a contact between them is not ruled out; left indeterminate, not reported clear"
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
    /// Whether `m` is `i` (the relative poses are inverted).
    inv: bool,
    /// How far (mm) the moving body may leave its samples' swept box between two COARSE
    /// samples (half the largest [`travel_bound`] across one; `0` for a fine sweep): added to
    /// the margins that prove the pair apart over the whole sweep and clip the still body.
    slack: f64,
}

/// One sample of a pair judged on the meshes.
#[derive(Clone, Copy, Debug)]
enum MeshSample {
    /// No relative pose at this sample (the loops did not close).
    Missing,
    /// The boxes are apart, this far (mm).
    BoxApart(f64),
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
            let mb = moved_box(&t.mbox, r);
            if boxes_apart(&mb, &t.sbox, 0.1) {
                return MeshSample::BoxApart(box_gap(&mb, &t.sbox));
            }
            match crate::collide::judge(&mi.moved(r), si, MOTION_ALLOWANCE_MM3, MOTION_DISTANCE_CAP_MM) {
                Verdict::Apart(d) => MeshSample::Apart(d),
                Verdict::Touch => MeshSample::Touch,
                Verdict::Collide | Verdict::Unsure => MeshSample::Kernel,
            }
        })
        .collect()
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

    /// A sample of a body translated `q` mm along x: its pose relative to the still body and
    /// as its own world placement (the still body stays at the origin).
    fn slid(q: f64, probe: Probe) -> Pt {
        let t = Transform::translation(q, 0.0, 0.0);
        Pt {
            q,
            rel: Some(t),
            world: [Some(Transform::IDENTITY), Some(t)],
            probe,
        }
    }

    fn clear(bound: f64) -> Probe {
        Probe::Clear { bound, seen: None }
    }

    /// A 10 µm tab (x `q`..`q` + 0.01) moving along x past a 10 µm stop at x 0.125..0.135:
    /// apart by the gap between them, overlapping on a 3 × 3 mm face while they cross.
    fn tab_past_stop(q: f64) -> Probe {
        let (lo, hi) = (q, q + 0.01);
        let gap = (0.125 - hi).max(lo - 0.135);
        if gap > 0.0 {
            clear(gap)
        } else {
            Probe::Collide(9.0 * (hi.min(0.135) - lo.max(0.125)))
        }
    }

    const TAB: BBox = BBox {
        min: [0.0, 0.0, 0.0],
        max: [0.01, 3.0, 3.0],
    };

    // Value: protects=an interval whose two ends are apart but do not cover the travel between them is halved, and a collision inside it is found; fails_when=a box-apart sample counts as infinitely far (or such an interval is left a sampled pass), so a thin tab passing a thin stop between two samples 0.25 mm apart is certified clear; why_new=no test drove the interval certification with a crossing between two apart samples; seam=none; no_claim=does not pin the OCCT or mesh measurements
    #[test]
    fn a_thin_tab_passing_a_stop_between_two_samples_is_found() {
        // 0.25 mm apart: the tab 0.115 mm short of the stop, then 0.115 mm past it.
        let pts = [slid(0.0, tab_past_stop(0.0)), slid(0.25, tab_past_stop(0.25))];
        for p in &pts {
            assert!(matches!(p.probe, Probe::Clear { bound, .. } if (bound - 0.115).abs() < 1e-12), "{p:?}");
        }
        let mut asked = Vec::new();
        let c = certify(&pts, &TAB, [Some(TAB), Some(TAB)], SUBDIVISION_BUDGET, &mut |qs| {
            asked.extend_from_slice(qs);
            qs.iter().map(|&q| slid(q, tab_past_stop(q))).collect()
        });
        let (q, v) = c.collision.expect("the crossing is found");
        assert!((q - 0.125).abs() < 1e-12 && v > MOTION_ALLOWANCE_MM3, "{c:?}");
        assert_eq!(asked, vec![0.125], "one halving finds it");
    }

    // Value: protects=an interval of a capped sweep a pair cannot certify is never a pass, and a fine interval with a contact end stays the documented sampled pass without extra samples; fails_when=certify reads a coarse uncertified interval as sampled (or keeps halving a sliding contact on a fine sweep); why_new=no test drove the subdivision's limits; seam=none; no_claim=does not pin the subdivision order beyond these cases
    #[test]
    fn a_coarse_interval_left_uncertified_is_capped_and_a_fine_contact_is_sampled() {
        // A carriage riding on its guide (separation 0 at every sample), 4 mm per interval.
        let contact = [slid(0.0, clear(0.0)), slid(4.0, clear(0.0)), slid(8.0, clear(0.0))];
        let mut asked = 0usize;
        // No subdivision budget: both coarse intervals stay uncertified — capped.
        let c = certify(&contact, &TAB, [Some(TAB), Some(TAB)], 0, &mut |qs| {
            asked += qs.len();
            qs.iter().map(|&q| slid(q, clear(0.0))).collect()
        });
        assert_eq!(c.capped, Some((0.0, 4.0)), "{c:?}");
        assert_eq!(asked, 0);
        // With the budget the coarse intervals are halved until the step is fine (16 parts
        // of 0.25 mm each): then the contact is a sampled pass, never capped.
        let c = certify(&contact, &TAB, [Some(TAB), Some(TAB)], SUBDIVISION_BUDGET, &mut |qs| {
            asked += qs.len();
            qs.iter().map(|&q| slid(q, clear(0.0))).collect()
        });
        assert_eq!((c.capped, c.sampled, c.collision), (None, true, None), "{c:?}");
        assert_eq!(asked, 2 * 15, "each 4 mm interval halved down to 0.25 mm steps");
        // A fine interval with a contact end: sampled, nothing measured between.
        let fine = [slid(0.0, clear(0.0)), slid(0.2, clear(0.05))];
        let c = certify(&fine, &TAB, [Some(TAB), Some(TAB)], SUBDIVISION_BUDGET, &mut |_| {
            panic!("a fine contact interval is not halved")
        });
        assert_eq!((c.capped, c.sampled, c.added), (None, true, 0), "{c:?}");
        // Both ends apart, the travel not covered: halved until certified.
        let near = [slid(0.0, clear(0.1)), slid(0.25, clear(0.1))];
        let c = certify(&near, &TAB, [Some(TAB), Some(TAB)], SUBDIVISION_BUDGET, &mut |qs| {
            qs.iter().map(|&q| slid(q, clear(0.1))).collect()
        });
        assert_eq!((c.capped, c.sampled, c.added), (None, false, 1), "{c:?}");
    }

    // Value: protects=a turning body's travel bound is never below the chord its corners take, and a pure translation keeps the chord exactly; fails_when=the interval certification measures a turning body's travel by its corner chords only; why_new=the bound is new; seam=none; no_claim=does not bound a solver path that is not a uniform turn
    #[test]
    fn the_travel_bound_covers_a_turn_and_keeps_a_slide_exact() {
        let b = BBox {
            min: [10.0, -1.0, -1.0],
            max: [30.0, 1.0, 1.0],
        };
        let slide = Transform::translation(0.0, 0.0, 0.25);
        assert_eq!(travel_bound(&b, &Transform::IDENTITY, &slide), corner_travel(&b, &Transform::IDENTITY, &slide));
        // A quarter turn about z: the far corner (30, ±1) travels its arc, π/2 · 30.02 mm.
        let turn = Transform {
            rot: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            trans: [0.0; 3],
        };
        let arc = std::f64::consts::FRAC_PI_2 * (30.0f64.powi(2) + 1.0).sqrt();
        let bound = travel_bound(&b, &Transform::IDENTITY, &turn);
        assert!(bound >= arc - 1e-9 && bound > corner_travel(&b, &Transform::IDENTITY, &turn), "{bound} vs arc {arc}");
    }

    /// A link `a` turning 0°..`HI` on the base's pin, and a second link `b` glued on top of it
    /// turning on the same pin (its pivot closes the loop: its turn is read back from its
    /// frames), ranged 0°..`HI` too.
    const TWO_LINKS: &str = r#"
struct Pin { d: Length }
struct Cap { d: Length }
fn main() {
    process fdm;
    let pin = cylinder(6mm, 12mm, datum_z());
    let base = fuse(move(box(60mm, 60mm, 3mm), -30mm, -30mm, -3mm), pin);
    let upper = move(cylinder(6mm, 4mm, datum_z()), 0mm, 0mm, 4mm);
    let ba = cylinder(6.4mm, 4mm, datum_z());
    let a = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), ba);
    let bb = move(cylinder(6.4mm, 4mm, datum_z()), 0mm, 0mm, 4mm);
    let b = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 4mm), bb);
    let g = move(cylinder(4mm, 0.2mm, datum_z()), 20mm, 0mm, 4mm);
    pivot(provide(base.pin, Pin { d: 6mm }, pin), provide(a.bore, Pin { d: 6.4mm }, ba), 0deg, HI);
    pivot(provide(base.upper, Pin { d: 6mm }, upper), provide(b.bore, Pin { d: 6.4mm }, bb), 0deg, HI);
    glue(provide(a.top, Cap { d: 4mm }, g), provide(b.bottom, Cap { d: 4mm }, g));
    let m = assembly(base, a, b);
    emit m;
}
"#;

    // Value: protects=a pivot ranged past half a turn is compared with its range by its continuous angle along the sweep, the driven one and a dependent one alike; fails_when=the sweep compares the frames' atan2 angle in (−180°, 180°] with the range directly, so a measured 200° reads −160° and is a false E0777 "leaves its range"; why_new=no test swept a pivot past 180°; seam=none; no_claim=does not check the pair verdicts (the stub boxes nothing)
    #[test]
    fn a_pivot_swept_past_half_a_turn_stays_in_its_range() {
        for hi in ["180deg", "270deg"] {
            let design = crate::mechanism::check_view(&design_of(&TWO_LINKS.replace("HI", hi)));
            let graph = build_graph(&design);
            let report = check_motion(&design, &graph, &mut StubBackend::new());
            assert!(report.error.is_none(), "{:?}", report.error);
            assert_eq!(report.sweeps.len(), 1, "{hi}: {:#?}", report.sweeps);
            let sweep = &report.sweeps[0];
            assert_eq!(sweep.moved_with, vec![0, 1], "{hi}: the glued link turns with the driven one");
            assert!(sweep.unsolved.is_empty(), "{hi}: {sweep:?}");
            assert!(sweep.out_of_range.is_empty(), "{hi}: {:?}", sweep.out_of_range);
        }
        // Past the stop it is still out of range: the driven link ranged 0°..270°, the glued
        // one only 0°..200°.
        let src = TWO_LINKS.replacen("0deg, HI);", "0deg, 270deg);", 1).replace("HI", "200deg");
        let design = crate::mechanism::check_view(&design_of(&src));
        let graph = build_graph(&design);
        let report = check_motion(&design, &graph, &mut StubBackend::new());
        let sweep = &report.sweeps[0];
        let (k, q, v) = *sweep.out_of_range.first().expect("the glued link passes its 200° stop");
        assert_eq!(k, 1, "{:?}", sweep.out_of_range);
        assert!(q > 200f64.to_radians() && (v - q).abs() < 1e-6, "{:?}", sweep.out_of_range);
    }

    // Value: protects=a joint that is back where it started at the far end of the driver's range still moves with the driver; fails_when=moved_with compares a coupled joint only at the two range ends, so the glued link of a full-turn sweep (0° = 360°) is pinned at its pose, its loop cannot close and every sample reads "the loops do not close" (a false FAIL); why_new=no test had a coupled joint at the same value at both range ends; seam=none; no_claim=does not check the pair verdicts (the stub boxes nothing)
    #[test]
    fn a_joint_back_at_its_start_at_the_range_end_still_moves_with_the_driver() {
        let design = crate::mechanism::check_view(&design_of(&TWO_LINKS.replace("HI", "360deg")));
        let graph = build_graph(&design);
        let report = check_motion(&design, &graph, &mut StubBackend::new());
        assert!(report.error.is_none(), "{:?}", report.error);
        assert_eq!(report.sweeps.len(), 1, "{:#?}", report.sweeps);
        let sweep = &report.sweeps[0];
        assert_eq!(sweep.moved_with, vec![0, 1]);
        assert!(sweep.unsolved.is_empty(), "{:?}", sweep.unsolved);
        assert!(sweep.out_of_range.is_empty(), "{:?}", sweep.out_of_range);
    }

    // Value: protects=a sweep that reaches its sample cap spends the samples where the parts move furthest; fails_when=the refinement halves the intervals from the start of the range on, so the cap leaves the fastest end of the motion at the coarser step; why_new=no test read where a capped refinement puts its samples; seam=none; no_claim=does not pin the samples of a sweep below the cap (those are the same in any order)
    #[test]
    fn a_capped_refinement_halves_the_widest_interval_first() {
        // A slide whose travel grows with the cube of the driver: 1000 mm over 0..1.
        let x = |q: f64| 1000.0 * q.powi(3);
        let mut qs: Vec<f64> = (0..=16).map(|i| i as f64 / 16.0).collect();
        let mut poses: Vec<f64> = qs.iter().map(|&q| x(q)).collect();
        refine(&mut qs, &mut poses, &mut |q| x(q), &|a, b| (b - a).abs());
        assert_eq!(qs.len(), MAX_SAMPLES);
        assert!(qs.windows(2).all(|w| w[0] < w[1]), "{qs:?}");
        let widest = poses.windows(2).map(|w| w[1] - w[0]).fold(0.0, f64::max);
        // Halving from the start of the range on leaves the last 1/256 of it unsplit
        // (11.7 mm); widest first equalizes the steps far below that.
        let last = 1000.0 * (1.0 - (255.0f64 / 256.0).powi(3));
        assert!(widest < 0.5 * last, "widest step {widest} mm (the last 1/256: {last} mm)");
        // Below the cap the samples are each interval halved until fine, in any order.
        let mut qs: Vec<f64> = (0..=16).map(|i| i as f64 / 16.0).collect();
        let mut poses: Vec<f64> = qs.clone();
        refine(&mut qs, &mut poses, &mut |q| q, &|a, b| (b - a).abs() * 10.0);
        assert_eq!(qs.len(), 65, "1/16 of 10 mm halved twice: 0.625 → 0.156 mm");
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

    /// The stub with a scripted kernel separation: `clip_sep` from the `clip` handle,
    /// `whole_sep` from any other; the bodies each probe measured against, in order.
    struct ScriptedSeparation {
        inner: StubBackend,
        clip: Option<Handle>,
        clip_sep: f64,
        whole_sep: f64,
        probed: Vec<Handle>,
    }

    impl GeometryBackend for ScriptedSeparation {
        fn cylinder(&mut self, d: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn locate(&mut self, h: Handle, axis: [f64; 3], angle: f64, trans: [f64; 3]) -> crate::geom::GeometryResult<Handle> {
            self.inner.locate(h, axis, angle, trans)
        }
        fn compound(&mut self, parts: &[Handle]) -> crate::geom::GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn separation(&mut self, _a: Handle, b: Handle) -> crate::geom::GeometryResult<f64> {
            self.probed.push(b);
            Ok(if Some(b) == self.clip { self.clip_sep } else { self.whole_sep })
        }
        /// A clip of the still body: a fresh solid, from now on THE clip.
        fn intersect(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<Handle> {
            let c = self.inner.box3(3.0, 3.0, 3.0)?;
            self.clip = Some(c);
            Ok(c)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.common_volume(a, b)
        }
        fn volume(&mut self, h: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> crate::geom::GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> crate::geom::GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    // Value: protects=a kernel probe against the CLIPPED still body is a lower bound on the
    // separation from the WHOLE body only up to the clip margin (material outside the clip box
    // can be as near as the gap from the moving box to the box's face): its bound is capped
    // there, a farther distance is no measured nearest, and a pose that leaves the clip box is
    // probed against the whole body; fails_when=the clipped distance is taken as the bound (4 mm
    // where the whole body may be 1 mm away: intervals certified clear on an overstated
    // clearance); why_new=no test separated the clip's distance from the body's; seam=none;
    // no_claim=the OCCT clip itself (a boolean of the still body with the box)
    #[test]
    fn a_clipped_probe_is_capped_at_the_clip_margin() {
        let mut b = ScriptedSeparation {
            inner: StubBackend::new(),
            clip: None,
            clip_sep: 4.0,
            whole_sep: 1.5,
            probed: Vec::new(),
        };
        let s = b.box3(100.0, 100.0, 100.0).expect("still");
        let m = b.box3(1.0, 1.0, 1.0).expect("moving");
        let c = b.box3(3.0, 3.0, 3.0).expect("clip");
        b.clip = Some(c);
        let unit = BBox {
            min: [0.0; 3],
            max: [1.0; 3],
        };
        let t = PairTask {
            i: 0,
            j: 1,
            s,
            m,
            sbox: BBox {
                min: [-50.0; 3],
                max: [50.0; 3],
            },
            mbox: unit,
            swept: unit,
            rel: Vec::new(),
            inv: false,
            slack: 0.0,
        };
        // Clipped to the swept box + 1 mm.
        let col = BBox {
            min: [-1.0; 3],
            max: [2.0; 3],
        };
        let clip = Some((c, col));
        let at = |x: f64| Transform::translation(x, 0.0, 0.0);
        // 1 mm inside the clip box on every side: capped at 1 mm, not the clip's 4 mm.
        assert_eq!(still_probe(&mut b, &t, clip, &at(0.0)), Probe::Clear { bound: 1.0, seen: None });
        // Half a millimetre from its +x face: capped at that.
        assert_eq!(still_probe(&mut b, &t, clip, &at(0.5)), Probe::Clear { bound: 0.5, seen: None });
        // A separation within the margin is the measured one.
        b.clip_sep = 0.3;
        assert_eq!(
            still_probe(&mut b, &t, clip, &at(0.0)),
            Probe::Clear {
                bound: 0.3,
                seen: Some(0.3)
            }
        );
        assert_eq!(b.probed, vec![c, c, c]);
        // A pose outside the clip box: the whole still body is measured.
        assert_eq!(
            still_probe(&mut b, &t, clip, &at(5.0)),
            Probe::Clear {
                bound: 1.5,
                seen: Some(1.5)
            }
        );
        assert_eq!(b.probed.last(), Some(&s));
        // No clip: the whole body.
        assert_eq!(
            still_probe(&mut b, &t, None, &at(0.0)),
            Probe::Clear {
                bound: 1.5,
                seen: Some(1.5)
            }
        );
    }

    // Value: protects=with collision meshes, the samples the meshes leave to the kernel are
    // measured against the still body CLIPPED to the moving body's swept box (as without
    // meshes), cut only when such a sample exists; fails_when=the mesh path probes the whole
    // still body (every probe pays the full board: 2993 probes / 110 s on the formwork
    // assembly) or cuts a clip for pairs the meshes decide alone; why_new=the mesh path's
    // kernel body was never observed; seam=none; no_claim=the OCCT timings
    #[test]
    fn the_mesh_paths_kernel_probes_measure_the_clipped_still_body() {
        let run = |judged: MeshSample| {
            let mut b = ScriptedSeparation {
                inner: StubBackend::new(),
                clip: None,
                clip_sep: 0.3,
                whole_sep: 1.5,
                probed: Vec::new(),
            };
            let s = b.box3(100.0, 100.0, 100.0).expect("still");
            let m = b.box3(1.0, 1.0, 1.0).expect("moving");
            let unit = BBox {
                min: [0.0; 3],
                max: [1.0; 3],
            };
            let t = PairTask {
                i: 0,
                j: 1,
                s,
                m,
                sbox: BBox {
                    min: [-50.0; 3],
                    max: [50.0; 3],
                },
                mbox: unit,
                swept: unit,
                rel: vec![Some(Transform::IDENTITY)],
                inv: false,
                slack: 0.0,
            };
            let pose = vec![Some(Transform::IDENTITY), Some(Transform::IDENTITY)];
            let names = ["a".to_string(), "b".to_string()];
            let ctx = PairContext {
                qs: &[0.0],
                poses: &[&pose],
                local_boxes: &[None, None],
                base: &[Some(Transform::IDENTITY), Some(Transform::IDENTITY)],
                names: &names,
                carried: &[false, false],
            };
            let p = resolve_pair(&mut b, &t, None, Some(vec![judged]), &ctx, &mut |_| None);
            (p, b.probed, b.clip, s)
        };
        // A sample the meshes leave undecided: measured against the clip (0.3 mm there).
        let (p, probed, clip, s) = run(MeshSample::Kernel);
        let clip = clip.expect("the clip was cut");
        assert_ne!(clip, s);
        assert_eq!(probed, vec![clip], "{p:?}");
        assert_eq!(p.min_separation, Some(0.3), "{p:?}");
        // The meshes decide every sample: no clip is cut, the kernel never runs.
        let (p, probed, clip, _) = run(MeshSample::Apart(1.0));
        assert!(clip.is_none() && probed.is_empty(), "{p:?}");
        assert_eq!(p.min_separation, Some(1.0));
    }

    /// The stub with a kernel that finds every pair in contact (separation 0) and reports
    /// the scripted common volume `v`.
    struct ScriptedVolume {
        inner: StubBackend,
        v: f64,
    }

    impl GeometryBackend for ScriptedVolume {
        fn cylinder(&mut self, d: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn locate(&mut self, h: Handle, axis: [f64; 3], angle: f64, trans: [f64; 3]) -> crate::geom::GeometryResult<Handle> {
            self.inner.locate(h, axis, angle, trans)
        }
        fn compound(&mut self, parts: &[Handle]) -> crate::geom::GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Ok(0.0)
        }
        fn separation(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Ok(0.0)
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Ok(self.v)
        }
        fn volume(&mut self, h: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> crate::geom::GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> crate::geom::GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    // Value: protects=a kernel common volume that is no measurement (NaN, infinite, negative
    // beyond round-off) or that lies within the near-boundary band of the allowance is
    // UNMEASURED (the pair INDETERMINATE), as retention's decide_block reads it; fails_when=
    // kernel_probe compares `v > allowance` only, so a NaN or a negative volume — and a value a
    // hair under the allowance — reads as a contact and the sample passes; why_new=no test fed
    // the probe a volume that is no measurement; seam=none; no_claim=what OCCT returns
    #[test]
    fn a_volume_that_is_no_measurement_or_on_the_allowance_is_unmeasured() {
        let eps = crate::discharge::NEAR_BOUNDARY_EPSILON;
        let contact = Probe::Clear { bound: 0.0, seen: Some(0.0) };
        for (v, want) in [
            (f64::NAN, Probe::Unmeasured),
            (f64::INFINITY, Probe::Unmeasured),
            (-1.0, Probe::Unmeasured),
            (-2.0 * eps, Probe::Unmeasured),
            (MOTION_ALLOWANCE_MM3, Probe::Unmeasured),
            (MOTION_ALLOWANCE_MM3 - 0.5 * eps, Probe::Unmeasured),
            (MOTION_ALLOWANCE_MM3 + 0.5 * eps, Probe::Unmeasured),
            (MOTION_ALLOWANCE_MM3 + 2.0 * eps, Probe::Collide(MOTION_ALLOWANCE_MM3 + 2.0 * eps)),
            (1.0, Probe::Collide(1.0)),
            (0.0, contact),
            (-1e-12, contact),
            (MOTION_ALLOWANCE_MM3 - 2.0 * eps, contact),
        ] {
            let mut b = ScriptedVolume { inner: StubBackend::new(), v };
            let s = b.box3(10.0, 10.0, 10.0).expect("still");
            let m = b.box3(1.0, 1.0, 1.0).expect("moving");
            assert_eq!(kernel_probe_untimed(&mut b, m, s, &Transform::IDENTITY), want, "common volume {v}");
        }
    }
}
