//! Kernel evidence for the statics model. Locators select a bearing plane. The
//! equilibrium uses the measured planes, and contact is checked on the actual
//! placed member solids before exposing reactions or preload.

use std::collections::BTreeMap;

use super::{
    at_frames, requested, solve, solve_root, Equilibrium, SpringBindings, SpringStop, StopSiteId,
    StopState, GAP_TOL,
};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::Diagnostic;
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::Design;
use crate::mechanism::{self, CoordOverride};
use crate::spring::{Owner, SpringSiteId, SEAT_LINEAR_TOLERANCE};
use crate::spring_pose::{self, FinishedSeats};

const PATCH_DIAMETER: f64 = 1.0;
const PATCH_THICKNESS: f64 = 0.01;
const PENETRATION_VOLUME: f64 = 1e-6;

/// One stop with measured finished faces at a settled pose.
#[derive(Clone, Debug, PartialEq)]
pub struct VerifiedStop {
    pub state: StopState,
    pub bearing: Status,
    /// The stop's normal has certified restoring spring preload without dead
    /// loads, with bilateral paths to ground and to the spring-loaded member.
    pub preload_held: bool,
}

/// Point evidence shared by assembly, motion and obligation discharge.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StaticsProof {
    pub equilibrium: Option<Equilibrium>,
    pub stops: Vec<VerifiedStop>,
    pub diagnostics: Vec<Diagnostic>,
}

impl StaticsProof {
    /// Whether this emitted root has a statics result or a localized proof failure.
    pub fn applies(&self) -> bool {
        self.equilibrium.is_some() || !self.diagnostics.is_empty()
    }

    pub fn status(&self) -> Status {
        spring_pose::status(&self.diagnostics)
    }
}

/// Finished bearing offsets are constant in the members' own frames. Measure
/// them once, then use them in every equilibrium solve in this deliverable.
pub struct FinishedStatics {
    springs: FinishedSeats,
    stops: BTreeMap<StopSiteId, [f64; 2]>,
    /// Every settle so far, by its design, graph and driver overrides (bit patterns): a
    /// settle is a pure function of them, and the motion sweep, its statics bounds and
    /// the spring checks ask for the same driver values again.
    settled: std::sync::Mutex<BTreeMap<SettleKey, SettleResult>>,
}

type SettleKey = (usize, usize, Vec<(usize, usize, u64)>);
type SettleResult = Result<Option<Equilibrium>, Diagnostic>;

impl FinishedStatics {
    pub(super) fn spring_offsets(&self, site: SpringSiteId) -> Option<[f64; 2]> {
        self.springs.offsets.get(&site).copied()
    }

    pub(super) fn stop_offsets(&self, site: StopSiteId) -> Option<[f64; 2]> {
        self.stops.get(&site).copied()
    }

    /// Verify the build pose and prepare the model for its motion samples.
    pub fn measure(
        design: &Design,
        graph: &AssemblyGraph,
        base: &SolveResult,
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> (Option<Self>, StaticsProof) {
        let mut proof = StaticsProof::default();
        if !requested(design) {
            return (None, proof);
        }
        let nominal = match solve(design, graph, &[]) {
            Ok(Some(result)) => result,
            Ok(None) => return (None, proof),
            Err(d) => {
                proof.diagnostics.push(d);
                return (None, proof);
            }
        };
        if !has_settled_model(design, graph, &nominal) {
            return (None, proof);
        }
        let mark = backend.arena_mark();
        let nominal_springs = spring_pose::resolve_poses(design, graph, base);
        let springs = FinishedSeats::measure(design, &nominal_springs, members, backend);
        let mut poses = springs.resolve(design, graph, base);
        springs.finish_general(design, &mut poses, members, backend);
        proof.diagnostics.extend(poses.diagnostics);
        for pose in &poses.elements {
            let mark = backend.arena_mark();
            proof
                .diagnostics
                .extend(spring_pose::measure_pose(design, pose, members, backend).diagnostics);
            if let Err(e) = backend.arena_truncate(mark) {
                proof
                    .diagnostics
                    .push(pose.diagnostic(design, e.message, "W0831"));
            }
        }
        // Every general pose's solid and bearing, the printed coils measured in concurrent
        // batches; the poses' shapes are released together (a truncate of a fresh mark only
        // fails on an exhausted arena generation counter: then every pose reports it).
        let general_mark = backend.arena_mark();
        let bearings =
            spring_pose::general::lower_and_bear(design, &poses.general, members, backend);
        let released = backend.arena_truncate(general_mark);
        for (pose, bearing) in poses.general.iter().zip(bearings) {
            if let Err(d) = bearing {
                proof.diagnostics.push(d);
            }
            if let Err(e) = &released {
                proof
                    .diagnostics
                    .push(pose.diagnostic(design, e.message.clone(), "W0831"));
            }
        }
        let mut finished = Self {
            springs,
            stops: BTreeMap::new(),
            settled: Default::default(),
        };
        for state in &nominal.stops {
            let Some(spec) = design.spring_stops.get(state.site.0) else {
                continue;
            };
            let offsets = measure_stop_planes(design, spec, state, members, backend);
            match offsets {
                Ok(offsets) => {
                    finished.stops.insert(state.site, offsets);
                }
                Err(d) => proof.diagnostics.push(d),
            }
        }
        if let Err(e) = backend.arena_truncate(mark) {
            proof
                .diagnostics
                .push(location(design, graph, e.message, "W0831"));
        }
        if proof.status() != Status::Pass {
            return (None, proof);
        }
        let result = if finished
            .stops
            .values()
            .chain(finished.springs.offsets.values())
            .all(|offsets| *offsets == [0.0; 2])
        {
            Ok(Some(nominal))
        } else {
            finished.settle(design, graph, &[])
        };
        let equilibrium = match result {
            Ok(Some(equilibrium)) => equilibrium,
            Ok(None) => return (None, proof),
            Err(d) => {
                proof.diagnostics.push(d);
                return (None, proof);
            }
        };
        // The exporters and rigid analyses still place the shared IR at its
        // modeled pose. Do not certify a different working assembly by mistake.
        if !same_placements(base, &equilibrium.solved) {
            proof.diagnostics.push(location(
                design, graph,
                "the finished bearing planes change the settled placement; align the locators to those planes",
                "W0831",
            ));
            return (None, proof);
        }
        let mut proof = Self::verify(design, graph, base, members, equilibrium, backend);
        if proof.status() == Status::Pass {
            finished.credit_preload(design, graph, &mut proof);
        }
        let finished = (proof.status() == Status::Pass).then_some(finished);
        if finished.is_none() {
            proof.equilibrium = None;
        }
        (finished, proof)
    }

    /// Settle using finished planes and exact driver overrides.
    pub fn settle(
        &self,
        design: &Design,
        graph: &AssemblyGraph,
        overrides: &[CoordOverride],
    ) -> Result<Option<Equilibrium>, Diagnostic> {
        let key: SettleKey = (
            design as *const Design as usize,
            graph as *const AssemblyGraph as usize,
            overrides
                .iter()
                .map(|&(j, c, v)| (j, c, v.to_bits()))
                .collect(),
        );
        if let Some(done) = self.cached(&key) {
            return done;
        }
        let result = solve_root(
            design,
            graph,
            &SpringBindings::new(design, graph),
            overrides,
            Some(self),
            true,
        );
        if let Ok(mut settled) = self.settled.lock() {
            settled.entry(key).or_insert_with(|| result.clone());
        }
        result
    }

    fn cached(&self, key: &SettleKey) -> Option<SettleResult> {
        self.settled.lock().ok()?.get(key).cloned()
    }

    fn credit_preload(&self, design: &Design, graph: &AssemblyGraph, proof: &mut StaticsProof) {
        let Some(loaded) = &proof.equilibrium else {
            return;
        };
        if !proof
            .stops
            .iter()
            .any(|s| s.state.active && s.state.bounds.lower > 0.0)
        {
            return;
        }
        let bindings = SpringBindings::new(design, graph);
        let fixed = crate::retention::bilateral_clusters(design, graph);
        let Some(&ground) = fixed.first() else { return };
        let spring_paths: Vec<_> = design
            .spring_sites
            .iter()
            .filter_map(|s| {
                let owners = bindings.resolve(s).ok()??;
                let [a, b] = [*fixed.get(owners.a)?, *fixed.get(owners.b)?];
                (a != b).then_some([a, b])
            })
            .collect();
        if spring_paths.is_empty() {
            return;
        }
        let unloaded;
        let preload = if design
            .applied_loads
            .iter()
            .any(|l| bindings.owner(l.site) != Owner::Missing)
        {
            let Ok(Some(settled)) = solve_root(design, graph, &bindings, &[], Some(self), false)
            else {
                return;
            };
            // The bearing was measured at the loaded pose. Transfer that
            // evidence only when the spring-only pose agrees.
            if !same_placements(&loaded.solved, &settled.solved) {
                return;
            }
            unloaded = settled;
            &unloaded
        } else {
            loaded
        };
        for stop in &mut proof.stops {
            let [support, hit] = stop.state.members;
            let (Some(&support_cluster), Some(&hit_cluster)) = (fixed.get(support), fixed.get(hit))
            else {
                continue;
            };
            // Every spring spanning moving sides must act directly on these
            // two clusters. A seated nest cannot transfer a retention credit.
            stop.preload_held = stop.state.active
                && stop.state.bounds.lower > 0.0
                && support_cluster == ground
                && hit_cluster != ground
                && spring_paths
                    .iter()
                    .all(|ends| ends.contains(&ground) && ends.contains(&hit_cluster))
                && !crate::assembly::held_by_nest(design, graph, hit)
                && preload
                    .stops
                    .iter()
                    .any(|s| s.site == stop.state.site && s.active && s.bounds.lower > 0.0);
        }
    }

    /// Check the actual contact of each active stop in a sampled pose.
    /// Preload credit is assigned at the measured build pose.
    pub fn verify(
        design: &Design,
        _graph: &AssemblyGraph,
        base: &SolveResult,
        members: &[Option<Handle>],
        equilibrium: Equilibrium,
        backend: &mut impl GeometryBackend,
    ) -> StaticsProof {
        let mut proof = StaticsProof::default();
        for &state in &equilibrium.stops {
            let Some(spec) = design.spring_stops.get(state.site.0) else {
                continue;
            };
            let mark = backend.arena_mark();
            let contact = if state.active {
                let bodies = state.members.map(|m| {
                    let h = members.get(m).copied().flatten()?;
                    let from = base.placement(m)?;
                    let to = equilibrium.solved.placement(m)?;
                    if from == to {
                        return Some(h);
                    }
                    mechanism::place(backend, h, &to.compose(&from.inverse())).ok()
                });
                check_contact(design, spec, &state, bodies, backend)
            } else {
                Ok(())
            };
            let mut bearing = Status::Pass;
            if let Err(d) = contact {
                bearing = spring_pose::status([&d]);
                proof.diagnostics.push(d);
            }
            if let Err(e) = backend.arena_truncate(mark) {
                bearing = crate::joint::worst(bearing, Status::Indeterminate);
                proof
                    .diagnostics
                    .push(stop_diagnostic(design, spec, e.message, "W0831"));
            }
            proof.stops.push(VerifiedStop {
                state,
                bearing,
                preload_held: false,
            });
        }
        proof.equilibrium = Some(equilibrium);
        proof
    }
}

/// A passive connector on a cut edge can merely constrain a prescribed
/// Phase 1 sweep (e.g. a second rail that pins a slide's roll). It does not
/// introduce a passive tree coordinate to be settled.
fn has_settled_model(design: &Design, graph: &AssemblyGraph, pose: &Equilibrium) -> bool {
    if !pose.stops.is_empty() {
        return true;
    }
    let bindings = SpringBindings::new(design, graph);
    if design
        .applied_loads
        .iter()
        .any(|load| bindings.owner(load.site) != crate::spring::Owner::Missing)
        || design.obligations.iter().any(|o| {
            o.predicate.as_ref().is_some_and(|p| {
                super::drive_joint(design, graph, p.metric, p.span).is_ok_and(|j| j.is_some())
            })
        })
    {
        return true;
    }
    let (_, parents) = crate::assembly::walk_with(design, graph, &pose.pose.coords);
    parents.into_iter().flatten().any(|edge| {
        graph
            .edges
            .get(edge)
            .and_then(|e| design.connectors.get(e.connector))
            .and_then(|c| c.kind.mech_joint())
            .and_then(|j| design.mech_joints.get(j))
            .is_some_and(|j| j.at.is_none())
    })
}

fn same_placements(a: &SolveResult, b: &SolveResult) -> bool {
    a.placements.len() == b.placements.len()
        && a.placements
            .iter()
            .zip(&b.placements)
            .all(|(a, b)| match (a, b) {
                (Some(a), Some(b)) => {
                    a.trans
                        .iter()
                        .zip(b.trans)
                        .all(|(a, b)| (a - b).abs() <= GAP_TOL)
                        && a.rot
                            .iter()
                            .flatten()
                            .zip(b.rot.iter().flatten())
                            .all(|(a, b)| (a - b).abs() <= 1e-9)
                }
                (None, None) => true,
                _ => false,
            })
}

fn measure_stop_planes(
    design: &Design,
    spec: &SpringStop,
    state: &StopState,
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Result<[f64; 2], Diagnostic> {
    let mut offsets = [0.0; 2];
    for (i, ((offset, frame), member)) in offsets
        .iter_mut()
        .zip(state.frames)
        .zip(state.members)
        .enumerate()
    {
        let sign = if i == 0 { -1.0 } else { 1.0 };
        let name = if i == 0 { "support" } else { "hit" };
        let normal = frame.z_axis().map(|z| sign * z);
        let body = members.get(member).copied().flatten();
        let Some((_, _, delta)) = bearing_patch(design, spec, frame, sign, normal, body, backend)?
        else {
            return Err(stop_diagnostic(
                design,
                spec,
                format!("the stop {name} has no finished planar bearing at its locator"),
                "E0838",
            ));
        };
        if !delta.is_finite() {
            return Err(stop_diagnostic(
                design,
                spec,
                "the measured stop plane is non-finite",
                "W0831",
            ));
        }
        if delta.abs() > GAP_TOL {
            return Err(stop_diagnostic(
                design,
                spec,
                format!(
                    "the stop {name} locator misses its finished bearing plane by {:.6} mm",
                    delta.abs()
                ),
                "E0838",
            ));
        }
        *offset = if delta.abs() < 1e-10 {
            0.0
        } else {
            delta * sign
        };
    }
    Ok(offsets)
}

fn bearing_patch(
    design: &Design,
    spec: &SpringStop,
    frame: Transform,
    sign: f64,
    normal: [f64; 3],
    body: Option<Handle>,
    backend: &mut impl GeometryBackend,
) -> Result<Option<(f64, Handle, f64)>, Diagnostic> {
    let unmeasured = |why: String| stop_diagnostic(design, spec, why, "W0831");
    let body = body.ok_or_else(|| unmeasured("a finished stop member is unavailable".into()))?;
    let pad = backend
        .cylinder(PATCH_DIAMETER, PATCH_THICKNESS)
        .map_err(|e| unmeasured(e.message))?;
    let frame_at = if sign < 0.0 {
        frame
    } else {
        frame.compose(&Transform::translation(0.0, 0.0, -PATCH_THICKNESS))
    };
    let pad = mechanism::place(backend, pad, &frame_at).map_err(|e| unmeasured(e.message))?;
    backend
        .planar_bearing(
            pad,
            body,
            frame.trans,
            normal,
            normal,
            SEAT_LINEAR_TOLERANCE,
        )
        .map_err(|e| unmeasured(e.message))
}

fn check_contact(
    design: &Design,
    spec: &SpringStop,
    state: &StopState,
    bodies: [Option<Handle>; 2],
    backend: &mut impl GeometryBackend,
) -> Result<(), Diagnostic> {
    let missing = || {
        stop_diagnostic(
            design,
            spec,
            "the active stop has no overlapping finished bearing at the contact point",
            "E0838",
        )
    };
    let [support, hit] = state.frames;
    let [nx, ny, nz] = support.z_axis();
    let [x, y, z] = hit.trans;
    // The wrench acts at the hit point. Test a common footprint centered
    // there, projected onto the support's measured plane.
    let projected = Transform {
        trans: [x - state.gap * nx, y - state.gap * ny, z - state.gap * nz],
        ..support
    };
    let [a, b] = bodies;
    let Some((_, mask_a, delta_a)) = bearing_patch(
        design,
        spec,
        projected,
        -1.0,
        support.z_axis().map(|z| -z),
        a,
        backend,
    )?
    else {
        return Err(missing());
    };
    let Some((_, mask_b, delta_b)) =
        bearing_patch(design, spec, hit, 1.0, hit.z_axis(), b, backend)?
    else {
        return Err(missing());
    };
    let common = |backend: &mut dyn GeometryBackend, a, b| {
        let measured = backend
            .common_volume(a, b)
            .map_err(|e| stop_diagnostic(design, spec, e.message, "W0831"))?;
        if !measured.is_finite() {
            return Err(stop_diagnostic(
                design,
                spec,
                "the measured stop overlap is non-finite",
                "W0831",
            ));
        }
        Ok(measured)
    };
    if delta_a.abs() > GAP_TOL
        || delta_b.abs() > GAP_TOL
        || common(backend, mask_a, mask_b)? <= PENETRATION_VOLUME
    {
        return Err(missing());
    }
    if let (Some(a), Some(b)) = (a, b) {
        let volume = common(backend, a, b)?;
        if volume > PENETRATION_VOLUME {
            return Err(stop_diagnostic(
                design,
                spec,
                format!("the active stop bodies interpenetrate by {volume:.6} mm³"),
                "E0838",
            ));
        }
    }
    Ok(())
}

pub(crate) fn stop_diagnostic(
    design: &Design,
    spec: &SpringStop,
    message: impl Into<String>,
    code: &'static str,
) -> Diagnostic {
    at_frames(design, spec.span, &[spec.support, spec.hit], message, code)
}

pub(crate) fn location(
    design: &Design,
    graph: &AssemblyGraph,
    message: impl Into<String>,
    code: &'static str,
) -> Diagnostic {
    let span = graph
        .parts
        .first()
        .and_then(|p| design.shapes.get(p.shape.0))
        .map_or(crate::span::Span::new(0, 0), |s| s.span);
    let message = message.into();
    if code.starts_with('W') {
        Diagnostic::warning(message, span).with_code(code)
    } else {
        Diagnostic::error(message, span).with_code(code)
    }
}
