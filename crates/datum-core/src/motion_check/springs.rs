//! Spring certificates on the mechanism sweep's sample and subdivision frontier.

use std::collections::BTreeMap;

use super::{box_gap, certify, interval_travel, Probe, Pt, Sampler, MAX_SAMPLES};
use crate::assembly::{self, AssemblyEdge, AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::{
    member_box, spring_hardware, spring_pairs_traced, SpringHardware, SpringReach,
    SPRING_OVERLAP_EPS,
};
use crate::diag::{Diagnostic, Label, Severity};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::{ConnectorKind, Design, Dof, DofSet, MechKind};
use crate::retention::{self, RetentionReport};
use crate::spring::{
    AxialGap, SpringSiteId, BUCKLING_MARGIN, SEAT_ANGLE_TOLERANCE, SEAT_LINEAR_TOLERANCE,
};
use crate::spring_pose::{self, ElementPose, Envelope, PoseSet};

const RIGID_EPS: f64 = 1e-9;
/// What a measured separation must exceed beyond a certified travel bound to clear an
/// obstacle over an interval (mm).
const CLEAR_MARGIN: f64 = 1e-6;
const POINT: BBox = BBox {
    min: [0.0; 3],
    max: [0.0; 3],
};
const AXIS: BBox = BBox {
    min: [0.0, 0.0, 1.0],
    max: [0.0, 0.0, 1.0],
};

/// Travel extrema for one physical spring. With `certified` set, the bounds
/// cover the whole driver interval. Otherwise they describe the measured
/// samples and any intervals that could already be bounded.
#[derive(Clone, Debug, PartialEq)]
pub struct SpringRange {
    pub site: SpringSiteId,
    pub length: [f64; 2],
    pub force: [f64; 2],
    /// Driver coordinate intervals associated with the lower and upper force bounds.
    /// A point interval identifies an attained extremum.
    pub force_at: [[f64; 2]; 2],
    pub corrected_stress: [f64; 2],
    pub min_bind_margin: f64,
    pub certified: bool,
}

impl SpringRange {
    fn new(p: &ElementPose, length: [f64; 2], force_at: [[f64; 2]; 2]) -> Self {
        let [lo, hi] = length;
        Self {
            site: p.site,
            length,
            force: [p.coil.force(hi).max(0.0), p.coil.force(lo).max(0.0)],
            force_at,
            corrected_stress: [
                p.coil.corrected_stress(hi).max(0.0),
                p.coil.corrected_stress(lo).max(0.0),
            ],
            min_bind_margin: lo - p.coil.min_length(),
            certified: false,
        }
    }

    fn extend(&mut self, other: Self) {
        for (i, (at, other_at)) in self.force_at.iter_mut().zip(other.force_at).enumerate() {
            if (i == 0 && other.force[0] < self.force[0])
                || (i == 1 && other.force[1] > self.force[1])
            {
                *at = other_at;
            }
        }
        self.length = union(self.length, other.length);
        self.force = union(self.force, other.force);
        self.corrected_stress = union(self.corrected_stress, other.corrected_stress);
        self.min_bind_margin = self.min_bind_margin.min(other.min_bind_margin);
    }
}

fn union(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0].min(b[0]), a[1].max(b[1])]
}

pub(super) struct Scene<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    base: &'a SolveResult,
    base_poses: PoseSet,
    nominal_base: PoseSet,
    finished_seats: spring_pose::FinishedSeats,
    members: &'a [Option<Handle>],
    boxes: Vec<Option<BBox>>,
    hardware: Vec<SpringHardware>,
    hardware_boxes: Vec<Option<BBox>>,
    retention: RetentionReport,
    rigid_clusters: Vec<usize>,
    /// Every finished-pose measurement so far, of every sweep (see [`MeasureRecord`]).
    measured: std::cell::RefCell<Vec<MeasureRecord>>,
}

type Sample = (Option<Vec<Option<Transform>>>, SolveResult);
/// A sweep's solved samples by driver-value bits: every member's placement and the
/// springs' poses there.
type SampleMap = BTreeMap<u64, (Vec<Option<Transform>>, PoseSet)>;

/// The most measurements one scene keeps for reuse (a bound on its memory; beyond it a
/// measurement is simply not kept).
const MAX_MEASURE_RECORDS: usize = 64;

/// One finished-pose spring measurement ([`SweepProbe::measure_one`]: the springs'
/// bearings, guides and clearances against every member and fastener) kept for reuse.
///
/// The measurement is a pure function of the finished spring poses, every member's solid
/// (the scene's member at its placement) and every fastener's (its owner's placement); the
/// scene's design, graph and solids are fixed. So a configuration whose finished poses are
/// the same — every field, every number by its bits — and whose placements are the same
/// bits gets the same verdict and diagnostics. A member placed elsewhere does not change
/// them either when the springs' proofs never read its solid: not one they reference, and
/// its box decides every test of it in both configurations ([`SpringReach`]). A second
/// driver that moves only parts far from the springs measures the springs again at the
/// same poses: that is reused, not recomputed.
struct MeasureRecord {
    /// The finished poses' exact identity ([`Self::key`]).
    poses: String,
    placements: Vec<Option<Transform>>,
    reach: SpringReach,
    status: Status,
    diagnostics: Vec<Diagnostic>,
}

impl MeasureRecord {
    /// The finished poses' identity: their full `Debug` form, which prints every field and
    /// every number in its shortest round-trip form (distinct bits, distinct text; `-0.0`
    /// too). `None` when a number is not a number (NaN payloads all print alike): never
    /// reused.
    fn key(poses: &PoseSet) -> Option<String> {
        let key = format!("{poses:?}");
        (!key.contains("NaN")).then_some(key)
    }
}

/// Two placements by their exact bits.
fn same_placement(a: &Option<Transform>, b: &Option<Transform>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(a), Some(b)) => a
            .rot
            .iter()
            .flatten()
            .chain(&a.trans)
            .zip(b.rot.iter().flatten().chain(&b.trans))
            .all(|(x, y)| x.to_bits() == y.to_bits()),
        _ => false,
    }
}

impl<'a> Scene<'a> {
    pub(super) fn new(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        base: &'a SolveResult,
        members: &'a [Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Option<Self> {
        if design.spring_sites.is_empty() {
            return None;
        }
        let nominal = spring_pose::resolve_poses(design, graph, base);
        if nominal.elements.is_empty()
            && nominal.general.is_empty()
            && nominal.diagnostics.is_empty()
        {
            return None;
        }
        let finished_seats =
            spring_pose::FinishedSeats::measure(design, &nominal, members, backend);
        let base_poses = finished_seats.resolve(design, graph, base);
        let boxes = members
            .iter()
            .map(|h| h.and_then(|h| member_box(backend, h)))
            .collect();
        let hardware = spring_hardware(design, graph, base, members, backend);
        let hardware_boxes = hardware
            .iter()
            .map(|h| h.handle.as_ref().ok().and_then(|&h| member_box(backend, h)))
            .collect();
        let retention = if graph.edges.iter().any(|e| {
            design.connectors.get(e.connector).is_some_and(|c| {
                matches!(
                    c.kind,
                    ConnectorKind::Nested
                        | ConnectorKind::Rest { .. }
                        | ConnectorKind::Dovetail { .. }
                )
            })
        }) {
            // Only material present at every screw angle can retain a rigid
            // side throughout the spring stroke, as in the assembly proof.
            let subset =
                (!design.threads.is_empty()).then(|| crate::mechanism::retention_view(design));
            retention::prove_retention(
                subset.as_ref().unwrap_or(design),
                graph,
                base,
                &assembly::loose_parts(design, graph, base),
                backend,
            )
        } else {
            RetentionReport::default()
        };
        Some(Self {
            design,
            graph,
            base,
            base_poses,
            nominal_base: nominal,
            finished_seats,
            members,
            boxes,
            hardware,
            hardware_boxes,
            retention,
            rigid_clusters: retention::bilateral_clusters(design, graph),
            measured: std::cell::RefCell::new(Vec::new()),
        })
    }

    /// A kept measurement that holds for these finished poses (`key`) at `placements`,
    /// `members` the scene's members placed there: its verdict and diagnostics. Every
    /// member placed differently from the kept configuration must be one the springs'
    /// proofs never read, decided by its box there and here ([`SpringReach::decides`]).
    fn reuse_measure(
        &self,
        key: &str,
        placements: &[Option<Transform>],
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Option<(Status, Vec<Diagnostic>)> {
        let records = self.measured.borrow();
        // Each moved member's box here, measured once (as `spring_pairs_traced` measures it).
        let mut boxes: BTreeMap<usize, Option<BBox>> = BTreeMap::new();
        'records: for record in records.iter() {
            if record.poses != key || record.placements.len() != placements.len() {
                continue;
            }
            for (j, (kept, here)) in record.placements.iter().zip(placements).enumerate() {
                if same_placement(kept, here) {
                    continue;
                }
                let reach = &record.reach;
                if !reach.complete || reach.referenced.contains(&j) {
                    continue 'records;
                }
                let here = *boxes.entry(j).or_insert_with(|| {
                    members
                        .get(j)
                        .copied()
                        .flatten()
                        .and_then(|h| member_box(backend, h))
                });
                let kept = reach.boxes.get(j).copied().flatten();
                if !reach.decides(kept) || !reach.decides(here) {
                    continue 'records;
                }
            }
            return Some((record.status, record.diagnostics.clone()));
        }
        None
    }

    fn remember_measure(&self, record: MeasureRecord) {
        let mut records = self.measured.borrow_mut();
        if records.len() < MAX_MEASURE_RECORDS {
            records.push(record);
        }
    }

    pub(super) fn unswept(&self, ranged: &[usize]) -> Vec<Diagnostic> {
        let mut out = self.base_poses.diagnostics.clone();
        if !ranged.iter().any(|&j| self.has_driver(j)) {
            let sides = self.rigid_sides(None, &[]);
            let unswept = self
                .graph
                .edges
                .iter()
                .find(|e| {
                    [e.a, e.b]
                        .iter()
                        .any(|&m| sides.get(m).is_none_or(Option::is_none))
                })
                .and_then(|e| self.design.connectors.get(e.connector));
            if let Some(connector) = unswept {
                out.extend(self.base_poses.general.iter().map(|p| {
                    p.diagnostic(
                        self.design,
                        format!(
                            "spring range may change with unswept {}",
                            connector.kind.name()
                        ),
                        "W0830",
                    )
                    .with_label(Label::new(connector.span, "unswept connector"))
                }));
                out.extend(self.base_poses.elements.iter().map(|p| {
                    p.diagnostic(
                        self.design,
                        format!(
                            "spring range may change with unswept {}",
                            connector.kind.name()
                        ),
                        "W0830",
                    )
                    .with_label(Label::new(connector.span, "unswept connector"))
                }));
            }
        }
        out
    }

    fn has_driver(&self, driver: usize) -> bool {
        self.graph.edges.iter().any(|edge| {
            self.design
                .connectors
                .get(edge.connector)
                .is_some_and(|c| c.kind.mech_joint() == Some(driver))
        })
    }

    pub(super) fn check_sweep(
        &self,
        driver: usize,
        motion: Option<&BoundedMotion>,
        (qs, samples): (&[f64], &[Sample]),
        determined: Option<&[bool]>,
        pose_at: &mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
        backend: &mut impl GeometryBackend,
    ) -> (Vec<SpringRange>, Vec<Diagnostic>) {
        if !self.has_driver(driver) {
            return Default::default();
        }
        let Some(joint) = self.design.mech_joints.get(driver) else {
            return Default::default();
        };
        let mut probe = SweepProbe {
            scene: self,
            driver,
            kind: joint.kind,
            motion,
            determined,
            backend,
            pose_at,
            samples: BTreeMap::new(),
            ranges: BTreeMap::new(),
            diagnostics: Vec::new(),
            pending: BTreeMap::new(),
            measured: [0; 2],
        };
        let pts: Vec<_> = qs
            .iter()
            .zip(samples)
            .map(|(&q, (valid, sol))| {
                let sample = valid
                    .as_ref()
                    .map(|_| self.finished_seats.resolve(self.design, self.graph, sol));
                let pt = point(q, sample.is_some());
                if let Some(poses) = sample {
                    probe.observe(q, &poses, sol);
                    probe
                        .samples
                        .insert(q.to_bits(), (sol.placements.clone(), poses));
                }
                pt
            })
            .collect();

        // A sample may reject a spring even on a passive loop. No inference
        // from the observed poses alone can certify that loop or combined drivers.
        if probe.failed() {
            return probe.finish(false);
        }
        if self.boxes.iter().any(Option::is_none) || self.hardware_boxes.iter().any(Option::is_none)
        {
            if let Some(p) = self.base_poses.elements.first() {
                probe.diagnostics.push(p.diagnostic(
                    self.design,
                    "a finished moving obstacle could not be measured",
                    "W0831",
                ));
            }
            probe.unresolved(
                qs.first().copied().unwrap_or_default(),
                qs.last().copied().unwrap_or_default(),
                "moving geometry is unmeasured",
            );
            return probe.finish(false);
        }
        if let Some((&first, &last)) = pts.first().zip(pts.last()) {
            // Validate the finished coil, seats and obstacles at the ends
            // before using the analytical shape family and interval enclosures.
            let mut witness = [first, last];
            probe.measure(&mut witness);
            if let Some(p) = witness
                .iter()
                .find(|p| !matches!(p.probe, Probe::Clear { .. }))
            {
                if p.probe == Probe::Unmeasured {
                    probe.unresolved(p.q, p.q, "finished spring geometry is unmeasured");
                }
                return probe.finish(false);
            }
        }
        if !self.base_poses.general.is_empty() {
            if joint.kind == MechKind::Pivot {
                if let Some(proven) = probe.torsion_sweep(&pts) {
                    return probe.finish(proven);
                }
            }
            if self.base_poses.elements.is_empty()
                && matches!(joint.kind, MechKind::Rail | MechKind::Slide)
                && pts.iter().all(|p| p.rel.is_some())
            {
                if let [Some(a), Some(m), Some(b)] =
                    [pts.first(), pts.get(pts.len() / 2), pts.last()]
                {
                    if let Some(ranges) = probe
                        .printed_intervals([a, m, b])
                        .or_else(|| probe.disc_interval([a, m, b]).map(|r| vec![r]))
                    {
                        for range in ranges {
                            probe.add_range(range);
                        }
                        return probe.finish(true);
                    }
                }
            }
            if let Some(p) = pts.get(pts.len() / 2) {
                probe.measure(&mut [*p]);
            }
            if !probe.failed() {
                probe.unresolved(qs.first().copied().unwrap_or_default(), qs.last().copied().unwrap_or_default(),
                    "general spring capture or clearance between these poses has no certified travel bound");
            }
            if self.base_poses.elements.is_empty() || probe.failed() {
                return probe.finish(false);
            }
        }
        let unbounded = match &probe.motion {
            None => {
                Some("relative travel of linked, combined or unswept motion has no certified bound")
            }
            Some(motion)
                if self
                    .base_poses
                    .elements
                    .iter()
                    .any(|p| motion.spin_offsets(p).is_none()) =>
            {
                Some("spring seats do not share the axis of the free-spinning slide")
            }
            _ => None,
        };
        if let Some(why) = unbounded {
            if let Some(p) = pts.get(pts.len() / 2) {
                probe.measure(&mut [*p]);
            }
            if !probe.failed() {
                probe.unresolved(
                    qs.first().copied().unwrap_or_default(),
                    qs.last().copied().unwrap_or_default(),
                    why,
                );
            }
            return probe.finish(false);
        }
        // The general sweep owns the interval frontier and depth cap. Limit
        // exact deforming kernel samples to the sweep's existing sample cap.
        let result = certify(&pts, &POINT, [None; 2], MAX_SAMPLES, 0.0, &mut probe);
        let unresolved = result
            .uncertified
            .map(|(a, b, _)| (a, b))
            .or_else(|| result.unmeasured.map(|q| (q, q)));
        if let Some((a, b)) = unresolved.filter(|_| !probe.failed()) {
            if let Some(mut d) = probe.pending.remove(&(a.to_bits(), b.to_bits())) {
                if d.code.as_deref() != Some("W0830") {
                    probe.diagnostics.push(probe.at_driver(d.clone(), a, b));
                    d = d.with_code("W0830");
                    d.message.push_str(". The interval remains uncertified");
                }
                probe.diagnostics.push(probe.at_driver(d, a, b));
            } else {
                probe.unresolved(a, b, "bearing, guide or moving pair could not be bounded");
            }
        }
        probe.finish(result.collision.is_none() && unresolved.is_none())
    }
}

fn point(q: f64, known: bool) -> Pt {
    Pt {
        q,
        rel: known.then_some(Transform::IDENTITY),
        world: [None; 2],
        probe: if known {
            Probe::apart(0.0, None)
        } else {
            Probe::Unmeasured
        },
    }
}

pub(super) struct BoundedMotion {
    sides: Vec<Option<bool>>,
    anchors: [usize; 2],
    free_spin: Option<Transform>,
    /// Members on neither side that the driver cannot move: every path from them to a
    /// member that moves (the other side, a passive member coupled to it) runs through the
    /// ground's rigid side ([`Scene::stationary`]). Each stands at the pose the sweep's model
    /// gives it, the same at every driver value.
    stationary: Vec<bool>,
}

impl BoundedMotion {
    /// An effort bound on a translating driver requires every body to belong
    /// to a rigid group and the guide to constrain roll.
    pub(super) fn translates_all(&self, kind: MechKind) -> bool {
        matches!(kind, MechKind::Rail | MechKind::Slide)
            && self.free_spin.is_none()
            && self.sides.iter().all(Option::is_some)
    }

    pub(super) fn translates_pair(&self, kind: MechKind, a: usize, b: usize) -> bool {
        matches!(kind, MechKind::Rail | MechKind::Slide)
            && self.free_spin.is_none()
            && [a, b]
                .iter()
                .all(|&m| self.sides.get(m).is_some_and(Option::is_some))
    }

    /// An unloaded passive branch attached to just one translating side may
    /// retain its relative configuration throughout the sweep. Its constraints
    /// do no work on the driver. A linkage bridging both sides needs its own
    /// branch proof.
    pub(super) fn translates_loads(
        &self,
        kind: MechKind,
        design: &Design,
        graph: &AssemblyGraph,
    ) -> bool {
        if self.translates_all(kind) {
            return true;
        }
        if !self.translates_pair(kind, self.anchors[0], self.anchors[1])
            || !design.applied_loads.is_empty()
        {
            return false;
        }
        let mut adj = vec![Vec::new(); self.sides.len()];
        for e in &graph.edges {
            if self.sides[e.a].is_none() || self.sides[e.b].is_none() {
                adj[e.a].push(e.b);
                adj[e.b].push(e.a);
            }
        }
        let mut attached = self.sides.clone();
        let mut queue: Vec<_> = (0..attached.len())
            .filter(|&m| attached[m].is_some())
            .collect();
        while let Some(m) = queue.pop() {
            for &next in &adj[m] {
                if attached[next].is_none() {
                    attached[next] = attached[m];
                    queue.push(next);
                } else if attached[next] != attached[m] {
                    return false;
                }
            }
        }
        attached.iter().all(Option::is_some)
    }

    fn crosses(&self, a: usize, b: usize) -> bool {
        self.sides.get(a) != self.sides.get(b)
    }

    fn follows_sides(&self, deltas: &[[Transform; 3]]) -> bool {
        deltas.iter().zip(&self.sides).all(|(delta, side)| {
            side.and_then(|b| self.anchors.get(usize::from(b)))
                .and_then(|&anchor| deltas.get(anchor))
                .is_some_and(|anchor| delta.iter().zip(anchor).all(|(a, b)| same_frame(a, b)))
        })
    }

    fn spin_offsets(&self, pose: &ElementPose) -> Option<[f64; 2]> {
        let Some(axis) = self.free_spin else {
            return Some([0.0; 2]);
        };
        let [a, b] = pose.mount_frames.map(|seat| axis.inverse().compose(&seat));
        // Clocking a compression coil does not change its axial length, force
        // or annular tube. For parallel seats, bound any small eccentricity
        // over a full roll as well. A tilted tube has no stationary bearing
        // plane in the opposite side's frame.
        let parallel = |f: &Transform| {
            let [x, y, _] = f.z_axis();
            x.hypot(y) <= RIGID_EPS
        };
        let [ra, rb] = [a, b].map(|f| f.trans[0].hypot(f.trans[1]));
        (parallel(&a) && parallel(&b) && ra.max(rb) <= SEAT_LINEAR_TOLERANCE).then_some([ra, rb])
    }
}

/// A pinned coordinate is an additional constraint. It does not pin the
/// independent roll of a round slide, or any of a rest's in-plane freedoms.
fn pinned(design: &Design, kind: ConnectorKind) -> bool {
    kind.mech_joint()
        .and_then(|j| design.mech_joints.get(j))
        .is_some_and(|j| {
            j.kind != MechKind::Rest && j.range.map_or(j.at.is_some(), |(lo, hi)| lo == hi)
        })
}

impl Scene<'_> {
    /// The two rigid groups of a sweep of `driver` (`None`: the ground's group alone).
    /// `held[j]`: the sweep prescribes joint `j`'s coordinate at one value at every sample
    /// and between them (it is not the driver, and its `at` or the sweep's override fixes
    /// it — [`super::SweepPlan::held`]); such a joint constrains like a pinned one in this
    /// sweep. A joint moving with the driver is never held: its two members may be on
    /// different sides only through the driver's own motion.
    fn rigid_sides(&self, driver: Option<AssemblyEdge>, held: &[bool]) -> Vec<Option<bool>> {
        let mut sides = vec![None; self.graph.parts.len()];
        if let Some(e) = driver {
            if let Some(a) = sides.get_mut(e.a) {
                *a = Some(false);
            }
            if let Some(b) = sides.get_mut(e.b) {
                *b = Some(true);
            }
        } else if let Some(ground) = sides.first_mut() {
            *ground = Some(false);
        }

        // Reuse the assembly rank check, but count only actual constraints.
        // Intentional freedom belongs in a looseness report, not a rigid side.
        let mut constraints = self.design.clone();
        for c in &mut constraints.connectors {
            let held = c
                .kind
                .mech_joint()
                .is_some_and(|j| held.get(j).copied().unwrap_or(false));
            c.intended_free = if held || pinned(self.design, c.kind) {
                crate::ir::Connector::default_intended_free(c.kind)
            } else {
                DofSet::EMPTY
            };
        }
        let edges: Vec<_> = self
            .graph
            .edges
            .iter()
            .copied()
            .filter(|e| Some(*e) != driver)
            .filter(|e| {
                self.design.connectors.get(e.connector).is_some_and(|c| {
                    c.kind.ride().is_none()
                        && (!matches!(c.kind, ConnectorKind::Rest { .. })
                            || self.rest_proven(e.connector))
                })
            })
            .collect();

        // A part can use the combined constraints of several neighbors only
        // after those neighbors are known to share a rigid frame.
        for _ in 0..sides.len() {
            let mut changed = false;
            for member in 0..sides.len() {
                if sides.get(member).copied().flatten().is_some() {
                    continue;
                }
                for side in [false, true] {
                    let holding: Vec<_> = edges
                        .iter()
                        .filter_map(|&e| {
                            let partner = other_end(e, member)?;
                            (sides.get(partner) == Some(&Some(side))).then_some(e)
                        })
                        .collect();
                    if self.held(&constraints, member, &holding, &sides, side) {
                        if let Some(slot) = sides.get_mut(member) {
                            *slot = Some(side);
                            changed = true;
                        }
                        break;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        sides
    }

    fn held(
        &self,
        constraints: &Design,
        member: usize,
        holding: &[AssemblyEdge],
        sides: &[Option<bool>],
        side: bool,
    ) -> bool {
        if holding.iter().any(|e| {
            constraints
                .connectors
                .get(e.connector)
                .is_some_and(|c| c.removed_dof().union(c.intended_free) == DofSet::ALL)
        }) {
            return true;
        }
        // Contract the holding side to one anchor for the rank query. The
        // moving member keeps its own world frame, so all its constraint
        // rows (including the moment arms of distinct bolts) are unchanged.
        let (Some(anchor), Some(part)) = (self.graph.parts.first(), self.graph.parts.get(member))
        else {
            return false;
        };
        let edges: Vec<_> = holding
            .iter()
            .filter(|e| {
                constraints
                    .connectors
                    .get(e.connector)
                    .is_some_and(|c| assembly::connector_is_located(constraints, c))
            })
            .map(|e| AssemblyEdge {
                a: usize::from(e.a == member),
                b: usize::from(e.b == member),
                connector: e.connector,
            })
            .collect();
        if edges.is_empty() {
            return false;
        }
        let graph = AssemblyGraph {
            parts: vec![*anchor, *part],
            edges,
            ..Default::default()
        };
        let solved = SolveResult {
            placements: vec![Some(Transform::IDENTITY), self.base.placement(member)],
            ..Default::default()
        };
        assembly::loose_parts(constraints, &graph, &solved)
            .loose
            .iter()
            .all(|l| {
                l.reason == assembly::LooseReason::PendingRetention
                    && l.claims.iter().all(|claim| {
                        // Axial slide-off claims are separate from mobility.
                        // A nest needs a real stop locked to the same side.
                        claim.kind == assembly::ClaimKind::Axial
                            || self.retention.results.iter().any(|proof| {
                                proof.member == member
                                    && proof.claim.connector == claim.connector
                                    && proof.claim.kind == claim.kind
                                    && proof.status == Status::Pass
                                    && !proof.blockers.is_empty()
                                    && proof
                                        .blockers
                                        .iter()
                                        .all(|&b| sides.get(b) == Some(&Some(side)))
                            })
                    })
            })
    }

    fn rest_proven(&self, connector: usize) -> bool {
        self.retention
            .rests
            .iter()
            .any(|r| r.connector == connector && r.status == Status::Pass)
    }

    /// `held`: the joints the sweep of `driver` prescribes ([`Self::rigid_sides`]).
    pub(super) fn bounded_motion(&self, driver: usize, held: &[bool]) -> Option<BoundedMotion> {
        let kind = self.design.mech_joints.get(driver)?.kind;
        let mut edges = self.graph.edges.iter().filter(|e| {
            self.design
                .connectors
                .get(e.connector)
                .is_some_and(|c| c.kind.mech_joint() == Some(driver))
        });
        let edge = *edges.next()?;
        if edges.next().is_some() || kind == MechKind::Rest {
            return None;
        }
        let sides = self.rigid_sides(Some(edge), held);
        // Printed bodies can also prove clearance from independently moving
        // obstacles by enclosing the obstacle's entire joint travel.
        let printed_only = self.base_poses.elements.is_empty()
            && self.base_poses.general.iter().all(|p| {
                matches!(
                    p.body,
                    spring_pose::general::Body::Leaf(_)
                        | spring_pose::general::Body::PrintedCoil(_)
                ) && [p.members.a, p.members.b]
                    .iter()
                    .all(|&m| sides.get(m).is_some_and(Option::is_some))
            });
        if sides.first()?.is_none() || (!printed_only && sides.iter().any(Option::is_none)) {
            return None;
        }
        let axis = self.mate_frame(edge)?;
        let stationary = self.stationary(&sides, held);
        let mut motion = BoundedMotion {
            sides,
            anchors: [edge.a, edge.b],
            free_spin: (kind == MechKind::Slide).then_some(axis),
            stationary,
        };
        for &e in &self.graph.edges {
            if e == edge
                || motion.sides.get(e.a)?.is_none()
                || motion.sides.get(e.b)?.is_none()
                || !motion.crosses(e.a, e.b)
            {
                continue;
            }
            // Only admit cross-side constraints that preserve the entire
            // translation analytically. A general passive loop can reverse
            // between witnesses and supplies no certified travel bound.
            if kind.is_angular() {
                return None;
            }
            if self.translation_holds_spin(e, axis)? {
                motion.free_spin = None;
            }
        }
        Some(motion)
    }

    /// Bound a moving obstacle in the frame of a known rigid side. Any one
    /// constraining edge suffices: the other edges of a loop can only restrict
    /// that motion further. Spin uses the full circle about the real joint axis.
    fn passive_clear(
        &self,
        motion: &BoundedMotion,
        member: usize,
        bounds: &BBox,
        deltas: &[[Transform; 3]],
        spring: &BBox,
        frames: &[Transform; 3],
    ) -> bool {
        self.graph.edges.iter().any(|e| {
            let (anchor, moving) = if motion.sides.get(e.a).is_some_and(Option::is_some) {
                (e.a, e.b)
            } else {
                (e.b, e.a)
            };
            if motion.sides.get(anchor).is_none_or(Option::is_none)
                || self.rigid_clusters.get(moving) != self.rigid_clusters.get(member)
            {
                return false;
            }
            let Some(j) = self
                .design
                .connectors
                .get(e.connector)
                .and_then(|c| c.kind.mech_joint())
                .and_then(|j| self.design.mech_joints.get(j))
            else {
                return false;
            };
            let Some(axis) = self.mate_frame(*e) else {
                return false;
            };
            let inv = axis.inverse();
            let mut swept = super::moved_box(bounds, &inv);
            if matches!(j.kind, MechKind::Pivot | MechKind::Slide) {
                let r = swept.min[0]
                    .abs()
                    .max(swept.max[0].abs())
                    .hypot(swept.min[1].abs().max(swept.max[1].abs()));
                swept.min[0..2].fill(-r);
                swept.max[0..2].fill(r);
            }
            match j.kind {
                MechKind::Rail | MechKind::Slide => {
                    // A declared range is itself a travel obligation. Bound
                    // clearance even if this passive guide travels beyond it.
                    swept.min[2] = f64::NEG_INFINITY;
                    swept.max[2] = f64::INFINITY;
                }
                MechKind::Pivot => {}
                MechKind::Rest if self.rest_proven(e.connector) => {
                    // Translation in the contact plane and spin about its normal
                    // preserve the obstacle's height in the support frame.
                    swept.min[..2].fill(f64::NEG_INFINITY);
                    swept.max[..2].fill(f64::INFINITY);
                }
                _ => return false,
            }
            let spring_box = |k: usize| {
                super::moved_box(spring, &inv.compose(&deltas[anchor][k]).compose(&frames[k]))
            };
            super::boxes_apart(
                &swept,
                &super::union_box(&spring_box(0), &spring_box(2)),
                SEAT_LINEAR_TOLERANCE,
            )
        })
    }

    /// The members on neither side of `sides` that stand still in the sweep: only SET DOWN
    /// relative to the ground's side. The ground's side (member `0`'s) is rigid and stands
    /// still; a member every path of whose couplings to the moving side (the other rigid
    /// group) runs through that side has coordinates no loop ties to the driver, so the
    /// sweep's model places it the same at every driver value. The couplings are every
    /// connector of the graph (a ride, a gear, a rest — none filtered), every spring site's
    /// seats and guide, and every spring stop's two ends: a spring or a stop that pushes it
    /// from the moving side reaches it. A seat or a stop end whose owner is ambiguous leaves
    /// nothing stationary. Collisions are not couplings: a moving part that would push the
    /// member collides with it in the sweep's own pair check, which judges that pair at the
    /// same model poses.
    ///
    /// Such a member may still have freedom of its own; only a `rest`'s is left to the
    /// looseness report (a part set down stays where it is set, as the sweep's pair check
    /// places it). Every connector of its group of unreached members must be a `rest` that
    /// touches its support ([`Self::rest_proven`]) or remove every freedom (a joint the
    /// sweep holds, `held`, or that is pinned counts as fixed). A free pivot, slide or rail
    /// leaves the whole group to the bounds of its free travel instead
    /// ([`Self::passive_clear`]): such a joint turns or slides on purpose.
    fn stationary(&self, sides: &[Option<bool>], held: &[bool]) -> Vec<bool> {
        let n = sides.len();
        let none = vec![false; n];
        let Some(Some(ground)) = sides.first().copied() else {
            return none;
        };
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
        let mut link = |a: usize, b: usize| {
            if a < n && b < n && a != b {
                adj[a].push(b);
                adj[b].push(a);
            }
        };
        for e in &self.graph.edges {
            link(e.a, e.b);
        }
        let bindings = crate::spring::SpringBindings::new(self.design, self.graph);
        for site in &self.design.spring_sites {
            match bindings.resolve(site) {
                Ok(Some(m)) => {
                    link(m.a, m.b);
                    if let Some(g) = m.guide {
                        link(m.a, g);
                        link(m.b, g);
                    }
                }
                Ok(None) => {}
                Err(_) => return none,
            }
        }
        for stop in &self.design.spring_stops {
            use crate::spring::Owner;
            match [bindings.owner(stop.support), bindings.owner(stop.hit)] {
                [Owner::Member(a), Owner::Member(b)] => link(a, b),
                [Owner::Ambiguous, _] | [_, Owner::Ambiguous] => return none,
                _ => {}
            }
        }
        // Reached: may move. Start at the moving group, never enter the ground's.
        let mut reached: Vec<bool> = sides.iter().map(|s| *s == Some(!ground)).collect();
        let mut queue: Vec<usize> = (0..n).filter(|&m| reached[m]).collect();
        while let Some(m) = queue.pop() {
            for &next in &adj[m] {
                if !reached[next] && sides[next].is_none() {
                    reached[next] = true;
                    queue.push(next);
                }
            }
        }
        let mut still: Vec<bool> = (0..n).map(|m| sides[m].is_none() && !reached[m]).collect();
        // A connector that leaves an unreached member free on purpose frees its whole group
        // (the unreached members joined to it), never a rigid side.
        let set_down = |connector: usize| {
            self.design.connectors.get(connector).is_some_and(|c| {
                if matches!(c.kind, ConnectorKind::Rest { .. }) {
                    return self.rest_proven(connector);
                }
                let fixed = c
                    .kind
                    .mech_joint()
                    .is_some_and(|j| held.get(j).copied().unwrap_or(false))
                    || pinned(self.design, c.kind);
                let intended = if fixed {
                    crate::ir::Connector::default_intended_free(c.kind)
                } else {
                    DofSet::EMPTY
                };
                c.kind.ride().is_none() && c.removed_dof().union(intended) == DofSet::ALL
            })
        };
        let mut queue: Vec<usize> = self
            .graph
            .edges
            .iter()
            .filter(|e| !set_down(e.connector))
            .flat_map(|e| [e.a, e.b])
            .filter(|&m| still.get(m).copied().unwrap_or(false))
            .collect();
        while let Some(m) = queue.pop() {
            if !std::mem::replace(&mut still[m], false) {
                continue;
            }
            queue.extend(
                self.graph
                    .edges
                    .iter()
                    .filter_map(|&e| other_end(e, m))
                    .filter(|&k| still.get(k).copied().unwrap_or(false)),
            );
        }
        still
    }

    fn mate_frame(&self, edge: AssemblyEdge) -> Option<Transform> {
        let c = self.design.connectors.get(edge.connector)?;
        assembly::world_interface_frame(self.design, self.graph, self.base, c.a, edge.a)
    }

    /// Does this redundant constraint preserve the slide's translation, and
    /// if so does it also forbid roll? Use its frame in the driver's frame.
    fn translation_holds_spin(&self, edge: AssemblyEdge, axis: Transform) -> Option<bool> {
        let c = self.design.connectors.get(edge.connector)?;
        if pinned(self.design, c.kind) {
            return None;
        }
        let relative = axis.inverse().compose(&self.mate_frame(edge)?);
        let [x, y, z] = relative.z_axis();
        match c.kind {
            ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. } if x.hypot(y) <= RIGID_EPS => {
                // A separated parallel axis pins roll just like the second
                // offset fastener in a two-bolt connection.
                Some(
                    c.removed_dof().contains(Dof::Rz)
                        || relative.trans[0].hypot(relative.trans[1]) > RIGID_EPS,
                )
            }
            ConnectorKind::Rest { .. }
                if z.abs() <= RIGID_EPS && self.rest_proven(edge.connector) =>
            {
                // Translation stays in the resting plane. Base contact alone
                // does not prove that the rest keeps touching at every phase.
                Some(false)
            }
            _ => None,
        }
    }
}

fn other_end(edge: AssemblyEdge, member: usize) -> Option<usize> {
    if edge.a == member {
        Some(edge.b)
    } else if edge.b == member {
        Some(edge.a)
    } else {
        None
    }
}

/// A deformable body inside a constant local enclosure, translating over
/// the interval. Work in each spring's frame so two parallel tilted beams
/// with a lateral gap remain separable even when their world boxes overlap.
struct TranslatedSpring {
    local: BBox,
    frames: [Transform; 2],
}

impl TranslatedSpring {
    fn clear_of(&self, other: &Self) -> bool {
        [(self, other), (other, self)].into_iter().any(|(a, b)| {
            let [start, end] = std::array::from_fn(|i| {
                super::moved_box(&b.local, &a.frames[i].inverse().compose(&b.frames[i]))
            });
            super::boxes_apart(
                &a.local,
                &super::union_box(&start, &end),
                SEAT_LINEAR_TOLERANCE,
            )
        })
    }
}

struct SweepProbe<'s, 'd, B> {
    scene: &'s Scene<'d>,
    driver: usize,
    kind: MechKind,
    motion: Option<&'s BoundedMotion>,
    /// Which members the sweep's loops and driver place ([`super::statics`]'s kinematic
    /// branch), when certified: only theirs is a pose the samples bound.
    determined: Option<&'s [bool]>,
    backend: &'s mut B,
    pose_at: &'s mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
    samples: SampleMap,
    ranges: BTreeMap<SpringSiteId, SpringRange>,
    diagnostics: Vec<Diagnostic>,
    pending: BTreeMap<(u64, u64), Diagnostic>,
    /// Finished-pose measurements of this sweep: `[measured, reused]` ([`MeasureRecord`]).
    measured: [usize; 2],
}

/// How a member stands against a translating printed spring's swept box.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Passive {
    /// On a rigid side: judged in that side's frame.
    Side,
    /// Its bound is apart from the spring's sweep.
    Clear,
    /// On no side, and no bound of its travel is apart from the spring's swept box.
    Near,
}

impl<B: GeometryBackend> SweepProbe<'_, '_, B> {
    /// Where each PASSIVE member (on neither rigid side of `motion`: a linkage the driver
    /// moves) goes over the whole sweep, in world coordinates: its box at every sample,
    /// grown by how far any of its points travels across the interval to the next sample —
    /// bounded from the interval's measured midpoint ([`interval_travel`], the bound the
    /// moving pairs are certified with). Only for a member the sweep's loops and driver are
    /// certified to place ([`Self::determined`]); `None` for any other, a member on a side,
    /// or one whose motion the samples do not resolve (an unplaced sample, an unresolved
    /// interval).
    fn passive_enclosures(&mut self, motion: &BoundedMotion) -> Vec<Option<BBox>> {
        let n = self.scene.graph.parts.len();
        let Some(determined) = self.determined else {
            return vec![None; n];
        };
        let local: Vec<Option<BBox>> = (0..n)
            .map(|m| {
                if !motion.sides.get(m).is_some_and(Option::is_none)
                    || !determined.get(m).copied().unwrap_or(false)
                {
                    return None;
                }
                let base = self.scene.base.placement(m)?;
                let world = self.scene.boxes.get(m).copied().flatten()?;
                Some(super::moved_box(&world, &base.inverse()))
            })
            .collect();
        let mut out: Vec<Option<BBox>> = vec![None; n];
        let mut known: Vec<bool> = local.iter().map(Option::is_some).collect();
        let mut qs: Vec<f64> = self.samples.keys().map(|&q| f64::from_bits(q)).collect();
        qs.sort_by(f64::total_cmp);
        if qs.len() < 2 {
            return out;
        }
        for w in qs.windows(2) {
            let (qa, qb) = (w[0], w[1]);
            let mid = (self.pose_at)(0.5 * (qa + qb));
            let (Some((pa, _)), Some((pb, _))) = (
                self.samples.get(&qa.to_bits()),
                self.samples.get(&qb.to_bits()),
            ) else {
                return vec![None; n];
            };
            for m in 0..n {
                let (Some(lb), true) = (local[m], known[m]) else {
                    continue;
                };
                let poses = (
                    pa.get(m).copied().flatten(),
                    mid.as_ref().and_then(|p| p.get(m).copied().flatten()),
                    pb.get(m).copied().flatten(),
                );
                let (Some(a), Some(mm), Some(b)) = poses else {
                    known[m] = false;
                    continue;
                };
                let Some(travel) = interval_travel(&lb, &a, &mm, &b) else {
                    known[m] = false;
                    continue;
                };
                let grown = |x: BBox| BBox {
                    min: x.min.map(|v| v - travel),
                    max: x.max.map(|v| v + travel),
                };
                let here = super::union_box(
                    &grown(super::moved_box(&lb, &a)),
                    &grown(super::moved_box(&lb, &b)),
                );
                out[m] = Some(match out[m] {
                    Some(o) => super::union_box(&o, &here),
                    None => here,
                });
            }
        }
        for m in 0..n {
            if !known[m] {
                out[m] = None;
            }
        }
        out
    }

    fn at_driver(&self, mut diagnostic: Diagnostic, a: f64, b: f64) -> Diagnostic {
        let unit = if self.kind == MechKind::Pivot {
            "rad"
        } else {
            "mm"
        };
        diagnostic.message.push_str(&format!(
            " at driver #{} {a:.6}..{b:.6} {unit}",
            self.driver
        ));
        if let Some(joint) = self.scene.design.mech_joints.get(self.driver) {
            diagnostic = diagnostic.with_label(Label::new(joint.span, "motion driver"));
        }
        diagnostic
    }

    fn unresolved(&mut self, a: f64, b: f64, why: &str) {
        let d = self
            .scene
            .nominal_base
            .general
            .first()
            .map(|p| p.diagnostic(self.scene.design, why, "W0830"))
            .or_else(|| {
                self.scene
                    .nominal_base
                    .elements
                    .first()
                    .map(|p| p.diagnostic(self.scene.design, why, "W0830"))
            });
        if let Some(d) = d {
            self.diagnostics.push(self.at_driver(d, a, b));
        }
    }

    fn failed(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error)
    }

    fn finish(mut self, proven: bool) -> (Vec<SpringRange>, Vec<Diagnostic>) {
        let [measured, reused] = self.measured;
        // Only sweeps that reached the springs' finished poses (a sweep of a joint that
        // drives no spring has nothing to report).
        if crate::ride_assembly::profiling() && measured + reused > 0 {
            eprintln!(
                "[assembly-profile]     springs of joint {}: {} finished poses measured, {reused} reused",
                self.driver, measured
            );
        }
        let certified = proven && self.diagnostics.is_empty();
        for r in self.ranges.values_mut() {
            r.certified = certified;
        }
        (self.ranges.into_values().collect(), self.diagnostics)
    }

    fn add_range(&mut self, r: SpringRange) {
        self.ranges
            .entry(r.site)
            .and_modify(|previous| previous.extend(r.clone()))
            .or_insert(r);
    }

    fn observe(&mut self, q: f64, poses: &PoseSet, solved: &SolveResult) {
        for p in &poses.elements {
            self.add_range(SpringRange::new(p, [p.length(); 2], [[q; 2]; 2]));
        }
        // Keep locator estimates for an unmeasured site. The bearing diagnostic
        // prevents interval certification and these estimates cannot reject a pose.
        if poses.elements.len() < self.scene.nominal_base.elements.len() {
            let nominal = spring_pose::resolve_poses(self.scene.design, self.scene.graph, solved);
            for p in &nominal.elements {
                if !poses.elements.iter().any(|e| e.site == p.site) {
                    self.add_range(SpringRange::new(p, [p.length(); 2], [[q; 2]; 2]));
                }
            }
        }
        if !self.failed() {
            if let Some(d) = poses.diagnostics.first().or_else(|| {
                poses
                    .elements
                    .iter()
                    .find_map(|p| p.proof.diagnostic.as_ref())
            }) {
                self.diagnostics.push(self.at_driver(d.clone(), q, q));
            }
        }
    }

    fn measure_one(&mut self, p: &Pt) -> Probe {
        let Some((placements, poses)) = self.samples.get(&p.q.to_bits()) else {
            return Probe::Unmeasured;
        };
        let mark = self.backend.arena_mark();
        let members: Vec<_> = self
            .scene
            .members
            .iter()
            .enumerate()
            .map(|(i, h)| move_handle(self.backend, self.scene.base, placements, i, (*h)?))
            .collect();
        let hardware: Vec<_> = self
            .scene
            .hardware
            .iter()
            .map(|h| {
                let pose = h.handle.clone().and_then(|handle| {
                    let owner = h.owner.ok_or_else(|| {
                        "fastener envelope has no traced moving frame".to_string()
                    })?;
                    move_handle(self.backend, self.scene.base, placements, owner, handle)
                        .ok_or_else(|| "hardware placement could not be measured".to_string())
                });
                SpringHardware {
                    name: h.name.clone(),
                    connector: h.connector,
                    span: h.span,
                    owner: h.owner,
                    members: h.members,
                    pose: None,
                    handle: pose,
                }
            })
            .collect();
        let mut finished = poses.clone();
        self.scene.finished_seats.finish_general(
            self.scene.design,
            &mut finished,
            &members,
            self.backend,
        );
        // The same finished springs measured before in a configuration that differs only in
        // members their proofs never reach: the same verdict ([`MeasureRecord`]). The
        // backend's memo switch (`DATUM_GEOM_MEMO`) turns the reuse off.
        let memo = self.backend.geom_memo().is_some_and(|m| m.enabled());
        let key = memo.then(|| MeasureRecord::key(&finished)).flatten();
        let reused = key.as_deref().and_then(|key| {
            self.scene
                .reuse_measure(key, placements, &members, self.backend)
        });
        self.measured[usize::from(reused.is_some())] += 1;
        let (status, diagnostics) = match reused {
            Some(known) => known,
            None => {
                let mut reach = SpringReach::default();
                let measured = spring_pairs_traced(
                    self.scene.design,
                    self.scene.graph,
                    placements,
                    &finished,
                    &members,
                    &hardware,
                    self.backend,
                    Some(&mut reach),
                );
                let status = measured.status();
                if let Some(key) = key {
                    self.scene.remember_measure(MeasureRecord {
                        poses: key,
                        placements: placements.clone(),
                        reach,
                        status,
                        diagnostics: measured.diagnostics.clone(),
                    });
                }
                (status, measured.diagnostics)
            }
        };
        let q = p.q;
        for p in &finished.general {
            let value = match p.effort {
                spring_pose::Effort::Force(v) | spring_pose::Effort::Torque(v) => v,
                spring_pose::Effort::GeometryOnly => 0.0,
            };
            self.add_range(SpringRange {
                site: p.site,
                length: [p.length; 2],
                force: [value; 2],
                force_at: [[q; 2]; 2],
                corrected_stress: [p.stress.map_or(0.0, |s| s.0); 2],
                min_bind_margin: 0.0,
                certified: false,
            });
        }
        for d in diagnostics {
            self.diagnostics.push(self.at_driver(d, p.q, p.q));
        }
        if let Err(e) = self.backend.arena_truncate(mark) {
            if let Some(element) = finished.general.first() {
                self.diagnostics
                    .push(element.diagnostic(self.scene.design, e.message, "W0831"));
            } else if let Some(element) = finished.elements.first() {
                self.diagnostics
                    .push(element.diagnostic(self.scene.design, e.message, "W0831"));
            }
            return Probe::Unmeasured;
        }
        match status {
            Status::Pass => Probe::apart(0.0, None),
            Status::Indeterminate => Probe::Unmeasured,
            Status::Fail => Probe::Collide(SPRING_OVERLAP_EPS),
        }
    }

    /// All sites share the same driver interval. Test the moving springs against
    /// one another as well as against rigid parts and hardware. For pure
    /// translations, the union of endpoint boxes encloses the swept local box.
    fn printed_intervals(&mut self, points: [&Pt; 3]) -> Option<Vec<SpringRange>> {
        let mark = self.backend.arena_mark();
        let ranges = (|| {
            let sites = &self.scene.base_poses.general;
            let views = if sites.iter().any(spring_pose::printed::is_leaf) {
                let base = spring_pose::resolve_finished_poses(
                    self.scene.design,
                    self.scene.graph,
                    self.scene.base,
                    self.scene.members,
                    self.backend,
                );
                spring_pose::printed::leaf_views(
                    self.scene.design,
                    &self.scene.base.placements,
                    &base.general,
                    self.scene.members,
                    self.backend,
                )
                .ok()?
            } else {
                Vec::new()
            };
            let mut sweeps = Vec::with_capacity(sites.len());
            let mut ranges = Vec::with_capacity(sites.len());
            for index in 0..sites.len() {
                let (range, sweep) = self.printed_interval(points, index, &views)?;
                if sweeps.iter().any(|other| !sweep.clear_of(other)) {
                    return None;
                }
                ranges.push(range);
                sweeps.push(sweep);
            }
            Some(ranges)
        })();
        self.backend.arena_truncate(mark).ok()?;
        ranges
    }

    /// An anti-rotation guide translates the spring seats. Bound the coil with its
    /// annular envelope, or the leaf by its swept rectangular sections and
    /// crown in each obstacle's frame.
    fn printed_interval(
        &mut self,
        points: [&Pt; 3],
        index: usize,
        views: &[spring_pose::printed::LeafView],
    ) -> Option<(SpringRange, TranslatedSpring)> {
        use spring_pose::general::Body;
        let [first, middle, last] = points;
        let motion = self.motion?;
        if motion.free_spin.is_some() {
            return None;
        }
        let travelled = self.passive_enclosures(motion);
        let samples = [first, middle, last].map(|p| self.samples.get(&p.q.to_bits()));
        let [Some(a), Some(m), Some(b)] = samples else {
            return None;
        };
        let samples = [a, m, b];
        let [a, m, b] = samples.map(|s| s.1.general.get(index));
        let (a, m, b) = (a?, m?, b?);
        if a.site != m.site || a.site != b.site {
            return None;
        }
        let deltas = self.scene.member_deltas(samples.map(|s| s.0.as_slice()))?;
        for (i, side) in motion.sides.iter().enumerate() {
            if let Some(side) = side {
                let anchor = motion.anchors[usize::from(*side)];
                if !deltas[i]
                    .iter()
                    .zip(&deltas[anchor])
                    .all(|(a, b)| same_frame(a, b))
                {
                    return None;
                }
            }
        }
        let [lo_offset, hi_offset] = *self.scene.finished_seats.offsets.get(&a.site)?;
        let lengths = [a, m, b].map(|p| p.length + hi_offset - lo_offset);
        let [lo, hi] = [lengths[0].min(lengths[2]), lengths[0].max(lengths[2])];
        let frames = [a, m, b].map(|p| {
            p.frame
                .compose(&Transform::translation(0.0, 0.0, lo_offset))
        });
        let local = match a.body {
            Body::Leaf(p) => p.leaf.flexible_bounds(),
            Body::PrintedCoil(p) => {
                let r = p.envelope(hi).outer_radius;
                BBox {
                    min: [-r, -r, 0.0],
                    max: [r, r, hi],
                }
            }
            _ => return None,
        };
        let swept = TranslatedSpring {
            local,
            frames: [frames[0], frames[2]],
        };
        // A guide must follow one of the rigid groups for its running
        // clearance to be certified by the translated coil interval.
        if let Body::PrintedCoil(c) = a.body {
            motion.sides.get(c.guide.member)?.as_ref()?;
        }
        // The spring's whole swept region (world): it translates between its end poses.
        let reach = [0, 1, 2]
            .map(|k| super::moved_box(&local, &frames[k]))
            .into_iter()
            .reduce(|a, b| super::union_box(&a, &b))?;
        // A member the driver cannot move ([`BoundedMotion::stationary`]) that the samples
        // place at its build pose: its own box is where it is over the whole sweep.
        let still = |member: usize| {
            motion.stationary.get(member).copied().unwrap_or(false)
                && deltas
                    .get(member)
                    .is_some_and(|d| d.iter().all(|f| same_frame(f, &Transform::IDENTITY)))
        };
        // `went`: where `bounds` really went over the sweep, when that is known. `Near`: on
        // no side and no box clears it; only the obstacle's own solid can
        // ([`passive_swept_clear`]).
        let clear_passive =
            |member: usize, bounds: Option<BBox>, went: Option<BBox>| -> Option<Passive> {
                if motion.sides.get(member)?.is_some() {
                    return Some(Passive::Side);
                }
                let bounds = bounds?;
                if self
                    .scene
                    .passive_clear(motion, member, &bounds, &deltas, &local, &frames)
                {
                    return Some(Passive::Clear);
                }
                let went = went.or_else(|| still(member).then_some(bounds));
                Some(
                    if went.is_some_and(|w| super::boxes_apart(&w, &reach, SEAT_LINEAR_TOLERANCE)) {
                        Passive::Clear
                    } else {
                        Passive::Near
                    },
                )
            };
        // A member's sampled poses, each interval grown by the certified travel between its
        // ends ([`Self::passive_enclosures`]). That encloses the member's own box only: its
        // hardware (a screw head standing out of the plate) has none, so a fastener of a
        // moving member the joint bound cannot clear leaves the interval uncertified.
        let went = |member: usize| travelled.get(member).copied().flatten();
        // Whose motion the samples bound: one standing still, or one the sweep places.
        let placed = |owner: usize| {
            still(owner) || self.determined.is_some_and(|d| d.get(owner) == Some(&true))
        };
        let mark = self.backend.arena_mark();
        let result = (|| {
            let measures = match a.body {
                Body::Leaf(leaf) => {
                    let [s_hi, s_lo] = [leaf.check(lo).ok()?.0, leaf.check(hi).ok()?.0];
                    for (i, &h) in self.scene.members.iter().enumerate() {
                        match clear_passive(i, self.scene.boxes[i], went(i))? {
                            Passive::Clear => continue,
                            Passive::Near => return None,
                            Passive::Side => {}
                        }
                        let body = views
                            .iter()
                            .find(|v| v.member == i)
                            .map(|v| v.rigid)
                            .or(h)?;
                        let d = deltas.get(i)?;
                        let relative = [0, 2].map(|k| d[k].compose(&frames[k]));
                        let pad = i == a.members.b;
                        if !spring_pose::printed::leaf_clear(
                            self.backend,
                            leaf.leaf,
                            [lengths[0], lengths[2]],
                            relative,
                            body,
                            pad,
                        )
                        .ok()?
                        {
                            return None;
                        }
                    }
                    for (hw, bounds) in self.scene.hardware.iter().zip(&self.scene.hardware_boxes) {
                        match clear_passive(hw.owner?, *bounds, None)? {
                            Passive::Clear => continue,
                            Passive::Near => return None,
                            Passive::Side => {}
                        }
                        let d = deltas.get(hw.owner?)?;
                        let relative = [0, 2].map(|k| d[k].compose(&frames[k]));
                        if !spring_pose::printed::leaf_clear(
                            self.backend,
                            leaf.leaf,
                            [lengths[0], lengths[2]],
                            relative,
                            *hw.handle.as_ref().ok()?,
                            false,
                        )
                        .ok()?
                        {
                            return None;
                        }
                    }
                    (
                        [
                            leaf.leaf.force(leaf.material, hi),
                            leaf.leaf.force(leaf.material, lo),
                        ],
                        [s_lo, s_hi],
                        (crate::spring::printed::LEAF_TRAVEL_LIMIT * leaf.leaf.length
                            - leaf.leaf.travel(lo))
                        .min(leaf.leaf.travel(hi)),
                    )
                }
                Body::PrintedCoil(coil) => {
                    if !coaxial(&frames) {
                        return None;
                    }
                    let stress = [
                        coil.coil.limits(coil.fdm, hi).ok()?.0,
                        coil.coil.limits(coil.fdm, lo).ok()?.0,
                    ];
                    let envelope = coil.envelope(hi);
                    // Both seats on one rigid group: the coil keeps its length and moves
                    // rigidly with that group, so an obstacle moving across its axis is
                    // judged against the coil's own tube ([`static_clear`]).
                    let seats = [a.members.a, a.members.b].map(|m| motion.sides.get(m).copied());
                    let rigid_coil = seats[0].is_some_and(|s| s.is_some())
                        && seats[0] == seats[1]
                        && lengths.iter().all(|l| (l - lengths[0]).abs() <= RIGID_EPS);
                    // The coil's swept solid in the world, built once when a passive obstacle
                    // needs it.
                    let mut region: Option<Option<Handle>> = None;
                    let mut region_of = |backend: &mut B| -> Option<Handle> {
                        *region.get_or_insert_with(|| {
                            let (tube, frame) = swept_tube(envelope, lengths, frames)?;
                            tube.build(backend, &frame).ok()
                        })
                    };
                    for (i, &h) in self.scene.members.iter().enumerate() {
                        match clear_passive(i, self.scene.boxes[i], went(i))? {
                            Passive::Clear => continue,
                            Passive::Near => {
                                let (Some(h), Some(bounds)) = (h, self.scene.boxes[i]) else {
                                    return None;
                                };
                                if !placed(i) {
                                    return None;
                                }
                                let region = region_of(self.backend)?;
                                if passive_swept_clear(
                                    self.backend,
                                    (self.scene.base, &self.samples),
                                    &mut *self.pose_at,
                                    (region, reach),
                                    (i, h, bounds),
                                    still(i),
                                ) {
                                    continue;
                                }
                                return None;
                            }
                            Passive::Side => {}
                        }
                        let d = deltas.get(i)?;
                        let relative = std::array::from_fn(|k| d[k].compose(&frames[k]));
                        if !disc_clear(
                            self.backend,
                            envelope,
                            lengths,
                            relative,
                            (h?, self.scene.boxes[i]),
                        ) && !(rigid_coil
                            && static_clear(
                                self.backend,
                                envelope,
                                lengths[0],
                                relative,
                                (h?, self.scene.boxes[i]),
                            ))
                        {
                            return None;
                        }
                        if i == a.members.a || i == a.members.b {
                            let z = if i == a.members.a { [0.0; 3] } else { lengths };
                            let terminals = std::array::from_fn::<_, 3, _>(|k| {
                                relative[k].compose(&Transform::translation(0.0, 0.0, z[k]))
                            });
                            if !terminals.iter().all(|f| same_frame(f, &terminals[0])) {
                                return None;
                            }
                        }
                    }
                    for (hw, bounds) in self.scene.hardware.iter().zip(&self.scene.hardware_boxes) {
                        let owner = hw.owner?;
                        match clear_passive(owner, *bounds, None)? {
                            Passive::Clear => continue,
                            Passive::Near => {
                                // Only a fastener of a member standing still is measured:
                                // one riding a moving passive member has no travelled box
                                // of its own (`a_nut_on_a_passive_rocker_…`).
                                if !still(owner) {
                                    return None;
                                }
                                let handle = *hw.handle.as_ref().ok()?;
                                let region = region_of(self.backend)?;
                                if passive_swept_clear(
                                    self.backend,
                                    (self.scene.base, &self.samples),
                                    &mut *self.pose_at,
                                    (region, reach),
                                    (owner, handle, (*bounds)?),
                                    true,
                                ) {
                                    continue;
                                }
                                return None;
                            }
                            Passive::Side => {}
                        }
                        let handle = *hw.handle.as_ref().ok()?;
                        let d = deltas.get(owner)?;
                        let relative = std::array::from_fn(|k| d[k].compose(&frames[k]));
                        if !disc_clear(self.backend, envelope, lengths, relative, (handle, *bounds))
                            && !(rigid_coil
                                && static_clear(
                                    self.backend,
                                    envelope,
                                    lengths[0],
                                    relative,
                                    (handle, *bounds),
                                ))
                        {
                            return None;
                        }
                    }
                    (
                        [coil.coil.force(hi), coil.coil.force(lo)],
                        stress,
                        lo - coil.coil.min_length(coil.fdm),
                    )
                }
                _ => return None,
            };
            let (force, corrected_stress, min_bind_margin) = measures;
            let force_at = if lengths[0] <= lengths[2] {
                [[last.q; 2], [first.q; 2]]
            } else {
                [[first.q; 2], [last.q; 2]]
            };
            Some(SpringRange {
                site: a.site,
                length: [lo, hi],
                force,
                force_at,
                corrected_stress,
                min_bind_margin,
                certified: false,
            })
        })();
        self.backend.arena_truncate(mark).ok()?;
        result.map(|range| (range, swept))
    }

    fn torsion_sweep(&mut self, pts: &[Pt]) -> Option<bool> {
        use crate::spring::{wire_ends::TorsionSpan, SpringBindings};
        use spring_pose::general::Body;
        let [base] = self.scene.base_poses.general.as_slice() else {
            return None;
        };
        let Body::Torsion { ref pose, .. } = base.body else {
            return None;
        };
        if !self.scene.base_poses.elements.is_empty() {
            return None;
        }
        let motion = self.motion?;
        let site = self.scene.design.spring_sites.get(base.site.0)?;
        if SpringBindings::new(self.scene.design, self.scene.graph)
            .pivot(site)
            .ok()?
            != self.driver
        {
            return None;
        }
        let first = pts.first()?.q;
        let last = pts.last()?.q;
        let q = self.scene.base.coords.get(self.driver)?.first().copied()?;
        let wind0 = pose.wind() - q;
        let mut finished = self.scene.base_poses.clone();
        let mark = self.backend.arena_mark();
        self.scene.finished_seats.finish_general(
            self.scene.design,
            &mut finished,
            self.scene.members,
            self.backend,
        );
        let [base] = finished.general.as_slice() else {
            self.backend.arena_truncate(mark).ok()?;
            return None;
        };
        let axis = TorsionSpan::axis(**pose, base.frame);
        let pivot_axis = base.frames[0].inverse().compose(&axis);
        // An eccentric axle does not give a common stationary annulus.
        let coaxial = pivot_axis.trans[0].hypot(pivot_axis.trans[1]) <= RIGID_EPS
            && pivot_axis.z_axis()[2] >= 1.0 - RIGID_EPS;
        let span = TorsionSpan::new(pose.spec(), [wind0 + first, wind0 + last]).ok();
        let proof = span.as_ref().map(|span| {
            base.torsion_guides(
                self.scene.design,
                self.scene.members,
                span.ends,
                self.backend,
            )
        });
        self.backend.arena_truncate(mark).ok()?;
        if !coaxial {
            return None;
        }
        if let Err(d) = proof? {
            self.diagnostics.push(self.at_driver(d, first, last));
            return Some(false);
        }
        let Body::Torsion { legs, .. } = base.body else {
            return None;
        };
        let obstacles: Vec<_> = self
            .scene
            .members
            .iter()
            .enumerate()
            .map(|(i, h)| (Some(i), *h))
            .chain(
                self.scene
                    .hardware
                    .iter()
                    .map(|h| (h.owner, h.handle.as_ref().ok().copied())),
            )
            .map(|(member, handle)| {
                let side = usize::from(motion.crosses(base.members.a, member?));
                Some((side, *legs.get(side)?, handle?))
            })
            .collect::<Option<_>>()?;
        let mut work = vec![(first, last, 0)];
        let mut unresolved = None;
        for _ in 0..MAX_SAMPLES {
            let Some((lo, hi, depth)) = work.pop() else {
                break;
            };
            let mid = (lo + hi) / 2.0;
            let mark = self.backend.arena_mark();
            let clear = (|| {
                let span = TorsionSpan::new(pose.spec(), [wind0 + lo, wind0 + hi]).ok()?;
                let seats = base
                    .torsion_slot_bodies(self.scene.design, self.scene.members, self.backend)
                    .ok()?;
                if !base.torsion_slots_clear(&span, axis, seats, self.backend) {
                    return Some(false);
                }
                for &(side, marker, obstacle) in &obstacles {
                    let spin = side as f64;
                    if !spring_pose::general::torsion_clear(
                        self.backend,
                        &span,
                        axis,
                        spin,
                        [-spin * (mid - q), 0.0],
                        obstacle,
                        Some((side, marker)),
                    )
                    .ok()?
                    {
                        return Some(false);
                    }
                }
                Some(true)
            })();
            self.backend.arena_truncate(mark).ok()?;
            if clear == Some(true) {
                continue;
            }
            // Only a kernel witness can reject a design. A conservative
            // enclosure touching a wall triggers refinement.
            if depth == 0 || depth >= 8 {
                let mut sample = self.pose(&[mid]);
                self.measure(&mut sample);
                if self.failed() {
                    return Some(false);
                }
            }
            if depth >= 8 || clear.is_none() {
                unresolved = Some((lo, hi));
                break;
            }
            work.extend([(mid, hi, depth + 1), (lo, mid, depth + 1)]);
        }
        if let Some((lo, hi)) = unresolved.or_else(|| work.last().map(|&(lo, hi, _)| (lo, hi))) {
            self.unresolved(
                lo,
                hi,
                "the torsion leg or coil enclosure could not prove capture and clearance",
            );
            return Some(false);
        }
        Some(true)
    }

    /// One direct rail moves two rigid sides affinely. An unslotted disc is a
    /// constant radial annulus, so the endpoint envelopes bound the complete
    /// sweep in each obstacle's relative frame.
    fn disc_interval(&mut self, points: [&Pt; 3]) -> Option<SpringRange> {
        use crate::spring::strip::{LengthUse, StripSpring};
        use spring_pose::general::Body;
        let [first, _, last] = points;
        let motion = self.motion?;
        let [a, m, b] = points.map(|p| self.samples.get(&p.q.to_bits()));
        let samples = [a?, m?, b?];
        let [[a], [m], [b]] = samples.map(|s| s.1.general.as_slice()) else {
            return None;
        };
        let Body::Strip(_, spec @ StripSpring::Disc(_)) = a.body else {
            return None;
        };
        let offsets = self.scene.finished_seats.offsets.get(&a.site)?;
        let frames =
            [a, m, b].map(|p| p.frames[0].compose(&Transform::translation(0.0, 0.0, offsets[0])));
        let lengths = [a, m, b].map(|p| p.length + offsets[1] - offsets[0]);
        let [lo, hi] = [lengths[0].min(lengths[2]), lengths[0].max(lengths[2])];
        let proof = spec.prove([lo, hi], LengthUse::Operating).ok()?;
        proof.check().ok()?;
        let envelope = spec.envelope([lo, hi]).ok()?.tube;
        let deltas = self.scene.member_deltas(samples.map(|s| s.0.as_slice()))?;
        if motion.free_spin.is_some() || !motion.follows_sides(&deltas) || !coaxial(&frames) {
            return None;
        }
        let mark = self.backend.arena_mark();
        let clear = (|| {
            let tol = SEAT_LINEAR_TOLERANCE;
            for (i, &h) in self.scene.members.iter().enumerate() {
                let body = h?;
                let delta = deltas.get(i)?;
                let relative = std::array::from_fn(|k| delta[k].compose(&frames[k]));
                if !disc_clear(
                    self.backend,
                    envelope,
                    lengths,
                    relative,
                    (body, self.scene.boxes[i]),
                ) {
                    return None;
                }
                let radius = if i == a.members.a {
                    envelope.outer_radius
                } else if i == a.members.b {
                    envelope.inner_radius
                } else {
                    continue;
                };
                let z = if i == a.members.a { [-tol; 3] } else { lengths };
                let backing: [Transform; 3] = std::array::from_fn(|k| {
                    relative[k].compose(&Transform::translation(0.0, 0.0, z[k]))
                });
                if !backing.iter().all(|f| same_frame(f, &backing[0])) {
                    return None;
                }
                let band = Envelope {
                    inner_radius: radius - tol,
                    outer_radius: radius + tol,
                    length: tol,
                };
                let witness = band.build(self.backend, &backing[0]).ok()?;
                let [volume, covered] = [
                    self.backend.volume(witness).ok()?,
                    self.backend.common_volume(witness, body).ok()?,
                ];
                if !volume.is_finite()
                    || !covered.is_finite()
                    || volume <= 0.0
                    || covered < volume - SPRING_OVERLAP_EPS
                {
                    return None;
                }
            }
            for (hw, bounds) in self.scene.hardware.iter().zip(&self.scene.hardware_boxes) {
                let delta = deltas.get(hw.owner?)?;
                let relative = std::array::from_fn(|k| delta[k].compose(&frames[k]));
                if !disc_clear(
                    self.backend,
                    envelope,
                    lengths,
                    relative,
                    (*hw.handle.as_ref().ok()?, *bounds),
                ) {
                    return None;
                }
            }
            Some(())
        })();
        self.backend.arena_truncate(mark).ok()?;
        clear?;
        let force_at = if lengths[0] <= lengths[2] {
            [[last.q; 2], [first.q; 2]]
        } else {
            [[first.q; 2], [last.q; 2]]
        };
        Some(SpringRange {
            site: a.site,
            length: [lo, hi],
            force: proof.force,
            force_at,
            corrected_stress: [0.0, proof.stress_limit - proof.stress_margin()],
            min_bind_margin: proof.travel_margin,
            certified: false,
        })
    }

    fn interval(&mut self, points: [&Pt; 3]) -> Option<bool> {
        let [a, m, b] = points;
        let motion = self.motion?;
        if self.kind == MechKind::Pivot && b.q - a.q > std::f64::consts::PI {
            return Some(false);
        }
        let samples = [
            self.samples.get(&a.q.to_bits())?,
            self.samples.get(&m.q.to_bits())?,
            self.samples.get(&b.q.to_bits())?,
        ];
        let pl = samples.map(|s| s.0.as_slice());
        let marks = self.backend.arena_mark();
        let outcome =
            self.scene
                .interval(self.backend, samples.map(|s| &s.1), pl, self.kind, motion);
        if let Err(e) = self.backend.arena_truncate(marks) {
            if let Some(pose) = self.scene.base_poses.elements.first() {
                self.diagnostics
                    .push(pose.diagnostic(self.scene.design, e.message, "W0831"));
            }
            return Some(false);
        }
        match outcome? {
            Ok(bounds) => {
                let ranges: Vec<_> = bounds
                    .into_iter()
                    .map(|(p, lengths)| {
                        let at = |length| {
                            [(a.q, &samples[0].1), (b.q, &samples[2].1)]
                                .into_iter()
                                .find_map(|(q, set)| {
                                    set.elements
                                        .iter()
                                        .any(|e| e.site == p.site && e.length() == length)
                                        .then_some([q; 2])
                                })
                                .unwrap_or([a.q, b.q])
                        };
                        SpringRange::new(&p, lengths, [at(lengths[1]), at(lengths[0])])
                    })
                    .collect();
                for range in ranges {
                    self.add_range(range);
                }
                Some(true)
            }
            Err(d) => {
                if d.severity == Severity::Error {
                    self.diagnostics.push(self.at_driver(d, a.q, b.q));
                } else {
                    self.pending.insert((a.q.to_bits(), b.q.to_bits()), d);
                }
                Some(false)
            }
        }
    }
}

impl<B: GeometryBackend> Sampler for SweepProbe<'_, '_, B> {
    fn pose(&mut self, qs: &[f64]) -> Vec<Pt> {
        qs.iter()
            .map(|&q| {
                let key = q.to_bits();
                if let std::collections::btree_map::Entry::Vacant(slot) = self.samples.entry(key) {
                    let Some(placements) = (self.pose_at)(q) else {
                        return point(q, false);
                    };
                    let mut solved = SolveResult {
                        placements,
                        ..Default::default()
                    };
                    if self.kind == MechKind::Pivot {
                        // A torsion witness needs the signed (unwrapped) driver value.
                        // A placement alone would use the pivot's build coordinate.
                        solved
                            .coords
                            .resize(self.scene.design.mech_joints.len(), Vec::new());
                        if let Some(coord) = solved.coords.get_mut(self.driver) {
                            coord.push(q);
                        }
                    }
                    let poses = self.scene.finished_seats.resolve(
                        self.scene.design,
                        self.scene.graph,
                        &solved,
                    );
                    slot.insert((solved.placements.clone(), poses.clone()));
                    self.observe(q, &poses, &solved);
                }
                point(q, true)
            })
            .collect()
    }

    fn measure(&mut self, pts: &mut [Pt]) {
        for p in pts {
            p.probe = if self.failed() {
                Probe::Collide(SPRING_OVERLAP_EPS)
            } else {
                self.measure_one(p)
            };
        }
    }

    fn near_area(&mut self, _p: &Pt, _reach: f64) -> Option<f64> {
        None
    }

    fn bounded_interval(&mut self, a: &Pt, m: &Pt, b: &Pt) -> Option<bool> {
        // Even a missing sample must use the deforming proof path.
        Some(!self.failed() && self.interval([a, m, b]).unwrap_or(false))
    }
}

/// The tube `tube` sweeps through when its frame moves along its own axis through the
/// coaxial `frames` with `lengths`: the tube from the lowest start to the highest end, and
/// its frame. `None` when the frames are not coaxial.
fn swept_tube(
    mut tube: Envelope,
    lengths: [f64; 3],
    frames: [Transform; 3],
) -> Option<(Envelope, Transform)> {
    if !coaxial(&frames) {
        return None;
    }
    let base = frames[0];
    let shifts = frames.map(|f| base.inverse().apply(f.trans)[2]);
    let low = shifts.into_iter().fold(f64::INFINITY, f64::min);
    let high = shifts
        .into_iter()
        .zip(lengths)
        .map(|(z, l)| z + l)
        .fold(f64::NEG_INFINITY, f64::max);
    tube.length = high - low;
    Some((tube, base.compose(&Transform::translation(0.0, 0.0, low))))
}

/// `obstacle_box`: the obstacle's box, when known — a tube whose own box is apart from it
/// shares no volume with it, so the kernel would measure `0`: clear without the boolean.
fn disc_clear(
    backend: &mut impl GeometryBackend,
    tube: Envelope,
    lengths: [f64; 3],
    frames: [Transform; 3],
    (obstacle, obstacle_box): (Handle, Option<BBox>),
) -> bool {
    let Some((tube, frame)) = swept_tube(tube, lengths, frames) else {
        return false;
    };
    if let Some(b) = obstacle_box {
        let reach = tube.bounds(&frame);
        if tube.length.is_finite() && super::boxes_apart(&reach, &b, SEAT_LINEAR_TOLERANCE) {
            return true;
        }
    }
    let Ok(bound) = tube.build(backend, &frame) else {
        return false;
    };
    backend
        .common_volume(bound, obstacle)
        .is_ok_and(|v| (0.0..=SPRING_OVERLAP_EPS).contains(&v))
}

/// A coil that keeps its `length` and moves rigidly through the poses `frames` (its frame
/// in the obstacle's, at an interval's start, middle and end) against an obstacle that
/// crosses its axis. No point of the tube moves farther relative to the obstacle than the
/// interval's certified travel ([`interval_travel`], the bound the moving pairs are
/// certified with), so an obstacle whose SEPARATION from the tube at an end pose exceeds
/// that travel shares no volume with the coil anywhere in the interval. Its box gap is
/// tried first (a lower bound on the separation).
fn static_clear(
    backend: &mut impl GeometryBackend,
    tube: Envelope,
    length: f64,
    frames: [Transform; 3],
    (obstacle, obstacle_box): (Handle, Option<BBox>),
) -> bool {
    let tube = Envelope { length, ..tube };
    let [a, m, b] = frames;
    let Some(travel) = interval_travel(&tube.bounds(&Transform::IDENTITY), &a, &m, &b) else {
        return false;
    };
    let margin = travel + CLEAR_MARGIN;
    if !margin.is_finite() {
        return false;
    }
    if obstacle_box.is_some_and(|o| [a, b].iter().any(|f| box_gap(&tube.bounds(f), &o) > margin)) {
        return true;
    }
    [a, b].iter().any(|f| {
        tube.build(backend, f)
            .and_then(|h| backend.separation_exceeds(h, obstacle, margin))
            .unwrap_or(false)
    })
}

/// Whether a passive obstacle stays clear of a printed spring's swept solid `region` (its
/// world box `reach`) over the whole sweep: `handle`, at its build pose with world box
/// `bounds`, moves with member `owner`. A `still` owner stands at its build pose throughout,
/// so a positive separation clears it. Otherwise the sweep's samples place the owner (its
/// motion is certified, [`SweepProbe::determined`]), and between every two samples no
/// point of it travels farther than [`interval_travel`] of its box from the interval's
/// measured midpoint — the bound [`SweepProbe::passive_enclosures`] grows its boxes by. An
/// interval whose grown boxes are apart from `reach` is clear; any other is clear when the
/// obstacle's separation from `region` at one of its ends exceeds that travel.
fn passive_swept_clear<B: GeometryBackend>(
    backend: &mut B,
    (base, samples): (&SolveResult, &SampleMap),
    pose_at: &mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
    (region, reach): (Handle, BBox),
    (owner, handle, bounds): (usize, Handle, BBox),
    still: bool,
) -> bool {
    if still {
        return backend
            .separation_exceeds(region, handle, CLEAR_MARGIN)
            .unwrap_or(false);
    }
    let Some(base_pose) = base.placement(owner) else {
        return false;
    };
    let local = super::moved_box(&bounds, &base_pose.inverse());
    let mut qs: Vec<f64> = samples.keys().map(|&q| f64::from_bits(q)).collect();
    qs.sort_by(f64::total_cmp);
    if qs.len() < 2 {
        return false;
    }
    // The obstacle's separation from the region at each sample, measured once.
    let mut separations: BTreeMap<u64, f64> = BTreeMap::new();
    for w in qs.windows(2) {
        let (qa, qb) = (w[0], w[1]);
        let at = |q: f64| {
            samples
                .get(&q.to_bits())
                .and_then(|(pl, _)| pl.get(owner).copied().flatten())
        };
        let mid = pose_at(0.5 * (qa + qb)).and_then(|pl| pl.get(owner).copied().flatten());
        let (Some(pa), Some(pm), Some(pb)) = (at(qa), mid, at(qb)) else {
            return false;
        };
        let Some(travel) = interval_travel(&local, &pa, &pm, &pb) else {
            return false;
        };
        let grown = |x: BBox| BBox {
            min: x.min.map(|v| v - travel),
            max: x.max.map(|v| v + travel),
        };
        let swept = super::union_box(
            &grown(super::moved_box(&local, &pa)),
            &grown(super::moved_box(&local, &pb)),
        );
        if super::boxes_apart(&swept, &reach, SEAT_LINEAR_TOLERANCE) {
            continue;
        }
        let mut clear_at = |q: f64, pose: Transform| {
            let separation = *separations.entry(q.to_bits()).or_insert_with(|| {
                let moved = pose.compose(&base_pose.inverse());
                crate::mechanism::place(backend, handle, &moved)
                    .and_then(|placed| backend.separation(region, placed))
                    .ok()
                    .filter(|d| d.is_finite())
                    .unwrap_or(f64::NEG_INFINITY)
            });
            separation > travel + CLEAR_MARGIN
        };
        if !clear_at(qa, pa) && !clear_at(qb, pb) {
            return false;
        }
    }
    true
}

fn move_handle(
    backend: &mut impl GeometryBackend,
    base: &SolveResult,
    pl: &[Option<Transform>],
    i: usize,
    h: Handle,
) -> Option<Handle> {
    let base = base.placement(i)?;
    let delta = pl.get(i).copied().flatten()?.compose(&base.inverse());
    crate::mechanism::place(backend, h, &delta).ok()
}

fn axis_of(a: &Transform, b: &Transform) -> bool {
    let relative = a.inverse().compose(b);
    let [x, y, z] = relative.z_axis();
    x.hypot(y) <= RIGID_EPS && z > 0.0 && relative.trans[0].hypot(relative.trans[1]) <= RIGID_EPS
}

fn coaxial(poses: &[Transform; 3]) -> bool {
    let [a, m, b] = poses;
    axis_of(a, m) && axis_of(a, b)
}

fn relative_seat(p: &ElementPose) -> Transform {
    p.mount_frames[0].inverse().compose(&p.mount_frames[1])
}

fn length_range(
    poses: [&ElementPose; 3],
    kind: MechKind,
    spin_lateral: f64,
) -> Option<([f64; 2], bool)> {
    let [a, _, b] = poses;
    let [ra, rm, rb] = poses.map(relative_seat);
    let [x, y, z] = poses.map(|p| {
        let spring_pose::Deformation::Axial { gap, .. } = p.deformation;
        gap
    });
    let bound = interval_travel(&POINT, &ra, &rm, &rb)?;
    let linear = kind != MechKind::Pivot || bound <= RIGID_EPS;
    let axis_travel = if kind == MechKind::Pivot {
        let [a, m, b] = [ra, rm, rb].map(|r| Transform {
            trans: [0.0; 3],
            ..r
        });
        interval_travel(&AXIS, &a, &m, &b)?
    } else {
        0.0
    };
    let extent = if kind == MechKind::Pivot { bound } else { 0.0 };
    let lengths = [
        x.length.min(z.length) - extent,
        x.length.max(z.length) + extent,
    ];
    let lateral = x.lateral.max(y.lateral).max(z.lateral).max(spin_lateral) + extent;
    let tilt = x.tilt.max(y.tilt).max(z.tilt) + axis_travel;
    let gap = AxialGap {
        length: lengths[0],
        lateral,
        tilt,
    };
    let coil = a.coil;
    if gap.lateral > SEAT_LINEAR_TOLERANCE
        || gap.tilt > SEAT_ANGLE_TOLERANCE
        || lengths[0] < coil.min_length()
        || lengths[1] > coil.max_operating_length()
        || coil.corrected_stress(lengths[0]) > coil.operating_stress_limit()
    {
        return None;
    }
    if coil
        .critical_deflection()
        .is_some_and(|c| c <= BUCKLING_MARGIN * (coil.free_length() - lengths[0]))
        && b.guide
            .is_none_or(|g| g.spec.max_play > coil.guided_play_limit())
    {
        return None;
    }
    // Linear axial projection is exact for a direct slide; a near-invariant
    // pivot still uses its tiny origin-travel bound for clearance.
    Some((lengths, linear))
}

type Bounds = Vec<(ElementPose, [f64; 2])>;

struct IntervalElement<'a> {
    poses: [&'a ElementPose; 3],
    lengths: [f64; 2],
    linear: bool,
    env: Envelope,
    spin_reach: f64,
}

impl Scene<'_> {
    fn interval(
        &self,
        backend: &mut impl GeometryBackend,
        sets: [&PoseSet; 3],
        placements: [&[Option<Transform>]; 3],
        kind: MechKind,
        motion: &BoundedMotion,
    ) -> Option<Result<Bounds, Diagnostic>> {
        let [a, m, b] = sets;
        if [m, b].iter().any(|s| s.elements.len() != a.elements.len()) {
            return None;
        }
        let deltas = self.member_deltas(placements)?;
        if !motion.follows_sides(&deltas) {
            return None;
        }
        let mut elements = Vec::new();
        for ((a, m), b) in a.elements.iter().zip(&m.elements).zip(&b.elements) {
            let unknown = |why| Some(Err(a.diagnostic(self.design, why, "W0830")));
            let poses = [a, m, b];
            let Some([ra, rb]) = motion.spin_offsets(a) else {
                return unknown("spring seats do not share the axis of the free-spinning slide");
            };
            let spin_lateral = if motion.crosses(a.members.a, a.members.b) {
                ra + rb
            } else {
                0.0
            };
            let Some((lengths, linear)) = length_range(poses, kind, spin_lateral) else {
                return unknown("the length, alignment or operating margin straddles a limit");
            };
            let mut env = Envelope {
                length: lengths[1],
                ..a.envelope
            };
            if let Some(guide) = a.guide {
                let h = self.members.get(guide.member).copied().flatten()?;
                let frames = deltas.get(guide.member)?;
                let guide_relative = poses.map(|s| {
                    s.guide
                        .map(|g| s.mount_frames[0].inverse().compose(&g.frame))
                });
                let [Some(g0), Some(gm), Some(g1)] = guide_relative else {
                    return None;
                };
                let guide_rolls = motion.free_spin.is_some_and(|axis| {
                    if !motion.crosses(a.members.a, guide.member) {
                        return false;
                    }
                    let g = axis.inverse().compose(&guide.frame);
                    ra > RIGID_EPS
                        || g.trans[0].hypot(g.trans[1]) > RIGID_EPS
                        || g.z_axis()[0].hypot(g.z_axis()[1]) > RIGID_EPS
                });
                if guide_rolls
                    || !coaxial(&[g0, gm, g1])
                    || !linear
                    || (kind == MechKind::Pivot && (!same_frame(&g0, &gm) || !same_frame(&g0, &g1)))
                {
                    return unknown(
                        "the moving guide's axis and working span could not be bounded",
                    );
                }
                // For these direct slides/coaxial turns the guide has a fixed
                // coaxial cylinder geometry. Axial coverage extremes are at the ends.
                for (pose, delta) in [(a, frames[0]), (b, frames[2])] {
                    let guide = pose.guide?;
                    let Ok(member) = crate::mechanism::place(backend, h, &delta.inverse()) else {
                        return unknown("the finished guide could not be placed for measurement");
                    };
                    let mut handles = vec![None; self.graph.parts.len()];
                    if let Some(slot) = handles.get_mut(guide.member) {
                        *slot = Some(member);
                    }
                    let fit = match spring_pose::measure_guide(
                        self.design,
                        pose,
                        guide,
                        &handles,
                        backend,
                    ) {
                        Ok(fit) => fit,
                        Err(d) => return Some(Err(d)),
                    };
                    let guided = fit.guided_envelope(pose, guide);
                    env.inner_radius = env.inner_radius.min(guided.inner_radius);
                    env.outer_radius = env.outer_radius.max(guided.outer_radius);
                }
            }
            elements.push(IntervalElement {
                poses,
                lengths,
                linear,
                env,
                spin_reach: 2.0 * ra,
            });
        }
        for (i, element) in elements.iter().enumerate() {
            let p = element.poses[0];
            let unknown = |why: String| Some(Err(p.diagnostic(self.design, why, "W0830")));
            let coil_frames = element.poses.map(|p| p.mount_frames[0]);
            let spin_reach = |member| {
                if motion.crosses(p.members.a, member) {
                    element.spin_reach
                } else {
                    0.0
                }
            };
            for (j, ((handle, bbox), delta)) in self
                .members
                .iter()
                .zip(&self.boxes)
                .zip(&deltas)
                .enumerate()
            {
                let (Some(h), Some(bbox)) = (*handle, *bbox) else {
                    return None;
                };
                let frames = std::array::from_fn(|i| delta[i].compose(&coil_frames[i]));
                if !clear_of(backend, element, frames, h, bbox, spin_reach(j)) {
                    return unknown(format!(
                        "clearance against member #{j} could not be bounded"
                    ));
                }
                if let Some(patch) = element.poses[0].contacts.iter().position(|p| p.member == j) {
                    let terminal = std::array::from_fn(|i| {
                        delta[i].compose(&element.poses[i].contacts[patch].frame)
                    });
                    if !covers_ground_band(backend, h, terminal, element, patch, spin_reach(j)) {
                        return unknown(format!(
                            "continuous bearing on seat member #{j} could not be proven"
                        ));
                    }
                }
            }
            for (h, bbox) in self.hardware.iter().zip(&self.hardware_boxes) {
                let (Ok(handle), Some(bbox), Some(owner)) = (&h.handle, *bbox, h.owner) else {
                    return unknown(format!("the path of hardware `{}` is unmeasured", h.name));
                };
                let delta = deltas.get(owner)?;
                let frames = std::array::from_fn(|i| delta[i].compose(&coil_frames[i]));
                if !clear_of(backend, element, frames, *handle, bbox, spin_reach(owner)) {
                    return unknown(format!(
                        "clearance against hardware `{}` could not be bounded",
                        h.name
                    ));
                }
            }
            for other in elements.iter().skip(i + 1) {
                let frames = std::array::from_fn(|i| {
                    other.poses[i].mount_frames[0]
                        .inverse()
                        .compose(&coil_frames[i])
                });
                let name = other.poses[0].site.0;
                let Ok(tube) = other.env.build(backend, &Transform::IDENTITY) else {
                    return unknown(format!("could not build the envelope of spring #{name}"));
                };
                if !clear_of(
                    backend,
                    element,
                    frames,
                    tube,
                    other.env.bounds(&Transform::IDENTITY),
                    spin_reach(other.poses[0].members.a),
                ) {
                    return unknown(format!(
                        "clearance against spring #{name} could not be bounded"
                    ));
                }
            }
        }
        Some(Ok(elements
            .into_iter()
            .map(|e| (e.poses[0].clone(), e.lengths))
            .collect()))
    }

    fn member_deltas(&self, placements: [&[Option<Transform>]; 3]) -> Option<Vec<[Transform; 3]>> {
        (0..self.graph.parts.len())
            .map(|i| {
                let base = self.base.placement(i)?;
                let [Some(a), Some(m), Some(b)] = placements.map(|pl| pl.get(i).copied().flatten())
                else {
                    return None;
                };
                Some([a, m, b].map(|p| base.compose(&p.inverse())))
            })
            .collect()
    }
}

// The spring's support can be certified when the same fixed annular region
// contains the full terminal pad in the seat frame at every pose. The exact
// pad is still measured at witnesses. The union of the verified plane masks
// is compared to the whole annular slab, so duplicate faces cannot fill a hole.
fn covers_ground_band(
    backend: &mut impl GeometryBackend,
    seat: Handle,
    frames: [Transform; 3],
    spring: &IntervalElement<'_>,
    end: usize,
    spin_reach: f64,
) -> bool {
    let [a, m, b] = frames;
    if !coaxial(&frames)
        || [m, b]
            .iter()
            .any(|p| norm(a.inverse().apply(p.trans)) > RIGID_EPS)
    {
        return false;
    }
    let direction = if end == 0 { -1.0 } else { 1.0 };
    let normal = a.z_axis().map(|x| x * direction);
    let tol = SEAT_LINEAR_TOLERANCE;
    // Bearing uses the nominal, end-ground wire footprint with stock radial
    // bounds. Bow is allowed in the active span and does not move a seated pad.
    let mut env = inflate_radially(spring.poses[0].envelope, spin_reach);
    env.length = 2.0 * tol;
    let prism_tf = a.compose(&Transform::translation(0.0, 0.0, -tol));
    let pad_tf = a.compose(&Transform::translation(
        0.0,
        0.0,
        if end == 0 { 0.0 } else { -env.length },
    ));
    let Ok(pad) = env.build(backend, &pad_tf) else {
        return false;
    };
    let Ok(Some((_, mask))) =
        spring_pose::seated_bearing(backend, pad, seat, a.trans, normal, normal)
    else {
        return false;
    };
    let Ok(slab) = env.build(backend, &prism_tf) else {
        return false;
    };
    let required =
        std::f64::consts::PI * (env.outer_radius.powi(2) - env.inner_radius.powi(2)) * env.length;
    backend
        .common_volume(slab, mask)
        .is_ok_and(|v| v.is_finite() && v >= required - SPRING_OVERLAP_EPS)
}

fn clear_of(
    backend: &mut impl GeometryBackend,
    spring: &IntervalElement<'_>,
    poses: [Transform; 3],
    obstacle: Handle,
    bbox: BBox,
    spin_reach: f64,
) -> bool {
    let [a, m, b] = poses;
    let env = inflate_radially(spring.env, spin_reach);
    let body = env.bounds(&Transform::IDENTITY);
    let x = box_gap(&env.bounds(&a), &bbox);
    let y = box_gap(&env.bounds(&b), &bbox);
    if interval_travel(&body, &a, &m, &b).is_some_and(|travel| x + y > travel + 1e-6) {
        return true;
    }
    if !coaxial(&poses) {
        return false;
    }
    // Both axial boundaries of the tube move affinely for a direct slide.
    // Test the union in the obstacle's own frame, so the closed end on its
    // seat does not spuriously cross that seat as the gap changes.
    let shifts = [
        0.0,
        a.inverse().apply(m.trans)[2],
        a.inverse().apply(b.trans)[2],
    ];
    let low = shifts.into_iter().fold(f64::INFINITY, f64::min);
    let high = if spring.linear {
        shifts
            .into_iter()
            .zip(spring.poses)
            .map(|(s, p)| s + p.length())
            .fold(f64::NEG_INFINITY, f64::max)
            + (env.length
                - spring
                    .poses
                    .iter()
                    .map(|p| p.length())
                    .fold(f64::NEG_INFINITY, f64::max))
            .max(0.0)
    } else {
        env.length + shifts.into_iter().fold(f64::NEG_INFINITY, f64::max)
    };
    let tube = Envelope {
        length: high - low,
        ..env
    };
    let tf = a.compose(&Transform::translation(0.0, 0.0, low));
    tube.build(backend, &tf)
        .and_then(|h| backend.common_volume(h, obstacle))
        .is_ok_and(|overlap| overlap.is_finite() && (0.0..=SPRING_OVERLAP_EPS).contains(&overlap))
}

fn inflate_radially(env: Envelope, reach: f64) -> Envelope {
    Envelope {
        inner_radius: (env.inner_radius - reach).max(0.0),
        outer_radius: env.outer_radius + reach,
        ..env
    }
}

fn norm(v: [f64; 3]) -> f64 {
    v[0].hypot(v[1]).hypot(v[2])
}

fn same_frame(a: &Transform, b: &Transform) -> bool {
    let delta = a.inverse().compose(b);
    norm(delta.trans) <= RIGID_EPS
        && delta
            .rot
            .iter()
            .flatten()
            .zip(Transform::IDENTITY.rot.into_iter().flatten())
            .all(|(a, b)| (a - b).abs() <= RIGID_EPS)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn swept_spring_boxes_follow_a_tilted_pair_and_detect_crossing_paths() {
        let local = BBox {
            min: [0.0, -1.0, -1.0],
            max: [45.0, 1.0, 1.0],
        };
        let rotation = Transform::rotation(0.0, 0.0, 1.0, std::f64::consts::FRAC_PI_4).unwrap();
        let at = |y, z| rotation.compose(&Transform::translation(0.0, y, z));
        let leaf = TranslatedSpring {
            local,
            frames: [at(0.0, 0.0), at(0.0, 10.0)],
        };
        let parallel = TranslatedSpring {
            local,
            frames: [at(6.0, 0.0), at(6.0, 10.0)],
        };
        let crossing = TranslatedSpring {
            local,
            frames: [at(6.0, 0.0), at(-6.0, 10.0)],
        };
        assert!(leaf.clear_of(&parallel));
        assert!(!leaf.clear_of(&crossing));
    }
}
