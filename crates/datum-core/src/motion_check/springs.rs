//! Spring certificates on the mechanism sweep's sample and subdivision frontier.

use std::collections::BTreeMap;

use super::{box_gap, certify, interval_travel, Probe, Pt, Sampler, MAX_SAMPLES};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::{
    member_box, spring_hardware, spring_pairs_at, SpringHardware, SPRING_OVERLAP_EPS,
};
use crate::diag::{Diagnostic, Label, Severity};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::{ConnectorKind, Design, MechKind};
use crate::spring::{
    AxialGap, SpringSiteId, BUCKLING_MARGIN, SEAT_ANGLE_TOLERANCE, SEAT_LINEAR_TOLERANCE,
};
use crate::spring_pose::{self, ElementPose, Envelope, PoseSet};

const RIGID_EPS: f64 = 1e-9;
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
    pub corrected_stress: [f64; 2],
    pub min_bind_margin: f64,
    pub certified: bool,
}

impl SpringRange {
    fn new(p: &ElementPose, length: [f64; 2]) -> Self {
        let [lo, hi] = length;
        Self {
            site: p.site,
            length,
            force: [p.coil.force(hi), p.coil.force(lo)],
            corrected_stress: [p.coil.corrected_stress(hi), p.coil.corrected_stress(lo)],
            min_bind_margin: lo - p.coil.min_length(),
            certified: false,
        }
    }

    fn extend(&mut self, other: Self) {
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
    members: &'a [Option<Handle>],
    boxes: Vec<Option<BBox>>,
    hardware: Vec<SpringHardware>,
    hardware_boxes: Vec<Option<BBox>>,
}

type Sample = (Option<Vec<Option<Transform>>>, SolveResult);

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
        let base_poses = spring_pose::resolve_poses(design, graph, base);
        if base_poses.elements.is_empty() && base_poses.diagnostics.is_empty() {
            return None;
        }
        let boxes = members
            .iter()
            .map(|h| h.and_then(|h| member_box(backend, h)))
            .collect();
        let hardware = spring_hardware(design, graph, base, members, backend);
        let hardware_boxes = hardware
            .iter()
            .map(|h| h.handle.as_ref().ok().and_then(|&h| member_box(backend, h)))
            .collect();
        Some(Self {
            design,
            graph,
            base,
            base_poses,
            members,
            boxes,
            hardware,
            hardware_boxes,
        })
    }

    pub(super) fn unswept(&self, ranged: &[usize]) -> Vec<Diagnostic> {
        let mut out = self.base_poses.diagnostics.clone();
        if !ranged.iter().any(|&j| self.has_driver(j)) {
            let unswept = self
                .graph
                .edges
                .iter()
                .filter_map(|e| self.design.connectors.get(e.connector))
                .find(|c| !fixed(self.design, c.kind));
            if let Some(connector) = unswept {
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
        qs: &[f64],
        samples: &[Sample],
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
            backend,
            pose_at,
            samples: BTreeMap::new(),
            ranges: BTreeMap::new(),
            diagnostics: Vec::new(),
            pending: BTreeMap::new(),
        };
        let pts: Vec<_> = qs
            .iter()
            .zip(samples)
            .map(|(&q, (valid, sol))| {
                let sample = valid
                    .as_ref()
                    .map(|_| spring_pose::resolve_poses(self.design, self.graph, sol));
                let pt = point(q, sample.is_some());
                if let Some(poses) = sample {
                    probe.observe(q, &poses);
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
        let bounded = single_driver(self.design, self.graph, driver);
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
        if !bounded {
            if let Some(p) = pts.get(pts.len() / 2) {
                probe.measure(&mut [*p]);
            }
            if !probe.failed() {
                probe.unresolved(
                    qs.first().copied().unwrap_or_default(),
                    qs.last().copied().unwrap_or_default(),
                    "relative travel of linked, combined or unswept motion has no certified bound",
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

// Rigid links may form loops. Removing the one moving joint must separate
// the graph into two rigid sides, so all relative motions are exactly fixed or
// one screw motion. Numerical closure samples cannot establish that property.
fn single_driver(design: &Design, graph: &AssemblyGraph, j: usize) -> bool {
    // A round slide's modeled coordinate leaves spin free. A parallel
    // spin restraint would need its own loop/relative-motion proof.
    if !design
        .mech_joints
        .get(j)
        .is_some_and(|joint| matches!(joint.kind, MechKind::Rail | MechKind::Pivot))
    {
        return false;
    }
    let mut edges = graph.edges.iter().filter(|e| {
        design
            .connectors
            .get(e.connector)
            .is_some_and(|c| c.kind.mech_joint() == Some(j))
    });
    let Some(driver) = edges.next() else {
        return false;
    };
    if edges.next().is_some() {
        return false;
    }
    let mut cluster: Vec<usize> = (0..graph.parts.len()).collect();
    for e in graph
        .edges
        .iter()
        .filter(|e| e.connector != driver.connector)
    {
        if !design
            .connectors
            .get(e.connector)
            .is_some_and(|c| fixed(design, c.kind))
        {
            return false;
        }
        let (Some(&a), Some(&b)) = (cluster.get(e.a), cluster.get(e.b)) else {
            return false;
        };
        if a != b {
            for id in &mut cluster {
                if *id == b {
                    *id = a;
                }
            }
        }
    }
    cluster.get(driver.a) != cluster.get(driver.b)
}

fn fixed(design: &Design, connector: ConnectorKind) -> bool {
    match connector {
        ConnectorKind::Glued
        | ConnectorKind::Attach
        | ConnectorKind::Bayonet { .. }
        | ConnectorKind::PanelMount
        | ConnectorKind::Peg { .. }
        | ConnectorKind::Lock { .. } => true,
        ConnectorKind::Pivot { joint }
        | ConnectorKind::Rail { joint }
        | ConnectorKind::Slide { joint } => design
            .mech_joints
            .get(joint)
            .is_some_and(|j| j.range.map_or(j.at.is_some(), |(lo, hi)| lo == hi)),
        _ => false,
    }
}

struct SweepProbe<'s, 'd, B> {
    scene: &'s Scene<'d>,
    driver: usize,
    kind: MechKind,
    backend: &'s mut B,
    pose_at: &'s mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
    samples: BTreeMap<u64, (Vec<Option<Transform>>, PoseSet)>,
    ranges: BTreeMap<SpringSiteId, SpringRange>,
    diagnostics: Vec<Diagnostic>,
    pending: BTreeMap<(u64, u64), Diagnostic>,
}

impl<B: GeometryBackend> SweepProbe<'_, '_, B> {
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
        if let Some(p) = self.scene.base_poses.elements.first() {
            let diagnostic = p.diagnostic(self.scene.design, why, "W0830");
            self.diagnostics.push(self.at_driver(diagnostic, a, b));
        }
    }

    fn failed(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error)
    }

    fn finish(mut self, proven: bool) -> (Vec<SpringRange>, Vec<Diagnostic>) {
        let certified = proven && self.diagnostics.is_empty();
        for r in self.ranges.values_mut() {
            r.certified = certified;
        }
        (self.ranges.into_values().collect(), self.diagnostics)
    }

    fn add_range(&mut self, p: &ElementPose, length: [f64; 2]) {
        let r = SpringRange::new(p, length);
        self.ranges
            .entry(p.site)
            .and_modify(|previous| previous.extend(r.clone()))
            .or_insert(r);
    }

    fn observe(&mut self, q: f64, poses: &PoseSet) {
        for p in &poses.elements {
            self.add_range(p, [p.length(); 2]);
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
                    span: h.span,
                    owner: h.owner,
                    handle: pose,
                }
            })
            .collect();
        let measured = spring_pairs_at(
            self.scene.design,
            self.scene.graph,
            poses,
            &members,
            &hardware,
            self.backend,
        );
        let status = measured.status();
        for d in measured.diagnostics {
            self.diagnostics.push(self.at_driver(d, p.q, p.q));
        }
        if let Err(e) = self.backend.arena_truncate(mark) {
            if let Some(element) = poses.elements.first() {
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

    fn interval(&mut self, points: [&Pt; 3]) -> Option<bool> {
        let [a, m, b] = points;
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
        let outcome = self
            .scene
            .interval(self.backend, samples.map(|s| &s.1), pl, self.kind);
        if let Err(e) = self.backend.arena_truncate(marks) {
            if let Some(pose) = self.scene.base_poses.elements.first() {
                self.diagnostics
                    .push(pose.diagnostic(self.scene.design, e.message, "W0831"));
            }
            return Some(false);
        }
        match outcome? {
            Ok(bounds) => {
                for (p, bounds) in bounds {
                    self.add_range(&p, bounds);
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
                    let solved = SolveResult {
                        placements,
                        ..Default::default()
                    };
                    let poses =
                        spring_pose::resolve_poses(self.scene.design, self.scene.graph, &solved);
                    slot.insert((solved.placements, poses.clone()));
                    self.observe(q, &poses);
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

fn length_range(poses: [&ElementPose; 3], kind: MechKind) -> Option<([f64; 2], bool)> {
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
    let lateral = x.lateral.max(y.lateral).max(z.lateral) + extent;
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
}

impl Scene<'_> {
    fn interval(
        &self,
        backend: &mut impl GeometryBackend,
        sets: [&PoseSet; 3],
        placements: [&[Option<Transform>]; 3],
        kind: MechKind,
    ) -> Option<Result<Bounds, Diagnostic>> {
        let [a, m, b] = sets;
        if [m, b].iter().any(|s| s.elements.len() != a.elements.len()) {
            return None;
        }
        let deltas = self.member_deltas(placements)?;
        let mut elements = Vec::new();
        for ((a, m), b) in a.elements.iter().zip(&m.elements).zip(&b.elements) {
            let unknown = |why| Some(Err(a.diagnostic(self.design, why, "W0830")));
            let poses = [a, m, b];
            let Some((lengths, linear)) = length_range(poses, kind) else {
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
                if !coaxial(&[g0, gm, g1])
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
            });
        }
        for (i, element) in elements.iter().enumerate() {
            let p = element.poses[0];
            let unknown = |why: String| Some(Err(p.diagnostic(self.design, why, "W0830")));
            let coil_frames = element.poses.map(|p| p.mount_frames[0]);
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
                if !clear_of(backend, element, frames, h, bbox) {
                    return unknown(format!(
                        "clearance against member #{j} could not be bounded"
                    ));
                }
                if let Some(patch) = element.poses[0].contacts.iter().position(|p| p.member == j) {
                    let terminal = std::array::from_fn(|i| {
                        delta[i].compose(&element.poses[i].contacts[patch].frame)
                    });
                    if !covers_ground_band(backend, h, terminal, element, patch) {
                        return unknown(format!(
                            "continuous bearing on seat member #{j} could not be proven"
                        ));
                    }
                }
            }
            for (h, bbox) in self.hardware.iter().zip(&self.hardware_boxes) {
                let (Ok(handle), Some(bbox), Some(delta)) = (
                    &h.handle,
                    *bbox,
                    h.owner.and_then(|owner| deltas.get(owner)),
                ) else {
                    return unknown(format!("the path of hardware `{}` is unmeasured", h.name));
                };
                let frames = std::array::from_fn(|i| delta[i].compose(&coil_frames[i]));
                if !clear_of(backend, element, frames, *handle, bbox) {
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
    let mut env = spring.poses[0].envelope;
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
    let Ok(Some((_, mask))) = backend.planar_bearing(pad, seat, a.trans, normal, normal, tol)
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
) -> bool {
    let [a, m, b] = poses;
    let env = spring.env;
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
