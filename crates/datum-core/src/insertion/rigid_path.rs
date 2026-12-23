//! Bounded search over rigid poses, optionally with independently moving joints.

use super::{continuous_slide_status, retraction_along};
use crate::assembly::Transform;
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

const MARGIN: f64 = 2e-6;
/// How often an interval of a path is halved before it stays unproven.
const MAX_SPLITS: u32 = 11;
/// The same for an interval only the kernel can tell from contact.
const MAX_KERNEL_SPLITS: u32 = 8;
/// The most intervals one pair of bodies may take on one leg.
const MAX_INTERVALS: usize = 4096;
const AXES: [[f64; 3]; 6] = [
    [1.0, 0.0, 0.0],
    [-1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, -1.0, 0.0],
    [0.0, 0.0, 1.0],
    [0.0, 0.0, -1.0],
];

/// The most joints one path moves beside the part itself.
pub const MAX_PATH_JOINTS: usize = 2;

/// The rigid group's pose and the optional blocker's joint displacement. The
/// offset is in world millimetres. The rotation vector's length is radians.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RigidWaypoint {
    pub offset: [f64; 3],
    pub rotation: [f64; 3],
    pub joints: [f64; MAX_PATH_JOINTS],
}

/// A joint that temporarily moves a group while a part is fitted. The
/// displacements are relative to the solved pose, in radians or millimetres.
#[derive(Clone, Debug, PartialEq)]
pub struct PathJoint {
    pub members: Vec<usize>,
    pub connector: usize,
    pub angular: bool,
    pub axis: [f64; 3],
    pub origin: [f64; 3],
}

/// A rigid path, in withdrawal order, certified across each interval. The
/// primary body rotates around `pivot` and then translates. Interpolate the
/// offset and joint coordinate linearly and use the shortest orientation arc.
#[derive(Clone, Debug, PartialEq)]
pub struct RigidPath {
    pub pivot: [f64; 3],
    /// The seated pose is reached from the last one by turning it into a thread.
    pub threaded_lead: bool,
    pub joints: Vec<PathJoint>,
    pub poses: Vec<RigidWaypoint>,
}

pub(super) type Solid = (Handle, BBox);
type Meshes = BTreeMap<Handle, crate::collide::MeshInstance>;

/// Work of one exact kernel distance, in judgements of the same two bodies' meshes.
const KERNEL_WORK: usize = 30;
/// Work of one continuous sweep along a contact: its kernel distances and cuts.
const SLIDE_WORK: usize = 500;

/// The work limit of one search, counted in mesh judgements weighted by the bodies' size
/// (never in time: the same design always gets the same answer).
pub(super) struct Budget(std::cell::Cell<usize>);

impl Budget {
    /// The two-bend shaft of `cli_rigid_paths` takes about two thirds of it.
    const FULL: usize = 400_000;

    pub(super) fn full() -> Self {
        Self(std::cell::Cell::new(Self::FULL))
    }

    /// The limit of one of `n` searches: a full one each for two, the same together for more.
    pub(super) fn one_of(n: usize) -> Self {
        Self(std::cell::Cell::new(Self::FULL * 2 / n.max(2)))
    }

    pub(super) fn spent(&self) -> bool {
        self.0.get() == 0
    }

    /// Take `work` done on bodies `a` and `b`. `false` when that much is not left, and then
    /// nothing is.
    fn take(&self, work: usize, (a, b): (Handle, Handle), meshes: &Meshes) -> bool {
        let triangles: usize = [a, b]
            .iter()
            .filter_map(|h| meshes.get(h))
            .map(|m| m.mesh.triangle_count())
            .sum();
        // Measured: the time of a judgement grows with about the root of the triangles.
        self.spend(work * (1 + triangles.isqrt() / 3))
    }

    fn spend(&self, work: usize) -> bool {
        let left = self.0.get().checked_sub(work);
        self.0.set(left.unwrap_or(0));
        left.is_some()
    }
}

pub(super) struct JointTrial<'a> {
    pub motion: &'a PathJoint,
    pub limits: (f64, f64),
    pub bodies: &'a [Solid],
}

pub(super) struct Search<'a> {
    pub moving: &'a [Solid],
    pub fixed: &'a [Solid],
    /// Spring envelopes whose box itself is treated as an obstacle.
    pub envelopes: &'a [BBox],
    pub joints: &'a [JointTrial<'a>],
    pub pivot: [f64; 3],
    pub preferred: &'a [[f64; 3]],
    pub budget: &'a Budget,
}

fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    a.map(|x| x * s)
}
fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] + b[i])
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    add(a, scale(b, -1.0))
}
fn norm(a: [f64; 3]) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}

fn corners(b: BBox) -> impl Iterator<Item = [f64; 3]> {
    (0..8).map(move |c| {
        std::array::from_fn(|i| {
            if c & (1 << i) == 0 {
                b.min[i]
            } else {
                b.max[i]
            }
        })
    })
}

fn union(boxes: impl IntoIterator<Item = BBox>) -> Option<BBox> {
    boxes.into_iter().reduce(|a, b| BBox {
        min: std::array::from_fn(|i| a.min[i].min(b.min[i])),
        max: std::array::from_fn(|i| a.max[i].max(b.max[i])),
    })
}

pub(super) fn center(moving: &[Solid]) -> Option<[f64; 3]> {
    let b = union(moving.iter().map(|&(_, b)| b))?;
    Some(scale(add(b.min, b.max), 0.5))
}

fn transformed(bounds: BBox, pose: Transform) -> BBox {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for p in corners(bounds).map(|p| pose.apply(p)) {
        for i in 0..3 {
            min[i] = min[i].min(p[i]);
            max[i] = max[i].max(p[i]);
        }
    }
    BBox { min, max }
}

fn gap(a: BBox, b: BBox) -> f64 {
    (0..3)
        .map(|i| (a.min[i] - b.max[i]).max(b.min[i] - a.max[i]))
        .fold(f64::NEG_INFINITY, f64::max)
}

fn rotation(v: [f64; 3]) -> Option<Transform> {
    let angle = norm(v);
    if angle == 0.0 {
        return Some(Transform::IDENTITY);
    }
    Transform::rotation(v[0], v[1], v[2], angle)
}

fn around(mut rot: Transform, pivot: [f64; 3], offset: [f64; 3]) -> Transform {
    rot.trans = add(offset, sub(pivot, rot.apply_dir(pivot)));
    rot
}

#[derive(Clone, Copy)]
struct Leg {
    pivot: [f64; 3],
    offset: [f64; 3],
    travel: [f64; 3],
    start: Transform,
    axis: [f64; 3],
    sweep: f64,
}

impl Leg {
    const STILL: Self = Self {
        pivot: [0.0; 3],
        offset: [0.0; 3],
        travel: [0.0; 3],
        start: Transform::IDENTITY,
        axis: [0.0, 0.0, 1.0],
        sweep: 0.0,
    };

    fn rigid(pivot: [f64; 3], a: RigidWaypoint, b: RigidWaypoint) -> Option<Self> {
        let start = rotation(a.rotation)?;
        let delta = rotation(b.rotation)?.compose(&start.inverse());
        let (axis, sweep) = if a.rotation == b.rotation {
            ([0.0, 0.0, 1.0], 0.0)
        } else {
            delta.axis_angle()?
        };
        Some(Self {
            pivot,
            offset: a.offset,
            travel: sub(b.offset, a.offset),
            start,
            axis,
            sweep,
        })
    }

    fn joint(j: &PathJoint, a: f64, b: f64) -> Option<Self> {
        let mut leg = Self::STILL;
        if j.angular {
            leg.pivot = j.origin;
            leg.axis = j.axis;
            leg.start = Transform::rotation(j.axis[0], j.axis[1], j.axis[2], a)?;
            leg.sweep = b - a;
        } else {
            leg.offset = scale(j.axis, a);
            leg.travel = scale(j.axis, b - a);
        }
        Some(leg)
    }

    fn sample(self, t: f64) -> Option<Transform> {
        let turn = if self.sweep == 0.0 {
            self.start
        } else {
            Transform::rotation(self.axis[0], self.axis[1], self.axis[2], self.sweep * t)?
                .compose(&self.start)
        };
        Some(around(
            turn,
            self.pivot,
            add(self.offset, scale(self.travel, t)),
        ))
    }

    fn speed(self, bounds: BBox) -> f64 {
        let radius = corners(bounds)
            .map(|p| norm(sub(p, self.pivot)))
            .fold(0.0, f64::max);
        norm(self.travel) + radius * self.sweep.abs()
    }
}

// A pair of independently moving bodies closes its midpoint gap by at most
// the sum of their individual displacement bounds, even if both turn.
fn pair_clear(
    backend: &mut impl GeometryBackend,
    (a, pa): (Solid, Leg),
    (b, pb): (Solid, Leg),
    meshes: &Meshes,
    budget: &Budget,
) -> bool {
    let speed = pa.speed(a.1) + pb.speed(b.1);
    let mut intervals = vec![(0.0_f64, 1.0_f64, 0)];
    for _ in 0..MAX_INTERVALS {
        let Some((lo, hi, depth)) = intervals.pop() else {
            return true;
        };
        let t = (lo + hi) * 0.5;
        let (Some(at), Some(bt)) = (pa.sample(t), pb.sample(t)) else {
            return false;
        };
        let reach = (hi - lo) * 0.5 * speed + MARGIN;
        if gap(transformed(a.1, at), transformed(b.1, bt)) > reach {
            continue;
        }
        if let (Some(am), Some(bm)) = (meshes.get(&a.0), meshes.get(&b.0)) {
            use crate::collide::{judge_quick, Quick, Verdict};
            let (am, bm) = (am.moved(&at), bm.moved(&bt));
            if !budget.take(1, (a.0, b.0), meshes) {
                return false;
            }
            match judge_quick(&am, &bm, 0.0, reach + 0.1) {
                Quick::Done(Verdict::Apart(gap)) if gap > reach => continue,
                Quick::Done(Verdict::Collide) | Quick::Deep(_) => return false,
                // Proven apart here, but not by enough for the whole interval. The gap clears
                // the poses within `gap / speed` of this one: only what lies beyond them is
                // left. The kernel is asked only within the meshes' own deviations, or when
                // the interval is split as far as it goes.
                Quick::Done(Verdict::Apart(gap)) if gap > MARGIN && depth < MAX_SPLITS => {
                    let cleared = (gap - MARGIN) / speed;
                    intervals.extend([(t + cleared, hi, depth + 1), (lo, t - cleared, depth + 1)]);
                    continue;
                }
                _ => {}
            }
        }
        if !budget.take(KERNEL_WORK, (a.0, b.0), meshes) {
            return false;
        }
        let mark = backend.arena_mark();
        let measured = (|| {
            let x = crate::mechanism::place(backend, a.0, &at).ok()?;
            let y = crate::mechanism::place(backend, b.0, &bt).ok()?;
            if backend.separation_exceeds(x, y, reach).ok()? {
                return Some((true, true));
            }
            Some((false, backend.separation_exceeds(x, y, MARGIN).ok()?))
        })();
        if backend.arena_truncate(mark).is_err() {
            return false;
        }
        let Some((clear, separated)) = measured else {
            return false;
        };
        if clear {
            continue;
        }
        if !separated || depth >= MAX_KERNEL_SPLITS {
            return false;
        }
        intervals.extend([(t, hi, depth + 1), (lo, t, depth + 1)]);
    }
    intervals.is_empty()
}

fn envelope_clear(bounds: BBox, leg: Leg, obstacle: BBox) -> bool {
    let speed = leg.speed(bounds);
    let mut intervals = vec![(0.0_f64, 1.0_f64, 0)];
    for _ in 0..128 {
        let Some((lo, hi, depth)) = intervals.pop() else {
            return true;
        };
        let t = (lo + hi) * 0.5;
        let Some(at) = leg.sample(t) else {
            return false;
        };
        let d = gap(transformed(bounds, at), obstacle);
        if d > (hi - lo) * 0.5 * speed + MARGIN {
            continue;
        }
        if d <= MARGIN || depth >= 10 {
            return false;
        }
        intervals.extend([(t, hi, depth + 1), (lo, t, depth + 1)]);
    }
    intervals.is_empty()
}

impl Search<'_> {
    pub(super) fn find(
        &self,
        backend: &mut impl GeometryBackend,
        start: RigidWaypoint,
        threaded_lead: bool,
        seed_only: bool,
    ) -> Option<RigidPath> {
        let bounds = union(self.moving.iter().map(|&(_, b)| b))?;
        let size = norm(sub(bounds.max, bounds.min));
        if !size.is_finite() || size == 0.0 {
            return None;
        }
        let scene: Vec<_> = self
            .fixed
            .iter()
            .map(|&(_, b)| b)
            .chain(self.envelopes.iter().copied())
            .chain(
                self.joints
                    .iter()
                    .flat_map(|j| j.bodies.iter().map(|&(_, b)| b)),
            )
            .collect();
        let axes = self
            .preferred
            .iter()
            .copied()
            .chain(AXES)
            .fold(Vec::new(), |mut a, v| {
                if !a.iter().any(|&u| dot(u, v) > 0.99999) {
                    a.push(v);
                }
                a
            });
        let meshes = if crate::collide::enabled() {
            self.moving
                .iter()
                .chain(self.fixed)
                .chain(self.joints.iter().flat_map(|j| j.bodies))
                .filter_map(|&(h, _)| backend.collision_mesh(h).map(|m| (h, m)))
                .collect()
        } else {
            Meshes::new()
        };
        for resolution in [1.0, 0.5] {
            let grid = Grid {
                search: self,
                meshes: &meshes,
                bounds,
                scene: &scene,
                axes: &axes,
                start,
                step: (size / 5.0).clamp(0.5, 6.0) * resolution,
                angle: std::f64::consts::FRAC_PI_6 * resolution,
            };
            let seed = if resolution == 1.0 {
                grid.seed(backend)
            } else {
                None
            };
            if let Some(poses) = seed.or_else(|| (!seed_only).then(|| grid.find(backend)).flatten())
            {
                return Some(RigidPath {
                    pivot: self.pivot,
                    threaded_lead,
                    joints: self.joints.iter().map(|j| j.motion.clone()).collect(),
                    poses,
                });
            }
            if seed_only {
                break;
            }
        }
        None
    }

    /// Whether the meshes show a pose reaching deeper into another body than a contact.
    /// Legs to it are not tried. `false` proves nothing.
    fn overlaps(&self, pose: RigidWaypoint, meshes: &Meshes) -> bool {
        use crate::collide::{judge_quick, Quick, Verdict};
        let Some(at) = rotation(pose.rotation).map(|r| around(r, self.pivot, pose.offset)) else {
            return false;
        };
        let joints = self.joints.iter().enumerate().filter_map(|(i, j)| {
            let leg = Leg::joint(j.motion, pose.joints[i], pose.joints[i])?;
            Some((j.bodies, leg.sample(0.0)?))
        });
        let others: Vec<_> = std::iter::once((self.fixed, Transform::IDENTITY))
            .chain(joints)
            .collect();
        self.moving.iter().any(|&(h, bounds)| {
            let Some(mesh) = meshes.get(&h).map(|m| m.moved(&at)) else {
                return false;
            };
            let bounds = transformed(bounds, at);
            others.iter().any(|&(bodies, to)| {
                bodies.iter().any(|&(o, b)| {
                    gap(bounds, transformed(b, to)) < 0.0
                        && meshes.get(&o).is_some_and(|m| {
                            self.budget.take(1, (h, o), meshes)
                                && matches!(
                                    judge_quick(
                                        &mesh,
                                        &m.moved(&to),
                                        super::MOTION_CLEARANCE_ALLOWANCE,
                                        0.0,
                                    ),
                                    Quick::Done(Verdict::Collide) | Quick::Deep(_)
                                )
                        })
                })
            })
        })
    }

    fn certify(
        &self,
        backend: &mut impl GeometryBackend,
        a: RigidWaypoint,
        b: RigidWaypoint,
        meshes: &Meshes,
    ) -> bool {
        if !self.budget.spend(1) {
            return false;
        }
        let Some(leg) = Leg::rigid(self.pivot, a, b) else {
            return false;
        };
        for &body in self.moving {
            if !self
                .envelopes
                .iter()
                .all(|&e| envelope_clear(body.1, leg, e))
            {
                return false;
            }
            for &fixed in self.fixed {
                if pair_clear(
                    backend,
                    (body, leg),
                    (fixed, Leg::STILL),
                    meshes,
                    self.budget,
                ) {
                    continue;
                }
                // A free part can lift or slide along a certified planar contact.
                // Rotating legs require positive separation throughout.
                let length = norm(leg.travel);
                if leg.sweep != 0.0 || length == 0.0 {
                    return false;
                }
                let Some(at) = leg.sample(0.0) else {
                    return false;
                };
                let pair = (body.0, fixed.0);
                if let (Some(a), Some(b)) = (meshes.get(&body.0), meshes.get(&fixed.0)) {
                    use crate::collide::{judge_quick, Quick, Verdict};
                    let a = a.moved(&at);
                    if !self.budget.take(1, pair, meshes)
                        || matches!(judge_quick(&a, b, 0.0, 0.1), Quick::Done(Verdict::Apart(_)))
                    {
                        return false;
                    }
                }
                if !self.budget.take(KERNEL_WORK, pair, meshes) {
                    return false;
                }
                let mark = backend.arena_mark();
                let pass = crate::mechanism::place(backend, body.0, &at).is_ok_and(|h| {
                    if backend.separation_exceeds(h, fixed.0, MARGIN) != Ok(false)
                        || !self.budget.take(SLIDE_WORK, pair, meshes)
                    {
                        return false;
                    }
                    continuous_slide_status(
                        backend,
                        h,
                        &transformed(body.1, at),
                        fixed.0,
                        &fixed.1,
                        scale(leg.travel, 1.0 / length),
                        length,
                        super::MOTION_CLEARANCE_ALLOWANCE,
                        false,
                    ) == Status::Pass
                });
                if backend.arena_truncate(mark).is_err() || !pass {
                    return false;
                }
            }
        }
        let mut previous: Vec<(&[Solid], Leg)> = Vec::new();
        for (i, j) in self.joints.iter().enumerate() {
            let Some(other) = Leg::joint(j.motion, a.joints[i], b.joints[i]) else {
                return false;
            };
            for &body in j.bodies {
                if !self
                    .moving
                    .iter()
                    .all(|&m| pair_clear(backend, (m, leg), (body, other), meshes, self.budget))
                {
                    return false;
                }
                if a.joints[i] != b.joints[i]
                    && (!self.fixed.iter().all(|&f| {
                        pair_clear(backend, (body, other), (f, Leg::STILL), meshes, self.budget)
                    }) || !self
                        .envelopes
                        .iter()
                        .all(|&e| envelope_clear(body.1, other, e)))
                {
                    return false;
                }
                if !previous.iter().all(|&(other_bodies, path)| {
                    other_bodies.iter().all(|&f| {
                        pair_clear(backend, (body, other), (f, path), meshes, self.budget)
                    })
                }) {
                    return false;
                }
            }
            previous.push((j.bodies, other));
        }
        true
    }
}

struct Grid<'a> {
    search: &'a Search<'a>,
    meshes: &'a Meshes,
    bounds: BBox,
    scene: &'a [BBox],
    axes: &'a [[f64; 3]],
    start: RigidWaypoint,
    step: f64,
    angle: f64,
}

// The first three coordinates are world translations. The next three sample
// rotation vectors. The last two sample blocker positions within their joint ranges.
type Node = [i8; 8];

impl Grid<'_> {
    fn pose(&self, n: Node) -> RigidWaypoint {
        let joints = std::array::from_fn(|i| {
            self.search.joints.get(i).map_or(0.0, |j| {
                let q = n[6 + i];
                let limit = if q < 0 { -j.limits.0 } else { j.limits.1 };
                f64::from(q) * limit / 6.0
            })
        });
        RigidWaypoint {
            offset: std::array::from_fn(|i| self.start.offset[i] + f64::from(n[i]) * self.step),
            rotation: std::array::from_fn(|i| f64::from(n[i + 3]) * self.angle),
            joints,
        }
    }

    fn escape(
        &self,
        backend: &mut impl GeometryBackend,
        at: RigidWaypoint,
    ) -> Option<Vec<RigidWaypoint>> {
        let frame = around(rotation(at.rotation)?, self.search.pivot, at.offset);
        let bounds = transformed(self.bounds, frame);
        let mut rays: Vec<_> = self
            .axes
            .iter()
            .map(|&axis| {
                let distance = if self.scene.is_empty() {
                    self.step
                } else {
                    retraction_along(self.scene, &bounds, axis) - super::RETRACTION_MARGIN_MM + 1.0
                };
                (axis, distance)
            })
            .collect();
        rays.sort_by(|a, b| a.1.total_cmp(&b.1));
        for (axis, d) in rays {
            let end = RigidWaypoint {
                offset: add(at.offset, scale(axis, d)),
                ..at
            };
            if !self.search.certify(backend, at, end, self.meshes) {
                continue;
            }
            if at.joints == [0.0; 2] {
                return Some(vec![end]);
            }
            let restored = RigidWaypoint {
                joints: [0.0; 2],
                ..end
            };
            if self.search.certify(backend, end, restored, self.meshes) {
                return Some(vec![end, restored]);
            }
        }
        None
    }

    fn seed(&self, backend: &mut impl GeometryBackend) -> Option<Vec<RigidWaypoint>> {
        if let Some(exit) = self.escape(backend, self.start) {
            return Some(std::iter::once(self.start).chain(exit).collect());
        }
        let mut seeds = Vec::new();
        let bounds = |i: usize| {
            self.search
                .joints
                .get(i)
                .map_or([0.0; 2], |j| [j.limits.0, j.limits.1])
        };
        for a in bounds(0) {
            for b in bounds(1) {
                for fraction in [1.0, 0.5, 0.25, 0.75] {
                    if a.abs() >= 1e-6 || b.abs() >= 1e-6 {
                        seeds.push(RigidWaypoint {
                            joints: [a * fraction, b * fraction],
                            ..self.start
                        });
                    }
                }
            }
        }
        for angle in [90.0_f64, 45.0, 30.0, 60.0] {
            for axis in AXES {
                seeds.push(RigidWaypoint {
                    rotation: scale(axis, angle.to_radians()),
                    ..self.start
                });
            }
        }
        for pose in seeds {
            if self.search.certify(backend, self.start, pose, self.meshes) {
                if let Some(exit) = self.escape(backend, pose) {
                    return Some([self.start, pose].into_iter().chain(exit).collect());
                }
                if pose.joints != [0.0; 2] {
                    for axis in AXES {
                        for distance in [self.step, self.step * 0.5, self.step * 2.0] {
                            let shifted = RigidWaypoint {
                                offset: add(pose.offset, scale(axis, distance)),
                                ..pose
                            };
                            if self.search.certify(backend, pose, shifted, self.meshes) {
                                if let Some(exit) = self.escape(backend, shifted) {
                                    return Some(
                                        [self.start, pose, shifted]
                                            .into_iter()
                                            .chain(exit)
                                            .collect(),
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
        None
    }

    fn find(&self, backend: &mut impl GeometryBackend) -> Option<Vec<RigidWaypoint>> {
        let root = [0; 8];
        let mut from = BTreeMap::from([(root, root)]);
        let mut queue = BinaryHeap::from([Reverse((0, 0, root))]);
        // Each pose is judged once, though many neighbours lead to it.
        let mut overlaps = BTreeMap::new();
        let extent = if self.step >= 2.0 { 14 } else { 20 };
        for _ in 0..220 {
            if self.search.budget.spent() {
                return None;
            }
            let Reverse((_, depth, node)) = queue.pop()?;
            let at = self.pose(node);
            if let Some(exit) = self.escape(backend, at) {
                let mut path = vec![at];
                let mut parent = node;
                while parent != root {
                    parent = from[&parent];
                    path.push(self.pose(parent));
                }
                path.reverse();
                path.extend(exit);
                return Some(path);
            }
            let mut candidates = Vec::new();
            let dims = 6 + self.search.joints.len();
            for (dim, sign) in (0..dims).flat_map(|d| [(d, -1), (d, 1)]) {
                let mut next = node;
                next[dim] += sign;
                candidates.push(next);
                // A tight passage may require turning as the part translates,
                // or moving the blocker's joint as the part advances.
                if dim < 3 || (dim == 6 && dims == 8) {
                    for (second, dir) in
                        (if dim < 3 { 3 } else { 7 }..dims).flat_map(|d| [(d, -1), (d, 1)])
                    {
                        let mut coupled = next;
                        coupled[second] += dir;
                        candidates.push(coupled);
                    }
                }
            }
            for next in candidates {
                if from.contains_key(&next)
                    || next[..3].iter().any(|v| v.abs() > extent)
                    || next[3..6].iter().any(|v| v.abs() > 8)
                    || next[6..dims].iter().zip(self.search.joints).any(|(&q, j)| {
                        q.abs() > 6
                            || (q < 0 && j.limits.0 >= -1e-6)
                            || (q > 0 && j.limits.1 <= 1e-6)
                    })
                {
                    continue;
                }
                let pose = self.pose(next);
                if norm(pose.rotation) > std::f64::consts::PI
                    || *overlaps
                        .entry(next)
                        .or_insert_with(|| self.search.overlaps(pose, self.meshes))
                    || !self.search.certify(backend, at, pose, self.meshes)
                {
                    continue;
                }
                from.insert(next, node);
                let progress = next[..3].iter().map(|v| v.abs()).max().unwrap_or(0) as i32;
                queue.push(Reverse((depth + 1 - progress, depth + 1, next)));
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::insertion::tests::BoxWorld;

    #[test]
    fn checks_two_moving_solids_in_the_same_interval() {
        let solids = [
            ([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]),
            ([2.0, 0.0, 0.0], [3.0, 1.0, 1.0]),
        ];
        let (mut backend, handles) = BoxWorld::of(&solids);
        let bodies: Vec<_> = solids
            .into_iter()
            .zip(handles)
            .map(|((min, max), h)| (h, BBox { min, max }))
            .collect();
        let moving = Leg {
            travel: [1.5, 0.0, 0.0],
            ..Leg::STILL
        };
        let meshes = Meshes::new();
        assert!(!pair_clear(
            &mut backend,
            (bodies[0], moving),
            (bodies[1], Leg::STILL),
            &meshes,
            &Budget::full()
        ));
        assert!(pair_clear(
            &mut backend,
            (bodies[0], moving),
            (bodies[1], moving),
            &meshes,
            &Budget::full()
        ));
    }

    #[test]
    fn rejects_two_blockers_crossing_between_clear_endpoints() {
        let solids = [
            ([0.0, 20.0, 0.0], [1.0, 21.0, 1.0]),
            ([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]),
            ([3.0, 0.0, 0.0], [4.0, 1.0, 1.0]),
        ];
        let (mut backend, handles) = BoxWorld::of(&solids);
        let bodies: Vec<_> = solids
            .into_iter()
            .zip(handles)
            .map(|((min, max), h)| (h, BBox { min, max }))
            .collect();
        let slider = |m| PathJoint {
            members: vec![m],
            connector: m,
            angular: false,
            axis: [1.0, 0.0, 0.0],
            origin: [0.0; 3],
        };
        let joints = [slider(1), slider(2)];
        let trials = [
            JointTrial {
                motion: &joints[0],
                limits: (0.0, 3.0),
                bodies: &bodies[1..2],
            },
            JointTrial {
                motion: &joints[1],
                limits: (-3.0, 0.0),
                bodies: &bodies[2..3],
            },
        ];
        let scene = Search {
            moving: &bodies[..1],
            fixed: &[],
            envelopes: &[],
            joints: &trials,
            pivot: [0.0; 3],
            preferred: &[],
            budget: &Budget::full(),
        };
        let end = RigidWaypoint {
            joints: [3.0, -3.0],
            ..Default::default()
        };
        assert!(!scene.certify(&mut backend, RigidWaypoint::default(), end, &Meshes::new()));
    }

    #[test]
    fn finds_an_exit_with_two_independent_slides() {
        let solids = [
            ([0.0, 0.25, 0.25], [1.0, 1.25, 1.25]),
            ([2.05, 0.05, 0.1], [2.25, 1.45, 1.4]),
            ([4.05, 0.05, 0.1], [4.25, 1.45, 1.4]),
            ([-1.0, -0.5, -0.5], [6.0, 4.5, 0.0]),
            ([-1.0, -0.5, 1.5], [6.0, 4.5, 2.0]),
            ([-1.0, -0.5, 0.0], [6.0, 0.0, 1.5]),
            ([-1.0, 0.0, 0.0], [-0.5, 1.5, 1.5]),
            ([-1.0, 1.5, 0.0], [1.9, 2.0, 1.5]),
            ([2.4, 1.5, 0.0], [3.9, 2.0, 1.5]),
            ([4.4, 1.5, 0.0], [6.0, 2.0, 1.5]),
        ];
        let (mut backend, handles) = BoxWorld::of(&solids);
        let bodies: Vec<_> = solids
            .into_iter()
            .zip(handles)
            .map(|((min, max), h)| (h, BBox { min, max }))
            .collect();
        let slide = |m| PathJoint {
            members: vec![m],
            connector: m,
            angular: false,
            axis: [0.0, 1.0, 0.0],
            origin: [0.0; 3],
        };
        let joints = [slide(1), slide(2)];
        let trials = [
            JointTrial {
                motion: &joints[0],
                limits: (0.0, 2.5),
                bodies: &bodies[1..2],
            },
            JointTrial {
                motion: &joints[1],
                limits: (0.0, 2.5),
                bodies: &bodies[2..3],
            },
        ];
        let scene = Search {
            moving: &bodies[..1],
            fixed: &bodies[3..],
            envelopes: &[],
            joints: &trials,
            pivot: [0.5, 0.75, 0.75],
            preferred: &[],
            budget: &Budget::full(),
        };
        let without_second_slide = Search {
            fixed: &bodies[2..],
            joints: &trials[..1],
            ..scene
        };
        assert!(without_second_slide
            .find(&mut backend, RigidWaypoint::default(), false, true)
            .is_none());
        let path = scene
            .find(&mut backend, RigidWaypoint::default(), false, true)
            .expect("both gates can open");
        assert!(path.poses.iter().any(|p| p.joints == [2.5; 2]));
        assert_eq!(path.poses.last().unwrap().joints, [0.0; 2]);
    }
}
