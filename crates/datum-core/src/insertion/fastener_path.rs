//! Local rigid motion after a printed fastener has cleared its threads.

use super::{retraction_along, trusted_box, BBox, GeometryBackend, Handle};
use crate::assembly_collision::box_separation;
use crate::discharge::Status;
use crate::geom::GeometryResult;
use std::collections::{BTreeMap, VecDeque};

const MARGIN: f64 = 0.000002;
const ANGLE_STEP: f64 = std::f64::consts::PI / 36.0;
const DIRECTIONS: [[f64; 3]; 6] = [
    [1.0, 0.0, 0.0],
    [-1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, -1.0, 0.0],
    [0.0, 0.0, 1.0],
    [0.0, 0.0, -1.0],
];

/// Screw withdrawal after a straight, fully disengaging threaded lead. The
/// screw starts seated. Between successive poses, interpolate translation
/// and rotation angle linearly about the same axis through `pivot`.
#[derive(Clone, Debug, PartialEq)]
pub struct FastenerPath {
    /// World point on the rotation axis, in millimetres.
    pub pivot: [f64; 3],
    /// Unit world rotation axis.
    pub axis: [f64; 3],
    /// From the end of the threaded lead to the exterior, in withdrawal order.
    pub poses: Vec<FastenerPose>,
}

/// Translation from the seated pose, after rotation through `angle` radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastenerPose {
    /// World translation in millimetres.
    pub offset: [f64; 3],
    /// Right-handed rotation in radians.
    pub angle: f64,
}

pub(super) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

pub(super) fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn scale(a: [f64; 3], f: f64) -> [f64; 3] {
    a.map(|x| x * f)
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] + b[i])
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    add(a, scale(b, -1.0))
}

fn norm(v: [f64; 3]) -> f64 {
    dot(v, v).sqrt()
}

fn shifted(b: BBox, offset: [f64; 3]) -> BBox {
    BBox {
        min: add(b.min, offset),
        max: add(b.max, offset),
    }
}

pub(super) struct Search<'a> {
    pub body: Handle,
    pub bounds: BBox,
    pub obstacles: &'a [(Handle, BBox)],
    /// The fixed scene, including springs (whose bounds are conservative).
    pub scene_bounds: &'a [BBox],
    pub springs: &'a [BBox],
    pub outward: [f64; 3],
    pub pivot: [f64; 3],
    pub lead: f64,
}

impl Search<'_> {
    /// Start with the planes containing the thread axis and a world axis. For
    /// each, search axial travel and tilt together. Try a straight exit from
    /// poses along the way, optionally after a short lateral step.
    pub(super) fn find(&self, backend: &mut impl GeometryBackend) -> Option<FastenerPath> {
        let size = norm(sub(self.bounds.max, self.bounds.min));
        let step = (size / 24.0).clamp(0.35, 1.0);
        let axial_steps = (size / step).ceil().min(40.0) as u8;
        let mut seen = Vec::new();
        for away in DIRECTIONS {
            let normal = cross(self.outward, away);
            let length = norm(normal);
            if length < 0.2 {
                continue;
            }
            let axis = scale(normal, 1.0 / length);
            if seen.iter().any(|&v| dot(v, axis) > 0.999) {
                continue;
            }
            seen.push(axis);
            let search = Plane {
                screw: self,
                axis,
                away: cross(axis, self.outward),
                radius: (0..3)
                    .map(|i| {
                        (self.bounds.min[i] - self.pivot[i])
                            .abs()
                            .max((self.bounds.max[i] - self.pivot[i]).abs())
                            .powi(2)
                    })
                    .sum::<f64>()
                    .sqrt(),
            };
            if let Some(poses) = search.find(backend, step, axial_steps) {
                return Some(FastenerPath {
                    pivot: self.pivot,
                    axis,
                    poses,
                });
            }
        }
        None
    }
}

struct Plane<'a> {
    screw: &'a Search<'a>,
    axis: [f64; 3],
    away: [f64; 3],
    radius: f64,
}

impl Plane<'_> {
    fn find(
        &self,
        backend: &mut impl GeometryBackend,
        step: f64,
        axial_steps: u8,
    ) -> Option<Vec<FastenerPose>> {
        let pose = |(x, a): (u8, u8)| FastenerPose {
            offset: scale(self.screw.outward, self.screw.lead + f64::from(x) * step),
            angle: f64::from(a) * ANGLE_STEP,
        };
        let mut from = BTreeMap::from([((0, 0), (0, 0))]);
        let mut queue = VecDeque::from([(0, 0)]);
        for _ in 0..360 {
            let node = queue.pop_front()?;
            let at = pose(node);
            if node.1 >= 4 {
                if let Some(exit) = self.exit(backend, at) {
                    let mut path = vec![at];
                    let mut n = node;
                    while n != (0, 0) {
                        n = from[&n];
                        path.push(pose(n));
                    }
                    path.reverse();
                    path.extend(exit);
                    return Some(path);
                }
            }
            for (dx, da) in [(1, 2), (1, 1), (1, 3), (1, 0), (0, 1), (1, -1), (0, -1)] {
                let x = i16::from(node.0) + dx;
                let a = i16::from(node.1) + da;
                if !(0..=i16::from(axial_steps)).contains(&x) || !(0..=12).contains(&a) {
                    continue;
                }
                let next = (x as u8, a as u8);
                if from.contains_key(&next) || !self.certify(backend, at, pose(next)) {
                    continue;
                }
                from.insert(next, node);
                queue.push_back(next);
            }
        }
        None
    }

    fn rotation(&self, angle: f64) -> impl Fn([f64; 3]) -> [f64; 3] {
        let (s, c) = angle.sin_cos();
        let axis = self.axis;
        move |p| {
            add(
                add(scale(p, c), scale(cross(axis, p), s)),
                scale(axis, dot(axis, p) * (1.0 - c)),
            )
        }
    }

    fn bounds(&self, pose: FastenerPose) -> Option<BBox> {
        let rotate = self.rotation(pose.angle);
        let p = self.screw.pivot;
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for corner in 0..8 {
            let v = std::array::from_fn(|i| {
                if corner & (1 << i) == 0 {
                    self.screw.bounds.min[i]
                } else {
                    self.screw.bounds.max[i]
                }
            });
            let q = add(add(p, pose.offset), rotate(sub(v, p)));
            for i in 0..3 {
                min[i] = min[i].min(q[i]);
                max[i] = max[i].max(q[i]);
            }
        }
        trusted_box(&BBox { min, max })
    }

    fn place(
        &self,
        backend: &mut impl GeometryBackend,
        pose: FastenerPose,
    ) -> GeometryResult<Handle> {
        let p = self.screw.pivot;
        let shift = add(pose.offset, sub(p, self.rotation(pose.angle)(p)));
        backend.locate(self.screw.body, self.axis, pose.angle, shift)
    }

    fn exit(
        &self,
        backend: &mut impl GeometryBackend,
        at: FastenerPose,
    ) -> Option<Vec<FastenerPose>> {
        if let Some(out) = self.straight_exit(backend, at) {
            return Some(vec![out]);
        }
        let width = norm(sub(self.screw.bounds.max, self.screw.bounds.min));
        for fraction in [0.4, 0.65] {
            let bend = FastenerPose {
                offset: add(at.offset, scale(self.away, width * fraction)),
                ..at
            };
            if self.certify(backend, at, bend) {
                if let Some(out) = self.straight_exit(backend, bend) {
                    return Some(vec![bend, out]);
                }
            }
        }
        None
    }

    fn straight_exit(
        &self,
        backend: &mut impl GeometryBackend,
        at: FastenerPose,
    ) -> Option<FastenerPose> {
        let bounds = self.bounds(at)?;
        for axis in [self.away, self.screw.outward]
            .into_iter()
            .chain(DIRECTIONS)
        {
            let travel = retraction_along(self.screw.scene_bounds, &bounds, axis);
            let end = FastenerPose {
                offset: add(at.offset, scale(axis, travel.max(1.0))),
                ..at
            };
            if travel.is_finite() && self.certify(backend, at, end) {
                return Some(end);
            }
        }
        None
    }

    fn certify(
        &self,
        backend: &mut impl GeometryBackend,
        a: FastenerPose,
        b: FastenerPose,
    ) -> bool {
        if a.angle == b.angle {
            let Some(bounds) = self.bounds(a) else {
                return false;
            };
            let travel = sub(b.offset, a.offset);
            let end = shifted(bounds, travel);
            let swept = BBox {
                min: std::array::from_fn(|i| bounds.min[i].min(end.min[i])),
                max: std::array::from_fn(|i| bounds.max[i].max(end.max[i])),
            };
            if self.screw.springs.iter().any(|s| !clear(s, &swept, MARGIN)) {
                return false;
            }
            let mark = backend.arena_mark();
            let passed = self.place(backend, a).is_ok_and(|at| {
                self.screw
                    .obstacles
                    .iter()
                    .filter(|(_, s)| !clear(s, &swept, MARGIN))
                    .all(|&(other, s)| {
                        super::continuous_translation_status(
                            backend,
                            at,
                            other,
                            (bounds, s),
                            travel,
                            1.0,
                        ) == Status::Pass
                    })
            });
            return backend.arena_truncate(mark).is_ok() && passed;
        }
        self.rotating_interval(backend, a, b, 0, self.screw.obstacles)
    }

    // At the interval midpoint, no point can move farther than half the
    // translation plus the arc swept by the farthest point on the screw.
    fn rotating_interval(
        &self,
        backend: &mut impl GeometryBackend,
        a: FastenerPose,
        b: FastenerPose,
        depth: u8,
        obstacles: &[(Handle, BBox)],
    ) -> bool {
        let mid = FastenerPose {
            offset: scale(add(a.offset, b.offset), 0.5),
            angle: 0.5 * (a.angle + b.angle),
        };
        let limit = 0.5 * (norm(sub(b.offset, a.offset)) + self.radius * (b.angle - a.angle).abs());
        let Some(bounds) = self.bounds(mid).filter(|b| trusted_box(b).is_some()) else {
            return false;
        };
        let spring_gap = self
            .screw
            .springs
            .iter()
            .all(|s| clear(s, &bounds, limit + MARGIN));
        if !spring_gap
            && self
                .screw
                .springs
                .iter()
                .any(|s| !clear(s, &bounds, MARGIN))
        {
            return false;
        }
        let mark = backend.arena_mark();
        let mut pending = Vec::new();
        let mut measured = None;
        for &(other, s) in obstacles {
            if clear(&s, &bounds, limit + MARGIN) {
                continue;
            }
            let moved = measured.get_or_insert_with(|| self.place(backend, mid));
            let Ok(&at) = moved.as_ref() else {
                let _ = backend.arena_truncate(mark);
                return false;
            };
            match backend.separation(at, other) {
                Ok(gap) if gap > limit + MARGIN && gap.is_finite() => (),
                Ok(gap) if gap > MARGIN && depth < 10 => pending.push((other, s)),
                _ => {
                    let _ = backend.arena_truncate(mark);
                    return false;
                }
            }
        }
        if backend.arena_truncate(mark).is_err() {
            return false;
        }
        if pending.is_empty() && spring_gap {
            return true;
        }
        depth < 10
            && self.rotating_interval(backend, a, mid, depth + 1, &pending)
            && self.rotating_interval(backend, mid, b, depth + 1, &pending)
    }
}

fn clear(a: &BBox, b: &BBox, margin: f64) -> bool {
    box_separation(a, b).is_some_and(|gap| gap > margin)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::insertion::tests::BoxWorld;

    #[test]
    fn endpoints_do_not_certify_the_turn_between_them() {
        let bar = ([1.0, -0.05, -0.05], [3.0, 0.05, 0.05]);
        let post = ([-0.1, 1.9, -0.1], [0.1, 2.1, 0.1]);
        let (mut backend, handles) = BoxWorld::of(&[bar, post]);
        backend.clips = true;
        let to_box = |(min, max)| BBox { min, max };
        let obstacle = to_box(post);
        let screw = Search {
            body: handles[0],
            bounds: to_box(bar),
            obstacles: &[(handles[1], obstacle)],
            scene_bounds: &[obstacle],
            springs: &[],
            outward: [1.0, 0.0, 0.0],
            pivot: [0.0; 3],
            lead: 1.0,
        };
        let plane = Plane {
            screw: &screw,
            axis: [0.0, 0.0, 1.0],
            away: [0.0, 1.0, 0.0],
            radius: 3.1,
        };
        let from = FastenerPose {
            offset: [0.0; 3],
            angle: 0.0,
        };
        let to = FastenerPose {
            angle: std::f64::consts::PI,
            ..from
        };
        for pose in [from, to] {
            let shape = plane.place(&mut backend, pose).unwrap();
            assert!(backend.separation(shape, handles[1]).unwrap() > 0.0);
        }
        assert!(!plane.certify(&mut backend, from, to));
        assert!(plane.certify(
            &mut backend,
            from,
            FastenerPose {
                angle: -to.angle,
                ..to
            }
        ));
    }
}
