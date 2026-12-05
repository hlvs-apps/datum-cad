//! JOINT ANCHORS: the B-rep entity of a part a joint frame sits on (`docs/targets/JOINTS.md`
//! §5), picked on datum's OWN exact build of the part at export.
//!
//! A target that places a joint origin on a face or an edge (Fusion's `JointGeometry`) keeps
//! it there through a parameter change by its own topological naming — the frame follows the
//! geometry, not a number. [`pick`] matches the frame's origin and `+Z` against the part's
//! circular edges and planar faces:
//!
//! - a CIRCLE whose centre lies on the frame's axis (within [`ON_TOL`]) and whose normal is
//!   along `±Z` — a hole's rim, a shoulder's end, a thread's entry: the axis of a pivot, a
//!   slide, a screw or a seat; nearest along the axis first (`along = 0`: the frame's origin
//!   is the circle's centre), then the larger radius, then the edge order;
//! - a PLANE through the frame's origin whose normal is along `±Z` — a contact face: a
//!   rest's support, a panel's face. It fixes only the frame's height along its normal: in
//!   the plane the target places the frame by its origin's EXPRESSIONS (the face's centre
//!   does not move with the frame — a post plate's mount point moves with its post).
//!
//! A planar joint (a `rest`) prefers the plane, every other kind the circle. No match is
//! `None`: the target places that frame by its numbers.

use datum_core::geom::{BrepCurve, BrepDesc, BrepSurface};

use crate::model::{Anchor, AnchorKind, JointKind};

/// How close (mm) a circle's centre must lie to the frame's axis, and the frame's origin to
/// a plane: the two are the same kernel numbers, so far below any modelling distance.
pub const ON_TOL: f64 = 1e-5;

/// How parallel (|cos|) an entity's normal must be to the frame's `+Z`.
const PARALLEL: f64 = 1.0 - 1e-9;

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn unit(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = dot(v, v).sqrt();
    (n.is_finite() && n > 1e-12).then(|| v.map(|c| c / n))
}

type Point = [f64; 3];

fn circles(desc: &BrepDesc) -> impl Iterator<Item = (Point, Point, f64)> + '_ {
    desc.edges.iter().filter_map(|edge| {
        let Some(BrepCurve::Circle { frame, radius }) = &edge.curve else {
            return None;
        };
        Some((frame.origin, unit(frame.z)?, *radius))
    })
}

fn planes(desc: &BrepDesc) -> impl Iterator<Item = (Point, Point, bool)> + '_ {
    desc.faces.iter().filter_map(|face| {
        let BrepSurface::Plane { frame } = &face.surface else {
            return None;
        };
        Some((frame.origin, unit(frame.z)?, face.reversed))
    })
}

fn circle_on(
    candidates: impl Iterator<Item = (Point, Point, f64)>,
    origin: Point,
    z: Point,
) -> Option<Anchor> {
    let mut best: Option<(f64, f64, Anchor)> = None;
    for (point, normal, radius) in candidates {
        if dot(normal, z).abs() < PARALLEL {
            continue;
        }
        let d = sub(origin, point);
        let along = dot(d, z);
        let off = sub(d, z.map(|c| c * along));
        if dot(off, off).sqrt() > ON_TOL {
            continue;
        }
        let key = (along.abs(), -radius);
        let better = match &best {
            None => true,
            Some((a, r, _)) => {
                key.0 < *a - ON_TOL || ((key.0 - *a).abs() <= ON_TOL && key.1 < *r - ON_TOL)
            }
        };
        if better {
            let anchor = Anchor {
                kind: AnchorKind::Circle {
                    radius,
                    along: if along.abs() <= ON_TOL { 0.0 } else { along },
                },
                point,
                normal,
            };
            best = Some((key.0, key.1, anchor));
        }
    }
    best.map(|(_, _, anchor)| anchor)
}

fn plane_on(
    candidates: impl Iterator<Item = (Point, Point, bool)>,
    origin: Point,
    z: Point,
) -> Option<Anchor> {
    for (point, normal, reversed) in candidates {
        if dot(normal, z).abs() < PARALLEL {
            continue;
        }
        if dot(sub(origin, point), normal).abs() > ON_TOL {
            continue;
        }
        return Some(Anchor {
            kind: AnchorKind::Plane,
            point: origin,
            normal: if reversed { normal.map(|c| -c) } else { normal },
        });
    }
    None
}

/// The circular edge the frame `(origin, z)` sits on the axis of (see the module docs).
pub fn circle(desc: &BrepDesc, origin: Point, z: Point) -> Option<Anchor> {
    circle_on(circles(desc), origin, unit(z)?)
}

/// The planar face through the frame's origin whose normal is along `±z` (its outward normal
/// kept; the first such face).
pub fn plane(desc: &BrepDesc, origin: Point, z: Point) -> Option<Anchor> {
    plane_on(planes(desc), origin, unit(z)?)
}

/// The anchor of a frame `(origin, z)` of a joint of `kind` on the part `desc` (module docs).
pub fn pick(desc: &BrepDesc, kind: JointKind, origin: Point, z: Point) -> Option<Anchor> {
    pick_on(circles(desc), planes(desc), kind, origin, z)
}

fn pick_on(
    circles: impl Iterator<Item = (Point, Point, f64)>,
    planes: impl Iterator<Item = (Point, Point, bool)>,
    kind: JointKind,
    origin: Point,
    z: Point,
) -> Option<Anchor> {
    let z = unit(z)?;
    if matches!(kind, JointKind::Planar { .. }) {
        plane_on(planes, origin, z).or_else(|| circle_on(circles, origin, z))
    } else {
        circle_on(circles, origin, z).or_else(|| plane_on(planes, origin, z))
    }
}

/// Circular edges and planar faces in B-rep order with their normals computed once
/// for all the joint frames anchored to a shape.
pub(super) struct Candidates {
    circles: Vec<(Point, Point, f64)>,
    planes: Vec<(Point, Point, bool)>,
}

impl Candidates {
    pub(super) fn new(desc: &BrepDesc) -> Self {
        Self {
            circles: circles(desc).collect(),
            planes: planes(desc).collect(),
        }
    }

    pub(super) fn pick(&self, kind: JointKind, origin: Point, z: Point) -> Option<Anchor> {
        pick_on(
            self.circles.iter().copied(),
            self.planes.iter().copied(),
            kind,
            origin,
            z,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::geom::{BrepEdge, BrepFace, BrepFrame};

    fn frame(o: [f64; 3], z: [f64; 3]) -> BrepFrame {
        // Any x perpendicular to z.
        let x = if z[0].abs() < 0.9 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 1.0, 0.0]
        };
        let x = unit(sub(x, z.map(|c| c * dot(x, z)))).unwrap();
        let y = [
            z[1] * x[2] - z[2] * x[1],
            z[2] * x[0] - z[0] * x[2],
            z[0] * x[1] - z[1] * x[0],
        ];
        BrepFrame { origin: o, x, y, z }
    }

    fn circle_edge(c: [f64; 3], n: [f64; 3], r: f64) -> BrepEdge {
        BrepEdge {
            curve: Some(BrepCurve::Circle {
                frame: frame(c, n),
                radius: r,
            }),
            range: [0.0, std::f64::consts::TAU],
            start: 0,
            end: 0,
            tolerance: 1e-7,
        }
    }

    fn plane_face(o: [f64; 3], n: [f64; 3], reversed: bool) -> BrepFace {
        BrepFace {
            surface: BrepSurface::Plane { frame: frame(o, n) },
            reversed,
            loops: Vec::new(),
            tolerance: 1e-7,
        }
    }

    /// A plate 5 mm thick with a Ø6 hole at (10, 10) (its two rims), a Ø10 counterbore rim at
    /// the same centre on the top, a rim off the axis, and its top / bottom faces.
    fn plate() -> BrepDesc {
        BrepDesc {
            edges: vec![
                circle_edge([30.0, 10.0, 5.0], [0.0, 0.0, 1.0], 3.0),
                circle_edge([10.0, 10.0, 0.0], [0.0, 0.0, -1.0], 3.0),
                circle_edge([10.0, 10.0, 5.0], [0.0, 0.0, 1.0], 3.0),
                circle_edge([10.0, 10.0, 5.0], [0.0, 0.0, 1.0], 5.0),
            ],
            faces: vec![
                plane_face([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], true),
                plane_face([0.0, 0.0, 5.0], [0.0, 0.0, 1.0], false),
            ],
            ..BrepDesc::default()
        }
    }

    #[test]
    fn a_pivot_sits_on_the_rim_whose_centre_is_its_origin() {
        let candidates = Candidates::new(&plate());
        let a = candidates
            .pick(
                JointKind::Revolute {
                    axis: crate::model::Axis::Z,
                },
                [10.0, 10.0, 0.0],
                [0.0, 0.0, 1.0],
            )
            .unwrap();
        assert_eq!(
            a.kind,
            AnchorKind::Circle {
                radius: 3.0,
                along: 0.0
            }
        );
        assert_eq!(a.point, [10.0, 10.0, 0.0]);
    }

    #[test]
    fn concentric_rims_take_the_larger_and_an_origin_between_rims_the_nearest() {
        // On the top: the Ø6 rim and the Ø10 rim share the centre — the larger one.
        let a = pick(
            &plate(),
            JointKind::Rigid,
            [10.0, 10.0, 5.0],
            [0.0, 0.0, -1.0],
        )
        .unwrap();
        assert_eq!(
            a.kind,
            AnchorKind::Circle {
                radius: 5.0,
                along: 0.0
            }
        );
        // 1.5 mm into the hole: the bottom rim is 1.5 below, the top ones 3.5 above.
        let a = pick(
            &plate(),
            JointKind::Rigid,
            [10.0, 10.0, 1.5],
            [0.0, 0.0, 1.0],
        )
        .unwrap();
        assert_eq!(
            a.kind,
            AnchorKind::Circle {
                radius: 3.0,
                along: 1.5
            }
        );
        assert_eq!(a.point, [10.0, 10.0, 0.0]);
    }

    #[test]
    fn a_rest_sits_on_the_contact_face_through_its_origin() {
        let a = pick(
            &plate(),
            JointKind::Planar {
                normal: crate::model::Axis::Z,
            },
            [20.0, 3.0, 5.0],
            [0.0, 0.0, 1.0],
        )
        .unwrap();
        assert_eq!(a.kind, AnchorKind::Plane);
        assert_eq!(a.point, [20.0, 3.0, 5.0]);
        assert_eq!(a.normal, [0.0, 0.0, 1.0]);
        // The bottom face is reversed: its outward normal is −Z.
        let a = pick(
            &plate(),
            JointKind::Planar {
                normal: crate::model::Axis::Z,
            },
            [20.0, 3.0, 0.0],
            [0.0, 0.0, 1.0],
        )
        .unwrap();
        assert_eq!(a.normal, [0.0, 0.0, -1.0]);
    }

    #[test]
    fn a_rigid_frame_off_every_axis_falls_back_to_the_face_and_else_to_nothing() {
        let a = pick(
            &plate(),
            JointKind::Rigid,
            [20.0, 3.0, 5.0],
            [0.0, 0.0, 1.0],
        )
        .unwrap();
        assert_eq!(a.kind, AnchorKind::Plane);
        // A tilted axis matches nothing.
        assert!(pick(
            &plate(),
            JointKind::Rigid,
            [10.0, 10.0, 5.0],
            [0.0, 0.6, 0.8]
        )
        .is_none());
        // An origin 0.001 mm off the axis is not on it.
        assert!(circle(&plate(), [10.001, 10.0, 5.0], [0.0, 0.0, 1.0]).is_none());
    }
}
