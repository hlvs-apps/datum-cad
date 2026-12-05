//! The replay's numeric geometry: vectors, rigid poses, sketch-plane frames and the closed
//! loops of a profile sketch, all at ONE evaluated parameter point.

use datum_core::assembly::Transform;
use datum_core::geom::{
    circle_outline, outline_ccw, polygon_points, GeometryBackend, Handle, OutlinePoint,
};

use super::kernel;

pub(crate) type Vec3 = [f64; 3];

pub(crate) fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(crate) fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub(crate) fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub(crate) fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

pub(crate) fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub(crate) fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// `a` scaled to unit length; `None` for a zero or non-finite vector.
pub(crate) fn unit(a: Vec3) -> Option<Vec3> {
    let n = norm(a);
    (n.is_finite() && n > 1e-300).then(|| scale(a, 1.0 / n))
}

/// The unit vector of a coordinate axis (0 = X, 1 = Y, 2 = Z).
pub(crate) fn axis_vec(i: usize) -> Vec3 {
    let mut v = [0.0; 3];
    v[i] = 1.0;
    v
}

/// A rigid motion `p ↦ rot · p + trans` (`rot` row-major, mm) — an occurrence's pose in
/// the root's frame, or a frame's placement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// The rotation, row-major (`rot[i][j]`: row `i`, column `j`).
    pub rot: [[f64; 3]; 3],
    /// The translation (mm).
    pub trans: [f64; 3],
}

impl Pose {
    /// No motion.
    pub const IDENTITY: Pose = Pose {
        rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        trans: [0.0; 3],
    };

    /// The pose whose rotation maps `+X`, `+Y`, `+Z` to `x`, `y`, `z`, then translates by
    /// `trans`.
    pub fn from_columns(x: Vec3, y: Vec3, z: Vec3, trans: Vec3) -> Pose {
        let mut rot = [[0.0; 3]; 3];
        for i in 0..3 {
            rot[i] = [x[i], y[i], z[i]];
        }
        Pose { rot, trans }
    }

    /// `self ∘ other`: first `other`, then `self`.
    pub fn compose(&self, other: &Pose) -> Pose {
        let mut rot = [[0.0; 3]; 3];
        for (i, row) in rot.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell = (0..3).map(|k| self.rot[i][k] * other.rot[k][j]).sum();
            }
        }
        Pose {
            rot,
            trans: add(self.apply_dir(other.trans), self.trans),
        }
    }

    /// The rotation applied to a direction.
    pub fn apply_dir(&self, v: Vec3) -> Vec3 {
        [
            dot(self.rot[0], v),
            dot(self.rot[1], v),
            dot(self.rot[2], v),
        ]
    }

    /// The rigid motion as the backend's axis–angle + translation (`angle` 0 for no
    /// rotation); `None` when the rotation is not orthonormal and right-handed.
    pub fn axis_angle(&self) -> Option<(Vec3, f64, Vec3)> {
        let t = Transform {
            rot: self.rot,
            trans: self.trans,
        };
        t.axis_angle()
            .map(|(axis, angle)| (axis, angle, self.trans))
    }
}

/// The rotation by `angle` (rad) about the unit `axis`, right-handed (Rodrigues).
pub(crate) fn rotation(axis: Vec3, angle: f64) -> [[f64; 3]; 3] {
    let (s, c) = angle.sin_cos();
    let t = 1.0 - c;
    let [x, y, z] = axis;
    [
        [c + x * x * t, x * y * t - z * s, x * z * t + y * s],
        [y * x * t + z * s, c + y * y * t, y * z * t - x * s],
        [z * x * t - y * s, z * y * t + x * s, c + z * z * t],
    ]
}

/// A copy of `h` moved by `pose` (rotate about the origin, then translate) — the motion a
/// BUILT body takes (a sketch's plane, a sweep's start frame). An identity part is skipped.
pub(crate) fn place<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    h: Handle,
    pose: &Pose,
) -> Result<Handle, String> {
    let (axis, angle, trans) = pose
        .axis_angle()
        .ok_or_else(|| "internal: a placement that is not a rigid rotation".to_string())?;
    let mut h = h;
    if angle != 0.0 {
        h = kernel(backend.rotate(h, axis[0], axis[1], axis[2], angle))?;
    }
    if trans != [0.0; 3] {
        h = kernel(backend.translate(h, trans[0], trans[1], trans[2]))?;
    }
    Ok(h)
}

/// A sketch plane's numeric frame: origin `o`, in-plane axes `u`, `v`, normal `n = u × v`
/// (unit vectors, mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Frame {
    pub o: Vec3,
    pub u: Vec3,
    pub v: Vec3,
    pub n: Vec3,
}

impl Frame {
    pub(crate) fn new(o: Vec3, u: Vec3, v: Vec3) -> Frame {
        Frame {
            o,
            u,
            v,
            n: cross(u, v),
        }
    }

    /// The model-space point of plane coordinates `p`.
    pub(crate) fn point(&self, p: (f64, f64)) -> Vec3 {
        add(self.o, add(scale(self.u, p.0), scale(self.v, p.1)))
    }

    /// Model-space `w` in this frame's `(u, v, n)` coordinates.
    pub(crate) fn local(&self, w: Vec3) -> Vec3 {
        let d = sub(w, self.o);
        [dot(d, self.u), dot(d, self.v), dot(d, self.n)]
    }

    /// The pose that carries the backend's sketch plane (`Z = 0`, `x` = u, `y` = v) onto
    /// this frame.
    pub(crate) fn pose(&self) -> Pose {
        Pose::from_columns(self.u, self.v, self.n, self.o)
    }
}

/// One closed loop of a profile sketch, in some plane's 2D coordinates (mm).
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Loop {
    /// A closed polyline (the first point not repeated).
    Poly(Vec<(f64, f64)>),
    /// A closed chain of lines and exact arcs (the first vertex not repeated).
    Outline(Vec<OutlinePoint>),
    /// An exact circle.
    Circle { c: (f64, f64), r: f64 },
    /// Exact ellipse. Its first semi-axis makes angle `angle` with local +X.
    Ellipse {
        c: (f64, f64),
        rx: f64,
        ry: f64,
        angle: f64,
    },
}

impl Loop {
    /// The loop with every point mapped by the RIGID 2D map `f` (a circle keeps its
    /// radius).
    pub(crate) fn map(&self, f: impl Fn((f64, f64)) -> (f64, f64)) -> Loop {
        match self {
            Loop::Poly(p) => Loop::Poly(p.iter().map(|&q| f(q)).collect()),
            Loop::Outline(o) => Loop::Outline(
                o.iter()
                    .map(|v| OutlinePoint {
                        at: f(v.at),
                        arc_through: v.arc_through.map(&f),
                    })
                    .collect(),
            ),
            Loop::Circle { c, r } => Loop::Circle { c: f(*c), r: *r },
            Loop::Ellipse { c, rx, ry, angle } => {
                let center = f(*c);
                let x = f((c.0 + angle.cos(), c.1 + angle.sin()));
                Loop::Ellipse {
                    c: center,
                    rx: *rx,
                    ry: *ry,
                    angle: (x.1 - center.1).atan2(x.0 - center.0),
                }
            }
        }
    }

    /// Points that bound the loop's reach in every direction a side test needs: the
    /// vertices and arc through-points (a circle: its centre and radius are used).
    pub(crate) fn points(&self) -> Vec<(f64, f64)> {
        match self {
            Loop::Poly(p) => p.clone(),
            Loop::Outline(o) => o
                .iter()
                .flat_map(|v| std::iter::once(v.at).chain(v.arc_through))
                .collect(),
            Loop::Circle { c, .. } | Loop::Ellipse { c, .. } => vec![*c],
        }
    }

    /// The signed reach of the loop along the 2D direction `q` from `p0`: the extreme
    /// (largest magnitude) of `(p − p0) · q` over the loop.
    pub(crate) fn reach(&self, p0: (f64, f64), q: (f64, f64)) -> f64 {
        let s = |p: (f64, f64)| (p.0 - p0.0) * q.0 + (p.1 - p0.1) * q.1;
        match self {
            Loop::Circle { c, r } => {
                let m = s(*c);
                if m >= 0.0 {
                    m + r
                } else {
                    m - r
                }
            }
            Loop::Ellipse { c, rx, ry, angle } => {
                let (sa, ca) = angle.sin_cos();
                let radius = (rx * (ca * q.0 + sa * q.1)).hypot(ry * (-sa * q.0 + ca * q.1));
                let mid = s(*c);
                if mid >= 0.0 {
                    mid + radius
                } else {
                    mid - radius
                }
            }
            _ => self
                .points()
                .into_iter()
                .map(s)
                .fold(0.0, |a: f64, b| if b.abs() > a.abs() { b } else { a }),
        }
    }

    /// The planar face of the loop in the backend's sketch plane (`Z = 0`), wound
    /// counter-clockwise: a polyline through [`GeometryBackend::profile`] (validated and
    /// oriented by [`polygon_points`], the evaluator's own rule), an outline or a circle
    /// (two exact half arcs, [`circle_outline`]) through [`GeometryBackend::profile_outline`].
    pub(crate) fn face<B: GeometryBackend + ?Sized>(
        &self,
        backend: &mut B,
    ) -> Result<Handle, String> {
        match self {
            Loop::Poly(p) => {
                let ccw = polygon_points(p).map_err(|m| format!("an invalid polygon: {m}"))?;
                kernel(backend.profile(&ccw))
            }
            Loop::Outline(o) => {
                let ccw = outline_ccw(o).map_err(|m| format!("an invalid outline: {m}"))?;
                kernel(backend.profile_outline(&ccw))
            }
            Loop::Ellipse { c, rx, ry, angle } => {
                if ![rx, ry].iter().all(|v| v.is_finite() && **v > 0.0) {
                    return Err("ellipse diameters must be finite and positive".to_string());
                }
                let mut h = kernel(backend.profile_ellipse(*rx, *ry))?;
                if *angle != 0.0 {
                    h = kernel(backend.rotate_z(h, *angle))?;
                }
                if *c != (0.0, 0.0) {
                    h = kernel(backend.translate(h, c.0, c.1, 0.0))?;
                }
                Ok(h)
            }
            Loop::Circle { c, r } => {
                if !(r.is_finite() && *r > 0.0) {
                    return Err(format!(
                        "a circle's diameter must be positive (got {})",
                        2.0 * r
                    ));
                }
                // datum's own `circle_profile` face (`geom::circle_outline`).
                kernel(backend.profile_outline(&circle_outline(*c, *r)))
            }
        }
    }
}
