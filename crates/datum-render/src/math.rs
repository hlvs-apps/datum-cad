//! The few vector operations the view needs, in `f64`.

use datum_view_proto::Pose;

pub type Vec3 = [f64; 3];

pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

/// `a + b * s`.
pub fn along(a: Vec3, b: Vec3, s: f64) -> Vec3 {
    add(a, scale(b, s))
}

pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn length(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

pub fn lerp(a: Vec3, b: Vec3, t: f64) -> Vec3 {
    add(scale(a, 1.0 - t), scale(b, t))
}

/// `None` for a vector without a direction (zero, or not finite).
pub fn unit(a: Vec3) -> Option<Vec3> {
    let l = length(a);
    (l.is_finite() && l > 1e-12).then(|| scale(a, 1.0 / l))
}

pub fn finite(a: Vec3) -> bool {
    a.iter().all(|x| x.is_finite())
}

pub fn wide(a: [f32; 3]) -> Vec3 {
    a.map(f64::from)
}

pub fn narrow(a: Vec3) -> [f32; 3] {
    a.map(|x| x as f32)
}

/// Two unit vectors that span the plane with unit normal `n`, with `u x v = n`.
pub fn plane_axes(n: Vec3) -> (Vec3, Vec3) {
    // The axis least along n, so the cross product is never short.
    let a = if n[0].abs() <= n[1].abs() && n[0].abs() <= n[2].abs() {
        [1.0, 0.0, 0.0]
    } else if n[1].abs() <= n[2].abs() {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let u = unit(cross(a, n)).unwrap_or([1.0, 0.0, 0.0]);
    (u, cross(n, u))
}

/// The point of triangle `t` nearest to `p` (Ericson, Real-Time Collision Detection, 5.1.5).
pub fn on_triangle(p: Vec3, [a, b, c]: [Vec3; 3]) -> Vec3 {
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return add(a, scale(ab, d1 / (d1 - d3)));
    }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return add(a, scale(ac, d2 / (d2 - d6)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return add(b, scale(sub(c, b), w));
    }
    let sum = va + vb + vc;
    if sum.abs() < 1e-300 {
        return a;
    }
    add(a, add(scale(ab, vb / sum), scale(ac, vc / sum)))
}

/// The nearest points of two segments (Ericson, 5.1.9).
pub fn between_segments([p1, q1]: [Vec3; 2], [p2, q2]: [Vec3; 2]) -> [Vec3; 2] {
    let (d1, d2, r) = (sub(q1, p1), sub(q2, p2), sub(p1, p2));
    let (a, e, f) = (dot(d1, d1), dot(d2, d2), dot(d2, r));
    let clamp = |x: f64| x.clamp(0.0, 1.0);
    let (s, t) = if a <= 1e-18 && e <= 1e-18 {
        (0.0, 0.0)
    } else if a <= 1e-18 {
        (0.0, clamp(f / e))
    } else {
        let c = dot(d1, r);
        if e <= 1e-18 {
            (clamp(-c / a), 0.0)
        } else {
            let b = dot(d1, d2);
            let denom = a * e - b * b;
            let s = if denom > 1e-12 * a * e {
                clamp((b * f - c * e) / denom)
            } else {
                0.0
            };
            let t = (b * s + f) / e;
            if t < 0.0 {
                (clamp(-c / a), 0.0)
            } else if t > 1.0 {
                (clamp((b - c) / a), 1.0)
            } else {
                (s, t)
            }
        }
    };
    [add(p1, scale(d1, s)), add(p2, scale(d2, t))]
}

/// An axis-aligned box; [`Aabb::EMPTY`] contains nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    pub min: [f32; 3],
    pub max: [f32; 3],
}

impl Aabb {
    pub const EMPTY: Aabb = Aabb {
        min: [f32::INFINITY; 3],
        max: [f32::NEG_INFINITY; 3],
    };

    pub fn is_empty(&self) -> bool {
        self.min[0] > self.max[0]
    }

    pub fn holds(&self, p: Vec3) -> bool {
        (0..3).all(|k| f64::from(self.min[k]) <= p[k] && p[k] <= f64::from(self.max[k]))
    }

    pub fn grow(&mut self, p: [f32; 3]) {
        for k in 0..3 {
            self.min[k] = self.min[k].min(p[k]);
            self.max[k] = self.max[k].max(p[k]);
        }
    }

    pub fn merge(&mut self, o: &Aabb) {
        for k in 0..3 {
            self.min[k] = self.min[k].min(o.min[k]);
            self.max[k] = self.max[k].max(o.max[k]);
        }
    }

    pub fn center(&self) -> Vec3 {
        std::array::from_fn(|k| 0.5 * (f64::from(self.min[k]) + f64::from(self.max[k])))
    }

    pub fn half(&self) -> Vec3 {
        std::array::from_fn(|k| 0.5 * (f64::from(self.max[k]) - f64::from(self.min[k])))
    }

    pub fn diagonal(&self) -> f64 {
        if self.is_empty() {
            0.0
        } else {
            2.0 * length(self.half())
        }
    }

    pub fn corners(&self) -> [Vec3; 8] {
        std::array::from_fn(|i| {
            std::array::from_fn(|k| {
                f64::from(if i >> k & 1 == 0 {
                    self.min[k]
                } else {
                    self.max[k]
                })
            })
        })
    }

    /// Around the box when it stands somewhere else.
    pub fn moved(&self, pose: &Pose) -> Aabb {
        let mut out = Aabb::EMPTY;
        if !self.is_empty() {
            self.corners()
                .into_iter()
                .for_each(|c| out.grow(narrow(pose.point(c))));
        }
        out
    }

    /// The smallest and largest `n . p` over the box.
    pub fn range_along(&self, n: Vec3) -> (f64, f64) {
        let c = dot(n, self.center());
        let h = self.half();
        let r = n[0].abs() * h[0] + n[1].abs() * h[1] + n[2].abs() * h[2];
        (c - r, c + r)
    }
}
