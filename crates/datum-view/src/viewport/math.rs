//! The few vector operations the view needs, in `f64`.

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

    /// The smallest and largest `n . p` over the box.
    pub fn range_along(&self, n: Vec3) -> (f64, f64) {
        let c = dot(n, self.center());
        let h = self.half();
        let r = n[0].abs() * h[0] + n[1].abs() * h[1] + n[2].abs() * h[2];
        (c - r, c + r)
    }
}
