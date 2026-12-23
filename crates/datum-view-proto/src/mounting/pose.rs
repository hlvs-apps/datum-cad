//! A rigid motion.

use serde::{Deserialize, Serialize};

use crate::BBox;

type Vec3 = [f64; 3];

/// Where something stands, seen from its place: every point `p` of it is at `turn · p + shift`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    /// A unit quaternion `x, y, z, w` ([`Pose::turned`]). About the origin, or the pivot of a
    /// [`crate::Track`].
    #[serde(default = "no_turn", skip_serializing_if = "is_no_turn")]
    pub turn: [f64; 4],
    /// mm.
    #[serde(default)]
    pub shift: Vec3,
}

const NO_TURN: [f64; 4] = [0.0, 0.0, 0.0, 1.0];

fn no_turn() -> [f64; 4] {
    NO_TURN
}

fn is_no_turn(turn: &[f64; 4]) -> bool {
    *turn == NO_TURN
}

impl Default for Pose {
    fn default() -> Self {
        Pose::STILL
    }
}

impl Pose {
    /// In its place.
    pub const STILL: Pose = Pose {
        turn: NO_TURN,
        shift: [0.0; 3],
    };

    pub fn shifted(shift: Vec3) -> Pose {
        Pose {
            shift,
            ..Pose::STILL
        }
    }

    /// Turned about the origin by a rotation vector: along the axis, right-handed, as long as the
    /// angle in radians.
    pub fn turned(by: Vec3) -> Pose {
        let angle = norm(by);
        if !(angle.is_finite() && angle > 0.0) {
            return Pose::STILL;
        }
        let (s, w) = (0.5 * angle).sin_cos();
        let [x, y, z] = by.map(|v| v / angle * s);
        Pose {
            turn: [x, y, z, w],
            ..Pose::STILL
        }
    }

    /// Turned about `pivot`, then shifted.
    pub fn about(pivot: Vec3, turn: [f64; 4], shift: Vec3) -> Pose {
        if is_no_turn(&turn) {
            // Not a digit is lost where nothing turns.
            return Pose { turn, shift };
        }
        let back = rotate(turn, pivot);
        Pose {
            turn,
            shift: std::array::from_fn(|k| pivot[k] - back[k] + shift[k]),
        }
    }

    pub fn point(&self, p: Vec3) -> Vec3 {
        let p = rotate(self.turn, p);
        std::array::from_fn(|k| p[k] + self.shift[k])
    }

    pub fn direction(&self, v: Vec3) -> Vec3 {
        rotate(self.turn, v)
    }

    pub fn inverse(&self) -> Pose {
        let [x, y, z, w] = self.turn;
        let turn = [-x, -y, -z, w];
        Pose {
            turn,
            shift: rotate(turn, self.shift).map(|v| -v),
        }
    }

    /// This one first, then `next`.
    pub fn then(&self, next: &Pose) -> Pose {
        let ([ax, ay, az, aw], [bx, by, bz, bw]) = (next.turn, self.turn);
        Pose {
            turn: [
                aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
                aw * bw - ax * bx - ay * by - az * bz,
            ],
            shift: next.point(self.shift),
        }
    }

    /// Part of the way to another one, from 0 to 1: it turns the shorter way round and shifts in
    /// a straight line.
    pub fn toward(&self, to: &Pose, t: f64) -> Pose {
        if t.is_nan() || t <= 0.0 {
            return *self;
        }
        if t >= 1.0 {
            return *to;
        }
        Pose {
            turn: between(self.turn, to.turn, t),
            shift: std::array::from_fn(|k| self.shift[k] + (to.shift[k] - self.shift[k]) * t),
        }
    }

    /// So little that nobody could tell it from its place.
    pub fn is_still(&self) -> bool {
        self.is_near(1e-6, 1e-9)
    }

    /// Shifted by at most `mm`, and turned by an angle whose half has at most this sine.
    pub(super) fn is_near(&self, mm: f64, sine: f64) -> bool {
        let [x, y, z, _] = self.turn;
        norm(self.shift) <= mm && norm([x, y, z]) <= sine
    }

    /// The box around a box that stands like this.
    pub fn boxed(&self, b: &BBox) -> BBox {
        if is_no_turn(&self.turn) {
            let by = |v: Vec3| std::array::from_fn(|k| v[k] + self.shift[k]);
            return BBox {
                min: by(b.min),
                max: by(b.max),
            };
        }
        let corners = (0..8).map(|i| {
            let pick = |k: usize| if i >> k & 1 == 1 { b.max[k] } else { b.min[k] };
            self.point([pick(0), pick(1), pick(2)])
        });
        let nothing = BBox {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        };
        corners.fold(nothing, |all, c| BBox {
            min: std::array::from_fn(|k| all.min[k].min(c[k])),
            max: std::array::from_fn(|k| all.max[k].max(c[k])),
        })
    }
}

/// How far two turns are apart: the cosine of half the angle, 1 for the same.
pub(super) fn likeness(a: [f64; 4], b: [f64; 4]) -> f64 {
    (0..4).map(|k| a[k] * b[k]).sum::<f64>().abs()
}

fn between(a: [f64; 4], b: [f64; 4], t: f64) -> [f64; 4] {
    if a == b {
        return a;
    }
    let dot: f64 = (0..4).map(|k| a[k] * b[k]).sum();
    // The same turn has two quaternions; the nearer one is the shorter way.
    let sign = if dot < 0.0 { -1.0 } else { 1.0 };
    let half = dot.abs().min(1.0).acos();
    let (p, q) = match half > 1e-6 {
        true => (((1.0 - t) * half).sin(), (t * half).sin()),
        false => (1.0 - t, t),
    };
    let mix: [f64; 4] = std::array::from_fn(|k| p * a[k] + q * sign * b[k]);
    let l = mix.iter().map(|v| v * v).sum::<f64>().sqrt();
    mix.map(|v| v / l)
}

fn rotate(q: [f64; 4], p: Vec3) -> Vec3 {
    let [x, y, z, w] = q;
    let v = [x, y, z];
    let c = cross(v, p);
    let c = std::array::from_fn(|k| c[k] + w * p[k]);
    let c = cross(v, c);
    std::array::from_fn(|k| p[k] + 2.0 * c[k])
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub(super) fn norm(v: Vec3) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}
