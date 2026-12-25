//! Plain arithmetic of vectors.

pub(super) type V = [f64; 3];

pub(super) fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(super) fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub(super) fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub(super) fn times(a: V, k: f64) -> V {
    [a[0] * k, a[1] * k, a[2] * k]
}
/// `a + k b`.
pub(super) fn along(a: V, k: f64, b: V) -> V {
    [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]]
}
pub(super) fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub(super) fn length(a: V) -> f64 {
    dot(a, a).sqrt()
}

/// A turn and then a shift: from the frame of the one body into that of the other.
#[derive(Clone, Copy, Debug)]
pub(super) struct Move {
    rows: [V; 3],
    by: V,
}

impl Move {
    pub(super) fn new(t: &occt_gp::Trsf) -> Move {
        let to = |x: f64, y: f64, z: f64| {
            let (mut x, mut y, mut z) = (x, y, z);
            t.transforms_coords(&mut x, &mut y, &mut z);
            [x, y, z]
        };
        let by = to(0.0, 0.0, 0.0);
        let columns = [sub(to(1.0, 0.0, 0.0), by), sub(to(0.0, 1.0, 0.0), by), sub(to(0.0, 0.0, 1.0), by)];
        Move { rows: [0, 1, 2].map(|i| [columns[0][i], columns[1][i], columns[2][i]]), by }
    }
    pub(super) fn turned(&self, v: V) -> V {
        [dot(self.rows[0], v), dot(self.rows[1], v), dot(self.rows[2], v)]
    }
    pub(super) fn turned_back(&self, v: V) -> V {
        [0, 1, 2].map(|i| self.rows[0][i] * v[0] + self.rows[1][i] * v[1] + self.rows[2][i] * v[2])
    }
    pub(super) fn point(&self, p: V) -> V {
        add(self.turned(p), self.by)
    }
}
