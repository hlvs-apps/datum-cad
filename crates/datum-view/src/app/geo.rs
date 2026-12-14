//! The little vector arithmetic the app needs.

pub type V = [f64; 3];

pub fn add(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] + b[i])
}

pub fn sub(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] - b[i])
}

pub fn scale(a: V, s: f64) -> V {
    a.map(|x| x * s)
}

pub fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn len(a: V) -> f64 {
    dot(a, a).sqrt()
}

pub fn unit(a: V) -> Option<V> {
    let l = len(a);
    (l > 1e-12).then(|| scale(a, 1.0 / l))
}

/// Any unit vector across `a`.
pub fn across(a: V) -> V {
    let other = if a[0].abs() < 0.7 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    unit(cross(a, other)).unwrap_or([0.0, 0.0, 1.0])
}

pub fn wide(p: [f32; 3]) -> V {
    p.map(f64::from)
}

pub use crate::viewport::math::{between_segments, on_triangle};
