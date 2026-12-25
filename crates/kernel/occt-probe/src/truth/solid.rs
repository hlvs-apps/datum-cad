// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Solids that have a formula: whether a point is inside, how far it is from the surface, where a line crosses it.

use super::space::{dot, norm, roots, Place, V3};
use std::f64::consts::PI;

/// The forms, each standing on z = 0 about the z axis, except the ball and the rings (about the origin), the block (in
/// the corner of the axes) and the half (x > 0).
#[derive(Clone, Copy, Debug)]
pub enum Form {
    Ball { r: f64 },
    Cylinder { r: f64, h: f64 },
    /// A cylinder whose two rims are rounded with the radius `edge`.
    RoundedCylinder { r: f64, h: f64, edge: f64 },
    Cone { bottom: f64, top: f64, h: f64 },
    Block { size: V3 },
    /// An ellipse with the half axes `across` and `along` (z), turned about the z axis at the distance `r`.
    Ring { r: f64, across: f64, along: f64, degrees: f64 },
    EllipticBar { a: f64, b: f64, h: f64 },
    /// A regular prism; `inner` is the distance from the axis to a side.
    Prism { sides: usize, inner: f64, h: f64 },
    Half,
}
use Form::*;

#[derive(Clone, Copy, Debug)]
pub struct Solid {
    pub form: Form,
    pub place: Place,
}

/// The directions of a prism's sides: the first corner is at 90 degrees.
fn sides(n: usize) -> impl Iterator<Item = (f64, f64)> {
    (0..n).map(move |i| {
        let w = PI / 2.0 + 2.0 * PI * (i as f64 + 0.5) / n as f64;
        (w.cos(), w.sin())
    })
}

fn in_ellipse(x: f64, y: f64, a: f64, b: f64) -> bool {
    x * x / (a * a) + y * y / (b * b) < 1.0
}

/// The angle of a point about the z axis, 0 to 360 degrees.
fn angle(x: f64, y: f64) -> f64 {
    let f = y.atan2(x) * 180.0 / PI;
    if f < 0.0 { f + 360.0 } else { f }
}

/// The signed distance to an ellipse with the half axes `a` and `b`, by the nearest point on it.
fn to_ellipse(x: f64, y: f64, a: f64, b: f64) -> f64 {
    let (x, y, a, b) = if a < b { (y.abs(), x.abs(), b, a) } else { (x.abs(), y.abs(), a, b) };
    if (a - b).abs() < 1e-12 {
        return x.hypot(y) - a;
    }
    let (near_x, near_y) = if y > 1e-14 && x > 1e-14 {
        let (mut lo, mut hi) = (-b * b + b * y, -b * b + (a * x).hypot(b * y));
        for _ in 0..100 {
            let t = 0.5 * (lo + hi);
            let f = (a * x / (t + a * a)).powi(2) + (b * y / (t + b * b)).powi(2) - 1.0;
            if f > 0.0 {
                lo = t;
            } else {
                hi = t;
            }
        }
        let t = 0.5 * (lo + hi);
        (a * a * x / (t + a * a), b * b * y / (t + b * b))
    } else if y > 1e-14 {
        (0.0, b)
    } else {
        let e = (a * a - b * b) / a;
        if x < e { (a * x / e, b * (1.0 - (x / e).powi(2)).max(0.0).sqrt()) } else { (a, 0.0) }
    };
    let v = (x - near_x).hypot(y - near_y);
    if in_ellipse(x, y, a, b) { -v } else { v }
}

/// The signed distance to an outline drawn up from z = 0 to `h`, by the one to the outline.
fn drawn_up(outline: f64, z: f64, h: f64) -> f64 {
    let end = (-z).max(z - h);
    outline.max(end).min(0.0) + outline.max(0.0).hypot(end.max(0.0))
}

impl Solid {
    /// The signed distance of a point to the surface, negative inside.
    pub fn distance(&self, world: V3) -> f64 {
        let p = self.place.local(world);
        let [x, y, z] = p;
        let u = x.hypot(y);
        match self.form {
            Ball { r } => norm(p) - r,
            Cylinder { r, h } => drawn_up(u - r, z, h),
            RoundedCylinder { r, h, edge } => drawn_up(u - (r - edge), z - edge, h - 2.0 * edge) - edge,
            Cone { bottom, top, h } => {
                let (half, y) = (h / 2.0, z - h / 2.0);
                let to_end = (u - u.min(if y < 0.0 { bottom } else { top }), y.abs() - half);
                let side = (top - bottom, 2.0 * half);
                let t = (((top - u) * side.0 + (half - y) * side.1) / (side.0 * side.0 + side.1 * side.1)).clamp(0.0, 1.0);
                let to_side = (u - top + side.0 * t, y - half + side.1 * t);
                let v = (to_end.0 * to_end.0 + to_end.1 * to_end.1).min(to_side.0 * to_side.0 + to_side.1 * to_side.1).sqrt();
                if to_side.0 < 0.0 && to_end.1 < 0.0 { -v } else { v }
            }
            Block { size } => {
                let q: V3 = std::array::from_fn(|i| (-p[i]).max(p[i] - size[i]));
                norm(q.map(|v| v.max(0.0))) + q[0].max(q[1]).max(q[2]).min(0.0)
            }
            Ring { r, across, along, degrees } => {
                let v = to_ellipse(u - r, z, across, along);
                let f = angle(x, y);
                if degrees >= 360.0 {
                    v
                } else if f > degrees {
                    // the nearer of the two end faces
                    let to_end = |g: f64| {
                        let (s, c) = (g * PI / 180.0).sin_cos();
                        to_ellipse(x * c + y * s - r, z, across, along).max(0.0).hypot(y * c - x * s)
                    };
                    to_end(0.0).min(to_end(degrees))
                } else {
                    v.max(-u * f.min(degrees - f) * PI / 180.0)
                }
            }
            EllipticBar { a, b, h } => drawn_up(to_ellipse(x, y, a, b), z, h),
            Prism { sides: n, inner, h } => {
                drawn_up(sides(n).map(|(c, s)| x * c + y * s - inner).fold(f64::MIN, f64::max), z, h)
            }
            Half => -x,
        }
    }

    pub fn holds(&self, world: V3) -> bool {
        let p = self.place.local(world);
        let [x, y, z] = p;
        let between = |h: f64| z > 0.0 && z < h;
        match self.form {
            Ball { r } => dot(p, p) < r * r,
            Cylinder { r, h } => between(h) && x * x + y * y < r * r,
            RoundedCylinder { r, h, edge } => {
                let u = x.hypot(y);
                let (up, out) = ((edge - z).max(z - (h - edge)), u - (r - edge));
                between(h) && u < r && (up <= 0.0 || out <= 0.0 || out * out + up * up < edge * edge)
            }
            Cone { bottom, top, h } => between(h) && x * x + y * y < (bottom + (top - bottom) * z / h).powi(2),
            Block { size } => (0..3).all(|i| p[i] > 0.0 && p[i] < size[i]),
            Ring { r, across, along, degrees } => {
                in_ellipse(x.hypot(y) - r, z, across, along) && (degrees >= 360.0 || angle(x, y) < degrees)
            }
            EllipticBar { a, b, h } => between(h) && in_ellipse(x, y, a, b),
            Prism { sides: n, inner, h } => between(h) && sides(n).all(|(c, s)| x * c + y * s < inner),
            Half => x > 0.0,
        }
    }

    /// A ball around the solid: its middle in the world, and its radius.
    pub fn around(&self) -> (V3, f64) {
        let up = |h: f64, r: f64| ([0.0, 0.0, h / 2.0], r.hypot(h / 2.0));
        let (middle, r) = match self.form {
            Ball { r } => ([0.0; 3], r),
            Cylinder { r, h } | RoundedCylinder { r, h, .. } => up(h, r),
            Cone { bottom, top, h } => up(h, bottom.max(top)),
            Block { size } => (size.map(|x| x / 2.0), norm(size) / 2.0),
            Ring { r, across, along, .. } => ([0.0; 3], r + across + along),
            EllipticBar { a, b, h } => up(h, a.max(b)),
            Prism { sides: n, inner, h } => up(h, inner / (PI / n as f64).cos()),
            Half => ([0.0; 3], 1e9),
        };
        (self.place.at(middle), r)
    }

    /// Adds the numbers t at which the line o + t d (d of length 1) may cross the surface; some lie beside the solid.
    pub fn crossings(&self, origin: V3, direction: V3, t: &mut Vec<f64>) {
        let (o, d) = (self.place.local(origin), self.place.local_direction(direction));
        // Where a value that is `at` in o and changes by `slope` along the line gets 0.
        let plane = |at: f64, slope: f64, t: &mut Vec<f64>| {
            if slope != 0.0 {
                t.push(-at / slope);
            }
        };
        let ends = |h: f64, t: &mut Vec<f64>| {
            plane(o[2], d[2], t);
            plane(o[2] - h, d[2], t);
        };
        let quadratic = |c: [f64; 3], t: &mut Vec<f64>| t.extend(roots(&c, -1e18, 1e18));
        // x^2 + y^2 along the line
        let round = [o[0] * o[0] + o[1] * o[1], 2.0 * (o[0] * d[0] + o[1] * d[1]), d[0] * d[0] + d[1] * d[1]];
        match self.form {
            Ball { r } => quadratic([dot(o, o) - r * r, 2.0 * dot(o, d), 1.0], t),
            Cylinder { r, h } => {
                quadratic([round[0] - r * r, round[1], round[2]], t);
                ends(h, t);
            }
            RoundedCylinder { r, h, edge } => {
                quadratic([round[0] - r * r, round[1], round[2]], t);
                ends(h, t);
                for z in [edge, h - edge] {
                    ring([o[0], o[1], o[2] - z], d, r - edge, edge, edge, t);
                }
            }
            Cone { bottom, top, h } => {
                let s = (top - bottom) / h;
                let g = bottom + s * o[2];
                quadratic([round[0] - g * g, round[1] - 2.0 * s * g * d[2], round[2] - s * s * d[2] * d[2]], t);
                ends(h, t);
            }
            Block { size } => {
                for i in 0..3 {
                    plane(o[i], d[i], t);
                    plane(o[i] - size[i], d[i], t);
                }
            }
            Ring { r, across, along, degrees } => {
                ring(o, d, r, across, along, t);
                if degrees < 360.0 {
                    for g in [0.0, degrees * PI / 180.0] {
                        let (s, c) = g.sin_cos();
                        plane(o[1] * c - o[0] * s, d[1] * c - d[0] * s, t);
                    }
                }
            }
            EllipticBar { a, b, h } => {
                let (p, q) = (1.0 / (a * a), 1.0 / (b * b));
                let c0 = o[0] * o[0] * p + o[1] * o[1] * q - 1.0;
                quadratic([c0, 2.0 * (o[0] * d[0] * p + o[1] * d[1] * q), d[0] * d[0] * p + d[1] * d[1] * q], t);
                ends(h, t);
            }
            Prism { sides: n, inner, h } => {
                for (c, s) in sides(n) {
                    plane(o[0] * c + o[1] * s - inner, d[0] * c + d[1] * s, t);
                }
                ends(h, t);
            }
            Half => plane(o[0], d[0], t),
        }
    }
}

/// Where the line o + t d crosses the ring of an ellipse with the half axes `p` (across) and `q` (z) at the distance `r`.
fn ring(o: V3, d: V3, r: f64, p: f64, q: f64, t: &mut Vec<f64>) {
    // Counted from the point of the line that is nearest to the middle: that keeps the numbers small.
    let start = -dot(o, d);
    let f: V3 = std::array::from_fn(|i| o[i] + start * d[i]);
    let reach = r + p.max(q);
    if dot(f, f) > reach * reach {
        return;
    }
    let w = p * p / (q * q);
    let u = [f[0] * f[0] + f[1] * f[1], 2.0 * (f[0] * d[0] + f[1] * d[1]), d[0] * d[0] + d[1] * d[1]];
    let g = [u[0] + w * f[2] * f[2] + r * r - p * p, u[1] + 2.0 * w * f[2] * d[2], u[2] + w * d[2] * d[2]];
    let k = 4.0 * r * r;
    let c = [
        g[0] * g[0] - k * u[0],
        2.0 * g[0] * g[1] - k * u[1],
        g[1] * g[1] + 2.0 * g[0] * g[2] - k * u[2],
        2.0 * g[1] * g[2],
        g[2] * g[2],
    ];
    t.extend(roots(&c, -1.01 * reach, 1.01 * reach).into_iter().map(|x| x + start));
}

/// How far the signed distance changes per mm in x, y and z.
pub fn slope(distance: impl Fn(V3) -> f64, p: V3) -> V3 {
    const STEP: f64 = 1e-6;
    std::array::from_fn(|k| {
        let (mut a, mut b) = (p, p);
        a[k] += STEP;
        b[k] -= STEP;
        (distance(a) - distance(b)) / (2.0 * STEP)
    })
}

#[cfg(test)]
mod tests {
    use super::super::space::{add, cross, scale, sub, unit, Random};
    use super::*;

    fn all() -> Vec<Solid> {
        let place = Place::moved([0.5, -1.0, 2.0]).after(&Place::turned([1.0, 2.0, 3.0], 40.0));
        let forms = [
            Ball { r: 3.0 },
            Cylinder { r: 3.0, h: 5.0 },
            RoundedCylinder { r: 3.0, h: 5.0, edge: 1.0 },
            Cone { bottom: 4.0, top: 1.0, h: 6.0 },
            Block { size: [3.0, 4.0, 5.0] },
            Ring { r: 4.0, across: 2.0, along: 1.0, degrees: 360.0 },
            Ring { r: 4.0, across: 1.0, along: 2.0, degrees: 250.0 },
            EllipticBar { a: 4.0, b: 2.0, h: 5.0 },
            Prism { sides: 5, inner: 3.0, h: 4.0 },
            Half,
        ];
        forms.map(|form| Solid { form, place }).to_vec()
    }

    #[test]
    fn inside_distance_and_crossings_say_the_same() {
        let mut r = Random(1);
        for s in all() {
            for _ in 0..300 {
                let p = [0; 3].map(|_| 12.0 * r.next() - 6.0);
                let v = s.distance(p);
                assert!(v.abs() < 1e-9 || s.holds(p) == (v < 0.0), "{s:?} {p:?} {v}");
                // A ball around p as large as the distance does not reach through the surface.
                let d = unit([0; 3].map(|_| r.next() - 0.5));
                let q = add(p, scale(d, 0.999 * v.abs()));
                assert_eq!(s.holds(p), s.holds(q), "{s:?} {p:?} {v}");
                // Inside changes along a line only where the line is said to cross.
                let mut t = vec![-40.0, 40.0];
                s.crossings(p, d, &mut t);
                t.sort_by(f64::total_cmp);
                for w in t.windows(2).filter(|w| w[1] - w[0] > 1e-6) {
                    let at = |k: f64| s.holds(add(p, scale(d, w[0] + k * (w[1] - w[0]))));
                    assert!(at(0.01) == at(0.5) && at(0.5) == at(0.99), "{s:?} {p:?} {d:?} {w:?}");
                }
            }
        }
    }

    #[test]
    fn a_solid_lies_in_the_ball_around_it() {
        let mut r = Random(2);
        for s in all().into_iter().filter(|s| !matches!(s.form, Half)) {
            let (c, reach) = s.around();
            for _ in 0..500 {
                let p = [0; 3].map(|_| 30.0 * r.next() - 15.0);
                assert!(!s.holds(p) || norm(sub(p, c)) <= reach, "{s:?} {p:?}");
            }
        }
    }

    #[test]
    fn the_distance_grows_by_one_per_mm() {
        let ball = Solid { form: Ball { r: 2.0 }, place: Place::HOME };
        let g = slope(|p| ball.distance(p), [3.0, 4.0, 0.0]);
        assert!((norm(g) - 1.0).abs() < 1e-8 && norm(cross(g, [0.6, 0.8, 0.0])) < 1e-8);
    }
}
