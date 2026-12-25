// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Points, places and the roots of polynomials. Written on its own, so that no fault of the kernel can get in.

pub type V3 = [f64; 3];

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale(a: V3, s: f64) -> V3 {
    a.map(|x| x * s)
}

pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

pub fn unit(a: V3) -> V3 {
    scale(a, 1.0 / norm(a))
}

/// Two directions square to `d` and to each other.
pub fn frame(d: V3) -> (V3, V3) {
    let u = unit(cross(d, if d[0].abs() < 0.7 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] }));
    (u, cross(d, u))
}

/// Where a solid stands: turned (or mirrored) by the rows `r`, then moved by `t`.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub r: [V3; 3],
    pub t: V3,
}

impl Place {
    pub const HOME: Place = Place { r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] };

    pub fn moved(t: V3) -> Place {
        Place { t, ..Place::HOME }
    }

    /// Mirrored at the plane x = 0.
    pub fn mirror_x() -> Place {
        Place { r: [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], ..Place::HOME }
    }

    /// Turned about an axis through the origin.
    pub fn turned(axis: V3, degrees: f64) -> Place {
        let a = unit(axis);
        let (s, c) = (degrees * std::f64::consts::PI / 180.0).sin_cos();
        let k = 1.0 - c;
        let r = [
            [c + a[0] * a[0] * k, a[0] * a[1] * k - a[2] * s, a[0] * a[2] * k + a[1] * s],
            [a[1] * a[0] * k + a[2] * s, c + a[1] * a[1] * k, a[1] * a[2] * k - a[0] * s],
            [a[2] * a[0] * k - a[1] * s, a[2] * a[1] * k + a[0] * s, c + a[2] * a[2] * k],
        ];
        Place { r, ..Place::HOME }
    }

    /// First `inner`, then this.
    pub fn after(&self, inner: &Place) -> Place {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, x) in row.iter_mut().enumerate() {
                *x = (0..3).map(|k| self.r[i][k] * inner.r[k][j]).sum();
            }
        }
        Place { r, t: self.at(inner.t) }
    }

    /// A point of the solid, in the world.
    pub fn at(&self, p: V3) -> V3 {
        add([dot(self.r[0], p), dot(self.r[1], p), dot(self.r[2], p)], self.t)
    }

    /// A direction of the world, seen from the solid.
    pub fn local_direction(&self, d: V3) -> V3 {
        std::array::from_fn(|j| (0..3).map(|i| self.r[i][j] * d[i]).sum())
    }

    /// A point of the world, seen from the solid.
    pub fn local(&self, p: V3) -> V3 {
        self.local_direction(sub(p, self.t))
    }
}

fn eval(c: &[f64], t: f64) -> f64 {
    c.iter().rev().fold(0.0, |v, k| v * t + k)
}

/// The roots of `c[0] + c[1] t + ... + c[n] t^n` between `lo` and `hi`, in rising order, for n up to 4. The roots of the
/// derivative part the range into pieces with one root at most. A root where the sign does not change is left out.
pub fn roots(c: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    let n = c.iter().rposition(|&x| x != 0.0).unwrap_or(0);
    let c = &c[..=n];
    let within = |t: &f64| *t > lo && *t < hi;
    match n {
        0 => vec![],
        1 => vec![-c[0] / c[1]].into_iter().filter(within).collect(),
        2 => {
            let (a, b) = (c[2], c[1] / 2.0);
            let d = b * b - a * c[0];
            if d <= 0.0 {
                return vec![];
            }
            let q = -(b + if b < 0.0 { -d.sqrt() } else { d.sqrt() });
            let x = q / a;
            let y = if q != 0.0 { c[0] / q } else { -x };
            [x.min(y), x.max(y)].into_iter().filter(within).collect()
        }
        _ => {
            let slope: Vec<f64> = (1..=n).map(|i| i as f64 * c[i]).collect();
            let mut stops = vec![lo];
            stops.extend(roots(&slope, lo, hi));
            stops.push(hi);
            stops.windows(2).filter_map(|w| root_between(c, &slope, w[0], w[1])).collect()
        }
    }
}

/// Newton's steps, held between `a` and `b` by halving.
fn root_between(c: &[f64], slope: &[f64], mut a: f64, mut b: f64) -> Option<f64> {
    let low_at_a = eval(c, a) < 0.0;
    if low_at_a == (eval(c, b) < 0.0) {
        return None;
    }
    let mut x = 0.5 * (a + b);
    for _ in 0..80 {
        let f = eval(c, x);
        if f == 0.0 {
            break;
        }
        if (f < 0.0) == low_at_a {
            a = x;
        } else {
            b = x;
        }
        if b - a < 1e-13 * (1.0 + x.abs()) {
            break;
        }
        let mut y = x - f / eval(slope, x);
        if !(y > a && y < b) {
            y = 0.5 * (a + b);
        }
        let done = (y - x).abs() < 1e-14 * (1.0 + x.abs());
        x = y;
        if done {
            break;
        }
    }
    Some(x)
}

/// Even numbers between 0 and 1 (splitmix64).
pub struct Random(pub u64);

impl Random {
    pub fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_polynomial_gives_back_its_roots() {
        // (t - 1)(t - 2)(t + 3)(t - 10) and (t - 1)(t - 2)
        let near = |a: &[f64], b: &[f64]| a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12);
        let c = [-60.0, 76.0, -7.0, -10.0, 1.0];
        assert!(near(&roots(&c, -100.0, 100.0), &[-3.0, 1.0, 2.0, 10.0]), "{:?}", roots(&c, -100.0, 100.0));
        assert!(near(&roots(&c, 0.0, 5.0), &[1.0, 2.0]));
        assert!(near(&roots(&[2.0, -3.0, 1.0, 0.0, 0.0], -9.0, 9.0), &[1.0, 2.0]));
        assert!(roots(&[1.0, 0.0, 1.0], -9.0, 9.0).is_empty() && roots(&[0.0], -9.0, 9.0).is_empty());
    }

    #[test]
    fn a_place_and_its_way_back() {
        let p = Place::moved([1.0, 2.0, 3.0]).after(&Place::turned([1.0, 2.0, -1.0], 77.0)).after(&Place::mirror_x());
        let q = [0.3, -4.0, 5.0];
        assert!(norm(sub(p.local(p.at(q)), q)) < 1e-14);
        let quarter = Place::turned([0.0, 0.0, 1.0], 90.0).at([1.0, 0.0, 0.0]);
        assert!(norm(sub(quarter, [0.0, 1.0, 0.0])) < 1e-15);
    }
}
