// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Two surfaces and the four parameters of a point on both: what is needed to find such a point and to follow a crossing
//! line (`trace`). Not in OCCT.

use crate::adaptor::Surface;
use crate::Result;
use occt_gp::Pnt;

pub type V = [f64; 3];
/// u, v on the first surface, u, v on the second.
pub type Uv = [f64; 4];

fn xyz(p: &Pnt) -> V {
    [p.x(), p.y(), p.z()]
}
pub(super) fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub(super) fn along(a: V, d: V, t: f64) -> V {
    [a[0] + d[0] * t, a[1] + d[1] * t, a[2] + d[2] * t]
}
pub(super) fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(super) fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub(super) fn norm(a: V) -> f64 {
    dot(a, a).sqrt()
}
pub(super) fn unit(a: V, least: f64) -> Option<V> {
    let n = norm(a);
    (n > least).then(|| [a[0] / n, a[1] / n, a[2] / n])
}

/// The two surfaces, the range of their four parameters, and which of them close on themselves.
pub struct Two<'a> {
    s1: &'a Surface,
    s2: &'a Surface,
    pub lo: Uv,
    pub hi: Uv,
    pub closed: [bool; 4],
    /// No step of a walk changes a parameter by more.
    pub(super) step: Uv,
    pub(super) tol: f64,
    /// Who knows better where to begin the search for a point.
    pub guide: Option<&'a dyn Guide>,
}

/// Two surfaces that lie in one place but for a hair cross each other at angles so small that Newton's method finds a point
/// of both only from next to it.
pub trait Guide {
    /// A place beside the point on both surfaces that is near `x` and fulfils `fix`.
    fn near(&self, x: &Uv, fix: Option<&Fix>) -> Option<Uv>;
}

/// Point on either surface and the four derivatives.
pub struct Ders {
    pub p: V,
    pub q: V,
    pub d: [V; 4],
}

/// What a point on both surfaces has to fulfil besides.
pub enum Fix {
    /// One parameter has this value.
    Param(usize, f64),
    /// It lies this far from the point along the direction.
    Ahead(V, V, f64),
}

impl<'a> Two<'a> {
    pub fn tol(&self) -> f64 {
        self.tol
    }

    pub fn new(s1: &'a Surface, s2: &'a Surface, tol: f64) -> Result<Two<'a>> {
        let lo = [s1.first_u_parameter(), s1.first_v_parameter(), s2.first_u_parameter(), s2.first_v_parameter()];
        let hi = [s1.last_u_parameter(), s1.last_v_parameter(), s2.last_u_parameter(), s2.last_v_parameter()];
        let closed = [s1.is_u_closed()?, s1.is_v_closed()?, s2.is_u_closed()?, s2.is_v_closed()?];
        let step = std::array::from_fn(|i| (hi[i] - lo[i]) / 200.0);
        Ok(Two { s1, s2, lo, hi, closed, step, tol, guide: None })
    }

    pub fn surfaces(&self) -> [&'a Surface; 2] {
        [self.s1, self.s2]
    }

    /// The longest step of a walk, for each parameter.
    pub fn step(&self) -> Uv {
        self.step
    }

    pub fn width(&self, i: usize) -> f64 {
        self.hi[i] - self.lo[i]
    }

    pub fn ders(&self, x: &Uv) -> Option<Ders> {
        let (a, b) = (self.s1.d1(x[0], x[1]).ok()?, self.s2.d1(x[2], x[3]).ok()?);
        let v = |d: &occt_gp::Vec3| [d.x(), d.y(), d.z()];
        Some(Ders { p: xyz(&a.p), q: xyz(&b.p), d: [v(&a.d1u), v(&a.d1v), v(&b.d1u), v(&b.d1v)] })
    }

    /// Moves `x` to a point of both surfaces that fulfils `fix` (Newton). None where it does not get there.
    pub fn solve(&self, x: Uv, fix: &Fix) -> Option<Uv> {
        let mut x = self.guide.and_then(|g| g.near(&x, Some(fix))).unwrap_or(x);
        for _ in 0..30 {
            let g = self.ders(&x)?;
            let mut m = [[0.0; 5]; 4];
            for r in 0..3 {
                for c in 0..4 {
                    m[r][c] = if c < 2 { g.d[c][r] } else { -g.d[c][r] };
                }
                m[r][4] = g.q[r] - g.p[r];
            }
            match *fix {
                Fix::Param(k, value) => {
                    m[3][k] = 1.0;
                    m[3][4] = value - x[k];
                }
                Fix::Ahead(from, dir, far) => {
                    m[3][0] = dot(g.d[0], dir);
                    m[3][1] = dot(g.d[1], dir);
                    m[3][4] = far - dot(sub(g.p, from), dir);
                }
            }
            let mut most = 0.0f64;
            for (c, s) in gauss(m)?.into_iter().enumerate() {
                if !s.is_finite() || s.abs() > 0.2 * self.width(c) {
                    return None;
                }
                x[c] += s;
                most = most.max(s.abs());
            }
            if most < 1e-12 {
                break;
            }
        }
        let g = self.ders(&x)?;
        (norm(sub(g.p, g.q)) < 0.1 * self.tol).then_some(x)
    }

    /// The end `x` of a line from the other side of the seams it lies on. None where it lies on none, or where the line,
    /// which has the point `next` before, runs along the seam.
    pub fn over_seam(&self, x: &Uv, next: &Uv) -> Option<Uv> {
        let (mut o, mut any) = (*x, false);
        for i in (0..4).filter(|&i| self.closed[i]) {
            let e = 1e-7 * self.width(i);
            let along = (next[i] - x[i]).abs() < e;
            if (x[i] - self.lo[i]).abs() < e {
                o[i] = self.hi[i];
                any |= !along;
            } else if (x[i] - self.hi[i]).abs() < e {
                o[i] = self.lo[i];
                any |= !along;
            }
        }
        any.then_some(o)
    }

    pub fn same(&self, a: &Uv, b: &Uv) -> bool {
        (0..4).all(|i| (a[i] - b[i]).abs() <= 1e-6 * self.width(i))
    }
}

pub(super) fn gauss(mut m: [[f64; 5]; 4]) -> Option<Uv> {
    for c in 0..4 {
        let b = (c..4).max_by(|&i, &k| m[i][c].abs().total_cmp(&m[k][c].abs()))?;
        if m[b][c].abs() < 1e-12 {
            return None;
        }
        m.swap(b, c);
        let pivot = m[c];
        for (r, row) in m.iter_mut().enumerate() {
            if r != c {
                let f = row[c] / pivot[c];
                for q in c..5 {
                    row[q] -= f * pivot[q];
                }
            }
        }
    }
    Some(std::array::from_fn(|c| m[c][4] / m[c][c]))
}
