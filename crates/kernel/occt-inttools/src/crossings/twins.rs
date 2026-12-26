// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Two cylinders, two cones or two rings that lie in one place but for a hair: the same body twice, moved or turned by a
//! little. Not in OCCT.
//!
//! Pieces of two such surfaces have to be tiny before their bounds tell which one is above the other, for each is bent
//! far more than they are apart. But the gap between the two is itself a smooth function of the parameters of the first,
//! and what it is bent is as little as what the bodies are moved. So the parameters of the first surface are cut in
//! rectangles, and the gap is looked at in each.

use std::f64::consts::TAU;

use occt_classify::pieces::vec3::{add, along, dot, length, sub, times, V};
use occt_geom::{GeomAdaptorSurface, SurfaceType};
use occt_gp::Ax3;
use occt_intss::intpatch::intersection::two::{Fix, Guide, Two, Uv};

use super::pair::{Gap, Verdict};

/// The place of a surface about an axis: in the frame `x`, `y`, `z` at `o`.
#[derive(Clone, Copy)]
struct Round {
    o: V,
    x: V,
    y: V,
    z: V,
    shape: Shape,
}

#[derive(Clone, Copy)]
enum Shape {
    /// Radius, sine and cosine of half the angle at the tip; a cylinder has 0 and 1.
    Straight(f64, f64, f64),
    /// The radius of the ring, and that of its tube.
    Ring(f64, f64),
}

/// Value, first and second derivatives: 1, u, v, uu, uv, vv.
type Jet = [V; 6];

impl Round {
    fn new(s: &GeomAdaptorSurface) -> Option<Round> {
        let (at, shape): (Ax3, Shape) = match s.get_type() {
            SurfaceType::Cylinder => {
                let c = s.cylinder().ok()?;
                (*c.position(), Shape::Straight(c.radius(), 0.0, 1.0))
            }
            SurfaceType::Cone => {
                let c = s.cone().ok()?;
                (*c.position(), Shape::Straight(c.ref_radius(), c.semi_angle().sin(), c.semi_angle().cos()))
            }
            SurfaceType::Torus => {
                let t = s.torus().ok()?;
                (*t.position(), Shape::Ring(t.major_radius(), t.minor_radius()))
            }
            _ => return None,
        };
        let dir = |d: &occt_gp::Dir| [d.x(), d.y(), d.z()];
        let o = at.location();
        Some(Round { o: [o.x(), o.y(), o.z()], x: dir(at.x_direction()), y: dir(at.y_direction()), z: dir(at.direction()), shape })
    }

    /// The point at `u`, `v` with its derivatives.
    fn jet(&self, u: f64, v: f64) -> Jet {
        let (sin, cos) = u.sin_cos();
        let e = add(times(self.x, cos), times(self.y, sin));
        let de = add(times(self.x, -sin), times(self.y, cos));
        let (sin, cos) = v.sin_cos();
        // The distance from the axis and the height: values, first and second derivatives.
        let (far, high) = match self.shape {
            Shape::Straight(r, s, c) => ([r + v * s, s, 0.0], [v * c, c, 0.0]),
            Shape::Ring(big, r) => ([big + r * cos, -r * sin, -r * cos], [r * sin, r * cos, -r * sin]),
        };
        let on = |k: usize| add(times(e, far[k]), times(self.z, high[k]));
        [add(self.o, on(0)), times(de, far[0]), on(1), times(e, -far[0]), times(de, far[1]), on(2)]
    }

    /// How far the points of `p` lie outside, with the derivatives of that.
    fn gap(&self, p: &Jet) -> [f64; 6] {
        let to = sub(p[0], self.o);
        let (x, y, high) = (dot(to, self.x), dot(to, self.y), dot(to, self.z));
        let wide = x.hypot(y);
        let e = times(add(times(self.x, x), times(self.y, y)), 1.0 / wide);
        let round = times(add(times(self.x, -y), times(self.y, x)), 1.0 / wide);
        // The gap, its direction, and how the surface is bent there round the axis and across.
        let (gap, n, bent, (across, tight)) = match self.shape {
            Shape::Straight(r, s, c) => ((wide - r) * c - high * s, sub(times(e, c), times(self.z, s)), c / wide, ([0.0; 3], 0.0)),
            Shape::Ring(big, r) => {
                let far = (wide - big).hypot(high);
                let (cos, sin) = ((wide - big) / far, high / far);
                (far - r, add(times(e, cos), times(self.z, sin)), cos / wide, (sub(times(self.z, cos), times(e, sin)), 1.0 / far))
            }
        };
        let bend = |i: usize, k: usize| bent * dot(round, p[i]) * dot(round, p[k]) + tight * dot(across, p[i]) * dot(across, p[k]);
        [gap, dot(n, p[1]), dot(n, p[2]), dot(n, p[3]) + bend(1, 1), dot(n, p[4]) + bend(1, 2), dot(n, p[5]) + bend(2, 2)]
    }

    /// The parameters of the nearest point.
    fn foot(&self, p: V) -> [f64; 2] {
        let to = sub(p, self.o);
        let (x, y, high) = (dot(to, self.x), dot(to, self.y), dot(to, self.z));
        let wide = x.hypot(y);
        let v = match self.shape {
            Shape::Straight(r, s, c) => (wide - r) * s + high * c,
            Shape::Ring(big, _) => high.atan2(wide - big),
        };
        [y.atan2(x), v]
    }

    fn far(&self, v: f64) -> f64 {
        match self.shape {
            Shape::Straight(r, s, _) => r + v * s,
            Shape::Ring(big, r) => big + r * v.cos(),
        }
    }
}

/// The gap from the second surface to the first one, by the parameters of the first.
pub(crate) struct Twins {
    a: Round,
    b: Round,
    /// Which way the parameters of the second go, and where they begin.
    sign: [f64; 2],
    from: [f64; 2],
    /// No point is farther from its twin, and no derivative of the way between the two is larger, by `u` and by `v / long`.
    apart: f64,
    long: f64,
    /// The part of `v` that is looked at.
    range: [f64; 2],
}

/// A rectangle of the parameters of the first surface: middle and halves.
#[derive(Clone, Copy)]
pub(super) struct Rect {
    pub middle: [f64; 2],
    pub half: [f64; 2],
}

/// The surfaces are twins only if they are bent less than this within the width of the gap.
const NEAR: f64 = 0.05;

impl Twins {
    /// None if the two are not in nearly one place.
    pub fn new(s: [&GeomAdaptorSurface; 2], two: &Two<'_>) -> Option<Twins> {
        let (a, b) = (Round::new(s[0])?, Round::new(s[1])?);
        let turn = if dot(a.z, b.z) < 0.0 { -1.0 } else { 1.0 };
        let hand = |r: &Round| dot(occt_classify::pieces::vec3::cross(r.x, r.y), r.z).signum();
        let sign = [hand(&a) * hand(&b) * turn, turn];
        let from_u = dot(a.x, b.y).atan2(dot(a.x, b.x));
        let to = sub(a.o, b.o);
        let ends = [two.lo[1], two.hi[1]];
        // How far the frames are turned against each other.
        let (sin, cos) = from_u.sin_cos();
        let dx = length(sub(a.x, add(times(b.x, cos), times(b.y, sin))));
        let dy = length(sub(a.y, times(add(times(b.x, -sin), times(b.y, cos)), sign[0])));
        let twist = dx.hypot(dy);
        let dz = sub(a.z, times(b.z, turn));
        let (from_v, apart, long, range, bend) = match (a.shape, b.shape) {
            (Shape::Straight(r, s, c), Shape::Straight(q, t, d)) => {
                let from_v = dot(to, b.z) * d + (r - q) * t;
                let rest = along(to, -from_v * d, b.z);
                let lean = sub(times(a.z, c), times(b.z, turn * d));
                let at = |v: f64| {
                    let wide = (r - q - from_v * t + v * (s - turn * t)).abs();
                    length(along(rest, v, lean)) + wide + a.far(v).abs() * twist
                };
                let long = 0.5 * (ends[1] - ends[0]);
                let apart = at(ends[0]).max(at(ends[1]));
                // Beside its tip a cone is bent more than any gap is narrow.
                let mut range = ends;
                let least = apart * c.abs() / NEAR;
                if s != 0.0 {
                    let tip = (least - r) / s;
                    range[usize::from(s < 0.0)] = if s > 0.0 { range[0].max(tip) } else { range[1].min(tip) };
                }
                let wide = a.far(range[0]).min(a.far(range[1]));
                (from_v, apart, long, range, d.abs() / wide)
            }
            (Shape::Ring(big, r), Shape::Ring(other, q)) => {
                let apart = length(to) + (big - other).abs() + 2.0 * (r - q).abs() + (big + r) * twist + r * length(dz);
                let thin = big - r;
                (0.0, apart, 1.0, ends, if thin > 0.0 { (1.0 / thin).max(1.0 / r) } else { f64::INFINITY })
            }
            _ => return None,
        };
        let is_near = bend > 0.0 && apart * bend <= NEAR * 1.000001 && range[0] < range[1];
        is_near.then_some(Twins { a, b, sign, from: [from_u, from_v], apart, long, range })
    }

    /// The part of `v` that is left, beside the tip of a cone.
    pub fn rest(&self, two: &Two<'_>) -> Option<[f64; 2]> {
        let (low, high) = ([two.lo[1], self.range[0]], [self.range[1], two.hi[1]]);
        [low, high].into_iter().find(|r| r[0] < r[1])
    }

    fn twin(&self, [u, v]: [f64; 2]) -> [f64; 2] {
        [self.sign[0] * u + self.from[0], self.sign[1] * v + self.from[1]]
    }

    /// How far the parameters of the foot of a point may be from those of its twin.
    fn slack(&self) -> [f64; 2] {
        let far = self.a.far(self.range[0]).min(self.a.far(self.range[1]));
        match self.a.shape {
            Shape::Straight(..) => [2.0 * self.apart / far, 2.0 * self.apart],
            Shape::Ring(big, r) => [2.0 * self.apart / (big - r), 2.0 * self.apart / r],
        }
    }

    /// The rectangles of the first surface whose twins lie in the range of the second one.
    pub(super) fn rects(&self, two: &Two<'_>, tol: f64) -> Vec<Rect> {
        // They are one: which is above the other is but rounding.
        if self.apart < 0.5 * tol {
            return Vec::new();
        }
        let slack = self.slack();
        let is_ring = matches!(self.a.shape, Shape::Ring(..));
        let parts = |i: usize, own: [f64; 2]| -> Vec<[f64; 2]> {
            let turns = if i == 0 || is_ring { -3..=3 } else { 0..=0 };
            let mut out = Vec::new();
            for k in turns {
                let back = |x: f64| (x + k as f64 * TAU - self.from[i]) * self.sign[i];
                let (x, y) = (back(two.lo[2 + i] - slack[i]), back(two.hi[2 + i] + slack[i]));
                let part = [own[0].max(x.min(y)), own[1].min(x.max(y))];
                if part[0] < part[1] {
                    // Not much more than a radian at once.
                    let count = if i == 0 || is_ring { (part[1] - part[0]).ceil() } else { 1.0 };
                    let wide = (part[1] - part[0]) / count;
                    out.extend((0..count as usize).map(|n| [part[0] + wide * n as f64, part[0] + wide * (n + 1) as f64]));
                }
            }
            out
        };
        let (us, vs) = (parts(0, [two.lo[0], two.hi[0]]), parts(1, self.range));
        let rect = |[u0, u1]: [f64; 2], [v0, v1]: [f64; 2]| Rect { middle: [0.5 * (u0 + u1), 0.5 * (v0 + v1)], half: [0.5 * (u1 - u0), 0.5 * (v1 - v0)] };
        us.iter().flat_map(|u| vs.iter().map(move |v| rect(*u, *v))).collect()
    }

    /// How large a rectangle is, about.
    pub(super) fn size(&self, r: &Rect) -> f64 {
        let v = match self.a.shape {
            Shape::Straight(..) => r.half[1],
            Shape::Ring(_, small) => r.half[1] * small,
        };
        (r.half[0] * self.a.far(r.middle[1]).abs()).max(v)
    }

    /// Middle and halves for the four parameters.
    pub(super) fn place(&self, r: &Rect, two: &Two<'_>) -> (Uv, Uv) {
        let (mut on, slack) = (self.twin(r.middle), self.slack());
        for i in 0..2 {
            if i == 0 || matches!(self.a.shape, Shape::Ring(..)) {
                let middle = 0.5 * (two.lo[2 + i] + two.hi[2 + i]);
                on[i] -= ((on[i] - middle) / TAU).round() * TAU;
            }
        }
        ([r.middle[0], r.middle[1], on[0], on[1]], [r.half[0], r.half[1], r.half[0] + slack[0], r.half[1] + slack[1]])
    }

    pub(super) fn judge(&self, r: &Rect, tol: f64) -> Verdict {
        let ([u, v], h) = (r.middle, r.half);
        let gap = self.b.gap(&self.a.jet(u, v));
        // The gap is the way from the twin times the normal, but for what the second surface is bent within this way. The third
        // derivatives of a product of two that are no larger than 1 and `apart` are no larger than 8 `apart`; half of that
        // is added for the bend.
        let long = match self.a.shape {
            Shape::Straight(_, s, _) if s != 0.0 => self.long.min(self.a.far(v - h[1]).min(self.a.far(v + h[1])).max(1e-300) / s.abs()),
            _ => self.long,
        };
        let w = [h[0], h[1] / long];
        let wide = w[0] + w[1];
        let third = 12.0 * self.apart;
        let wrong = w.map(|w| 0.5 * third * w * wide * wide);
        let slope = [gap[1] * h[0], gap[2] * h[1]];
        let bends = [gap[3] * h[0] * h[0], gap[4] * h[0] * h[1], gap[5] * h[1] * h[1]];
        let gap = Gap { q: gap[0], g: slope, h: bends, error: third / 6.0 * wide.powi(3), wrong: Some(wrong) };
        gap.told(tol).unwrap_or_else(|| {
            let part = [0, 1].map(|i| slope[i].abs() + 0.5 * bends[2 * i].abs() + 0.5 * bends[1].abs() + wrong[i]);
            Verdict::Open(Some((true, usize::from(part[1] > part[0]))))
        })
    }
}

impl Guide for Twins {
    fn near(&self, x: &Uv, fix: Option<&Fix>) -> Option<Uv> {
        let mut at = [x[0], x[1]];
        if at[1] < self.range[0] || at[1] > self.range[1] {
            return None;
        }
        for _ in 0..12 {
            let p = self.a.jet(at[0], at[1]);
            let [gap, slope @ .., _, _, _] = self.b.gap(&p);
            let step = match fix {
                // The shortest way.
                None => {
                    let g = [slope[0], slope[1] * self.long];
                    let part = -gap / (g[0] * g[0] + g[1] * g[1]);
                    [part * g[0], part * g[1] * self.long]
                }
                Some(&Fix::Param(i, value)) => {
                    let k = i % 2;
                    let sign = if i < 2 { 1.0 } else { self.sign[k] };
                    let mut step = [x[k] + (value - x[i]) * sign - at[k]; 2];
                    step[1 - k] = -(gap + slope[k] * step[k]) / slope[1 - k];
                    step
                }
                Some(&Fix::Ahead(from, dir, far)) => {
                    let (a, b) = (dot(p[1], dir), dot(p[2], dir));
                    let miss = far - dot(sub(p[0], from), dir);
                    let det = slope[0] * b - slope[1] * a;
                    [(-gap * b - slope[1] * miss) / det, (slope[0] * miss + gap * a) / det]
                }
            };
            for k in 0..2 {
                at[k] += step[k];
            }
            // (Not farther than a line is straight, about.)
            let away = [(at[0] - x[0]).abs(), (at[1] - x[1]).abs() / self.long];
            if !(away[0] < 0.5 && away[1] < 1.0) {
                return None;
            }
            if step[0].abs() + step[1].abs() / self.long < 1e-13 {
                break;
            }
        }
        // It lies on both surfaces now, so its foot on the second one is the point itself.
        let foot = self.b.foot(self.a.jet(at[0], at[1])[0]);
        let is_ring = matches!(self.b.shape, Shape::Ring(..));
        let [u, v] = [0, 1].map(|k| match k == 0 || is_ring {
            true => foot[k] - ((foot[k] - x[2 + k]) / TAU).round() * TAU,
            false => foot[k],
        });
        Some([at[0], at[1], u, v])
    }
}
