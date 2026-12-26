//! The curves and surfaces of a body, and how far a piece of one is from flat.

use std::f64::consts::{PI, TAU};

use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_gp::{Ax1, Pnt, Vec3};

use super::vec3::{add, cross, dot, length, sub, times, V};
use crate::Result;

/// A place in the parameters of a part. A curve has only the first, a corner none.
pub type At = [f64; 2];
/// From and to, for each parameter.
pub type Range = [[f64; 2]; 2];

#[derive(Debug)]
pub enum Geometry {
    Corner(V),
    Curve(HCurve),
    /// An edge that has no curve of its own.
    CurveOnSurface(HCurve2d, HSurface),
    Surface(HSurface),
}

/// A point with its first derivatives, and the second ones by `uu`, `uv`, `vv`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Jet {
    pub p: V,
    pub d: [V; 2],
    pub dd: [V; 3],
}

/// The second derivatives of a piece by `uu`, `uv`, `vv`, each times half the length of the piece in both parameters it goes
/// by.
#[derive(Clone, Copy, Debug)]
pub struct Bend {
    /// No more than this anywhere.
    pub most: [f64; 3],
    /// No farther than this from those of the middle.
    pub change: [f64; 3],
}

impl Bend {
    fn new(most: [f64; 3], change: [f64; 3]) -> Bend {
        Bend { most, change: [0, 1, 2].map(|k| change[k].min(2.0 * most[k])) }
    }
    /// No point is farther than this from where the first derivatives of the middle lead.
    pub fn off(&self) -> f64 {
        let [uu, uv, vv] = self.most;
        0.5 * uu + uv + 0.5 * vv
    }
    /// How far the first derivative by this parameter changes, times half the length.
    pub fn turn(&self, parameter: usize) -> f64 {
        self.most[1] + self.most[2 * parameter]
    }
}

/// How much more than what was seen at a few places a second derivative may be between them.
pub(super) const UNSEEN: f64 = 1.5;

/// Nearly `half`: on the end of a piece itself a spline is evaluated in the span that begins there, and may be bent in quite
/// another way.
fn within(middle: f64, half: f64) -> f64 {
    (half * (1.0 - 1e-6)).min(half - 4.0 * f64::EPSILON * middle.abs()).max(0.0)
}

fn point(p: Pnt) -> V {
    [p.x(), p.y(), p.z()]
}
fn vector(v: Vec3) -> V {
    [v.x(), v.y(), v.z()]
}

impl Geometry {
    /// How many parameters it has.
    pub fn parameters(&self) -> usize {
        match self {
            Geometry::Corner(_) => 0,
            Geometry::Curve(_) | Geometry::CurveOnSurface(..) => 1,
            Geometry::Surface(_) => 2,
        }
    }

    pub fn jet(&self, at: At) -> Result<Jet> {
        Ok(match self {
            Geometry::Corner(p) => Jet { p: *p, ..Jet::default() },
            Geometry::Curve(c) => {
                let r = c.d2(at[0])?;
                Jet { p: point(r.p), d: [vector(r.d1), [0.0; 3]], dd: [vector(r.d2), [0.0; 3], [0.0; 3]] }
            }
            Geometry::CurveOnSurface(c, s) => {
                let r = c.d2(at[0])?;
                let s = s.d2(r.p.x(), r.p.y())?;
                let (su, sv) = (vector(s.d1u), vector(s.d1v));
                let (x, y) = (r.d1.x(), r.d1.y());
                let bend = add(times(vector(s.d2u), x * x), times(vector(s.d2v), y * y));
                let bend = add(bend, times(vector(s.d2uv), 2.0 * x * y));
                let bend = add(bend, add(times(su, r.d2.x()), times(sv, r.d2.y())));
                Jet { p: point(s.p), d: [add(times(su, x), times(sv, y)), [0.0; 3]], dd: [bend, [0.0; 3], [0.0; 3]] }
            }
            Geometry::Surface(s) => {
                let r = s.d2(at[0], at[1])?;
                Jet { p: point(r.p), d: [vector(r.d1u), vector(r.d1v)], dd: [vector(r.d2u), vector(r.d2uv), vector(r.d2v)] }
            }
        })
    }

    /// How a piece from `middle - half` to `middle + half` is bent. `jet` is that of the middle. For planes, circles and the
    /// surfaces made of them these are true bounds. Those of a polynomial are taken from a few places, with room for what
    /// lies between them.
    pub fn bend(&self, middle: At, half: At, jet: &Jet) -> Result<Bend> {
        let [a, b] = half;
        let scale = [a * a, a * b, b * b];
        let scaled = |x: [f64; 3]| [0, 1, 2].map(|k| x[k] * scale[k]);
        let known = match self {
            Geometry::Corner(_) => Some([[0.0; 3]; 2]),
            Geometry::Curve(c) => curve_bend(c).map(|most| [[most, 0.0, 0.0], [most * a, 0.0, 0.0]]),
            Geometry::CurveOnSurface(..) => None,
            Geometry::Surface(s) => surface_bend(s, middle[1], half),
        };
        if let Some([most, change]) = known {
            return Ok(Bend::new(scaled(most), scaled(change)));
        }
        let mut most = [0.0f64; 3];
        let mut change = [0.0f64; 3];
        let mut turned = [0.0f64; 2];
        let corners: &[[f64; 2]] = match self.parameters() {
            2 => &[[-1.0, -1.0], [1.0, -1.0], [-1.0, 1.0], [1.0, 1.0]],
            _ => &[[-1.0, 0.0], [1.0, 0.0]],
        };
        let mut see = |j: &Jet| {
            for k in 0..3 {
                most[k] = most[k].max(length(j.dd[k]));
                change[k] = change[k].max(length(sub(j.dd[k], jet.dd[k])));
            }
            for k in 0..2 {
                turned[k] = turned[k].max(length(sub(j.d[k], jet.d[k])));
            }
        };
        see(jet);
        for [x, y] in corners {
            see(&self.jet([middle[0] + x * within(middle[0], a), middle[1] + y * within(middle[1], b)])?);
        }
        let (mut most, mut change) = (scaled(most), scaled(change));
        // The first derivatives change by no more than the second ones allow. Where they do, a bend was missed.
        for (turned, sum) in [(turned[0] * a, most[0] + most[1]), (turned[1] * b, most[1] + most[2])] {
            let missed = (turned - sum).max(0.0);
            most = most.map(|x| x + missed);
            change = change.map(|x| x + missed);
        }
        Ok(Bend::new(most.map(|x| x * UNSEEN), change.map(|x| x * UNSEEN)))
    }

    /// Whether a piece of it is flat: a corner, a straight line or a part of a plane.
    pub fn is_flat(&self) -> bool {
        match self {
            Geometry::Corner(_) => true,
            Geometry::Curve(c) => matches!(untrimmed(c), Curve::Line(_)),
            Geometry::CurveOnSurface(c, s) => matches!(&**c, Curve2d::Line(_)) && normal_of_plane(s).is_some(),
            Geometry::Surface(s) => normal_of_plane(s).is_some(),
        }
    }
}

/// The direction square to all of the curve, if it lies in one plane and not on one line.
pub fn plane_of_curve(c: &Curve) -> Option<V> {
    let axis = |a: &Ax1| vector(Vec3::from_dir(a.direction()));
    let poles: Vec<V> = match untrimmed(c) {
        Curve::Circle(c) => return Some(axis(c.axis())),
        Curve::Ellipse(c) => return Some(axis(c.axis())),
        Curve::Bezier(c) => c.poles().iter().map(|p| point(*p)).collect(),
        Curve::BSpline(c) => c.poles().iter().map(|p| point(*p)).collect(),
        _ => return None,
    };
    let from = *poles.first()?;
    // The two ways from there that span the most.
    let far = poles.iter().map(|p| sub(*p, from)).max_by(|a, b| length(*a).total_cmp(&length(*b)))?;
    let square = poles.iter().map(|p| cross(far, sub(*p, from))).max_by(|a, b| length(*a).total_cmp(&length(*b)))?;
    let size = length(square);
    if size <= 1e-9 * length(far) {
        return None;
    }
    let square = times(square, 1.0 / size);
    poles.iter().all(|p| dot(square, sub(*p, from)).abs() < 1e-9).then_some(square)
}

/// The direction square to a plane.
pub fn normal_of_plane(s: &Surface) -> Option<V> {
    match s {
        Surface::Plane(p) => Some(vector(Vec3::from_dir(p.axis().direction()))),
        Surface::RectangularTrimmed(t) => normal_of_plane(t.basis_surface()),
        _ => None,
    }
}

pub fn untrimmed(c: &Curve) -> &Curve {
    match c {
        Curve::Trimmed(t) => untrimmed(t.basis_curve()),
        c => c,
    }
}

/// The largest second derivative of a line, a circle or an ellipse.
fn curve_bend(c: &Curve) -> Option<f64> {
    match untrimmed(c) {
        Curve::Line(_) => Some(0.0),
        Curve::Circle(c) => Some(c.radius()),
        Curve::Ellipse(e) => Some(e.major_radius()),
        _ => None,
    }
}

/// The largest cosine and the largest sine, without their signs, within `half` of `middle`.
fn largest_cos_sin(middle: f64, half: f64) -> (f64, f64) {
    // How near a multiple of pi comes to `x`.
    let off = |x: f64| (x - (x / PI).round() * PI).abs();
    let most = |x: f64| (off(x) - half).max(0.0).cos();
    (most(middle), most(middle - std::f64::consts::FRAC_PI_2))
}

/// The largest second derivatives of the surfaces of which that is known, around `v` by the second `half`, and how much
/// they change from the middle to the ends.
fn surface_bend(s: &Surface, v: f64, half: At) -> Option<[[f64; 3]; 2]> {
    let [a, b] = half;
    // From the largest radius of the turn, and how fast that grows and bends along `v`.
    let turned = |radius: f64, slope: f64, bend: f64| {
        [[radius, slope, bend], [radius * a + slope * b, slope * a + bend * b, bend * (a + b)]]
    };
    Some(match s {
        Surface::Plane(_) => [[0.0; 3]; 2],
        Surface::Cylinder(c) => turned(c.radius(), 0.0, 0.0),
        Surface::Cone(c) => {
            let slope = c.semi_angle().sin();
            turned((c.ref_radius() + v * slope).abs() + b * slope.abs(), slope.abs(), 0.0)
        }
        Surface::Sphere(s) => {
            let (cos, sin) = largest_cos_sin(v, b);
            turned(s.radius() * cos, s.radius() * sin, s.radius())
        }
        Surface::Torus(t) => {
            let sin = largest_cos_sin(v, b).1;
            // (On the inner side the turn is narrow, down to nothing in the middle of a ring without a hole.)
            let radius = |v: f64| t.major_radius() + t.minor_radius() * v.cos();
            let near = |at: f64| ((v - at) - ((v - at) / TAU).round() * TAU).abs() <= b;
            let ends = radius(v - b).abs().max(radius(v + b).abs());
            let outer = if near(0.0) { radius(0.0) } else { 0.0 };
            let inner = if near(PI) { radius(PI).abs() } else { 0.0 };
            turned(ends.max(outer).max(inner), t.minor_radius() * sin, t.minor_radius())
        }
        Surface::RectangularTrimmed(t) => return surface_bend(t.basis_surface(), v, half),
        // (Its second parameter runs along a line.)
        Surface::LinearExtrusion(e) => turned(curve_bend(e.basis_curve())?, 0.0, 0.0),
        _ => return None,
    })
}
