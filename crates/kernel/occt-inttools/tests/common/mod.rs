// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Where OCCT's curve leaves its crossing line, the port has another one. This measures both.

use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomCurve, GeomSurface, HSurface};
use occt_gp::{Pnt, Pnt2d};

/// A curve, by its parameters: its place, and its parameters on both faces.
pub struct Line<'a> {
    pub at: Box<dyn Fn(f64) -> (Pnt, Pnt2d, Pnt2d) + 'a>,
    pub ends: [f64; 2],
}

pub const N: usize = 400;

impl<'a> Line<'a> {
    pub fn new(c: &'a dyn GeomCurve, p1: &'a dyn GeomCurve2d, p2: &'a dyn GeomCurve2d) -> Line<'a> {
        let at = move |t: f64| (c.d0(t).unwrap(), p1.d0(t).unwrap(), p2.d0(t).unwrap());
        Line { at: Box::new(at), ends: [c.first_parameter(), c.last_parameter()] }
    }

    pub fn parameter(&self, i: usize) -> f64 {
        self.ends[0] + (self.ends[1] - self.ends[0]) * i as f64 / N as f64
    }

    /// How far the curve is from the points of both faces that belong to it, at most.
    pub fn off(&self, faces: [&HSurface; 2]) -> f64 {
        let far = |t: f64| {
            let (p, x, y) = (self.at)(t);
            faces[0].d0(x.x(), x.y()).unwrap().distance(&p).max(faces[1].d0(y.x(), y.y()).unwrap().distance(&p))
        };
        (0..=N).map(|i| far(self.parameter(i))).fold(0.0, f64::max)
    }

    /// The distance of a point from the curve.
    pub fn distance(&self, p: &Pnt) -> f64 {
        let far = |t: f64| (self.at)(t).0.distance(p);
        let near = (0..=N).min_by(|a, b| far(self.parameter(*a)).total_cmp(&far(self.parameter(*b)))).unwrap();
        let (mut a, mut b) = (self.parameter(near.saturating_sub(1)), self.parameter((near + 1).min(N)));
        for _ in 0..80 {
            let (c, d) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
            if far(c) < far(d) { b = d } else { a = c }
        }
        far(0.5 * (a + b)).min(far(self.parameter(near)))
    }
}
