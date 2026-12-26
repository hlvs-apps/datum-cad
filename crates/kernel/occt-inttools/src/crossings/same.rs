// Written for datum since 2026-12-25, not a part of Open CASCADE Technology: see NOTICE.
//! Whether two free-form surfaces are one and the same: a part that stands exactly in its own hollow. Between them there is
//! no line to find, and no pair of their pieces is ever apart.

use occt_geom::{BSplineCurve, BSplineSurface, Curve, GeomCurve, GeomSurface, Surface};
use occt_gp::{Pnt, Vec3};

/// The poles of a spline surface, or of a curve as one row, with all that says how they are blended.
struct Net<'a> {
    degree: [i32; 2],
    knots: [&'a [f64]; 2],
    mults: [&'a [i32]; 2],
    periodic: [bool; 2],
    poles: &'a [Pnt],
    weights: Option<&'a [f64]>,
    /// How many poles there are both ways, and how far apart two that follow each other lie in the list.
    count: [usize; 2],
    step: [usize; 2],
}

impl<'a> Net<'a> {
    fn of_curve(c: &'a BSplineCurve) -> Net<'a> {
        Net {
            degree: [c.degree(), 0],
            knots: [c.knots(), &[]],
            mults: [c.multiplicities(), &[]],
            periodic: [c.is_periodic(), false],
            poles: c.poles(),
            weights: c.weights_opt(),
            count: [c.poles().len(), 1],
            step: [1, 0],
        }
    }

    fn of_surface(s: &'a BSplineSurface) -> Net<'a> {
        let (nu, nv) = (s.nb_u_poles() as usize, s.nb_v_poles() as usize);
        Net {
            degree: [s.u_degree(), s.v_degree()],
            knots: [s.u_knots(), s.v_knots()],
            mults: [s.u_multiplicities(), s.v_multiplicities()],
            periodic: [s.is_u_periodic(), s.is_v_periodic()],
            poles: s.poles(),
            weights: s.weights_opt(),
            count: [nu, nv],
            step: [nv, 1],
        }
    }

    /// The poles agree within `tol`, less what they differ along `free`, where all else agrees: then no two points with the same
    /// parameters are farther apart. The parameters of the other one may run backwards, or be exchanged.
    fn is(&self, other: &Net, free: Option<&Vec3>, tol: f64) -> bool {
        (0..8).any(|way| {
            let (from, turned) = (|i: usize| if way & 4 == 0 { i } else { 1 - i }, |i: usize| way >> i & 1 == 1);
            let alike = |i: usize| {
                let (k, n) = (from(i), self.knots[i].len());
                let (a, b) = (self.knots[i], other.knots[k]);
                self.count[i] == other.count[k]
                    && self.degree[i] == other.degree[k]
                    && self.periodic[i] == other.periodic[k]
                    // (The poles of a closed spline that is turned round begin elsewhere.)
                    && !(turned(i) && self.periodic[i])
                    && n == b.len()
                    && (0..n).all(|j| {
                        let m = if turned(i) { n - 1 - j } else { j };
                        let part = |all: &[f64], j: usize| (all[j] - all[0]) / (all[n - 1] - all[0]);
                        let there = if turned(i) { 1.0 - part(b, m) } else { part(b, m) };
                        self.mults[i][j] == other.mults[k][m] && (part(a, j) - there).abs() < 1e-12
                    })
            };
            let same_pole = |i: usize, j: usize| {
                let at = [i, j];
                let here = i * self.step[0] + j * self.step[1];
                let there: usize = (0..2).map(|i| if turned(i) { self.count[i] - 1 - at[i] } else { at[i] } * other.step[from(i)]).sum();
                let weight = |net: &Net, at: usize| net.weights.map_or(1.0, |w| w[at]);
                off(&self.poles[here], &other.poles[there], free) <= tol && (weight(self, here) - weight(other, there)).abs() < 1e-12
            };
            alike(0) && alike(1) && (0..self.count[0]).all(|i| (0..self.count[1]).all(|j| same_pole(i, j)))
        })
    }
}

/// Whether the two are splines or conics that lie in one place, less what they differ along `free`.
fn is_one_curve(a: &Curve, b: &Curve, free: Option<&Vec3>, tol: f64) -> bool {
    let agree = |at: [f64; 3], tol: f64| {
        at.iter().all(|t| match (a.d0(*t), b.d0(*t)) {
            (Ok(p), Ok(q)) => off(&p, &q, free) <= tol,
            _ => false,
        })
    };
    match (a, b) {
        (Curve::Trimmed(a), b) => is_one_curve(a.basis_curve(), b, free, tol),
        (a, Curve::Trimmed(b)) => is_one_curve(a, b.basis_curve(), free, tol),
        (Curve::BSpline(a), Curve::BSpline(b)) => Net::of_curve(a).is(&Net::of_curve(b), free, tol),
        // (Three points with their parameters say all of a conic. Beyond them an open one runs away faster.)
        (Curve::Circle(_), Curve::Circle(_)) | (Curve::Ellipse(_), Curve::Ellipse(_)) => agree([0.0, 2.0, 4.0], 0.5 * tol),
        (Curve::Line(_), Curve::Line(_))
        | (Curve::Parabola(_), Curve::Parabola(_))
        | (Curve::Hyperbola(_), Curve::Hyperbola(_)) => agree([0.0, 1.0, 2.0], 0.01 * tol),
        _ => false,
    }
}

fn off(p: &Pnt, q: &Pnt, free: Option<&Vec3>) -> f64 {
    let off = Vec3::from_points(p, q);
    free.map_or(off, |free| off - *free * off.dot(free)).magnitude()
}

/// Whether the two are splines, or the same kind of sweep of one curve, that lie in one place all over.
pub(crate) fn in_one_place(a: &Surface, b: &Surface, tol: f64) -> bool {
    match (a, b) {
        (Surface::BSpline(a), Surface::BSpline(b)) => Net::of_surface(a).is(&Net::of_surface(b), None, tol),
        (Surface::LinearExtrusion(a), Surface::LinearExtrusion(b)) => {
            a.direction().is_parallel(b.direction(), 1e-12) && is_one_curve(a.basis_curve(), b.basis_curve(), Some(&Vec3::from_dir(a.direction())), tol)
        }
        (Surface::Revolution(a), Surface::Revolution(b)) => {
            let (o, p) = (a.axis(), b.axis());
            // (A point is off by as much as the curve and twice the axis.)
            o.is_coaxial(&p, 1e-12, 0.25 * tol) && is_one_curve(a.basis_curve(), b.basis_curve(), None, 0.5 * tol)
        }
        _ => false,
    }
}
