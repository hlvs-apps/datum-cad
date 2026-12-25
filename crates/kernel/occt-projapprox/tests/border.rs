// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ProjLib_ProjectedCurve of curves that run along, or end at, the border of a surface of revolution of a circle that is cut
//! to less than its period in both directions. OCCT 8.0.2 takes the border for a seam: it projects only a part of these
//! curves, or does not end. The input comes from a boolean of cones.
//!
//! Each case: a B-spline as number of poles, poles, number of knots, knots, multiplicities, degree, or an arc as -1, place,
//! normal and x direction, two radii; its range; place, normal, x direction and radius of the circle that turns about the z
//! axis; the box of the surface; the tolerance.

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{
    BSplineCurve, Circle, Curve, Ellipse, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Surface,
    SurfaceOfRevolution,
};
use occt_gp::{Ax1, Ax2, Dir, Pnt};
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_testkit::{fs, golden};
use std::sync::Arc;

#[test]
fn whole_curves_along_a_border() {
    for (k, case) in golden("projapprox_border_small").iter().enumerate() {
        let numbers = fs(case);
        let mut next = numbers.iter().copied();
        let mut n = || next.next().unwrap();
        let (poles, first, last);
        let c = if numbers[0] < 0. {
            n();
            let a = Ax2::new(Pnt::new(n(), n(), n()), Dir::new(n(), n(), n()).unwrap(), Dir::new(n(), n(), n()).unwrap()).unwrap();
            let (r1, r2) = (n(), n());
            if r1 == r2 {
                Curve::Circle(Circle::new(a, r1).unwrap())
            } else {
                Curve::Ellipse(Ellipse::new(a, r1, r2).unwrap())
            }
        } else {
            poles = (0..n() as usize).map(|_| Pnt::new(n(), n(), n())).collect();
            let nk = n() as usize;
            let knots = (0..nk).map(|_| n()).collect();
            let mults = (0..nk).map(|_| n() as i32).collect();
            Curve::BSpline(BSplineCurve::new(poles, knots, mults, n() as i32, false).unwrap())
        };
        (first, last) = (n(), n());
        let a = Ax2::new(Pnt::new(n(), n(), n()), Dir::new(n(), n(), n()).unwrap(), Dir::new(n(), n(), n()).unwrap()).unwrap();
        let circle: HCurve = Arc::new(Curve::Circle(Circle::new(a, n()).unwrap()));
        let axis = Ax1::new(Pnt::new(0., 0., 0.), Dir::new(0., 0., 1.).unwrap());
        let s: HSurface = Arc::new(Surface::Revolution(SurfaceOfRevolution::new(circle, &axis)));
        let hs = SurfaceAdaptor::Geom(GeomAdaptorSurface::with_bounds(&s, n(), n(), n(), n(), 0., 0.).unwrap());
        let tolerance = n();
        let c: HCurve = Arc::new(c);
        let hc = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&c, first, last).unwrap());

        let projected = ProjectedCurve::new(&hs, &hc, tolerance).unwrap();
        let c2d = projected.geom2d().unwrap().unwrap_or_else(|| panic!("case {k}: no curve"));
        let eps = 1e-9 * (last - first);
        assert!(c2d.first_parameter() <= first + eps && c2d.last_parameter() >= last - eps, "case {k}: only a part");
        for i in 0..=40 {
            let t = first + (last - first) * f64::from(i) / 40.;
            let q = c2d.d0(t).unwrap();
            let off = s.d0(q.x(), q.y()).unwrap().distance(&c.d0(t).unwrap());
            assert!(off < 2. * tolerance, "case {k}: {off:e} off at {t}, tolerance {tolerance:e}");
        }
    }
}
