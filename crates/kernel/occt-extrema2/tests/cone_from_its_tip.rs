// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Extrema_ExtPRevS` on a line that ends on the axis at the parameter 0: the surface has no direction to its first
//! point there. The distance to a cone is that to a ray.

use occt_extrema2::ext_ps::ProjectPointOnSurf;
use occt_extrema2::gen_ext_ps::ExtAlgo;
use occt_geom::{Curve, HSurface, Line, Surface, SurfaceOfRevolution, TrimmedCurve};
use occt_gp::{Ax1, Dir, Pnt};
use std::f64::consts::TAU;
use std::sync::Arc;

#[test]
fn points_beside_a_cone_turned_from_its_tip() {
    let tip = Pnt::new(0., 0., 0.);
    let line = Arc::new(Curve::Line(Line::new(Ax1::new(tip, Dir::new(0.8, 0., 0.6).unwrap()))));
    let line = Arc::new(Curve::Trimmed(TrimmedCurve::new(line, -10., 0., true, true).unwrap()));
    let cone: HSurface = Arc::new(Surface::Revolution(SurfaceOfRevolution::new(line, &Ax1::new(tip, Dir::DZ))));
    for i in 0..60 {
        let (angle, far, beside) = (0.37 * f64::from(i), 1. + 0.13 * f64::from(i), [0.4, -0.3, 1e-3][i as usize % 3]);
        // On the cone the radius is 0.8 and the height -0.6 of the way from the tip.
        let (r, z) = (0.8 * far + 0.6 * beside, -0.6 * far + 0.8 * beside);
        let p = Pnt::new(r * angle.cos(), r * angle.sin(), z);
        let near = ProjectPointOnSurf::with_bounds(&p, &cone, 0., TAU, -10., 0., ExtAlgo::Grad).unwrap();
        let got = near.lower_distance().unwrap();
        assert!((got - f64::abs(beside)).abs() < 1e-9, "{i}: {got}, right is {beside}");
    }
}
