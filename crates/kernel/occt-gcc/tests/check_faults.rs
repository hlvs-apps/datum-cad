// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Faults found by the check of the port that are not repaired yet, as small as they get.

use occt_gcc::geom2d::{Lin2d2Tan, Lin2dTanObl, QualifiedCurve};
use occt_geom::geom2d::{BezierCurve2d, Curve2d};
use occt_geom::Geom2dAdaptorCurve;
use occt_gp::{Dir2d, Lin2d, Pnt2d};
use std::sync::Arc;

fn bezier(p: &[(f64, f64)]) -> Geom2dAdaptorCurve {
    let poles = p.iter().map(|&(x, y)| Pnt2d::new(x, y)).collect();
    Geom2dAdaptorCurve::new(&Arc::new(Curve2d::Bezier(BezierCurve2d::new(poles).unwrap()))).unwrap()
}

/// The tangents of a Bezier curve through a point of the curve: the function to solve is 0 / 0 there. OCCT finds
/// them; here they are known from the poles.
#[test]
#[ignore = "fault: panics in occt-math linalg.rs, Svd::zero_small, on a derivative that is no number"]
fn tangent_through_a_point_of_the_curve() {
    let c = bezier(&[(0.0, 0.0), (1.0, 2.0), (3.0, 3.0), (5.0, 1.0)]);
    for (p, x, y) in [(Pnt2d::new(0.0, 0.0), -1.0, -2.0), (Pnt2d::new(5.0, 1.0), 1.0, -1.0)] {
        let s = Lin2d2Tan::curve_pnt(&QualifiedCurve::unqualified(&c), &p, 1e-6).unwrap();
        assert_eq!(s.nb_solutions().unwrap(), 1);
        let l = s.this_solution(1).unwrap();
        assert!(
            (l.direction().x() * y - l.direction().y() * x).abs() < 1e-6 && l.distance(&p) < 1e-6,
            "{l:?}"
        );
    }
}

/// Tangents of a given direction of a Bezier curve whose first two poles are the same.
#[test]
#[ignore = "fault: panics in occt-math linalg.rs, Svd::zero_small, on a derivative that is no number"]
fn tangent_of_a_curve_that_starts_without_one() {
    let c = bezier(&[(0.0, 0.0), (0.0, 0.0), (3.0, 3.0), (5.0, 1.0)]);
    let q = QualifiedCurve::unqualified(&c);
    for i in 0..16 {
        let (y, x) = (i as f64 * 0.4).sin_cos();
        let l = Lin2d::new(Pnt2d::new(0.0, 0.0), Dir2d::new(x, y).unwrap());
        // OCCT finds a tangent or throws Geom2dGcc_IsParallel.
        let _ = Lin2dTanObl::curve_lin(&q, &l, 1e-6, 0.3);
    }
}
