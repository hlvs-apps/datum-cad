// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The box of a closed spline curve once round, but for less than two knots can be apart: OCCT writes behind the end of
//! an array there.

use std::sync::Arc;

use occt_bnd::geom_bnd_lib::add_curve_range;
use occt_bnd::BndBox;
use occt_geom::{BSplineCurve, Curve, GeomAdaptorCurve};
use occt_gp::Pnt;

#[test]
fn a_box_once_round_from_beside_the_start() {
    let poles = (0..7).map(|i| f64::from(i) * 0.9).map(|a| Pnt::new(5.0 * a.cos(), 4.0 * a.sin(), a)).collect();
    let knots = vec![0.0, 4.667923805375999, 8.080950724937173, 14.217912285976595, 16.441782877659822, 20.39145269257, 23.502839628426056];
    let end = knots[6];
    let c = Arc::new(Curve::BSpline(BSplineCurve::new(poles, knots, vec![2, 1, 1, 1, 1, 1, 2], 3, true).unwrap()));
    let c = GeomAdaptorCurve::new(&c).unwrap();
    let boxed = |u1: f64, u2: f64| {
        let mut b = BndBox::new();
        add_curve_range(&c, u1, u2, 0.0, &mut b).unwrap();
        b.get().unwrap()
    };
    for start in [3.552713678800501e-15, -3.552713678800501e-15, 1e-13] {
        let (a, b) = (<[f64; 6]>::from(boxed(start, start + end)), <[f64; 6]>::from(boxed(0.0, end)));
        assert!(a.iter().zip(&b).all(|(a, b)| (a - b).abs() < 1e-12), "{start}: {a:?} {b:?}");
    }
}
