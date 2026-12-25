// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The grid of points of an offset curve against `oracle/geom_offset_grid.cpp`.

use std::sync::Arc;

use occt_geom::grid_eval::curve_grid_geom;
use occt_geom::{BSplineCurve, BezierCurve, Circle, Curve, Ellipse, Hyperbola, Line, OffsetCurve, Parabola, TrimmedCurve};
use occt_gp::{Ax2, Dir, Pnt};
use occt_testkit::{f, fs, ulps};

#[test]
fn every_basis() {
    let d = |x, y, z| Dir::new(x, y, z).unwrap();
    let ax = Ax2::new(Pnt::new(1., 2., 3.), d(0.36, 0.48, 0.8), d(0.8, -0.6, 0.)).unwrap();
    let p: Vec<Pnt> = (1..8).map(|i| Pnt::new(i as f64 * 1.1, (i * i % 5) as f64 * 0.7, (i * 3 % 4) as f64 * 0.3)).collect();
    let w: Vec<f64> = (1..8).map(|i| 1. + (i % 3) as f64 * 0.25).collect();
    let k = vec![0., 0.7, 1.9, 3.];
    let (m, mp) = (vec![4, 1, 2, 4], vec![2, 3, 2, 2]);
    let basis = [
        Curve::Line(Line::from_pnt_dir(Pnt::new(1., 2., 3.), d(0.6, 0.8, 0.))),
        Curve::Circle(Circle::new(ax, 2.5).unwrap()),
        Curve::Ellipse(Ellipse::new(ax, 3.1, 1.7).unwrap()),
        Curve::Hyperbola(Hyperbola::new(ax, 1.2, 0.9).unwrap()),
        Curve::Parabola(Parabola::new(ax, 0.8).unwrap()),
        Curve::Bezier(BezierCurve::new(p.clone()).unwrap()),
        Curve::Bezier(BezierCurve::new_rational(p.clone(), w.clone()).unwrap()),
        Curve::BSpline(BSplineCurve::new(p.clone(), k.clone(), m.clone(), 3, false).unwrap()),
        Curve::BSpline(BSplineCurve::new_rational(p.clone(), w.clone(), k.clone(), m, 3, false, true).unwrap()),
        Curve::BSpline(BSplineCurve::new_rational(p, w, k, mp, 3, true, true).unwrap()),
        Curve::Trimmed(TrimmedCurve::new(Arc::new(Curve::Circle(Circle::new(ax, 1.5).unwrap())), 0.1, 2., true, true).unwrap()),
    ];
    for c in occt_testkit::golden("geom_offset_grid") {
        let i = f(&c["curve"]) as usize;
        let o = OffsetCurve::new(Arc::new(basis[i].clone()), 0.37, d(0.1, -0.2, 0.9), true).unwrap();
        let got = curve_grid_geom(&Arc::new(Curve::Offset(o)), &fs(&c["at"])).unwrap();
        let got: Vec<f64> = got.iter().flat_map(|p| [p.x(), p.y(), p.z()]).collect();
        let want = fs(&c["points"]);
        assert_eq!(got.len(), want.len());
        let worst = got.iter().zip(&want).map(|(a, b)| ulps(*a, *b)).max();
        assert_eq!(worst, Some(0), "basis {i}: {got:?} {want:?}");
    }
}
