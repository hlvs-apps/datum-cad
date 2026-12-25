// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dAPI_InterCurveCurve / Geom2dInt_GInter against goldens/int2d_ginter.json (oracle/int2d_ginter.cpp) and
//! goldens/int2d_polypoly.json (oracle/int2d_polypoly.cpp, freeform pairs through IntCurve_IntPolyPolyGen).
mod common;
use common::*;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, Line2d};
use occt_geom::Geom2dAdaptorCurve;
use occt_gp::{Dir2d, Pnt2d};
use occt_int2d::{GInter, InterCurveCurve};
use occt_testkit::golden;
use std::sync::Arc;

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn ginter() {
    run("int2d_ginter");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn polypoly() {
    run("int2d_polypoly");
}

fn run(name: &str) {
    let mut chk = Check::default();
    for (n, case) in golden(name).iter().enumerate() {
        let c1 = geom2d_curve(&case["c1"]);
        let c2 = geom2d_curve(&case["c2"]);
        let tol = num(&case["t"]);
        let r = InterCurveCurve::new(&c1, &c2, tol);
        let id = format!("case {n} k{}-{}", case["c1"][0], case["c2"][0]);
        chk.compare(&id, case, r.as_ref().map(|i| &**i.intersector()).map_err(|e| e.to_string()));
    }
    chk.finish(name, 0);
}

/// INT2D_CASE=n prints one case (debugging aid).
#[test]
fn ginter_one() {
    let Ok(n) = std::env::var("INT2D_CASE") else { return };
    let n: usize = n.parse().unwrap();
    let name = std::env::var("INT2D_GOLDEN").unwrap_or_else(|_| "int2d_ginter".into());
    let case = &golden(&name)[n];
    let c1 = geom2d_curve(&case["c1"]);
    let c2 = geom2d_curve(&case["c2"]);
    let r = InterCurveCurve::new(&c1, &c2, num(&case["t"]));
    eprintln!("occt: {case}");
    match r {
        Ok(i) => {
            let g = i.intersector();
            eprintln!("rust done {}", g.is_done());
            for p in g.points() {
                eprintln!("  p {:?}", point(p));
            }
            for s in g.segments() {
                eprintln!("  s {s:?}");
            }
        }
        Err(e) => eprintln!("rust err {e}"),
    }
}

/// The parabola y = x²/4 as a spline from 0 to 1, taken up to the parameter 2: it crosses y = 3 beyond its end.
#[test]
fn a_line_and_a_spline_beyond_its_end() {
    let poles = vec![Pnt2d::new(0.0, 0.0), Pnt2d::new(1.0, 0.0), Pnt2d::new(2.0, 1.0)];
    let spline = BSplineCurve2d::new(poles, vec![0.0, 1.0], vec![3, 3], 2, false).unwrap();
    let line = Line2d::from_pnt_dir(Pnt2d::new(0.0, 3.0), Dir2d::new(1.0, 0.0).unwrap());
    let c1 = Geom2dAdaptorCurve::with_bounds(&Arc::new(Curve2d::BSpline(spline)), 0.0, 2.0).unwrap();
    let c2 = Geom2dAdaptorCurve::with_bounds(&Arc::new(Curve2d::Line(line)), 0.0, 10.0).unwrap();
    let mut g = GInter::new();
    g.perform(&c1, &c2, 1e-7, 1e-7).unwrap();
    let p: Vec<_> = g.points().iter().map(|p| (p.param_on_first(), p.param_on_second())).collect();
    assert_eq!(p.len(), 1);
    assert!((p[0].0 - 3f64.sqrt()).abs() < 1e-9 && (p[0].1 - 12f64.sqrt()).abs() < 1e-9, "{p:?}");
}
