// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dAPI_InterCurveCurve / Geom2dInt_GInter against goldens/int2d_ginter.json (oracle/int2d_ginter.cpp) and
//! goldens/int2d_polypoly.json (oracle/int2d_polypoly.cpp, freeform pairs through IntCurve_IntPolyPolyGen).
mod common;
use common::*;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::Geom2dAdaptorCurve;
use occt_int2d::ginter::GInter;
use occt_int2d::{Domain, InterCurveCurve};
use occt_testkit::{fs, golden};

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

/// One curve with itself: goldens/int2d_self.json (oracle/int2d_self.cpp).
#[test]
fn self_crossings() {
    let mut chk = Check::default();
    for (n, case) in golden("int2d_self").iter().enumerate() {
        let c = geom2d_curve(&case["c1"]);
        let (u, tol) = (fs(&case["dom"]), num(&case["t"]));
        let d = Domain::new(&c.value(u[0]).unwrap(), u[0], tol, &c.value(u[1]).unwrap(), u[1], tol);
        let mut g = GInter::new();
        let r = g.perform_self(&Geom2dAdaptorCurve::new(&c).unwrap(), &d, tol, tol);
        chk.compare(&format!("case {n}"), case, r.map(|_| &*g).map_err(|e| e.to_string()));
    }
    chk.finish("int2d_self", 0);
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
