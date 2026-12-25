// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dAPI_InterCurveCurve / Geom2dInt_GInter against goldens/int2d_ginter.json (oracle/int2d_ginter.cpp) and
//! goldens/int2d_polypoly.json (oracle/int2d_polypoly.cpp, freeform pairs through IntCurve_IntPolyPolyGen).
mod common;
use common::*;
use occt_geom::Geom2dAdaptorCurve;
use occt_int2d::{Domain, GInter, InterCurveCurve};
use occt_testkit::golden;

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

/// One curve with itself: Geom2dInt_GInter::Perform(C, TolConf, Tol) and Perform(C, D, TolConf, Tol) against
/// goldens/int2d_self.json (oracle/int2d_self.cpp).
#[test]
fn one_curve_with_itself() {
    run_self("int2d_self");
}

/// The same with other seeds and more curves (int2d_self <seed> <times>).
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_curves_with_themselves() {
    run_self("int2d_self_many");
}

fn run_self(name: &str) {
    let mut chk = Check::default();
    for (n, case) in golden(name).iter().enumerate() {
        let c = Geom2dAdaptorCurve::new(&geom2d_curve(&case["c"])).unwrap();
        let (tol_conf, tol) = (num(&case["t"]), num(&case["u"]));
        let mut g = GInter::new();
        let r = match case.get("r") {
            None => g.perform_self_whole(&c, tol_conf, tol),
            Some(r) => {
                let r = occt_testkit::fs(r);
                let (p0, p1) = (c.value(r[0]).unwrap(), c.value(r[1]).unwrap());
                g.perform_self(&c, &Domain::new(&p0, r[0], r[2], &p1, r[1], r[3]), tol_conf, tol)
            }
        };
        let id = format!("case {n} k{}", case["c"][0]);
        chk.compare(&id, case, r.map(|()| &*g).map_err(|e| e.to_string()));
    }
    chk.finish(name, 0);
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
