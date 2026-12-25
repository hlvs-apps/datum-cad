// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Approx_CurveOnSurface on a ProjLib_HCompProjectedCurve, ProjLib_CompProjectedCurve::Perform and GeomProjLib::Project
//! against OCCT (oracle/projapprox_comp_approx.cpp).

#[path = "../../occt-approx2/tests/common/mod.rs"]
mod common;

use common::{cmp_c2d, cmp_c3d, EdgeIn};
use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_geom::geom2d::{Curve2d, HCurve2d};
use occt_geom::{BSplineCurve, Curve, GeomAdaptorCurve, GeomAdaptorSurface, HCurve, Shape, TrimmedCurve};
use occt_projapprox::geom_proj_lib;
use occt_projapprox::hcomp::{approx_curve_on_surface, CompProjectedCurve};
use occt_testkit::{f, fs, golden, Agreement};
use std::sync::Arc;

fn bspline(c: Option<&HCurve>) -> Option<&BSplineCurve> {
    c.map(|c| match &**c {
        Curve::BSpline(b) => b,
        _ => panic!("not a B-spline"),
    })
}

#[test]
fn some_projected_curves() {
    compare("projapprox_comp_approx_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn projected_curves() {
    compare("projapprox_comp_approx");
}

fn compare(name: &str) {
    let (mut agr, mut fails) = (Agreement::default(), vec![]);
    for (k, c) in golden(name).iter().enumerate() {
        let e = EdgeIn::new(c);
        let tol = f(&c["tol"]);
        let hs = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&e.s).unwrap());
        let hc = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&e.c3d, e.a, e.b).unwrap());
        let mut project = || -> occt_projapprox::Result<()> {
            let hp = CompProjectedCurve::with_tols(&hs, &hc, tol / 10., tol / 10.)?;
            assert_eq!(i64::from(hp.nb_curves()), c["nb"].as_i64().unwrap(), "case {k}");
            if hp.nb_curves() != 1 {
                return Ok(());
            }
            let b = hp.bounds(1)?;
            agr.check_all(&format!("case {k} bounds"), &[b.0, b.1], &fs(&c["b"]));
            if hp.is_single_pnt(1)?.0 {
                assert_eq!(c["sp"], 1, "case {k}");
                return Ok(());
            }
            let ms = 20 + hp.build_intervals(Shape::C3)?.len() as i32 - 1;
            assert_eq!(i64::from(ms), c["ms"].as_i64().unwrap(), "case {k}");
            let ap = approx_curve_on_surface(&hp, &hs, b, tol, ms, 10, Shape::C1, false, true)?;
            let c2: Option<Curve2d> = ap.curve2d().map(|b| Curve2d::BSpline(b.clone()));
            cmp_c2d(&mut agr, &format!("case {k} pc"), c2.as_ref(), &c["pc"], &mut fails);
            agr.check_all(&format!("case {k} errors"), &[ap.max_error_2d_u(), ap.max_error_2d_v()], &fs(&c["pe"]));
            Ok(())
        };
        let r = project();
        assert_eq!(r.is_err(), c.get("x1").is_some(), "case {k}: {r:?}");

        let mut perform = || -> occt_projapprox::Result<()> {
            let mut cp = CompProjectedCurve::with_tol3d(tol, &hs, &hc, -1.)?;
            cp.set_proj3d(true);
            cp.perform()?;
            assert_eq!(i64::from(cp.nb_curves()), c["n2"].as_i64().unwrap(), "case {k}");
            if cp.nb_curves() >= 1 && !cp.result_is_point(1) {
                let c2: Option<&HCurve2d> = cp.get_result_2d_c(1);
                cmp_c2d(&mut agr, &format!("case {k} p2"), c2.map(|c| &**c), &c["p2"], &mut fails);
                cmp_c3d(&mut agr, &format!("case {k} p3"), bspline(cp.get_result_3d_c(1)), &c["p3"], &mut fails);
            }
            Ok(())
        };
        let r = perform();
        assert_eq!(r.is_err(), c.get("x2").is_some(), "case {k}: {r:?}");

        let trimmed: HCurve = Arc::new(TrimmedCurve::new(e.c3d.clone(), e.a, e.b, true, true).unwrap().into());
        let g = geom_proj_lib::project(&trimmed, &e.s);
        assert_eq!(g.is_err(), c.get("x3").is_some(), "case {k}: {g:?}");
        if let (Ok(g), None) = (g, c.get("gpl")) {
            cmp_c3d(&mut agr, &format!("case {k} gp"), bspline(g.as_ref()), &c["gp"], &mut fails);
        }
    }
    assert!(fails.is_empty(), "{} differ:\n{}", fails.len(), fails.join("\n"));
    agr.assert_within("projected curves", 0);
}
