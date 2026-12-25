// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_Gordon` against `oracle/geomfill_gordon.cpp`.

use std::sync::Arc;

use occt_geom::{BSplineCurve, Curve, GeomSurface, HCurve};
use occt_geomfill::gordon::{ApproximationMode, Gordon};
use occt_gp::Pnt;
use occt_testkit::{f, fs, golden, Agreement};
use serde_json::Value;

fn curves(v: &Value) -> Vec<HCurve> {
    let curve = |c: &Value| {
        let poles = fs(&c["poles"]).chunks_exact(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect();
        let (knots, mults): (Vec<f64>, Vec<i32>) = fs(&c["knots"]).chunks_exact(2).map(|k| (k[0], k[1] as i32)).unzip();
        let (weights, degree, periodic) = (fs(&c["weights"]), f(&c["degree"]) as i32, c["periodic"].as_bool().unwrap());
        let b = if weights.is_empty() {
            BSplineCurve::new(poles, knots, mults, degree, periodic)
        } else {
            BSplineCurve::new_rational(poles, weights, knots, mults, degree, periodic, true)
        };
        Arc::new(Curve::BSpline(b.unwrap()))
    };
    v.as_array().unwrap().iter().map(curve).collect()
}

fn knots(k: &[f64], m: &[i32]) -> Vec<f64> {
    k.iter().zip(m).flat_map(|(k, m)| [*k, f64::from(*m)]).collect()
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn networks() {
    let only = std::env::var("CASE").ok();
    let mut a = Agreement::default();
    for c in golden("geomfill_gordon") {
        let name = c["name"].as_str().unwrap();
        if only.as_ref().is_some_and(|o| o != name) {
            continue;
        }
        let mut g = Gordon::new(&curves(&c["profiles"]), &curves(&c["guides"]), f(&c["tol"])).unwrap();
        if c["approximate"].as_bool().unwrap() {
            g.set_approximation_mode(ApproximationMode::AllowApproximateFallback);
        }
        g.perform().unwrap();
        let r = *g.report();
        let status = (r.status as i64, r.failed_stage as i64, r.is_approximate);
        let wanted = (c["status"].as_i64().unwrap(), c["stage"].as_i64().unwrap(), c["is_approximate"].as_bool().unwrap());
        assert_eq!(status, wanted, "{name}: {r:?}");
        let deviations = [r.max_contact_gap, r.max_reparametrization_deviation, r.max_profile_deviation, r.max_guide_deviation, r.max_approximation_deviation];
        a.check_all(&format!("{name} deviations"), &deviations, &fs(&c["deviations"]));
        let Ok(s) = g.surface() else {
            continue;
        };
        let degree = [s.u_degree(), s.v_degree(), s.is_u_periodic() as i32, s.is_v_periodic() as i32].map(f64::from);
        a.check_all(&format!("{name} degree"), &degree, &fs(&c["degree"]));
        a.check_all(&format!("{name} u"), &knots(s.u_knots(), s.u_multiplicities()), &fs(&c["u"]));
        a.check_all(&format!("{name} v"), &knots(s.v_knots(), s.v_multiplicities()), &fs(&c["v"]));
        let poles: Vec<f64> = s.poles().iter().zip(s.weights()).flat_map(|(p, w)| [p.x(), p.y(), p.z(), *w]).collect();
        a.check_all(&format!("{name} poles"), &poles, &fs(&c["poles"]));
    }
    a.assert_within("gordon", 0);
}
