// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ProjLib_ProjectedCurve and ProjLib_CompProjectedCurve of curves on, along, beyond and over the borders and seams of
//! surfaces (oracle/check_projection.cpp). A projection is right when it covers the whole curve and its places on the
//! surface lie on the curve; that needs no kernel. Where OCCT is right the port has to be right too.

#[path = "../../occt-approx2/tests/common/mod.rs"]
mod common;

use common::EdgeIn;
use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface};
use occt_projapprox::hcomp::CompProjectedCurve;
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_testkit::{f, fa, fs, golden};
use serde_json::Value;
use std::sync::mpsc;
use std::time::Duration;

/// The range of the projection, then 41 places on it.
type Places = Vec<f64>;

/// How far the projection is from the curve, or infinite when it does not cover it.
fn off(e: &EdgeIn, places: &[f64]) -> f64 {
    let [a, b] = [places[0], places[1]];
    let eps = 1e-6 * (e.b - e.a);
    if a > e.a + eps || b < e.b - eps {
        return f64::INFINITY;
    }
    places[2..].chunks_exact(2).enumerate().fold(0.0, |m: f64, (i, uv)| {
        let t = a + (b - a) * i as f64 / 40.;
        m.max(e.s.d0(uv[0], uv[1]).unwrap().distance(&e.c3d.d0(t).unwrap()))
    })
}

struct Answer {
    places: Result<Places, String>,
    parts: [Result<Vec<f64>, String>; 2],
}

fn run(c: &Value) -> Answer {
    let e = EdgeIn::new(c);
    let ([u0, u1, v0, v1], tol) = (fa::<4>(&c["b"]), f(&c["tol"]));
    let hs = SurfaceAdaptor::Geom(GeomAdaptorSurface::with_bounds(&e.s, u0, u1, v0, v1, 0., 0.).unwrap());
    let hc = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&e.c3d, e.a, e.b).unwrap());
    let project = || -> occt_projapprox::Result<Places> {
        let p = ProjectedCurve::new(&hs, &hc, tol)?;
        let Some(c2d) = p.geom2d()? else { return Ok(vec![]) };
        let (a, b) = (c2d.first_parameter(), c2d.last_parameter());
        let mut out = vec![a, b];
        for i in 0..=40 {
            out.extend(c2d.d0(a + (b - a) * f64::from(i) / 40.)?.xy().to_array());
        }
        Ok(out)
    };
    let parts = |most: f64| -> Result<Vec<f64>, String> {
        let p = CompProjectedCurve::new(&hs, &hc, tol / 10., tol / 10., most).map_err(|e| e.to_string())?;
        Ok((1..=p.nb_curves()).flat_map(|i| <[f64; 2]>::from(p.bounds(i).unwrap())).collect())
    };
    Answer { places: project().map_err(|e| e.to_string()), parts: [parts(-1.), parts(100. * tol)] }
}

#[test]
fn some_projections() {
    compare("check_projection_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn projections() {
    compare("check_projection");
}

fn compare(name: &str) {
    let only: Option<i64> = std::env::var("CASE").ok().map(|c| c.parse().unwrap());
    let (mut fails, mut same, mut both_wrong, mut better, mut same_parts) = (vec![], 0, vec![], 0, [0; 2]);
    let cases = golden(name);
    for c in &cases {
        let k = c["c"].as_i64().unwrap();
        if only.is_some_and(|o| o != k) {
            continue;
        }
        let who = format!("case {k} kind {} way {} along v {} cut {}", c["kind"], c["way"], c["alongV"], c["cut"]);
        let (tx, rx) = mpsc::channel();
        let case = c.clone();
        std::thread::spawn(move || tx.send(run(&case)));
        let e = EdgeIn::new(c);
        let tol = f(&c["tol"]);
        let want = c.get("pj").map(fs);
        let occt = want.as_ref().filter(|w| !w.is_empty()).map_or(f64::INFINITY, |w| off(&e, w));
        let Ok(got) = rx.recv_timeout(Duration::from_secs(60)) else {
            fails.push(format!("{who}: no answer (panic, or more than 60 s); OCCT is {occt:e} off"));
            continue;
        };
        let port = got.places.as_ref().ok().filter(|p| !p.is_empty()).map_or(f64::INFINITY, |p| off(&e, p));
        let exact = matches!((&got.places, &want), (Ok(a), Some(b)) if a == b);
        same += i32::from(exact);
        for (i, name) in ["b1", "b2"].iter().enumerate() {
            let (a, b) = (got.parts[i].as_ref().ok(), c.get(*name).map(fs));
            same_parts[i] += i32::from(a == b.as_ref());
            if only.is_some() || a.map(Vec::len) != b.as_ref().map(Vec::len) {
                eprintln!("{who}: parts {name} port {:?} OCCT {b:?} of {:?}", got.parts[i], [e.a, e.b]);
            }
        }
        if port <= 3. * tol {
            better += i32::from(occt > 3. * tol);
        } else if occt <= 3. * tol {
            fails.push(format!("{who}: port {port:e} off, OCCT {occt:e}, tolerance {tol:e}; {:?}", got.places.as_ref().err()));
        } else {
            both_wrong.push(format!("{who}: port {port:e} OCCT {occt:e} tolerance {tol:e} the same {exact}"));
        }
    }
    eprintln!("{} cases, {same} equal to the last bit, {better} right where OCCT is not; parts the same in {same_parts:?}", cases.len());
    eprintln!("{} wrong on both sides:\n{}", both_wrong.len(), both_wrong.join("\n"));
    assert!(fails.is_empty(), "{} worse than OCCT:\n{}", fails.len(), fails.join("\n"));
}
