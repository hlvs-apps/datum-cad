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

/// The largest distance from the known 2D curve to the surface as it is cut.
fn beyond(e: &EdgeIn, [u0, u1, v0, v1]: [f64; 4]) -> f64 {
    (0..=100).fold(0.0, |m: f64, i| {
        let q = e.c2d.d0(e.a + (e.b - e.a) * f64::from(i) / 100.).unwrap();
        let inside = e.s.d0(q.x().clamp(u0, u1), q.y().clamp(v0, v1)).unwrap();
        m.max(e.s.d0(q.x(), q.y()).unwrap().distance(&inside))
    })
}

/// Two projections for which Extrema_GenExtPS, as in OCCT, does not find the nearest place at the start of the curve.
const NO_START: [i64; 2] = [516, 1183];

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

/// Curves that start on a seam, run along one or leave it slowly, and curves on or a little beyond the border of a surface
/// that is whole in one direction and cut in the other.
#[test]
fn projections_at_seams() {
    compare("check_projection_seams");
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
            // Over a seam only the first part is projected, and a curve with corners is approximated badly. All others that lie
            // on the surface have to be right.
            let crosses_or_bends = matches!(c["way"].as_i64(), Some(5 | 6));
            if !crosses_or_bends && beyond(&e, fa::<4>(&c["b"])) <= tol && !NO_START.contains(&k) {
                fails.push(format!("{who}: port {port:e} off, OCCT {occt:e}, tolerance {tol:e}; {:?}", got.places.as_ref().err()));
            }
            both_wrong.push(format!("{who}: port {port:e} OCCT {occt:e} tolerance {tol:e} the same {exact}"));
        }
    }
    eprintln!("{} cases, {same} equal to the last bit, {better} right where OCCT is not; parts the same in {same_parts:?}", cases.len());
    eprintln!("{} wrong on both sides:\n{}", both_wrong.len(), both_wrong.join("\n"));
    assert!(fails.is_empty(), "{} wrong:\n{}", fails.len(), fails.join("\n"));
}

/// Projections with numbers at their ends: curves whose parameters lie far from 0, small and null tolerances, surfaces cut
/// so that the projection stops half way. Each has to end, with an answer or an error. OCCT does not end where a step or a
/// tolerance is smaller than the distance between two numbers, and where a tolerance is larger than the parts it finds.
#[test]
fn wild_ranges() {
    use occt_geom::{BSplineCurve, ConicalSurface, Curve, CylindricalSurface, HCurve, HSurface, Plane, SphericalSurface, Surface, ToroidalSurface};
    use occt_gp::{Ax3, Dir, Pnt};
    use std::sync::Arc;
    let mut state = 0x5eed_u64;
    let mut uniform = move |a: f64, b: f64| {
        state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        a + (b - a) * ((state >> 11) as f64 / 9_007_199_254_740_992.0)
    };
    let ax = Ax3::new(Pnt::new(0., 0., 0.), Dir::new(0., 0., 1.).unwrap(), Dir::new(1., 0., 0.).unwrap()).unwrap();
    let mut bad = vec![];
    for k in 0..2500 {
        let (s, u, v): (Surface, [f64; 2], [f64; 2]) = match k % 5 {
            0 => (Surface::Plane(Plane::new(ax)), [-1., 0.3], [-1., 0.4]),
            1 => (Surface::Cylinder(CylindricalSurface::new(ax, 1.).unwrap()), [0.3, uniform(1., 6.5)], [-1., 0.2]),
            2 => (Surface::Sphere(SphericalSurface::new(ax, 1.).unwrap()), [0., uniform(1., 6.)], [-1.5, 0.7]),
            3 => (Surface::Torus(ToroidalSurface::new(ax, 2., 0.5).unwrap()), [0.1, uniform(1., 6.)], [0.2, uniform(1., 6.)]),
            _ => (Surface::Cone(ConicalSurface::new(ax, 0.4, 1.).unwrap()), [0., 4.], [-2.4, 1.]),
        };
        let s: HSurface = Arc::new(s);
        let hs = SurfaceAdaptor::Geom(GeomAdaptorSurface::with_bounds(&s, u[0], u[1], v[0], v[1], 0., 0.).unwrap());
        let poles: Vec<Pnt> = (0..4).map(|_| Pnt::new(uniform(-2., 2.), uniform(-2., 2.), uniform(-1., 1.))).collect();
        let start = [0., 1e3, 1e6, 1e9, -1e12][(uniform(0., 5.)) as usize];
        let length = [1e-6, 1e-3, 1., 1e3][(uniform(0., 4.)) as usize];
        // A range that vanishes beside its start makes no curve.
        let Ok(c) = BSplineCurve::new(poles, vec![start, start + length], vec![4, 4], 3, false) else { continue };
        let c: HCurve = Arc::new(Curve::BSpline(c));
        let hc = CurveAdaptor::Geom(GeomAdaptorCurve::new(&c).unwrap());
        let tol = [0., 1e-14, 1e-9, 1e-5, 0.1][(uniform(0., 5.)) as usize];
        let most = [-1., 0.5, 1e-9][(uniform(0., 3.)) as usize];
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let _ = CompProjectedCurve::new(&hs, &hc, tol, tol, most).map(|p| (p.nb_curves() > 0).then(|| p.d1(start + 0.5 * length)));
            let _ = tx.send(());
        });
        match rx.recv_timeout(Duration::from_secs(20)) {
            Ok(()) => {}
            Err(mpsc::RecvTimeoutError::Timeout) => bad.push(format!("case {k} (from {start:e}, length {length:e}, tolerance {tol:e}, at most {most}) does not end")),
            Err(_) => bad.push(format!("case {k} panics")),
        }
        if bad.len() > 2 {
            break;
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}
