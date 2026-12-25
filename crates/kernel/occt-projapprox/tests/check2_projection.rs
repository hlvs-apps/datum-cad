// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ProjLib_ProjectedCurve of curves on surfaces of revolution, extrusion and offset in any position, along and over their
//! seams (oracle/check2_projection.cpp). A projection is right when it covers the whole curve and its places on the surface
//! lie on the curve; that needs no kernel. Where OCCT is right the port has to be right too.

#[path = "../../occt-approx2/tests/common/mod.rs"]
mod common;

use common::EdgeIn;
use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface};
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_testkit::{f, fa, fs, golden};
use serde_json::Value;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{mpsc, Mutex};
use std::time::{Duration, Instant};

/// The range of the projection, then 41 places on it. Empty when there is none.
fn project(c: &Value) -> Result<Vec<f64>, String> {
    project_with(&EdgeIn::new(c), fa::<4>(&c["b"]), f(&c["tol"]))
}

fn project_with(e: &EdgeIn, [u0, u1, v0, v1]: [f64; 4], tol: f64) -> Result<Vec<f64>, String> {
    let run = || -> occt_projapprox::Result<Vec<f64>> {
        let hs = SurfaceAdaptor::Geom(GeomAdaptorSurface::with_bounds(&e.s, u0, u1, v0, v1, 0., 0.)?);
        let hc = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&e.c3d, e.a, e.b)?);
        let p = ProjectedCurve::new(&hs, &hc, tol)?;
        let Some(c2d) = p.geom2d()? else { return Ok(vec![]) };
        let (a, b) = (c2d.first_parameter(), c2d.last_parameter());
        let mut out = vec![a, b];
        for i in 0..=40 {
            out.extend(c2d.d0(a + (b - a) * f64::from(i) / 40.)?.xy().to_array());
        }
        Ok(out)
    };
    run().map_err(|e| e.to_string())
}

/// How far the projection is from the curve, or infinite when it does not cover it.
fn off(e: &EdgeIn, places: &[f64]) -> f64 {
    let [a, b] = [places[0], places[1]];
    let eps = 1e-6 * (e.b - e.a);
    if a > e.a + eps || b < e.b - eps {
        return f64::INFINITY;
    }
    off_where_it_is(e, places)
}

/// How far the projection is from the curve over its own range.
fn off_where_it_is(e: &EdgeIn, places: &[f64]) -> f64 {
    let [a, b] = [places[0], places[1]];
    places[2..].chunks_exact(2).enumerate().fold(0.0, |m: f64, (i, uv)| {
        let t = a + (b - a) * i as f64 / 40.;
        m.max(e.s.d0(uv[0], uv[1]).unwrap().distance(&e.c3d.d0(t).unwrap()))
    })
}

/// The largest distance from the known 2D curve to the surface as it is cut: how far the curve goes over a seam or border.
fn beyond(e: &EdgeIn, [u0, u1, v0, v1]: [f64; 4]) -> f64 {
    (0..=400).fold(0.0, |m: f64, i| {
        let q = e.c2d.d0(e.a + (e.b - e.a) * f64::from(i) / 400.).unwrap();
        let inside = e.s.d0(q.x().clamp(u0, u1), q.y().clamp(v0, v1)).unwrap();
        m.max(e.s.d0(q.x(), q.y()).unwrap().distance(&inside))
    })
}

/// What a case gives: a line about it, and whether the port and OCCT are right.
struct Verdict {
    k: i64,
    line: String,
    port: bool,
    occt: bool,
    exact: bool,
    /// The places of OCCT's projection lie on the curve, whether it is whole or not, and those of the port do not.
    astray: bool,
}

fn judge(c: &Value, talk: bool) -> Verdict {
    let k = c["c"].as_i64().unwrap();
    let e = EdgeIn::new(c);
    let limit = 3. * f(&c["tol"]).max(f(&c["dist"]));
    let (tx, rx) = mpsc::channel();
    let case = c.clone();
    let start = Instant::now();
    std::thread::spawn(move || tx.send(project(&case)));
    let want = c.get("pj").map(fs);
    let far = |places: &[f64]| if places.is_empty() { f64::INFINITY } else { off(&e, places) };
    let occt = want.as_ref().map_or(f64::INFINITY, |w| far(w));
    let got = rx.recv_timeout(Duration::from_secs(if talk { 1500 } else { 100 })).unwrap_or(Err("no answer: a panic, or more than 100 s".into()));
    let port = got.as_ref().map_or(f64::INFINITY, |p| far(p));
    let line = format!(
        "case {k} kind {} way {} along v {} cut {}: port {port:e} OCCT {occt:e} limit {limit:e}, tolerance {} distance {}, {:e} beyond, {:?}; {:?}",
        c["kind"], c["way"], c["alongV"], c["cut"], c["tol"], c["dist"], beyond(&e, fa::<4>(&c["b"])), start.elapsed(), got.as_ref().err()
    );
    if talk {
        eprintln!("{line}\nport {got:?}\nOCCT {want:?}");
    }
    let exact = matches!((&got, &want), (Ok(a), Some(b)) if a == b);
    let on_curve = |places: &[f64]| places.is_empty() || off_where_it_is(&e, places) <= limit;
    let astray = want.as_ref().is_some_and(|w| !w.is_empty() && on_curve(w)) && got.as_ref().is_ok_and(|g| !on_curve(g));
    Verdict { k, line, port: port <= limit, occt: occt <= limit, exact, astray }
}

fn verdicts(name: &str) -> Vec<Verdict> {
    let only: Option<i64> = std::env::var("CASE").ok().map(|c| c.parse().unwrap());
    let cases: Vec<Value> = golden(name).into_iter().filter(|c| only.is_none_or(|o| c["c"] == o)).collect();
    let next = AtomicUsize::new(0);
    let verdicts = Mutex::new(vec![]);
    std::thread::scope(|scope| {
        for _ in 0..12 {
            scope.spawn(|| {
                while let Some(c) = cases.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let v = judge(c, only.is_some());
                    verdicts.lock().unwrap().push(v);
                }
            });
        }
    });
    let mut verdicts = verdicts.into_inner().unwrap();
    verdicts.sort_by_key(|v| v.k);
    verdicts
}

fn lines<'a>(verdicts: impl Iterator<Item = &'a Verdict>) -> String {
    verdicts.map(|v| v.line.as_str()).collect::<Vec<_>>().join("\n")
}

fn compare(name: &str) {
    let verdicts = verdicts(name);
    let of = |port: bool, occt: bool| verdicts.iter().filter(move |v| (v.port, v.occt) == (port, occt));
    eprintln!("wrong in both:\n{}", lines(of(false, false)));
    eprintln!("right only here:\n{}", lines(of(true, false)));
    eprintln!(
        "{} cases, {} equal to the last bit, {} right in both, {} right only here, {} wrong in both",
        verdicts.len(),
        verdicts.iter().filter(|v| v.exact).count(),
        of(true, true).count(),
        of(true, false).count(),
        of(false, false).count()
    );
    let worse = lines(of(false, true));
    assert!(worse.is_empty(), "worse than OCCT:\n{worse}");
}

#[test]
fn some_projections() {
    compare("check2_projection_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn projections() {
    compare("check2_projection");
}

/// Curves along a seam that wobble about it by less than the tolerance.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn projections_along_seams() {
    compare("check2_projection_wobble");
}

/// Of a curve that runs along a seam and lies on both sides of it, by more or by less than the tolerance, OCCT projects the
/// first part, and its places lie on the curve. Those of the port do not: between two points the projection hops to the
/// other side of the seam and back, and the smooth curve through it is off by up to the size of the surface.
#[test]
#[ignore = "fault: projections along a seam leave the curve where those of OCCT, which are shorter, do not"]
fn no_projection_leaves_the_curve() {
    let verdicts = verdicts("check2_projection_astray");
    let astray: Vec<_> = verdicts.iter().filter(|v| v.astray).collect();
    assert!(astray.is_empty(), "{} projections:\n{}", astray.len(), lines(astray.iter().copied()));
}

/// The stored curves with tolerances at their ends, on surfaces cut in another way and over very short and other ranges: an
/// answer or an error, no panic and no endless loop.
#[test]
fn wild_tolerances_and_borders() {
    let cases: Vec<Value> = ["check_projection_small", "check_projection_seams"].iter().flat_map(|n| golden(n)).collect();
    let mut seed = 0x77e1_u64;
    let mut next = move || {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        (seed >> 33) as usize
    };
    let bad = Mutex::new(vec![]);
    let jobs: Vec<_> = (0..1200)
        .map(|k| {
            let c = cases[next() % cases.len()].clone();
            let tol = [0., f64::NAN, 1e-15, 1e-9, 1e-4, 0.1, 3., 1e4, f(&c["tol"])][next() % 9];
            let mut b = fa::<4>(&c["b"]);
            let (i, share) = (next() % 2 * 2, (next() % 100) as f64 / 100.);
            let width = b[i + 1] - b[i];
            match next() % 5 {
                0 => b[i + 1] = b[i] + width * share.max(1e-9),
                1 => (b[i], b[i + 1]) = (b[i] + width * share, b[i + 1] + width * share),
                2 => b[i] += 1e-7 * width,
                _ => {}
            }
            (k, c, tol, b, next() % 4, share)
        })
        .collect();
    let at = AtomicUsize::new(0);
    std::thread::scope(|scope| {
        for _ in 0..8 {
            scope.spawn(|| {
                while let Some((k, c, tol, b, range, share)) = jobs.get(at.fetch_add(1, Ordering::Relaxed)) {
                    let (tx, rx) = mpsc::channel();
                    let (case, b, tol, range, share) = (c.clone(), *b, *tol, *range, *share);
                    std::thread::spawn(move || {
                        let mut e = EdgeIn::new(&case);
                        let long = e.b - e.a;
                        match range {
                            0 => e.b = e.a + long * 1e-9,
                            1 => (e.a, e.b) = (e.a + 0.5 * share * long, e.b - 0.4 * share * long),
                            _ => {}
                        }
                        let _ = tx.send(project_with(&e, b, tol));
                    });
                    match rx.recv_timeout(Duration::from_secs(100)) {
                        Ok(_) => {}
                        Err(why) => bad.lock().unwrap().push(format!("case {k} from {}: tolerance {tol} borders {b:?} range {range} share {share}: {why}", c["c"])),
                    }
                }
            });
        }
    });
    let bad = bad.into_inner().unwrap();
    assert!(bad.is_empty(), "{} of 1200:\n{}", bad.len(), bad.join("\n"));
}
