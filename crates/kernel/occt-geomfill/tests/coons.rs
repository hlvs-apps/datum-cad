// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_ConstrainedFilling` against `oracle/geomfill_coons.cpp`.

use std::sync::Arc;

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_geom::geom2d::{Curve2d, Line2d};
use occt_geom::{BSplineSurface, BezierCurve, BezierSurface, Curve, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, Surface};
use occt_geomfill::coons::{Boundary, ConstrainedFilling};
use occt_geomfill::Result;
use occt_gp::{Dir2d, Pnt, Pnt2d};
use occt_testkit::{f, fs, golden, Agreement};
use serde_json::Value;

fn points(v: &Value) -> Vec<Pnt> {
    fs(v).chunks_exact(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect()
}

fn border(b: &Value, t3: f64, ta: f64) -> Result<Boundary> {
    if b["s"].is_null() {
        let c = Arc::new(Curve::Bezier(BezierCurve::new(points(&b["c"]))?));
        return Ok(Boundary::simple(CurveAdaptor::Geom(GeomAdaptorCurve::new(&c)?), t3, ta));
    }
    let s = Arc::new(Surface::Bezier(BezierSurface::new(&points(&b["s"]), 4)?));
    let line = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(0.0, 0.0), Dir2d::DX)));
    let on = CurveOnSurface::new(Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(&line, 0.0, 1.0)?), SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&s)?))?;
    Ok(Boundary::with_surf(on, t3, ta))
}

fn fill(c: &Value) -> Result<ConstrainedFilling> {
    let [t3, ta] = fs(&c["tol"])[..] else { panic!("tol") };
    let mut b = Vec::new();
    for x in c["borders"].as_array().unwrap() {
        b.push(border(x, t3, ta)?);
    }
    let touch: Vec<bool> = b.iter().map(Boundary::has_normals).collect();
    let mut fill = ConstrainedFilling::new(f(&c["deg"]) as i32, f(&c["seg"]) as i32);
    let nocheck = c["nocheck"].as_bool().unwrap();
    match <[Boundary; 4]>::try_from(b) {
        Ok(b) => fill.init4(b, nocheck)?,
        Err(b) => fill.init3(b.try_into().unwrap(), nocheck)?,
    }
    let dom = fs(&c["dom"]);
    if !dom.is_empty() {
        for (i, l) in dom.iter().enumerate().filter(|(i, _)| touch[*i]) {
            fill.set_domain(*l, i);
        }
        fill.rebuild()?;
    }
    Ok(fill)
}

fn compare(name: &str) {
    let mut a = Agreement::default();
    for c in golden(name) {
        let name = c["name"].as_str().unwrap();
        match (fill(&c), c.get("error")) {
            (Ok(fill), None) => check(&mut a, name, &c, fill.surface().unwrap()),
            (Err(e), Some(_)) if !e.to_string().contains("NotImplemented") => {}
            (r, w) => panic!("{name}: {:?}, OCCT {w:?}", r.err()),
        }
    }
    a.assert_within("coons", 0);
}

fn check(a: &mut Agreement, name: &str, c: &Value, s: &BSplineSurface) {
    let knots = |k: &[f64], m: &[i32]| k.iter().zip(m).flat_map(|(k, m)| [*k, f64::from(*m)]).collect::<Vec<_>>();
    a.check_all(&format!("{name} degree"), &[f64::from(s.u_degree()), f64::from(s.v_degree())], &fs(&c["degree"]));
    a.check_all(&format!("{name} u"), &knots(s.u_knots(), s.u_multiplicities()), &fs(&c["u"]));
    a.check_all(&format!("{name} v"), &knots(s.v_knots(), s.v_multiplicities()), &fs(&c["v"]));
    let poles: Vec<f64> = s.poles().iter().flat_map(|p| [p.x(), p.y(), p.z()]).collect();
    a.check_all(&format!("{name} poles"), &poles, &fs(&c["poles"]));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn fillings() {
    compare("geomfill_coons");
}
