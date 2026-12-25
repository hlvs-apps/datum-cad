// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `IntTools_FaceFace` on random pairs of free faces, against `oracle/inttools_ff_free.cpp`: every number of every curve.
//!
//! `FF_FREE=<file>` compares the answers of that file instead of the stored ones.

use occt_geom::geom2d::{Curve2d, GeomCurve2d};
use occt_geom::{Curve, GeomCurve};
use occt_inttools::context::Context;
use occt_inttools::face_face::FaceFace;
use occt_testkit::{f, fs, golden};
use occt_topo::topods::{self, Face};
use serde_json::Value;

fn face(v: &Value) -> Face {
    topods::face(&occt_topo::brep_tools::read(v.as_str().unwrap()).unwrap().shape).unwrap()
}

/// The numbers of a spline as the answers have them, or nothing for another curve.
fn space(c: &Curve) -> Option<Vec<f64>> {
    let Curve::BSpline(b) = c else { return None };
    let mut v = vec![f64::from(b.degree()), f64::from(c.is_periodic()), b.knots().len() as f64, b.poles().len() as f64];
    v.extend(b.knots().iter().zip(b.multiplicities()).flat_map(|(k, m)| [*k, f64::from(*m)]));
    v.extend((1..).zip(b.poles()).flat_map(|(i, p)| [p.x(), p.y(), p.z(), b.weight(i).unwrap()]));
    Some(v)
}

fn flat(c: &Curve2d) -> Option<Vec<f64>> {
    let Curve2d::BSpline(b) = c else { return None };
    let mut v = vec![f64::from(b.degree()), f64::from(c.is_periodic()), b.knots().len() as f64, b.poles().len() as f64];
    v.extend(b.knots().iter().zip(b.multiplicities()).flat_map(|(k, m)| [*k, f64::from(*m)]));
    v.extend((1..).zip(b.poles()).flat_map(|(i, p)| [p.x(), p.y(), b.weight(i).unwrap()]));
    Some(v)
}

fn same(what: &str, got: Option<Option<Vec<f64>>>, want: &Value) -> Result<(), String> {
    match (got, want) {
        (None, Value::Null) => Ok(()),
        (Some(None), Value::String(_)) => Ok(()),
        (Some(Some(g)), Value::Array(_)) => {
            let w = fs(want);
            if g.len() != w.len() {
                return Err(format!("{what}: {} numbers, OCCT {}", g.len(), w.len()));
            }
            match g.iter().zip(&w).position(|(a, b)| a != b) {
                Some(i) => Err(format!("{what}: number {i} is {:?}, OCCT {:?}", g[i], w[i])),
                None => Ok(()),
            }
        }
        (g, w) => Err(format!("{what}: {g:?}, OCCT {w}")),
    }
}

fn compare(c: &Value) -> Result<usize, String> {
    let mut ff = FaceFace::new();
    ff.set_parameters(true, true, true, 1e-7);
    ff.set_fuzzy_value(f(&c["fuzz"]));
    let done = ff.perform(&face(&c["f1"]), &face(&c["f2"]), &mut Context::new()).is_ok() && ff.is_done();
    if done == c["error"].is_string() {
        return Err(format!("done: {done}, OCCT {}", c["error"]));
    }
    if !done {
        return Ok(0);
    }
    if c["tangent"].as_bool() != Some(ff.tangent_faces()) {
        return Err(format!("tangent: {}", ff.tangent_faces()));
    }
    let points: Vec<_> = ff.points().iter().map(|p| *p.p1().pnt()).map(|p| vec![p.x(), p.y(), p.z()]).collect();
    if points != c["points"].as_array().unwrap().iter().map(fs).collect::<Vec<_>>() {
        return Err(format!("points: {points:?}, OCCT {}", c["points"]));
    }
    let (lines, want) = (ff.lines().unwrap(), c["curves"].as_array().unwrap());
    if lines.len() != want.len() {
        return Err(format!("{} curves, OCCT {}", lines.len(), want.len()));
    }
    for (i, (l, w)) in lines.iter().zip(want).enumerate() {
        let tol = vec![l.tolerance(), l.tangential_tolerance()];
        same(&format!("curve {i}"), l.curve().map(|c| space(c)), &w["c"])?;
        same(&format!("curve {i} on the first"), l.first_curve2d().map(|c| flat(c)), &w["p1"])?;
        same(&format!("curve {i} on the second"), l.second_curve2d().map(|c| flat(c)), &w["p2"])?;
        same(&format!("tolerance {i}"), Some(Some(tol)), &w["tol"])?;
    }
    Ok(lines.len())
}

fn all(cases: &[Value]) {
    let r: Vec<_> = cases.iter().map(compare).collect();
    let bad: Vec<_> = r.iter().enumerate().filter_map(|(i, r)| Some(format!("{i}: {}", r.as_ref().err()?))).collect();
    let curves: usize = r.iter().flatten().sum();
    println!("{} pairs, {} differ, {curves} curves are the same", cases.len(), bad.len());
    assert!(bad.is_empty(), "{bad:#?}");
}

#[test]
fn random_pairs_of_free_faces() {
    all(&golden("inttools_ff_free"));
}

#[test]
#[ignore = "needs FF_FREE"]
fn a_file() {
    let v: Value = serde_json::from_str(&std::fs::read_to_string(std::env::var("FF_FREE").unwrap()).unwrap()).unwrap();
    all(v["cases"].as_array().unwrap());
}
