// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `IntTools_FaceFace` on random pairs of free faces, against `oracle/inttools_ff_free.cpp`: every number of every curve, or
//! where OCCT's curve is off the faces, a curve of the same line that is nearer to them.
//!
//! `FF_FREE=<file>` compares the answers of that file instead of the stored ones.

mod common;

use common::{Line, N};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d};
use occt_geom::{BSplineCurve, Curve, GeomCurve};
use occt_gp::{Pnt, Pnt2d};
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

/// OCCT's curve of the numbers: knots with their multiplicities, and the poles, each `width` numbers with its weight.
fn read(v: &Value, width: usize) -> (Vec<f64>, Vec<i32>, i32, Vec<Vec<f64>>) {
    let v = fs(v);
    let (knots, from) = (v[2] as usize, 4 + 2 * v[2] as usize);
    let poles: Vec<Vec<f64>> = v[from..].chunks(width).map(<[f64]>::to_vec).collect();
    assert!(v[1] == 0.0 && poles.iter().all(|p| p[width - 1] == 1.0), "a ring or weights");
    ((0..knots).map(|i| v[4 + 2 * i]).collect(), (0..knots).map(|i| v[5 + 2 * i] as i32).collect(), v[0] as i32, poles)
}

/// Why this is not the line of OCCT's curve, or not as near to the faces as that is.
fn differs(line: &Line<'_>, occt: &Line<'_>, faces: [&occt_geom::HSurface; 2]) -> Option<String> {
    let (mine, theirs) = (line.off(faces), occt.off(faces));
    if mine > theirs.max(1e-7) {
        return Some(format!("{mine:e} off the faces, OCCT {theirs:e}"));
    }
    for i in 0..2 {
        let (a, b) = ((line.at)(line.ends[i]).0, (occt.at)(occt.ends[i]).0);
        if a.distance(&b) > theirs.max(1e-7) {
            return Some(format!("it ends at {a:?}, OCCT at {b:?}"));
        }
    }
    // (Beside a place where the faces lean little OCCT's curve is farther from the line than from the faces.)
    let room = 1e-7 + 10.0 * theirs;
    let apart = (0..=N).map(|i| line.distance(&(occt.at)(occt.parameter(i)).0).max(occt.distance(&(line.at)(line.parameter(i)).0)));
    let apart = apart.fold(0.0, f64::max);
    (apart > room).then(|| format!("{apart:e} from the line of OCCT, which is {theirs:e} off the faces"))
}

/// Whether another curve than OCCT's is the same line, and nearer to the faces.
fn same_line(l: &occt_inttools::curve::Curve3d, w: &Value, faces: [&Face; 2]) -> Result<(), String> {
    let flat = |v: &Value| {
        let (knots, mults, degree, poles) = read(v, 3);
        BSplineCurve2d::new(poles.iter().map(|p| Pnt2d::new(p[0], p[1])).collect(), knots, mults, degree, false).unwrap()
    };
    let (knots, mults, degree, poles) = read(&w["c"], 4);
    let c = BSplineCurve::new(poles.iter().map(|p| Pnt::new(p[0], p[1], p[2])).collect(), knots, mults, degree, false).unwrap();
    let (p1, p2) = (flat(&w["p1"]), flat(&w["p2"]));
    let (Some(d), Some(q1), Some(q2)) = (l.curve(), l.first_curve2d(), l.second_curve2d()) else { return Err("no curves".into()) };
    let [a, b] = faces.map(|f| occt_topo::brep::tool::surface_transformed(f).unwrap().unwrap());
    let (theirs, tolerance) = (Line::new(&c, &p1, &p2), fs(&w["tol"])[0]);
    if l.tolerance() > tolerance {
        return Err(format!("tolerance {:e}, OCCT {tolerance:e}", l.tolerance()));
    }
    let mine = Line::new(&**d, &**q1, &**q2);
    println!("another curve: {:e} off the faces, OCCT {:e}", mine.off([&a, &b]), theirs.off([&a, &b]));
    differs(&mine, &theirs, [&a, &b]).map_or(Ok(()), Err)
}

fn compare(c: &Value) -> Result<usize, String> {
    let mut ff = FaceFace::new();
    ff.set_parameters(true, true, true, 1e-7);
    ff.set_fuzzy_value(f(&c["fuzz"]));
    let (f1, f2) = (face(&c["f1"]), face(&c["f2"]));
    let done = ff.perform(&f1, &f2, &mut Context::new()).is_ok() && ff.is_done();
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
        let is_same = same("in space", l.curve().map(|c| space(c)), &w["c"])
            .and_then(|()| same("on the first", l.first_curve2d().map(|c| flat(c)), &w["p1"]))
            .and_then(|()| same("on the second", l.second_curve2d().map(|c| flat(c)), &w["p2"]))
            .and_then(|()| same("tolerance", Some(Some(tol)), &w["tol"]));
        is_same.or_else(|e| same_line(l, w, [&f1, &f2]).map_err(|why| format!("curve {i} {e}; {why}")))?;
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
