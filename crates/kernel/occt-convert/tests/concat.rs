// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ConcatC1 and C0BSplineToC1BSplineCurve in 2D and 3D against goldens/concat_c1.json (oracle/concat_c1.cpp).

use occt_convert::concat::{c0_bspline_to_c1, concat_c1, Spline};
use occt_geom::geom2d::BSplineCurve2d;
use occt_geom::BSplineCurve;
use occt_testkit::{f, fs, golden, Agreement};
use serde_json::Value;

fn curve<S: Spline>(v: &Value) -> S {
    let v = fs(v);
    let (degree, np, nk) = (v[0] as i32, v[1] as usize, v[2] as usize);
    let (poles, rest) = v[3..].split_at(np * S::DIM);
    let (weights, rest) = rest.split_at(np);
    let mults = rest[nk..2 * nk].iter().map(|&m| m as i32).collect();
    S::from_flat(poles, weights.to_vec(), rest[..nk].to_vec(), mults, degree).unwrap()
}

fn numbers<S: Spline>(c: &S) -> Vec<f64> {
    let mut v = vec![f64::from(c.degree()), c.weights().len() as f64, c.knots().len() as f64];
    v.extend(c.poles_flat());
    v.extend(c.weights());
    v.extend(c.knots());
    v.extend(c.mults().iter().map(|&m| f64::from(m)));
    v.push(f64::from(u8::from(c.is_periodic())));
    v
}

fn check<S: Spline>(n: usize, case: &Value, agree: &mut Agreement, bad: &mut Vec<String>) {
    let curves: Vec<S> = case["in"].as_array().unwrap().iter().map(curve).collect();
    let tol = f(&case["tol"]);
    let got = if case["k"] == "c1" {
        c0_bspline_to_c1(&curves[0], tol).map(|c| (vec![c], None))
    } else {
        let mut ring = f(&case["closed"]) != 0.;
        concat_c1(&curves, &vec![tol; curves.len() - 1], &mut ring, 1e-7, 1e-12).map(|(c, ix)| (c, Some((ix, ring))))
    };
    let (got, more) = match (got, case.get("e")) {
        (Err(_), Some(_)) => return,
        (Ok(g), None) => g,
        (Err(e), None) => return bad.push(format!("case {n}: {e}")),
        (Ok(_), Some(_)) => return bad.push(format!("case {n}: OCCT threw")),
    };
    let want = case["out"].as_array().unwrap();
    if want.len() != got.len() {
        return bad.push(format!("case {n}: {} curves, OCCT {}", got.len(), want.len()));
    }
    for (g, w) in got.iter().zip(want) {
        let (g, w) = (numbers(g), fs(w));
        if g.len() != w.len() {
            bad.push(format!("case {n}: {:?} OCCT {:?}", &g[..3], &w[..3]));
            continue;
        }
        agree.check_all(&format!("case {n}"), &g, &w);
    }
    if let Some((ix, ring)) = more {
        let want: Vec<usize> = fs(&case["ix"]).iter().map(|&x| x as usize).collect();
        if ix != want || ring != (f(&case["ring"]) != 0.) {
            bad.push(format!("case {n}: {ix:?} {ring} OCCT {want:?}"));
        }
    }
}

#[test]
fn concat() {
    let (mut agree, mut bad) = (Agreement::default(), Vec::new());
    for (n, case) in golden("concat_c1").iter().enumerate() {
        if case["d"] == 2 {
            check::<BSplineCurve2d>(n, case, &mut agree, &mut bad);
        } else {
            check::<BSplineCurve>(n, case, &mut agree, &mut bad);
        }
    }
    assert!(bad.is_empty(), "{} cases: {bad:#?}", bad.len());
    agree.assert_within("concat_c1", 0);
}
