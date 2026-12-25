// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! FairCurve_Batten against OCCT (oracle/faircurve_batten.cpp).

use occt_faircurve::{AnalysisCode, Batten, Result};
use occt_gp::Pnt2d;
use occt_testkit::{fa, fs, golden, Agreement};
use serde_json::Value;

fn put(r: &mut Vec<f64>, b: &Batten, ok: bool, code: AnalysisCode) {
    let code = match code {
        AnalysisCode::Ok => 0.0,
        AnalysisCode::NotConverged => 1.0,
        AnalysisCode::InfiniteSliding => 2.0,
        AnalysisCode::NullHeight => 3.0,
    };
    r.extend([f64::from(u8::from(ok)), code, b.get_angle1(), b.get_angle2(), b.get_sliding_factor()]);
    let c = b.curve();
    r.extend([f64::from(c.degree()), f64::from(c.nb_poles())]);
    r.extend(c.poles().iter().flat_map(|p| [p.x(), p.y()]));
    r.push(f64::from(c.nb_knots()));
    r.extend(c.knots().iter().zip(c.multiplicities()).flat_map(|(k, m)| [*k, f64::from(*m)]));
}

fn bend(c: &Value) -> Result<Vec<f64>> {
    let [x1, y1, x2, y2, x3, y3] = fa(&c["p"]);
    let [h, slope, free, o1, o2, a1, a2, sf, it, tol] = fa(&c["o"]);
    let mut b = Batten::new(&Pnt2d::new(x1, y1), &Pnt2d::new(x2, y2), h, slope)?;
    b.set_free_sliding(free == 1.0);
    if o1 == 1.0 {
        b.set_angle1(a1);
    } else {
        b.set_constraint_order1(0);
    }
    if o2 == 1.0 {
        b.set_angle2(a2);
    } else {
        b.set_constraint_order2(0);
    }
    if free == 0.0 {
        b.set_sliding_factor(sf);
    }
    let mut r = vec![b.sliding_of_reference()];
    let mut code = AnalysisCode::Ok;
    let ok = b.compute(&mut code, it as i32, tol)?;
    put(&mut r, &b, ok, code);
    if it == 50.0 {
        b.set_p2(&Pnt2d::new(x3, y3))?;
        let ok = b.compute(&mut code, it as i32, tol)?;
        put(&mut r, &b, ok, code);
    }
    Ok(r)
}

fn compare(name: &str) {
    let mut agr = Agreement::default();
    let mut bad = 0;
    for (i, c) in golden(name).iter().enumerate() {
        let r = bend(c);
        if c.get("x").is_some() {
            assert!(r.is_err(), "case {i}: OCCT throws");
            continue;
        }
        let (r, e) = (r.unwrap_or_else(|e| panic!("case {i}: {e}")), fs(&c["r"]));
        if r.len() != e.len() || r.iter().zip(&e).any(|(a, b)| a != b) {
            bad += 1;
            if bad < 6 {
                println!("case {i}: {} and {} numbers, {:?} and {:?}", r.len(), e.len(), &r[..8], &e[..8]);
            }
        }
        assert_eq!(r.len(), e.len(), "case {i}");
        agr.check_all(&format!("case {i}"), &r, &e);
    }
    println!("{bad} cases differ");
    agr.assert_within(name, 0);
}

#[test]
fn some_battens() {
    compare("faircurve_batten_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn battens() {
    compare("faircurve_batten");
}
