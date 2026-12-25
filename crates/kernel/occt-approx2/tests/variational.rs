// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AppDef_Variational against `oracle/appdef_variational.cpp`.

use occt_approx::app_par_curves::{Constraint, ConstraintCouple};
use occt_approx::line_tool::{MultiLine, MultiPointConstraint};
use occt_approx2::variational::Variational;
use occt_approx2::Result;
use occt_geom::Shape;
use occt_testkit::{f, fs, ulps};
use serde_json::Value;

fn ints(v: &Value) -> Vec<i64> {
    v.as_array().unwrap().iter().map(|x| x.as_i64().unwrap_or_else(|| i64::from(x.as_bool().unwrap()))).collect()
}

fn run(c: &Value) -> Result<Vec<(&'static str, Vec<f64>)>> {
    let int = |k: &str| c[k].as_i64().unwrap() as usize;
    let (n3, n2) = (int("n3"), int("n2"));
    let kinds = ints(&c["kinds"]);
    let [mut points, mut tangents, mut curvatures] = ["points", "tangents", "curvatures"].map(|k| fs(&c[k]).into_iter());
    let mut line = MultiLine::new(kinds.len() as i32)?;
    let mut couples = Vec::new();
    for (i, &kind) in (1..).zip(&kinds) {
        let mut mp = MultiPointConstraint::new(n3 as i32, n2 as i32);
        for k in 0..n3 + n2 {
            let index = k as i32 + 1;
            let next = |v: &mut std::vec::IntoIter<f64>| [v.next().unwrap(), v.next().unwrap(), if k < n3 { v.next().unwrap() } else { 0. }];
            let p = next(&mut points);
            if k < n3 {
                mp.mp.set_point(index, p);
            } else {
                mp.mp.set_point2d(index, [p[0], p[1]]);
            }
            if kind >= 2 {
                let t = next(&mut tangents);
                if k < n3 { mp.set_tang(index, t)? } else { mp.set_tang2d(index, [t[0], t[1]])? }
            }
            if kind >= 3 {
                let t = next(&mut curvatures);
                if k < n3 { mp.set_curv(index, t)? } else { mp.set_curv2d(index, [t[0], t[1]])? }
            }
        }
        line.set_value(i, mp)?;
        couples.push(ConstraintCouple::new(i, Constraint::from_i32(kind as i32)));
    }
    let set = ints(&c["set"]);
    let mut v = Variational::new(&line, &couples)?;
    let mut taken = vec![v.set_max_degree(set[0] as i32)?, v.set_continuity([Shape::C0, Shape::C1, Shape::C2][set[1] as usize])?];
    taken.push(v.set_max_segment(set[2] as usize));
    v.set_tolerance(f(&c["tol"]))?;
    v.set_with_min_max(set[4] != 0)?;
    taken.push(v.set_with_cutting(set[5] != 0)?);
    v.set_nb_iterations(set[3] as i32);
    let w = fs(&c["weights"]);
    v.set_criterium_weight([w[0], w[1], w[2]])?;
    let mut all = vec![("taken", taken.iter().map(|&b| f64::from(b)).collect())];
    all.push(("created", vec![f64::from(v.is_created())]));
    all.push(("over", vec![f64::from(v.is_over_constrained())]));
    v.approximate()?;
    let m = v.value()?;
    all.push(("mults", m.multiplicities().iter().map(|&x| x as f64).collect()));
    all.push(("knots", m.knots().to_vec()));
    all.push(("poles", m.curve.poles.iter().flat_map(|p| p.p3.iter().flatten().chain(p.p2.iter().flatten()).copied()).collect()));
    all.push(("pars", v.parameters()?.to_vec()));
    let e = v.criterium()?;
    all.push(("errors", vec![v.max_error()?, v.quadratic_error()?, v.average_error()?, e[0], e[1], e[2]]));
    all.push(("worst", vec![v.max_error_index()? as f64]));
    Ok(all)
}

fn compare(name: &str) {
    let mut bad = Vec::new();
    let mut made = 0;
    for (i, c) in occt_testkit::golden(name).iter().enumerate() {
        match (run(c), c.get("error")) {
            (Err(e), Some(_)) if !e.is_not_implemented() => {}
            (Err(e), _) => bad.push(format!("{i}: {e}")),
            (Ok(_), Some(_)) => bad.push(format!("{i}: OCCT fails")),
            (Ok(all), None) => {
                made += 1;
                for (what, got) in all {
                    let want = match &c[what] {
                        Value::Array(a) if a.first().is_some_and(Value::is_boolean) => ints(&c[what]).iter().map(|&x| x as f64).collect(),
                        Value::Array(_) => fs(&c[what]),
                        one => vec![f(one)],
                    };
                    let worst = got.iter().zip(&want).map(|(a, b)| ulps(*a, *b)).max();
                    if got.len() != want.len() || worst != Some(0) {
                        bad.push(format!("{i} {}: {what}: {} and {} numbers, {worst:?} ulps", c["set"], got.len(), want.len()));
                        break;
                    }
                }
            }
        }
    }
    println!("{made} curves made, {} different", bad.len());
    assert!(bad.is_empty() && made > 0, "{}", bad.join("\n"));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_lines() {
    compare("appdef_variational");
}

#[test]
fn some_random_lines() {
    compare("appdef_variational_small");
}
