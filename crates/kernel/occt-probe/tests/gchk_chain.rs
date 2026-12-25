// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Booleans one after the other, each on the result of the one before as it lies in memory, against OCCT and against
//! formulas (`oracle/gchk_chain.cpp`).
mod boolean_answers;
use boolean_answers::{measured, occt, same_body, Said};
use occt_bop::{BooleanOperation, Operation};
use occt_gp::Pnt;
use occt_testkit::golden;
use occt_topo::Shape;
use serde_json::Value;

fn port(c: &Value) -> Option<Said> {
    let read = |t: &Value| occt_topo::brep_tools::read(t.as_str().unwrap()).unwrap().shape;
    let all: Vec<Shape> = c["brep"].as_array().unwrap().iter().map(read).collect();
    let points: Vec<(Pnt, bool, bool)> = c["pts"].as_str().unwrap().lines().map(|l| {
        let x: Vec<f64> = l.split_whitespace().map(|x| x.parse().unwrap()).collect();
        (Pnt::new(x[0], x[1], x[2]), x[3] != 0.0, true)
    }).collect();
    let mut s = all[0].clone();
    for (tool, op) in all[1..].iter().zip(c["ops"].as_str().unwrap().chars()) {
        let mut b = BooleanOperation::with_shapes(s, tool.clone(), match op { 'c' => Operation::Common, 'f' => Operation::Fuse, _ => Operation::Cut });
        b.set_run_parallel(false);
        b.set_non_destructive(true);
        b.build();
        if b.has_errors() {
            return None;
        }
        s = b.shape().clone();
    }
    Some(measured(&s, "common", &points))
}

fn check(name: &str) {
    let cases = golden(name);
    let bad: Vec<String> = cases.iter().filter_map(|c| {
        let theirs = occt(c["occt"].as_str().unwrap()).unwrap();
        let ours = std::panic::catch_unwind(|| port(c));
        let differs = match ours {
            Err(_) => Some("panic".into()),
            Ok(None) => Some("refused".into()),
            Ok(Some(ours)) => same_body(&ours, &theirs).filter(|_| ours.wrong > 0 || theirs.wrong == 0),
        };
        differs.map(|d| format!("{} {}: {d}", c["name"].as_str().unwrap(), c["ops"]))
    }).collect();
    assert!(!cases.is_empty() && bad.is_empty(), "{} of {} differ:\n{}", bad.len(), cases.len(), bad.join("\n"));
}

#[test]
fn chains_of_booleans_are_those_of_occt() {
    check("gchk_chain");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_chains_of_booleans_are_those_of_occt() {
    check("gchk_chain_many");
}
