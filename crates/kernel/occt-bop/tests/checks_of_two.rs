// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BOPAlgo_ArgumentAnalyzer with all its tests at once and BRepAlgoAPI_Check on two bodies, for every operation
//! (oracle/checks_again.cpp two): a body and the same one a little moved, one of its faces or edges, or another body.
use occt_bop::{ArgumentAnalyzer, Check, CheckResult, Operation};
use occt_testkit::{f, golden};
use occt_topo::{top_exp, IndexedMapOfShape, Shape};
use serde_json::Value;

type Rows = Vec<Vec<i64>>;

fn numbers(s: &Shape) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    m
}

/// [status, faulty sub-shapes of the first body, -1, of the second].
fn rows(found: &[CheckResult], maps: &[IndexedMapOfShape; 2]) -> Rows {
    let of = |r: &CheckResult, k: usize| {
        let mut l: Vec<i64> = r.faulty[k].iter().map(|s| maps[k].find_index(s) as i64).collect();
        l.sort();
        l
    };
    let mut v: Rows = found.iter().map(|r| [vec![r.status as i64], of(r, 0), vec![-1], of(r, 1)].concat()).collect();
    v.sort();
    v
}

fn run(name: &str) {
    let (mut cases, mut crashes, mut answers, mut faults, mut wrong) = (0, 0, 0, 0, Vec::new());
    for c in golden(name) {
        let id = c["name"].as_str().unwrap();
        let read = |k: &str| occt_topo::brep_tools::read(c[k].as_str().unwrap()).expect("read .brep").shape;
        let shapes = [read("brep"), read("brep2")];
        let maps = [numbers(&shapes[0]), numbers(&shapes[1])];
        cases += 1;
        use Operation::*;
        for (k, op) in [Common, Fuse, Cut, Cut21, Section, Unknown].into_iter().enumerate() {
            let mut a = ArgumentAnalyzer::as_occt();
            a.set_shape1(shapes[0].clone());
            a.set_shape2(shapes[1].clone());
            a.operation = op;
            a.set_fuzzy_value(f(&c["fuzz"]));
            a.argument_type_mode = true;
            a.self_inter_mode = true;
            a.small_edge_mode = true;
            a.rebuild_face_mode = true;
            a.merge_vertex_mode = true;
            a.merge_edge_mode = true;
            a.continuity_mode = true;
            a.curve_on_surface_mode = true;
            a.perform();
            let check = Check::two(shapes[0].clone(), shapes[1].clone(), op, true, k == 0);
            for (what, mine) in [("found", rows(a.check_result(), &maps)), ("api", rows(check.result(), &maps))] {
                let Some(occt) = c.get(what) else {
                    crashes += 1;
                    continue;
                };
                let occt: Rows = occt[k].as_array().unwrap().iter().map(|r: &Value| r.as_array().unwrap().iter().map(|x| x.as_i64().unwrap()).collect()).collect();
                answers += 1;
                faults += occt.len();
                if mine != occt {
                    let only = |a: &Rows, b: &Rows| -> Rows { a.iter().filter(|x| !b.contains(x)).cloned().collect() };
                    wrong.push(format!("{id}, {what} {op:?}: only the port {:?} {:?}, only OCCT {:?}", only(&mine, &occt), a.failure(), only(&occt, &mine)));
                }
            }
        }
    }
    eprintln!("{name}: {cases} pairs, {crashes} answers on which OCCT crashes, {answers} answers, {faults} faults, {} wrong", wrong.len());
    wrong.iter().take(40).for_each(|w| eprintln!("  {}", &w[..w.len().min(500)]));
    assert!(cases > 0 && wrong.is_empty());
}

#[test]
fn few() {
    run("checks_of_two_few");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many() {
    run("checks_of_two");
}

/// The answers in the file that CHECKS_FILES names, for a search by hand.
#[test]
#[ignore = "needs CHECKS_FILES"]
fn given_file() {
    if let Ok(f) = std::env::var("CHECKS_FILES") {
        run(&f);
    }
}
