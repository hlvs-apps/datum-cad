// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BOPAlgo_ArgumentAnalyzer, BOPAlgo_CheckerSI and BRepAlgoAPI_Check against OCCT on bodies that are whole and on
//! bodies that meet themselves (oracle/bop_argcheck.cpp). Every pair of sub-shapes found has to be the same.
use occt_bop::{ArgumentAnalyzer, Check, CheckerSI, Operation};
use occt_testkit::{fs, golden, Agreement};
use occt_topo::{top_exp, IndexedMapOfShape, Shape};
use serde_json::Value;

fn read(v: &Value) -> Shape {
    occt_topo::brep_tools::read(v.as_str().unwrap()).expect("read .brep").shape
}
/// TopExp::MapShapes(S, M)
fn numbers(s: &Shape) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    m
}
fn ints(v: &Value) -> Vec<Vec<i64>> {
    v.as_array().unwrap().iter().map(|r| r.as_array().unwrap().iter().map(|x| x.as_i64().unwrap()).collect()).collect()
}
fn ask(s1: &Shape, s2: Option<&Shape>, set: impl Fn(&mut ArgumentAnalyzer)) -> ArgumentAnalyzer {
    let mut a = ArgumentAnalyzer::new();
    a.set_shape1(s1.clone());
    if let Some(s2) = s2 {
        a.set_shape2(s2.clone());
    }
    set(&mut a);
    a.perform();
    a
}
/// [status, faulty sub-shapes of the first shape...] of each result.
fn found(a: &ArgumentAnalyzer, m: &IndexedMapOfShape) -> Vec<Vec<i64>> {
    let of = |s: &Shape| m.find_index(s) as i64;
    a.check_result().iter().map(|r| [vec![r.status as i64], r.faulty[0].iter().map(of).collect()].concat()).collect()
}

/// A face 1.2e-7 wide next to its neighbour in one plane. Whether they cover each other is asked of a point in the
/// middle of the face, which `tools::point_in_face` finds without BOPTools_AlgoTools3D::PointInFace's hatcher.
const NARROW: &str = "box with tiny edge";

fn run(name: &str) {
    let mut agree = Agreement::default();
    let (mut cases, mut met, mut bad) = (0, 0, Vec::new());
    for c in golden(name) {
        let id = c["name"].as_str().unwrap();
        let s = read(&c["brep"]);
        let m = numbers(&s);
        cases += 1;
        let mut same = |what: &str, mine: Vec<Vec<i64>>, occt: Vec<Vec<i64>>| {
            if mine != occt {
                bad.push(format!("{id}, {what}: {mine:?}, OCCT {occt:?}"));
            }
        };
        if let Some(b2) = c.get("brep2") {
            let s2 = read(b2);
            let m2 = numbers(&s2);
            use Operation::*;
            let types = [Common, Fuse, Cut, Cut21, Section, Unknown].map(|op| {
                ask(&s, Some(&s2), |a| {
                    a.argument_type_mode = true;
                    a.operation = op;
                })
                .check_result()
                .len() as i64
            });
            same("types", vec![types.to_vec()], vec![c["types"].as_array().unwrap().iter().map(|x| x.as_i64().unwrap()).collect()]);
            for edges in [false, true] {
                let a = ask(&s, Some(&s2), |a| {
                    a.merge_vertex_mode = !edges;
                    a.merge_edge_mode = edges;
                });
                let mine: Vec<Vec<i64>> = a
                    .check_result()
                    .iter()
                    .flat_map(|r| {
                        let f = |k: usize, m: &IndexedMapOfShape| r.faulty[k].iter().map(|s| m.find_index(s) as i64).collect();
                        [vec![r.status as i64], f(0, &m), f(1, &m2)]
                    })
                    .collect();
                let what = if edges { "edges" } else { "vertices" };
                same(what, mine, c[what].as_array().unwrap().iter().flat_map(ints).collect());
            }
            continue;
        }
        let a = ask(&s, None, |a| a.self_inter_mode = true);
        if c.get("crash").is_some() {
            if !a.has_faulty() {
                same("OCCT crashes or never ends", vec![], vec![vec![0]]);
            }
            continue;
        }
        let mut mine = found(&a, &m);
        mine.iter_mut().for_each(|p| p[1..].sort());
        mine.sort();
        met += mine.len();
        same("self", mine, ints(&c["self"]));
        let mut checker = CheckerSI::new();
        checker.set_arguments(vec![s.clone()]);
        checker.perform();
        let mine: Vec<&str> = checker.errors().iter().map(|e| e.as_str()).collect();
        let occt: Vec<&str> = c["err"].as_array().unwrap().iter().map(|e| e.as_str().unwrap()).collect();
        if mine != occt {
            same(&format!("errors {mine:?} {:?} {occt:?}", checker.failure()), vec![], vec![vec![0]]);
        }
        // Turned boxes keep pairs apart that do not meet, and no others.
        let mut by_obb = CheckerSI::new();
        by_obb.set_use_obb(true);
        by_obb.set_arguments(vec![s.clone()]);
        by_obb.perform();
        let pairs = |c: &CheckerSI| -> Vec<Vec<i64>> { c.interferences().iter().map(|p| vec![p.0.into(), p.1.into()]).collect() };
        same("with turned boxes", pairs(&by_obb), pairs(&checker));
        same("small", found(&ask(&s, None, |a| a.small_edge_mode = true), &m), ints(&c["small"]));
        let rebuilt = ask(&s, None, |a| {
            a.rebuild_face_mode = true;
            a.operation = Operation::Fuse;
        });
        same("rebuild", found(&rebuilt, &m), ints(&c["rebuild"]));
        same("c0", found(&ask(&s, None, |a| a.continuity_mode = true), &m), ints(&c["c0"]));
        let cos = ask(&s, None, |a| a.curve_on_surface_mode = true);
        let occt = c["cos"].as_array().unwrap();
        let pairs = |l: Vec<Vec<f64>>| -> Vec<Vec<i64>> { l.iter().map(|p| vec![p[0] as i64, p[1] as i64]).collect() };
        same("cos", found(&cos, &m).iter().map(|p| p[1..].to_vec()).collect(), pairs(occt.iter().map(fs).collect()));
        for (r, o) in cos.check_result().iter().zip(occt) {
            agree.check_all(id, &[r.max_distance[0], r.max_parameter[0]], &fs(o)[2..]);
        }
        let mut mine: Vec<i64> = Check::one(s.clone(), true, true).result().iter().map(|r| r.status as i64).collect();
        mine.sort();
        same("api", vec![mine], vec![c["api"].as_array().unwrap().iter().map(|x| x.as_i64().unwrap()).collect()]);
    }
    eprintln!("{name}: {cases} cases, {met} self-intersections, {} answers different, {agree:?}", bad.len());
    bad.iter().take(60).for_each(|b| eprintln!("  {}", &b[..b.len().min(600)]));
    assert!(cases > 0 && bad.iter().all(|b| b.starts_with(NARROW)));
}

#[test]
fn few() {
    run("bop_argcheck_few");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all() {
    run("bop_argcheck");
}
