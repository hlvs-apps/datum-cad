// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Builder against oracle/check_fillet2d_profiles.cpp: profiles like those datum makes. The same status after every
//! operation, the same descendants and basis edges, and a face that is written as the same text.

mod common;

use common::in_one_wire;
use occt_fillet2d::{find_connected_edges, Builder, ConstructionError, Result};
use occt_shapediff::read_text;
use occt_testkit::fs;
use occt_topo::brep_tools::write;
use occt_topo::top_exp;
use occt_topo::topods::{self, Edge, Face};
use occt_topo::{IndexedMapOfShape, ShapeEnum};
use serde_json::Value;
use std::panic::{catch_unwind, AssertUnwindSafe};

fn map(f: &Face, kind: ShapeEnum) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(f, kind, &mut m);
    m
}
fn turned(e: &Edge) -> Edge {
    topods::edge(&e.reversed()).unwrap()
}

/// `None`: there is nothing to work on.
fn apply(m: &mut Builder, first: &Face, verts: &IndexedMapOfShape, op: &[f64]) -> Result<Option<()>> {
    match op[0] as i32 {
        k @ 0..=2 => {
            let v = topods::vertex(verts.find_key(op[1] as usize % verts.extent() + 1)).unwrap();
            if k == 0 {
                m.add_fillet(&v, op[2])?;
                return Ok(Some(()));
            }
            // The first two edges at the vertex, also when there are more.
            let mut at = occt_topo::top_tools::IndexedDataMapOfShapeListOfShape::new();
            top_exp::map_shapes_and_ancestors(m.result().as_shape(), ShapeEnum::Vertex, ShapeEnum::Edge, &mut at);
            let list: Vec<Edge> = match at.seek(v.as_shape()) {
                Some(l) => l.iter().map(|e| topods::edge(e).unwrap()).collect(),
                None => Vec::new(),
            };
            if list.len() < 2 {
                return Ok(None);
            }
            let (mut e1, mut e2) = (list[0].clone(), list[1].clone());
            if k == 1 {
                let how = op[4] as i32;
                if how & 1 != 0 {
                    std::mem::swap(&mut e1, &mut e2);
                }
                if how & 2 != 0 {
                    (e1, e2) = (turned(&e1), turned(&e2));
                }
                m.add_chamfer(&e1, &e2, op[2], op[3])?;
            } else {
                m.add_chamfer_angle(if op[2] != 0.0 { &e1 } else { &e2 }, &v, op[3], op[4])?;
            }
        }
        k @ (3 | 4) => {
            let n = m.fillet_edges().len();
            if n == 0 {
                return Ok(None);
            }
            let fillet = m.fillet_edges()[op[1] as usize % n].clone();
            if k == 3 {
                m.modify_fillet(&fillet, op[2])?;
            } else {
                m.remove_fillet(&fillet)?;
            }
        }
        6 => {
            let n = m.chamfer_edges().len();
            if n == 0 {
                return Ok(None);
            }
            let chamfer = m.chamfer_edges()[op[1] as usize % n].clone();
            m.remove_chamfer(&chamfer)?;
        }
        _ => {
            let now = m.result();
            m.init_modified(first, &now)?;
        }
    }
    Ok(Some(()))
}

/// The line with 0 for numbers too small to come from anything but memory that was never written.
fn without_garbage(line: &str) -> String {
    let word = |w: &str| match w.parse::<f64>() {
        Ok(x) if x != 0.0 && x.abs() < 1e-300 => "0".into(),
        _ => w.to_string(),
    };
    line.split(' ').map(word).collect::<Vec<String>>().join(" ")
}

#[derive(PartialEq, Debug)]
enum Verdict {
    Same,
    /// The chamfer of DEPARTURES.md whose ends are one point.
    PointChamfer,
}

fn check(case: &Value) -> std::result::Result<Verdict, String> {
    let face = topods::face(&read_text(case["face"].as_str().unwrap()).unwrap()).unwrap();
    let (verts, edges) = (map(&face, ShapeEnum::Vertex), map(&face, ShapeEnum::Edge));
    let mut m = Builder::default();
    if case["new"].as_bool().unwrap() {
        m = Builder::new(&face).map_err(|e| e.to_string())?;
    } else {
        m.init(&face).map_err(|e| e.to_string())?;
    }
    let want = fs(&case["status"]);
    let loops = occt_topo::Explorer::find(&face, ShapeEnum::Wire).count();
    for (i, op) in case["ops"].as_array().unwrap().iter().enumerate().take(want.len()) {
        let r = apply(&mut m, &face, &verts, &fs(op));
        let got = match &r {
            Ok(Some(())) => m.status() as i32 as f64,
            Ok(None) => -2.0,
            Err(_) => -1.0,
        };
        if got == -1.0 && want[i] == 5.0 && case["result"].as_str().unwrap().contains("nan") {
            return Ok(Verdict::PointChamfer);
        }
        // A chamfer whose line runs away from the other edge leaves an edge with a backward range, and OCCT throws if
        // its classifier comes to that edge. In a wire of several loops it comes to all of them, in one loop it need not.
        if got == 5.0 && want[i] == -1.0 && op[0] == 2 && loops > 1 {
            return Ok(Verdict::Same);
        }
        if got != want[i] {
            return Err(format!(
                "operation {i} {op}: status {got} {}, OCCT {}",
                r.err().map(|e| e.to_string()).unwrap_or_default(),
                want[i]
            ));
        }
        if got == -1.0 {
            return Ok(Verdict::Same);
        }
    }
    let counts = [m.fillet_edges().len() as f64, m.chamfer_edges().len() as f64];
    if counts[..] != fs(&case["counts"])[..] {
        return Err(format!("{counts:?} fillets and chamfers, OCCT {}", case["counts"]));
    }
    let now = m.result();
    let got = write(&in_one_wire(&now, &face));
    let want: Vec<String> = case["result"].as_str().unwrap().lines().map(without_garbage).collect();
    if let Some((a, b)) = got.lines().zip(&want).find(|(a, b)| a != b) {
        return Err(format!("text {a}, OCCT {b}"));
    }
    if got.lines().count() != want.len() {
        return Err("texts of another length".into());
    }
    let after = map(&now, ShapeEnum::Edge);
    let place =
        |m: &IndexedMapOfShape, e: &Edge| (1..=m.extent()).find(|&i| m.find_key(i).is_same(e)).unwrap_or(0) as f64;
    let basis: Vec<f64> = after
        .iter()
        .map(|e| place(&edges, &m.basis_edge(&topods::edge(e).unwrap())))
        .collect();
    // Two edges with the same descendant: OCCT answers with one of them, on another run with the other, for its map is
    // in the order of addresses.
    let as_good = |i: usize, k: f64| {
        let other = topods::edge(edges.find_key(k as usize)).unwrap();
        m.descendant_edge(&other)
            .is_ok_and(|d| d.is_same(after.find_key(i + 1)))
    };
    let want = fs(&case["basis"]);
    let differs = |i: usize| basis[i] != want[i] && !(basis[i] > 0.0 && want[i] > 0.0 && as_good(i, want[i]));
    if basis.len() != want.len() || (0..basis.len()).any(differs) {
        return Err(format!("basis edges {basis:?}, OCCT {}", case["basis"]));
    }
    let descendant: Vec<f64> = edges
        .iter()
        .map(|e| {
            m.descendant_edge(&topods::edge(e).unwrap())
                .map_or(0.0, |d| place(&after, d))
        })
        .collect();
    if descendant != fs(&case["descendant"]) {
        return Err(format!("descendants {descendant:?}, OCCT {}", case["descendant"]));
    }
    Ok(Verdict::Same)
}

/// Compares the cases of a golden, or only those of one kind.
fn compare(golden: &str, only: Option<&str>) {
    let (mut points, mut bad) = (0, Vec::new());
    let cases: Vec<Value> = occt_testkit::golden(golden)
        .into_iter()
        .filter(|c| only.is_none_or(|o| c.get("fault").and_then(Value::as_str) == Some(o)))
        .collect();
    for (n, case) in cases.iter().enumerate() {
        let r = catch_unwind(AssertUnwindSafe(|| check(case))).unwrap_or_else(|_| Err("panics".into()));
        match r {
            Ok(v) => points += (v == Verdict::PointChamfer) as usize,
            Err(e) => bad.push(format!("{n} {}: {e}", case["family"])),
        }
    }
    eprintln!(
        "{golden}: {} cases, {points} chamfers of one point, {} differ",
        cases.len(),
        bad.len()
    );
    assert!(!cases.is_empty());
    assert!(bad.is_empty(), "{}\n{}", bad.len(), bad[..bad.len().min(40)].join("\n"));
}

#[test]
fn like_occt() {
    compare("check_fillet2d_profiles", None);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn like_occt_many() {
    compare("check_fillet2d_profiles_many", None);
}

/// AddChamfer(E1, E2, ..) at a vertex that joins more than two edges: OCCT does not look at what FindConnectedEdges
/// says and cuts the corner between the first two.
#[test]
fn chamfer_where_more_than_two_edges_meet() {
    compare("check_fillet2d_profiles", Some("loops"));
}

/// RemoveFillet and RemoveChamfer on an outline of two edges: OCCT takes the wrong common vertex and answers with two
/// full circles.
#[test]
fn remove_from_an_outline_of_two_edges() {
    compare("check_fillet2d_profiles", Some("edges"));
}

/// AddChamfer(E, V, D, Ang) whose line runs away from the other edge: the range of an edge runs backwards. The
/// classifier of the face throws only when it comes to that edge.
#[test]
fn chamfer_that_runs_backwards() {
    compare("check_fillet2d_profiles", Some("range"));
}

#[test]
fn find_connected_edges_of_a_null_face_and_vertex() {
    let v = topods::Vertex::default();
    let (status, e1, e2) = find_connected_edges(&Face::default(), &v);
    assert!(status == ConstructionError::ConnexionError && e1.is_null() && e2.is_null());
}
