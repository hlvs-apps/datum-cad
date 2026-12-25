// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! MakeFillet2d against oracle/fillet2d_builder.cpp: the same status after every operation, the same history, and a
//! face that is written as the same text.

mod common;

use common::in_one_wire;
use occt_fillet2d::{common_vertex, find_connected_edges, Builder, ConstructionError, Error, MakeFillet2d, Result};
use occt_shapediff::read_text;
use occt_topo::brep_tools::write;
use occt_testkit::{f, fs};
use occt_topo::top_exp;
use occt_topo::topods::{self, Edge, Vertex};
use occt_topo::{IndexedMapOfShape, ShapeEnum};
use serde_json::Value;

/// Does what the oracle does with one operation; `None`: there is nothing to work on.
fn apply(m: &mut Builder, verts: &IndexedMapOfShape, op: &[f64]) -> Result<Option<()>> {
    let (k, i) = (op[0] as i32, op[1] as usize);
    match k {
        0..=2 => {
            let v = topods::vertex(verts.find_key(i % verts.extent() + 1)).unwrap();
            if k == 0 {
                m.add_fillet(&v, op[2])?;
                return Ok(Some(()));
            }
            let (status, e1, e2) = find_connected_edges(&m.result(), &v);
            if status != ConstructionError::IsDone {
                return Ok(None);
            }
            if k == 1 {
                m.add_chamfer(&e1, &e2, op[2], op[3])?;
            } else {
                m.add_chamfer_angle(if op[2] != 0.0 { &e1 } else { &e2 }, &v, op[3], op[4])?;
            }
        }
        3 | 4 => {
            let n = m.fillet_edges().len();
            if n == 0 {
                return Ok(None);
            }
            let fillet = m.fillet_edges()[i % n].clone();
            if k == 3 {
                m.modify_fillet(&fillet, op[2])?;
            } else {
                m.remove_fillet(&fillet)?;
            }
        }
        _ => {
            let n = m.chamfer_edges().len();
            if n == 0 {
                return Ok(None);
            }
            let chamfer = m.chamfer_edges()[i % n].clone();
            let (_, last) = top_exp::vertices(&chamfer, false);
            let next: Edge = match find_connected_edges(&m.result(), &last) {
                (ConstructionError::IsDone, e1, e2) => m.basis_edge(if e1.is_same(&chamfer) { &e2 } else { &e1 }),
                _ => Edge::default(),
            };
            match k {
                5 => drop(m.modify_chamfer(&chamfer, &next, &next, op[2], op[3])?),
                6 => drop(m.remove_chamfer(&chamfer)?),
                _ => drop(m.modify_chamfer_angle(&chamfer, &next, op[2], op[3])?),
            }
        }
    }
    Ok(Some(()))
}

/// The line with 0 for numbers too small to come from anything but memory that was never written.
fn without_garbage(line: &str) -> String {
    let word = |w: &str| {
        if w.parse().is_ok_and(|x: f64| x != 0.0 && x.abs() < 1e-300) {
            "0".into()
        } else {
            w.into()
        }
    };
    line.split(' ').map(word).collect::<Vec<String>>().join(" ")
}

fn check(n: usize, case: &Value) -> std::result::Result<bool, String> {
    let face = topods::face(&read_text(case["face"].as_str().unwrap()).unwrap()).unwrap();
    let (mut verts, mut edges) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    top_exp::map_shapes(&face, ShapeEnum::Vertex, &mut verts);
    top_exp::map_shapes(&face, ShapeEnum::Edge, &mut edges);
    let mut made = MakeFillet2d::default();
    if n % 2 == 0 {
        made.init(&face).unwrap();
    } else {
        *made = Builder::new(&face).unwrap();
    }
    let want = fs(&case["status"]);
    let ops = case["ops"].as_array().unwrap();
    let mut thrown = false;
    for (i, op) in ops.iter().enumerate().take(want.len()) {
        let got = match apply(&mut made, &verts, &fs(op)) {
            Ok(Some(())) => made.status() as i32 as f64,
            Ok(None) => -2.0,
            // The ends of a chamfer meet: OCCT goes on with an edge whose direction is not a number.
            Err(Error::Gp(occt_gp::Error::Construction(_))) if want[i] == ConstructionError::IsDone as i32 as f64 => {
                let result = case["result"].as_str().unwrap();
                assert!(i + 1 < want.len() || result.contains("nan"), "{n}: {result}");
                return Ok(false);
            }
            Err(e) => {
                if want[i] != -1.0 {
                    return Err(format!("operation {i} {op}: {e}, OCCT {}", want[i]));
                }
                -1.0
            }
        };
        if got != want[i] {
            return Err(format!("operation {i} {op}: status {got}, OCCT {}", want[i]));
        }
        thrown = got == -1.0;
    }
    if thrown {
        return Ok(false);
    }
    let counts = [made.fillet_edges().len() as f64, made.chamfer_edges().len() as f64];
    if counts[..] != fs(&case["counts"])[..] {
        return Err(format!("{counts:?} fillets and chamfers, OCCT {}", case["counts"]));
    }
    for (e, want) in edges.iter().zip(case["changed"].as_array().unwrap()) {
        if made.is_modified(&topods::edge(e).unwrap()) != (f(want) != 0.0) {
            return Err("another history".into());
        }
    }
    // ComputePoint leaves the parameter unwritten where the line of a chamfer misses the other edge.
    let want = case["result"]
        .as_str()
        .unwrap()
        .lines()
        .map(without_garbage)
        .collect::<Vec<_>>()
        .join("\n");
    made.build();
    if made.is_done() != !want.is_empty() {
        return Err(format!("done {}, OCCT {}", made.is_done(), !want.is_empty()));
    }
    if want.is_empty() {
        return Ok(false);
    }
    let got = write(&in_one_wire(made.shape().unwrap(), &face));
    match got.lines().zip(want.lines()).position(|(a, b)| a != b) {
        None if got.lines().count() == want.lines().count() => Ok(true),
        None => Err("texts of another length".into()),
        Some(i) => Err(format!(
            "line {i} is {}, OCCT {}",
            got.lines().nth(i).unwrap(),
            want.lines().nth(i).unwrap()
        )),
    }
}

fn compare(golden: &str) {
    let (mut faces, mut bad) = (0, Vec::new());
    let cases = occt_testkit::golden(golden);
    for (n, case) in cases.iter().enumerate() {
        match check(n, case) {
            Ok(face) => faces += face as usize,
            Err(e) => bad.push(format!("{n}: {e}")),
        }
    }
    eprintln!(
        "{golden}: {} cases, {faces} faces the same, {} cases differ",
        cases.len(),
        bad.len()
    );
    assert!(bad.is_empty(), "\n{}", bad[..bad.len().min(25)].join("\n"));
}

#[test]
fn like_occt() {
    compare("fillet2d_builder");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn like_occt_many() {
    compare("fillet2d_builder_many");
}

#[test]
fn vertex_of_two_edges() {
    let case = &occt_testkit::golden("fillet2d_builder")[0];
    let face = topods::face(&read_text(case["face"].as_str().unwrap()).unwrap()).unwrap();
    let mut verts = IndexedMapOfShape::new();
    top_exp::map_shapes(&face, ShapeEnum::Vertex, &mut verts);
    for v in verts.iter() {
        let v = topods::vertex(v).unwrap();
        let (status, e1, e2) = find_connected_edges(&face, &v);
        if status == ConstructionError::IsDone {
            assert!(common_vertex(&e1, &e2).is_some_and(|c| c.is_same(&v)) || verts.extent() == 2);
        }
    }
    let (status, e1, e2) = find_connected_edges(&face, &Vertex::default());
    assert!(status == ConstructionError::ConnexionError && e1.is_null() && e2.is_null());
}
