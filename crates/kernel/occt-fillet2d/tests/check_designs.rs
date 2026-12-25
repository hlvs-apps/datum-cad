// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! MakeFillet2d and Builder against oracle/check_fillet2d_designs.cpp: gears, threads, plane booleans, offset outlines,
//! faces of drilled bodies, frames inside frames, slits, open and loose outlines. The same status after every call, the
//! same places of the new and the changed edges, and a face that is written as the same text.

mod common;

use common::in_one_wire;
use occt_brepadaptor::BRepAdaptorCurve;
use occt_fillet2d::{
    find_connected_edges, Builder, ConstructionError, Error, MakeFillet2d, Result,
};
use occt_gp::Vec3;
use occt_shapediff::read_text;
use occt_testkit::fs;
use occt_topo::brep::tool;
use occt_topo::brep_tools::write;
use occt_topo::top_exp;
use occt_topo::top_tools::IndexedDataMapOfShapeListOfShape;
use occt_topo::topods::{self, Edge, Face, Vertex};
use occt_topo::{IndexedMapOfShape, ShapeEnum};
use serde_json::Value;

/// The two classes of the oracle.
enum Made {
    Api(MakeFillet2d),
    Builder(Builder),
}
impl Made {
    fn b(&mut self) -> &mut Builder {
        match self {
            Made::Api(m) => m,
            Made::Builder(m) => m,
        }
    }
    /// The face as it is now; null when MakeFillet2d has none to show.
    fn now(&mut self) -> Result<Face> {
        match self {
            Made::Api(m) => {
                m.build();
                Ok(if m.is_done() {
                    m.shape()?.clone()
                } else {
                    Face::default()
                })
            }
            Made::Builder(m) => Ok(m.result()),
        }
    }
}

fn map(f: &Face, kind: ShapeEnum) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(f, kind, &mut m);
    m
}
fn place(m: &IndexedMapOfShape, e: &Edge) -> f64 {
    (1..=m.extent())
        .find(|&i| m.find_key(i).is_same(e))
        .unwrap_or(0) as f64
}
fn turned(e: &Edge) -> Edge {
    topods::edge(&e.reversed()).unwrap()
}
fn tangent(e: &Edge, v: &Vertex) -> Result<Vec3> {
    Ok(BRepAdaptorCurve::new(e)?.d1(tool::parameter(v, e)?)?.d1)
}

/// Does the operation; false when there is nothing to work on.
fn apply(m: &mut Made, face: &mut Face, o: &[f64], status: &mut Vec<f64>) -> Result<bool> {
    let verts = map(face, ShapeEnum::Vertex);
    match o[0] as i32 {
        k @ 0..=2 => {
            let v = topods::vertex(verts.find_key(o[1] as usize % verts.extent() + 1))?;
            if k == 0 {
                m.b().add_fillet(&v, o[2])?;
                return Ok(true);
            }
            let (_, mut e1, mut e2) = find_connected_edges(&m.now()?, &v);
            if e1.is_null() || e2.is_null() {
                return Ok(false);
            }
            if k == 1 {
                let how = o[4] as i32;
                if how & 1 != 0 {
                    std::mem::swap(&mut e1, &mut e2);
                }
                if how & 2 != 0 {
                    (e1, e2) = (turned(&e1), turned(&e2));
                }
                m.b().add_chamfer(&e1, &e2, o[2], o[3])?;
            } else {
                m.b()
                    .add_chamfer_angle(if o[2] != 0.0 { &e1 } else { &e2 }, &v, o[3], o[4])?;
            }
        }
        k @ (3 | 4) => {
            let m = m.b();
            let n = m.fillet_edges().len();
            if n == 0 {
                return Ok(false);
            }
            let fillet = m.fillet_edges()[o[1] as usize % n].clone();
            if k == 3 {
                m.modify_fillet(&fillet, o[2])?;
            } else {
                m.remove_fillet(&fillet)?;
            }
        }
        k @ 5..=7 => {
            let n = m.b().chamfer_edges().len();
            if n == 0 {
                return Ok(false);
            }
            let chamfer = m.b().chamfer_edges()[o[1] as usize % n].clone();
            if k == 6 {
                m.b().remove_chamfer(&chamfer)?;
                return Ok(true);
            }
            let (f, l) = top_exp::vertices(&chamfer, false);
            let at = m.now()?;
            let next = [f, l].map(|v| match find_connected_edges(&at, &v) {
                (ConstructionError::IsDone, a, b) => {
                    m.b().basis_edge(if a.is_same(&chamfer) { &b } else { &a })
                }
                _ => Edge::default(),
            });
            let (e, other) = if o[2] != 0.0 {
                (&next[0], &next[1])
            } else {
                (&next[1], &next[0])
            };
            if k == 5 {
                m.b().modify_chamfer(&chamfer, e, other, o[3], o[4])?;
            } else {
                m.b().modify_chamfer_angle(&chamfer, e, o[3], o[4])?;
            }
        }
        // What datum's fillet_profile does without a list of corners.
        8 => {
            let mut at = IndexedDataMapOfShapeListOfShape::new();
            top_exp::map_shapes_and_ancestors(
                face.as_shape(),
                ShapeEnum::Vertex,
                ShapeEnum::Edge,
                &mut at,
            );
            for key in verts.iter() {
                let v = topods::vertex(key)?;
                let edges: Vec<Edge> = at
                    .seek(key)
                    .unwrap()
                    .iter()
                    .map(|e| topods::edge(e).unwrap())
                    .collect();
                if edges.len() != 2 || edges[0].is_same(&edges[1]) {
                    continue;
                }
                let (t, u) = (tangent(&edges[0], &v)?, tangent(&edges[1], &v)?);
                let g = t.magnitude() * u.magnitude();
                if g <= 0.0 || t.crossed(&u).magnitude() / g < 1e-6 {
                    continue;
                }
                m.b().add_fillet(&v, o[1])?;
                status.push(m.b().status() as i32 as f64);
                if m.b().status() != ConstructionError::IsDone {
                    break;
                }
            }
        }
        11 => status.push(match m {
            Made::Api(m) => {
                m.build();
                100.0 + m.is_done() as i32 as f64
            }
            Made::Builder(_) => -2.0,
        }),
        k => {
            let f = m.now()?;
            if f.is_null() {
                return Ok(false);
            }
            if k == 9 {
                *face = f;
                m.b().init(face)?;
            } else {
                m.b().init_modified(face, &f)?;
            }
        }
    }
    Ok(true)
}

/// The line with 0 for numbers too small to come from anything but memory that was never written.
fn without_garbage(line: &str) -> String {
    let word = |w: &str| match w.parse::<f64>() {
        Ok(x) if x != 0.0 && x.abs() < 1e-300 => "0".into(),
        _ => w.to_string(),
    };
    line.split(' ').map(word).collect::<Vec<String>>().join(" ")
}

/// False for the chamfer of DEPARTURES.md whose ends are one point.
fn check(case: &Value) -> std::result::Result<bool, String> {
    let mut face = topods::face(&read_text(case["face"].as_str().unwrap()).unwrap()).unwrap();
    let mut m = if case["api"].as_bool().unwrap() {
        Made::Api(MakeFillet2d::new(&face).map_err(|e| e.to_string())?)
    } else {
        Made::Builder(Builder::new(&face).map_err(|e| e.to_string())?)
    };
    let (want, text) = (fs(&case["status"]), case["shape"].as_str().unwrap());
    let mut status = Vec::new();
    let mut error: Option<Error> = None;
    for op in case["ops"].as_array().unwrap() {
        match apply(&mut m, &mut face, &fs(op), &mut status) {
            Ok(true) => status.push(m.b().status() as i32 as f64),
            Ok(false) => status.push(-2.0),
            Err(e) => {
                status.push(-1.0);
                error = Some(e);
                break;
            }
        }
    }
    if let Some(i) = (0..status.len().max(want.len())).find(|&i| status.get(i) != want.get(i)) {
        let no_direction = matches!(error, Some(Error::Gp(occt_gp::Error::Construction(_))));
        let ops = case["ops"].as_array().unwrap();
        let chamfer = ops.iter().any(|o| matches!(fs(o)[0] as i32, 1 | 2 | 5 | 7));
        if status.get(i) == Some(&-1.0) && want.get(i) == Some(&5.0) && no_direction && chamfer {
            return Ok(false);
        }
        return Err(format!(
            "statuses {status:?} {}, OCCT {want:?}",
            error.map(|e| e.to_string()).unwrap_or_default()
        ));
    }
    if error.is_some() {
        return Ok(true);
    }
    let shape = match &mut m {
        Made::Api(m) => m.shape().ok().cloned(),
        Made::Builder(m) => Some(m.result()),
    };
    let got = (shape.as_ref()).map_or_else(String::new, |s| write(&in_one_wire(s, &face)));
    let expected: Vec<String> = text.lines().map(without_garbage).collect();
    if let Some((a, b)) = got.lines().zip(&expected).find(|(a, b)| a != b) {
        return Err(format!("text {a}, OCCT {b}"));
    }
    if got.lines().count() != expected.len() {
        return Err(format!(
            "{} lines, OCCT {}",
            got.lines().count(),
            expected.len()
        ));
    }
    let after = shape.map_or_else(IndexedMapOfShape::new, |s| map(&s, ShapeEnum::Edge));
    let b = m.b();
    let new: Vec<f64> = b
        .fillet_edges()
        .iter()
        .chain(b.chamfer_edges())
        .map(|e| place(&after, e))
        .collect();
    if let Made::Api(m) = &m {
        assert_eq!(m.nb_curves(), new.len());
        assert!(m.new_edge(0).is_err() && m.new_edge(new.len() + 1).is_err());
        assert!((1..=new.len()).all(|i| place(&after, m.new_edge(i).unwrap()) == new[i - 1]));
    }
    if new != fs(&case["new"]) {
        return Err(format!("new edges {new:?}, OCCT {}", case["new"]));
    }
    let modified: Vec<f64> = map(&face, ShapeEnum::Edge)
        .iter()
        .map(|e| {
            m.b()
                .descendant_edge(&topods::edge(e).unwrap())
                .map_or(-1.0, |d| place(&after, d))
        })
        .collect();
    if modified != fs(&case["modified"]) {
        return Err(format!(
            "modified edges {modified:?}, OCCT {}",
            case["modified"]
        ));
    }
    Ok(true)
}

/// `check` on a thread of its own, so that a panic or a loop without end is a difference.
fn limited(case: &Value) -> std::result::Result<bool, String> {
    let (send, receive) = std::sync::mpsc::channel();
    let case = case.clone();
    std::thread::spawn(move || send.send(check(&case)));
    receive
        .recv_timeout(std::time::Duration::from_secs(60))
        .unwrap_or_else(|e| Err(format!("no answer: {e}")))
}

/// Compares the cases of a golden with this mark in "fault", or those without one.
fn compare(golden: &str, fault: Option<&str>) {
    let (mut points, mut bad) = (0, Vec::new());
    let mut cases = occt_testkit::golden(golden);
    cases.retain(|c| c.get("fault").and_then(Value::as_str) == fault);
    for (n, case) in cases.iter().enumerate() {
        match limited(case) {
            Ok(same) => points += !same as usize,
            Err(e) => bad.push(format!("{n} {}: {e}", case["family"])),
        }
    }
    eprintln!(
        "{golden}: {} cases, {points} chamfers of one point, {} differ",
        cases.len(),
        bad.len()
    );
    assert!(!cases.is_empty() && points <= cases.len() / 50 + 1);
    assert!(
        bad.is_empty(),
        "{}\n{}",
        bad.len(),
        bad[..bad.len().min(40)].join("\n")
    );
}

#[test]
fn like_occt() {
    compare("check_fillet2d_designs", None);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn like_occt_many() {
    compare("check_fillet2d_designs_many", None);
}

/// Outlines with an offset curve, whose first corner is rounded: the new face has another plane, on which the offset
/// curve has to be projected. Two corners between lines are rounded, too, in a case whose face comes out turned round.
#[test]
#[ignore = "fault: occt-extrema does not approximate an offset curve on a plane, and occt-topo drops the error; the rounded face is turned round (repaired by aab59360 on kernel/gaps)"]
fn beside_an_offset_curve() {
    compare("check_fillet2d_designs", Some("offset curve"));
}

#[test]
#[ignore = "fault: as beside_an_offset_curve; needs OCCT_GOLDENS"]
fn beside_an_offset_curve_many() {
    compare("check_fillet2d_designs_many", Some("offset curve"));
}
