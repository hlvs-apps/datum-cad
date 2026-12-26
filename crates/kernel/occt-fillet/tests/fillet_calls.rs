// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1995-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Whole calls of `MakeFillet` and `MakeChamfer` against `oracle/fillet_calls.cpp`: the shape has the same text, and
//! `Generated`, `Modified` and `IsDeleted` say the same of every shape of the body. `fillet_calls.txt` (in `OCCT_GOLDENS`) holds the
//! calls: the edges with their radii or distances, and the body.

use occt_fillet::{FilletShape, LocalOperation, MakeChamfer, MakeFillet, Result};
use occt_gp::Pnt2d;
use occt_topo::{brep_tools, top_exp, topods, IndexedMapOfShape, Shape, ShapeEnum};
use serde_json::Value;

/// Generated, Modified and IsDeleted of one shape.
type Told = (Vec<Shape>, Vec<Shape>, bool);

/// One line of a call: the kind, the edge, the face, and the numbers.
struct Op<'a> {
    kind: &'a str,
    edge: usize,
    face: usize,
    a: Vec<f64>,
}

fn op(line: &str) -> Op<'_> {
    let w: Vec<&str> = line.split_whitespace().collect();
    Op {
        kind: w[0],
        edge: w[1].parse().unwrap(),
        face: w[2].parse().unwrap(),
        a: w[4..].iter().map(|x| x.parse().unwrap()).collect(),
    }
}

/// The shape and the history, of a damaged body too.
fn told(m: &mut impl LocalOperation, all: &IndexedMapOfShape) -> Result<(Shape, Vec<Told>)> {
    m.build()?;
    let r = match m.damaged_shape() {
        Some(d) => d.clone(),
        None => m.shape()?,
    };
    let keys = (1..=all.extent()).map(|i| all.find_key(i));
    let told = keys.map(|x| Ok((m.generated(x)?, m.modified(x), m.is_deleted(x)))).collect::<Result<_>>()?;
    Ok((r, told))
}

/// Makes the shape of a call as OCCT does. The history is in the order of `all`.
fn made(s: &Shape, ops: &[Op], all: &IndexedMapOfShape) -> Result<(Shape, Vec<Told>)> {
    let (mut es, mut fs) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    top_exp::map_shapes(s, ShapeEnum::Edge, &mut es);
    top_exp::map_shapes(s, ShapeEnum::Face, &mut fs);
    let mut f = MakeFillet::new(s, FilletShape::Rational);
    let mut c = MakeChamfer::new(s);
    f.base_mut().repair(false);
    c.base_mut().repair(false);
    let mut chamfer = false;
    for x in ops {
        let e = topods::edge(es.find_key(x.edge)).unwrap();
        let face = || topods::face(fs.find_key(x.face)).unwrap();
        chamfer |= matches!(x.kind, "d" | "t" | "a");
        match x.kind {
            "r" => f.add_radius(x.a[0], &e)?,
            "v" => f.add_radii(x.a[0], x.a[1], &e)?,
            "u" => f.add_u_and_r(&x.a.chunks(2).map(|c| Pnt2d::new(c[0], c[1])).collect::<Vec<_>>(), &e)?,
            "d" => c.add_dist(x.a[0], &e)?,
            "t" => c.add_dists(x.a[0], x.a[1], &e, &face())?,
            _ => c.add_da(x.a[0], x.a[1], &e, &face())?,
        }
    }
    if chamfer { told(&mut c, all) } else { told(&mut f, all) }
}

/// Of a text, as the oracle makes it (FNV-1a).
fn hash(t: &str) -> String {
    format!("#{:016x}", t.bytes().fold(14_695_981_039_346_656_037_u64, |h, q| (h ^ u64::from(q)).wrapping_mul(1_099_511_628_211)))
}

fn text(told: &[Told], made: &Shape) -> String {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(made, &mut m, true, true);
    let list = |l: &[Shape]| format!("[{}]", l.iter().map(|x| format!("{},", m.find_index(x))).collect::<String>());
    told.iter().map(|(g, c, d)| format!("{}{}{}", list(g), list(c), if *d { "x" } else { "o" })).collect()
}

/// Runs the calls and gives OCCT's answers.
fn compare(answers: &str, mut rest: &str) -> Value {
    let answers: Value = serde_json::from_str(answers).unwrap();
    let mut wrong = Vec::new();
    for want in answers.as_array().unwrap() {
        let name = want["name"].as_str().unwrap();
        let (head, body) = rest.split_once('\n').unwrap();
        let bytes: usize = head.strip_prefix(&format!("== {name} ")).unwrap().parse().unwrap();
        let (call, after) = body.split_at(bytes);
        rest = after;
        let (n, mut body) = call.split_once('\n').unwrap();
        let mut ops = Vec::new();
        for _ in 0..n.trim().parse::<usize>().unwrap() {
            let (l, b) = body.split_once('\n').unwrap();
            ops.push(op(l));
            body = b;
        }
        let s = brep_tools::read(body).unwrap().shape;
        let mut all = IndexedMapOfShape::new();
        top_exp::map_shapes_all(&s, &mut all, true, true);
        let done = want["done"].as_bool().unwrap();
        match made(&s, &ops, &all) {
            Ok((r, told)) => {
                if !done {
                    wrong.push(format!("{name}: made, OCCT does not"));
                } else if hash(&occt_topo::brep_tools::write(&r)) != want["text"].as_str().unwrap() {
                    wrong.push(format!("{name}: another shape"));
                } else if text(&told, &r) != want["history"].as_str().unwrap() {
                    wrong.push(format!("{name}: another history"));
                }
            }
            Err(e) if done => wrong.push(format!("{name}: {e:?}")),
            Err(_) => {}
        }
    }
    assert!(rest.is_empty(), "a call without an answer");
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
    answers
}

/// The calls of the other tests of this crate.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn whole_calls() {
    let all = std::path::PathBuf::from(std::env::var_os("OCCT_GOLDENS").expect("OCCT_GOLDENS"));
    let read = |name| std::fs::read_to_string(all.join(name)).unwrap();
    compare(&read("fillet_calls.json"), &read("fillet_calls.txt"));
}

/// The calls of OCCT's own tests (`oracle/fillet_calls_gtest.cpp`), with the areas those tests name.
#[test]
fn calls_of_the_tests_of_occt() {
    let answers =
        compare(include_str!("../../goldens/fillet_calls_gtest.json"), include_str!("../../goldens/fillet_calls_gtest.txt"));
    for (name, area, off) in
        [("occ570.1", 58500.0, 0.01), ("occ828.1", 17816.2, 0.002), ("occ1077.3", 587.181, 0.001), ("occ426.1", 7507.61, 0.001)]
    {
        let a = answers.as_array().unwrap().iter().find(|a| a["name"] == name).unwrap();
        assert!((a["area"].as_f64().unwrap() - area).abs() < area * off, "{name}");
        assert_eq!(a["valid"], true, "{name}");
    }
}
