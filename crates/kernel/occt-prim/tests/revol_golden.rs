// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepPrimAPI_MakeRevol` against `oracle/prim_revol.cpp`.

#[path = "../../occt-brepfill/tests/common/mod.rs"]
mod common;

use common::{check_valid, compare_shape, count, selected, shape, sub_shape, Tally};
use occt_gp::{Ax1, Dir, Pnt};
use occt_prim::{MakeRevol, Result};
use occt_testkit::{f, fs};
use occt_topo::{Builder, Shape, ShapeEnum};
use serde_json::Value;

fn run(c: &Value, t: &mut Tally) -> Result<()> {
    let name = c["name"].as_str().unwrap();
    let s = shape(&c["shape"]);
    let a = fs(&c["axis"]);
    let axis = Ax1::new(Pnt::new(a[0], a[1], a[2]), Dir::new(a[3], a[4], a[5])?);
    let mut mk = MakeRevol::new(&s, &axis, f(&c["angle"]), c["copy"].as_bool().unwrap())?;
    let mut check = |what: &str, got: &Shape, want: &Value| match want.as_str() {
        Some(w) => t.add(name, what, compare_shape(&format!("{name}.{what}"), got, w)),
        None if got.is_null() => {}
        None => t.fail(name, what, "OCCT has none"),
    };
    check("result", mk.shape(), &c["result"]);
    check("first", &mk.first_shape()?, &c["first"]);
    check("last", &mk.last_shape()?, &c["last"]);
    let parts: Vec<Shape> = [ShapeEnum::Face, ShapeEnum::Edge, ShapeEnum::Vertex].iter().flat_map(|&k| (1..=count(&s, k)).map(|i| sub_shape(&s, k, i)).collect::<Vec<_>>()).collect();
    let mut deleted = Vec::new();
    for (i, p) in parts.iter().enumerate() {
        let all = Builder.make_compound();
        for g in mk.generated(p)? {
            Builder.add(&all, &g)?;
        }
        check(&format!("generated {i}"), &all, &c["generated"][i]);
        deleted.push(Value::Bool(mk.is_deleted(p)));
    }
    if Value::Array(deleted.clone()) != c["deleted"] || mk.degenerated().len() as i64 != c["degenerated"].as_i64().unwrap() {
        t.fail(name, "history", &format!("deleted {deleted:?}, degenerated {}, OCCT {} {}", mk.degenerated().len(), c["deleted"], c["degenerated"]));
    }
    if !mk.shape().is_null() {
        check_valid(t, name, "result", mk.shape(), &c["valid"]);
    }
    Ok(())
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn every_shape() {
    let mut t = Tally::default();
    for c in occt_testkit::golden("prim_revol") {
        let name = c["name"].as_str().unwrap();
        if !selected(name) {
            continue;
        }
        let made = c["done"].as_bool() == Some(true);
        match run(&c, &mut t) {
            Ok(()) if made => {}
            Ok(()) => t.fail(name, "outcome", &format!("made, OCCT: {}", c["error"])),
            Err(e) if !made && !e.to_string().contains("not ported") => {}
            Err(e) => t.fail(name, "error", &e.to_string()),
        }
    }
    t.print();
    assert!(t.bad.is_empty());
}
