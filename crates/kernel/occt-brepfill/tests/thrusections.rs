// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_ThruSections` against `oracle/brepfill_thrusections.cpp`.

pub mod common;

use common::{check_valid, compare_shape, count, selected, shape, sub_shape, Tally};
use occt_approx::bspl_compute_line::ParametrizationType;
use occt_brepfill::api::ThruSections;
use occt_brepfill::Result;
use occt_geom::Shape as GeomShape;
use occt_testkit::{f, fs};
use occt_topo::top_abs::ShapeEnum;
use occt_topo::topods::{self, Iterator as TIterator, Shape};
use serde_json::Value;

fn build(c: &Value, all: &Shape) -> Result<ThruSections> {
    let yes = |k: &str| c[k].as_bool().unwrap();
    let int = |k: &str| c[k].as_i64().unwrap();
    let mut mk = ThruSections::new(yes("solid"), yes("ruled"), f(&c["pres"]));
    if int("degree") > 0 {
        mk.set_max_degree(int("degree") as i32);
    }
    if int("check") >= 0 {
        mk.check_compatibility(int("check") != 0);
    }
    if int("smoothing") >= 0 {
        mk.set_smoothing(int("smoothing") != 0);
    }
    if int("par") >= 0 {
        mk.set_par_type(ParametrizationType::from_i32(int("par") as i32));
    }
    match int("cont") {
        2 => mk.set_continuity(GeomShape::C1),
        x if x >= 0 => panic!("continuity {x}"),
        _ => {}
    }
    if let [a, b, c] = fs(&c["weights"])[..] {
        mk.set_criterium_weight(a, b, c);
    }
    mk.set_mutable_input(yes("mutable"));
    let mut it = TIterator::of(all);
    while it.more() {
        match it.value().shape_type() {
            ShapeEnum::Vertex => mk.add_vertex(&topods::vertex(it.value())?)?,
            _ => mk.add_wire(&topods::wire(it.value())?),
        }
        it.next();
    }
    mk.build()?;
    Ok(mk)
}

pub fn run(c: &Value, t: &mut Tally) -> Result<()> {
    let name = c["name"].as_str().unwrap();
    let all = shape(&c["sections"]);
    let mk = build(c, &all)?;
    let (done, status) = (mk.is_done(), mk.get_status() as i64);
    if c["done"].as_bool() != Some(done) || c["status"].as_i64() != Some(status) {
        t.fail(name, "outcome", &format!("done {done} status {status}, OCCT {} {}", c["done"], c["status"]));
        return Ok(());
    }
    if !done {
        t.cases += 1;
        t.text += 1;
        return Ok(());
    }
    t.add(name, "shape", compare_shape(name, mk.shape(), c["shape"].as_str().unwrap()));
    check_valid(t, name, "shape", mk.shape(), &c["valid"]);
    for (k, s) in [("first", mk.first_shape()), ("last", mk.last_shape())] {
        match c[k].as_str() {
            Some(w) => t.add(name, k, compare_shape(&format!("{name}.{k}"), s, w)),
            None if !s.is_null() => t.fail(name, k, "OCCT has none"),
            None => {}
        }
    }
    let Some(gen) = c.get("generated").and_then(Value::as_array) else { return Ok(()) };
    let mut k = 0;
    for ty in [ShapeEnum::Edge, ShapeEnum::Vertex, ShapeEnum::Wire] {
        for i in 1..=count(&all, ty) {
            let s = sub_shape(&all, ty, i);
            match (mk.generated(&s), gen[k].as_array()) {
                (Ok(got), Some(want)) if got.len() == want.len() => {
                    for (g, w) in got.iter().zip(want) {
                        t.add(name, &format!("generated {k}"), compare_shape(&format!("{name}.g{k}"), g, w.as_str().unwrap()));
                    }
                }
                (Err(_), None) => {}
                (got, want) => t.fail(name, &format!("generated {k}"), &format!("{:?} shapes, OCCT {:?}", got.map(|g| g.len()), want.map(Vec::len))),
            }
            if ty == ShapeEnum::Edge {
                let face = mk.generated_face(&s);
                match c["faces"][k].as_str() {
                    Some(w) if !face.is_null() => t.add(name, &format!("face of {k}"), compare_shape(&format!("{name}.f{k}"), &face, w)),
                    None if face.is_null() => {}
                    w => t.fail(name, &format!("face of {k}"), &format!("null: {}, OCCT null: {}", face.is_null(), w.is_none())),
                }
            }
            k += 1;
        }
    }
    Ok(())
}

fn all(golden: &str) -> Tally {
    let mut t = Tally::default();
    for c in occt_testkit::golden(golden) {
        let name = c["name"].as_str().unwrap();
        if !selected(name) {
            continue;
        }
        match (run(&c, &mut t), c.get("error").and_then(Value::as_str)) {
            (Ok(()), None) => {}
            (Ok(()), Some(w)) => t.fail(name, "outcome", &format!("no error, OCCT: {w}")),
            (Err(e), _) if e.to_string().contains("NotImplemented") => t.fail(name, "missing", &e.to_string()),
            // (OCCT says that it is not done where the port says why.)
            (Err(e), w) if w.is_some() || c["done"].as_bool() == Some(false) => {
                println!("{name}: refused, {e}");
                t.cases += 1;
                t.text += 1;
            }
            (Err(e), _) => t.fail(name, "error", &e.to_string()),
        }
    }
    t.print();
    t
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn what_datum_calls() {
    assert!(all("brepfill_thrusections_datum").bad.is_empty());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn every_mode() {
    assert!(all("brepfill_thrusections_modes").bad.is_empty());
}
