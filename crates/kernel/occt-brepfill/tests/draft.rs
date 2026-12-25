// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MakeDraft` against `oracle/brepfill_draft.cpp`.

pub mod common;

use common::{check_valid, compare_cut, compare_shape, count, selected, shape, sub_shape, Tally};
use occt_brepfill::api::MakeDraft;
use occt_brepfill::{Result, TransitionMode};
use occt_gp::Dir;
use occt_testkit::f;
use occt_topo::brep::tool;
use occt_topo::top_abs::ShapeEnum;
use occt_topo::topods;
use serde_json::Value;

pub fn run(c: &Value, t: &mut Tally) -> Result<()> {
    let name = c["name"].as_str().unwrap();
    let yes = |k: &str| c[k].as_bool().unwrap();
    let s = shape(&c["shape"]);
    let mut mk = MakeDraft::new(&s, &Dir::DZ, f(&c["angle"]))?;
    mk.set_options(if c["style"].as_i64() == Some(1) { TransitionMode::Round } else { TransitionMode::Right }, 0.01, 3.0);
    mk.set_draft(yes("internal"));
    let (surface, stop) = (shape(&c["surface"]), shape(&c["stop"]));
    if !surface.is_null() {
        mk.perform_surface(&tool::surface(&topods::face(&surface)?).0.unwrap(), yes("keep"))?;
    } else if !stop.is_null() {
        mk.perform_shape(&stop, yes("keep"))?;
    } else {
        mk.perform_length(f(&c["length"]))?;
    }
    if c["done"].as_bool() != Some(mk.is_done()) {
        t.fail(name, "outcome", &format!("done {}, OCCT {}", mk.is_done(), c["done"]));
    }
    if !mk.is_done() {
        return Ok(());
    }
    t.add(name, "result", compare_cut(&format!("{name}.result"), mk.shape(), c["result"].as_str().unwrap()));
    t.add(name, "shell", compare_shape(&format!("{name}.shell"), mk.shell().as_shape(), c["shell"].as_str().unwrap()));
    let gen = c["generated"].as_array().unwrap();
    for i in 1..=count(&s, ShapeEnum::Edge) {
        match (mk.generated(&sub_shape(&s, ShapeEnum::Edge, i))?, gen[i - 1].as_str()) {
            (Some(g), Some(w)) => t.add(name, &format!("generated {i}"), compare_cut(&format!("{name}.g{i}"), &g, w)),
            (None, None) => {}
            (g, w) => t.fail(name, &format!("generated {i}"), &format!("{}, OCCT {}", g.is_some(), w.is_some())),
        }
    }
    check_valid(t, name, "result", mk.shape(), &c["valid"]);
    Ok(())
}

fn all(kind: &str) -> Tally {
    let mut t = Tally::default();
    for c in occt_testkit::golden("brepfill_draft") {
        let name = c["name"].as_str().unwrap();
        if !name.contains(kind) || !selected(name) {
            continue;
        }
        match (run(&c, &mut t), c.get("error").and_then(Value::as_str)) {
            (Ok(()), None) => {}
            (Ok(()), Some(w)) => t.fail(name, "outcome", &format!("no error, OCCT: {w}")),
            (Err(e), Some(_)) if !e.to_string().contains("NotImplemented") => {}
            (Err(e), _) => t.fail(name, "error", &e.to_string()),
        }
    }
    t.print();
    t
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn to_a_length() {
    assert!(all("-length-").bad.is_empty());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn to_a_surface() {
    assert!(all("-surface-").bad.is_empty());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn to_a_shape() {
    assert!(all("-shape-").bad.is_empty());
}
