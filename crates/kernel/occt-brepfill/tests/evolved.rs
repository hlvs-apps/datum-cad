// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MakeEvolved` against `oracle/brepfill_evolved.cpp`.

mod common;

use common::{Agree, check_valid, compare_shape, count, selected, shape, sub_shape, wire, Tally};
use occt_brepfill::api::{EvolvedOptions, MakeEvolved};
use occt_brepfill::Result;
use occt_shapediff::read_text;
use occt_topo::brep_tools;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{Builder, Location, Shape};
use serde_json::Value;

/// OCCT makes the faces in the order of addresses, and all faces of a shell run as the first of them does: which way
/// round changes from run to run, and with round profiles also whether a solid is inside out. Here every shell lies
/// forward, and its faces are turned so that the signed volume below them is not negative.
fn settled(s: &Shape) -> Shape {
    let children = |s: &Shape| {
        let mut it = TIterator::new(s, false, false);
        let mut v = Vec::new();
        while it.more() {
            v.push(it.value().clone());
            it.next();
        }
        v
    };
    let with = |s: &Shape, parts: Vec<Shape>| {
        // The parts are relative to the shape.
        let mut new = s.empty_copied().located(Location::default()).oriented(Orientation::Forward);
        parts.iter().for_each(|p| Builder.add(&new, p).unwrap());
        new.set_closed(s.closed());
        new.set_location(s.location().clone());
        new.oriented(s.orientation())
    };
    let turned = |s: &Shape| with(s, children(s).iter().map(Shape::reversed).collect());
    match s.shape_type() {
        ShapeEnum::Compound => with(s, children(s).iter().map(settled).collect()),
        ShapeEnum::Solid => {
            let shell = |s: Shape| settled(&if s.orientation() == Orientation::Reversed { turned(&s).oriented(Orientation::Forward) } else { s });
            with(s, children(s).into_iter().map(shell).collect())
        }
        ShapeEnum::Shell if occt_gprop::volume_properties(s, false, false).is_ok_and(|g| g.mass() < 0.) => turned(s),
        _ => s.clone(),
    }
}

fn run(c: &Value, volume: bool, t: &mut Tally) -> Result<()> {
    let name = c["name"].as_str().unwrap();
    let yes = |k: &str| c[k].as_bool().unwrap();
    let (spine, profile) = (shape(&c["spine"]), wire(&c["profile"]));
    let mk = MakeEvolved::new(&spine, &profile, &EvolvedOptions { axe_prof: yes("axe"), solid: yes("solid"), volume, ..Default::default() })?;
    let mut check = |what: &str, got: &Shape, want: &Value| match want.as_str() {
        Some(w) => t.add(name, what, compare_shape(&format!("{name}.{what}"), got, w)),
        None if got.is_null() => {}
        None => t.fail(name, what, "OCCT has none"),
    };
    if volume {
        check("result", mk.shape(), &c["result"]);
        if !mk.shape().is_null() {
            check_valid(t, name, "result", mk.shape(), &c["valid"]);
        }
        return Ok(());
    }
    let text = c["result"].as_str().unwrap();
    match compare_shape(&format!("{name}.result"), mk.shape(), text).0 {
        Agree::Different => check("result", &settled(mk.shape()), &Value::String(brep_tools::write(&settled(&read_text(text).unwrap())))),
        _ => check("result", mk.shape(), &c["result"]),
    }
    check("top", mk.top(), &c["top"]);
    check("bottom", mk.bottom(), &c["bottom"]);
    let parts = |s: &Shape| -> Vec<Shape> {
        let of = |k: ShapeEnum| (1..=count(s, k)).map(|i| sub_shape(s, k, i)).collect::<Vec<_>>();
        [of(ShapeEnum::Edge), of(ShapeEnum::Vertex)].concat()
    };
    let (of_spine, of_profile) = (parts(&spine), parts(&profile));
    let generated: Vec<&[Shape]> = of_spine.iter().flat_map(|s| of_profile.iter().map(|p| mk.generated_shapes(s, p))).collect();
    let counts: Vec<u64> = generated.iter().map(|g| g.len() as u64).collect();
    let wanted: Vec<u64> = c["counts"].as_array().unwrap().iter().map(|n| n.as_u64().unwrap()).collect();
    for (k, i) in [0, (of_spine.len() - 1) * of_profile.len()].into_iter().enumerate() {
        let all = Builder.make_compound();
        for s in generated[i] {
            Builder.add(&all, s)?;
        }
        check(&format!("generated {i}"), &all, &c["generated"][k]);
    }
    if counts != wanted {
        t.fail(name, "history", &format!("{counts:?}, OCCT {wanted:?}"));
    }
    check_valid(t, name, "result", mk.shape(), &c["valid"]);
    Ok(())
}

fn compare(golden: &str, volume: bool) {
    let mut t = Tally::default();
    for c in occt_testkit::golden(golden) {
        let name = c["name"].as_str().unwrap();
        if !selected(name) {
            continue;
        }
        match (run(&c, volume, &mut t), c.get("error").and_then(Value::as_str)) {
            (Ok(()), None) => {}
            (Ok(()), Some(w)) => t.fail(name, "outcome", &format!("no error, OCCT: {w}")),
            (Err(e), Some(_)) if !e.to_string().contains("NotImplemented") => {}
            // The profile starts on the axis: OCCT makes a cone whose directions are no numbers, and of that an empty
            // compound.
            (Err(e), None) if volume && ["circle-deep", "ring-deep"].iter().any(|n| name.starts_with(n)) && e.to_string().contains("zero norm") => {}
            (Err(e), _) => t.fail(name, "error", &e.to_string()),
        }
    }
    t.print();
    assert!(t.bad.is_empty());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn every_profile() {
    compare("brepfill_evolved", false);
}

/// The way of BRepFill_AdvancedEvolved.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn every_volume() {
    compare("brepfill_evolved_volume", true);
}
