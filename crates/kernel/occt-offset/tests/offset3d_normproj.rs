// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_NormalProjection` against OCCT (`oracle/offset3d_normproj.cpp`).

mod offset3d;

use occt_brepalgo::NormalProjection;
use occt_testkit::{f, golden};
use occt_topo::{topods, Explorer, ShapeEnum};
use offset3d::{dump, map, near, read, text, Tally};
use serde_json::{json, Value};

/// Curves that run along the border of a surface cut to less than its period, or end at it: the port projects them, OCCT
/// throws or leaves out the end (`has_seam` in DEPARTURES.md).
const ALONG_A_BORDER: &[&str] = &[
    "box_fillet_all 2",
    "box_fillet_all 3",
    "box_fillet_all 4",
    "box_fillet_all 5",
    "l_fillet 1",
    "l_fillet 4",
    "revolved 2",
    "revolved 3",
    "revolved 5",
];

fn case(t: &mut Tally, name: &str, c: &Value) -> Result<(), Box<dyn std::error::Error>> {
    let body = read(&c["body"]);
    let es = map(&read(&c["in"]), ShapeEnum::Edge);
    let fs = map(&body, ShapeEnum::Face);
    let mut p = NormalProjection::from_shape(&body);
    for e in es.iter() {
        p.add(e)?;
    }
    p.set_max_distance(f(&c["max"]));
    p.compute3d(c["with3d"] != 0);
    p.set_limit(c["limit"] != 0);
    p.build()?;
    if ALONG_A_BORDER.contains(&name) {
        t.check(format!("{name} done"), &json!(p.is_done()), &json!(true));
        return Ok(());
    }
    t.check(format!("{name} done"), &json!(i32::from(p.is_done())), &c["done"]);
    if c["done"] == "x" {
        return Ok(());
    }
    let r = text(p.projection());
    let occt = c["r"].as_str().unwrap();
    if r != occt {
        dump(&name.replace(' ', "_"), &r, occt);
    }
    if r != occt && near(&r, occt, 1.0e-13) {
        t.near += 1;
    } else {
        t.check(format!("{name} projection"), &json!(r), &c["r"]);
    }
    let mut of = Vec::new();
    for e in Explorer::find(p.projection(), ShapeEnum::Edge) {
        let e = topods::edge(&e)?;
        of.push(json!([es.find_index(p.ancestor(&e)?), fs.find_index(p.couple(&e)?)]));
    }
    t.check(format!("{name} ancestors"), &Value::Array(of), &c["of"]);
    let gen = es.iter().map(|e| json!(p.generated(e).unwrap().len())).collect();
    t.check(format!("{name} generated"), &Value::Array(gen), &c["gen"]);
    let mut l = Vec::new();
    let wire = p.build_wire(&mut l).map_or(json!("x"), |b| json!(i32::from(b)));
    t.check(format!("{name} is a wire"), &wire, &c["wire"]);
    t.check(format!("{name} wire"), &json!(l.first().map(text).unwrap_or_default()), &c["w"]);
    Ok(())
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn normal_projection() {
    let mut t = Tally::default();
    for c in golden("offset3d_normproj") {
        let name = format!("{} {}", c["name"].as_str().unwrap(), c["n"]);
        if let Err(e) = case(&mut t, &name, &c) {
            t.check(format!("{name}: {e}"), &json!("x"), &c["done"]);
        }
    }
    t.finish("normal projection");
    assert_eq!(t.near, 0);
}

/// The bodies of `oracle/offset3d_check.cpp`. Where OCCT throws, `offset3d_check.rs` looks whether the port's projection
/// is one.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn projections_on_other_bodies() {
    let mut t = Tally::default();
    for c in golden("offset3d_check_normproj").iter().filter(|c| c["done"] != "x") {
        let name = format!("{} {}", c["name"].as_str().unwrap(), c["n"]);
        if let Err(e) = case(&mut t, &name, c) {
            t.check(format!("{name}: {e}"), &json!("x"), &c["done"]);
        }
    }
    t.finish("normal projection");
    assert!(t.near <= 1, "{} differ in the last digits", t.near);
}
