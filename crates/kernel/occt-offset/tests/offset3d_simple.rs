// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_MakeSimpleOffset` and the simple methods of `BRepOffsetAPI_MakeOffsetShape` and `MakeThickSolid` against
//! OCCT (`oracle/offset3d_simple.cpp`).

mod offset3d;

use occt_offset::{MakeOffsetShape, MakeSimpleOffset, MakeThickSolid};
use occt_testkit::golden;
use occt_topo::Shape;
use offset3d::{dump, num, read, text, Index, Tally};
use serde_json::{json, Value};

fn run(s: &Shape, c: &Value) -> Value {
    let off = c["off"].as_f64().unwrap();
    let solid = c["solid"] == 1;
    let mut m = MakeSimpleOffset::from_shape(s, off);
    m.set_build_solid_flag(solid);
    let mut o = json!({"off": off, "solid": i32::from(solid)});
    o["safe"] = num(m.get_safe_offset(0.1));
    if let Err(e) = m.perform() {
        o["err"] = json!("x");
        println!("{e}");
        return o;
    }
    o["err"] = json!(m.get_error() as i32);
    if !m.is_done() {
        return o;
    }
    o["shape"] = json!(text(m.get_result_shape()));
    let (from, to) = (Index::new(s), Index::new(m.get_result_shape()));
    let gen: Vec<i64> = from.0.iter().map(|x| to.of(&m.generated(x).unwrap())).collect();
    o["gen"] = json!(gen);
    o["mod"] = from.0.iter().map(|x| to.of(&m.modified(x))).collect::<Vec<_>>().into();
    let mut t = MakeThickSolid::new();
    let mut p = MakeOffsetShape::new();
    let done = if solid {
        t.make_thick_solid_by_simple(s, off).unwrap();
        t.is_done()
    } else {
        p.perform_by_simple(s, off).unwrap();
        p.is_done()
    };
    o["nd"] = json!(i32::from(done));
    o
}

fn compare(golden_name: &str) {
    let mut t = Tally::default();
    for c in golden(golden_name) {
        let name = c["name"].as_str().unwrap();
        for r in c["runs"].as_array().unwrap() {
            let what = format!("{name} {} {}", r["off"], r["solid"]);
            if r == "crash" {
                println!("{what}: OCCT crashes");
                continue;
            }
            let port = run(&read(&c["in"]), r);
            for k in ["safe", "err", "gen", "mod", "nd"] {
                t.check(format!("{what} {k}"), &port[k], &r[k]);
            }
            if port["shape"] != r["shape"] {
                dump(
                    &format!("{name}_{}_{}", r["off"], r["solid"]),
                    port["shape"].as_str().unwrap_or(""),
                    r["shape"].as_str().unwrap_or(""),
                );
            }
            t.check(format!("{what} shape"), &port["shape"], &r["shape"]);
        }
    }
    t.finish("simple offset");
}

#[test]
fn some_simple_offsets() {
    compare("offset3d_simple_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn simple_offset_as_occt() {
    compare("offset3d_simple");
}

/// Random sheets: nets of poles as datum makes them, sewn pairs, sheets with holes, bodies without a face.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn sheets_as_occt() {
    compare("offset3d_sheets");
}

/// The bodies of `oracle/offset3d_check.cpp`.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn other_bodies_as_occt() {
    compare("offset3d_check_simple");
}
