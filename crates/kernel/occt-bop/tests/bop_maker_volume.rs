// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BOPAlgo_MakerVolume` against OCCT (`oracle/bop_maker_volume.cpp`). `CASE` picks one case; with `OCCT_DUMP` set to a
//! folder both texts of a result that differs are written there.

#[allow(dead_code)]
mod same_body;

use occt_bop::MakerVolume;
use occt_testkit::{f, golden};
use occt_topo::{brep_tools, top_exp, topods, IndexedMapOfShape, Shape};
use serde_json::{json, Value};

fn all_shapes(s: &Shape) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    m
}

fn run(c: &Shape, o: &Value) -> Value {
    let mut m = MakerVolume::new();
    m.builder.set_arguments(topods::Iterator::of(c).collect());
    m.set_intersect(o[0] == 1);
    m.set_avoid_internal_shapes(o[1] == 1);
    m.builder.set_fuzzy_value(f(&o[2]));
    m.perform();
    let b = &m.builder;
    let (e, w) = (i32::from(b.has_errors()), i32::from(b.has_warnings()));
    if e == 1 {
        return json!({ "e": e, "w": w });
    }
    let (from, to) = (all_shapes(c), all_shapes(b.shape()));
    let places = |l: &[Shape]| -> Vec<i64> {
        l.iter()
            .map(|s| match to.find_index(s) {
                0 => -2,
                i => 4 * i as i64 + s.orientation() as i64,
            })
            .collect()
    };
    json!({
        "e": e,
        "w": w,
        "s": brep_tools::write(b.shape()),
        "f": m.faces().len(),
        "h": from.iter().map(|x| places(b.modified(x))).collect::<Vec<_>>(),
        "g": from.iter().map(|x| places(b.generated(x))).collect::<Vec<_>>(),
        "d": from.iter().map(|x| i32::from(b.is_deleted(x))).collect::<Vec<_>>(),
    })
}

/// The arguments cross each other in a run that is told that they do not. A face that lies half in a solid counts as in it or
/// as outside by the one point of it that is asked, and OCCT asks another one.
fn have_no_right_answer(args: &Shape, o: &Value) -> bool {
    let faces = |crossed: i32| run(args, &json!([crossed, o[1], o[2]]))["f"].as_u64().unwrap_or(0);
    o[0] == 0 && faces(1) > faces(0)
}

/// All is the same but for the last digits of the shape.
fn is_same_body(ours: &Value, theirs: &Value) -> bool {
    let shape = |v: &Value| brep_tools::read(v["s"].as_str().unwrap_or("")).map(|r| r.shape);
    let is_same = |k: &str| ours[k] == theirs[k];
    let (Ok(a), Ok(b)) = (shape(theirs), shape(ours)) else { return false };
    ["e", "w", "f", "h", "g", "d"].into_iter().all(is_same) && same_body::other_body(&a, &b).is_none()
}

fn compare(golden_name: &str) {
    let one: Option<usize> = std::env::var("CASE").ok().and_then(|x| x.parse().ok());
    let (mut same, mut moved, mut other) = (0, 0, Vec::new());
    for (n, c) in golden(golden_name).iter().enumerate() {
        if one.is_some_and(|o| o != n) {
            continue;
        }
        for r in c["runs"].as_array().unwrap() {
            if r["r"] == "crash" || r["r"] == "x" {
                continue;
            }
            // Each time from the text: a run changes the arguments.
            let args = brep_tools::read(c["in"].as_str().unwrap()).unwrap().shape;
            let port = run(&args, &r["o"]);
            // OCCT walks some maps in the order of addresses: what it gives with other addresses is right too.
            let all: Vec<&Value> = std::iter::once(&r["r"]).chain(r["other"].as_array().unwrap()).collect();
            match all.iter().position(|o| **o == port) {
                Some(0) => same += 1,
                Some(_) => moved += 1,
                None if have_no_right_answer(&args, &r["o"]) || is_same_body(&port, &r["r"]) => same += 1,
                None => {
                    let keys: Vec<&str> =
                        ["e", "w", "s", "f", "h", "g", "d"].into_iter().filter(|k| port[*k] != r["r"][*k]).collect();
                    if let Some(d) = std::env::var_os("OCCT_DUMP") {
                        let d = std::path::PathBuf::from(d);
                        for (side, v) in [("port", &port), ("occt", &r["r"])] {
                            std::fs::write(d.join(format!("mv_{n}.{side}.brep")), v["s"].as_str().unwrap_or("")).unwrap();
                        }
                    }
                    other.push(format!("{n} {}: {keys:?}", r["o"]));
                }
            }
        }
    }
    println!("{same} equal, {moved} equal with other addresses, {} differ", other.len());
    for o in other.iter().take(40) {
        println!("  {o}");
    }
    assert!(other.is_empty(), "{} differ", other.len());
    assert!(same > 0);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn volumes_as_occt() {
    compare("bop_maker_volume");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn some_volumes_as_occt() {
    compare("bop_maker_volume_small");
}
