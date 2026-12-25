// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MiddlePath` against OCCT (`oracle/offset3d_middle.cpp`).

mod offset3d;

use occt_offset::{MiddlePath, Result};
use occt_testkit::golden;
use occt_topo::{topods, Builder, Shape, ShapeEnum};
use offset3d::{dump, map, read, text, Tally};
use serde_json::json;

fn path(s: &Shape, a: &Shape, b: &Shape) -> Result<String> {
    let mut m = MiddlePath::new(s, a, b)?;
    m.build()?;
    Ok(if m.is_done() { text(m.shape()?) } else { "none".into() })
}

fn compare(golden_name: &str) {
    let mut t = Tally::default();
    let mut crashes = [0; 2];
    for c in golden(golden_name) {
        let name = c["name"].as_str().unwrap();
        for r in c["runs"].as_array().unwrap() {
            let (i, j, wire) = (r["i"].as_u64().unwrap(), r["j"].as_u64().unwrap(), r["wire"] == 1);
            let mut s = read(&c["in"]);
            let fs = map(&s, ShapeEnum::Face);
            let (mut a, mut b) = (fs[i as usize].clone(), fs[j as usize].clone());
            if wire {
                let sh = Builder.make_shell();
                for (k, f) in fs.iter().enumerate() {
                    if k as u64 + 1 != i && k as u64 + 1 != j {
                        Builder.add(&sh, f).unwrap();
                    }
                }
                s = sh.into_shape();
                let outer = |f: &Shape| {
                    occt_brepbuilder::tools::outer_wire(&topods::face(f).unwrap()).unwrap().into_shape()
                };
                (a, b) = (outer(&a), outer(&b));
            }
            let what = format!("{name} {i} {j} {}", if wire { "wires" } else { "faces" });
            let port = path(&s, &a, &b);
            if r["r"] == "crash" {
                crashes[usize::from(port.is_ok())] += 1;
                continue;
            }
            let port = port.unwrap_or_else(|e| {
                if r["r"] != "x" {
                    println!("{what}: {e}");
                }
                "x".into()
            });
            if port != r["r"] {
                dump(&what.replace(' ', "_"), &port, r["r"].as_str().unwrap());
            }
            t.check(what, &json!(port), &r["r"]);
        }
    }
    println!("where OCCT crashes or does not end the port has {} errors and {} results", crashes[0], crashes[1]);
    t.finish("middle path");
}

#[test]
fn some_middle_paths() {
    compare("offset3d_middle_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn middle_path_as_occt() {
    compare("offset3d_middle");
}

/// The bodies of `oracle/offset3d_check.cpp`.
#[test]
#[ignore = "fault: three bodies in which the search of the sections has no end and takes all memory, as in OCCT"]
fn other_bodies_as_occt() {
    compare("offset3d_check_middle");
}
