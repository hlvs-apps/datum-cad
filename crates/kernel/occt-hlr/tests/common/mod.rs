// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The bodies and views of oracle/hlr_common.hxx, read back from a golden.
#![allow(dead_code)]

use occt_gp::{Ax2, Dir, Pnt, Vec3};
use occt_hlr::hlralgo::Projector;
use occt_testkit::fa;
use occt_topo::Shape;
use serde_json::Value;
use std::collections::BTreeMap;

/// The bodies of a golden by name, and its other cases.
pub fn bodies_and_cases(name: &str) -> (BTreeMap<String, Shape>, Vec<Value>) {
    let mut bodies = BTreeMap::new();
    let mut cases = Vec::new();
    for c in occt_testkit::golden(name) {
        match c.get("body") {
            Some(b) => {
                let shape = occt_shapediff::read_text(c["text"].as_str().expect("text")).expect("a shape");
                bodies.insert(b.as_str().expect("a name").to_string(), shape);
            }
            None => cases.push(c),
        }
    }
    (bodies, cases)
}

/// HLRAlgo_Projector from `ax` (the normal and the X direction) and `focus`.
pub fn projector(c: &Value) -> Projector {
    let a: [f64; 6] = fa(&c["ax"]);
    let dir = |x: f64, y: f64, z: f64| Dir::from_vec(Vec3::new(x, y, z)).expect("a direction");
    let ax = Ax2::new(Pnt::new(0.0, 0.0, 0.0), dir(a[0], a[1], a[2]), dir(a[3], a[4], a[5])).expect("a frame");
    match c["persp"].as_bool() {
        Some(true) => Projector::from_ax2_perspective(&ax, occt_testkit::f(&c["focus"])),
        _ => Projector::from_ax2(&ax),
    }
}
