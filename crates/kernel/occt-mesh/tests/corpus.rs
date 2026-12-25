// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The meshes of many shapes are OCCT's to the last bit: nodes, parameters, triangles, polygons on the edges and
//! deflections, as they lie on the shape. Answers from oracle/mesh_corpus.cpp.

mod common;

use occt_topo::brep_tools;
use std::sync::atomic::Ordering;

fn check(cases: &[serde_json::Value], text: impl Fn(&serde_json::Value) -> Option<String>) {
    // The comparison is with OCCT's own grid on a torus: DEPARTURES.md.
    occt_mesh::range_splitter::TORUS_GRID_OF_OCCT.store(true, Ordering::Relaxed);
    let mut last = String::new();
    let (mut bad, mut parts) = (Vec::new(), 0);
    for c in cases {
        if let Some(t) = text(c) {
            last = t;
        }
        let shape = brep_tools::read(&last).unwrap().shape;
        bad.extend(common::compare(c, &shape).0);
        parts += c["parts"].as_array().unwrap().len();
    }
    println!("{} cases, {parts} faces and free edges", cases.len());
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

#[test]
fn a_few_shapes() {
    check(&occt_testkit::golden("mesh_small"), |c| c["brep"].as_str().map(String::from));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_shapes() {
    let folder = occt_testkit::golden_path("mesh_corpus").with_extension("");
    let read = |c: &serde_json::Value| {
        let file = folder.join(c["file"].as_str().unwrap()).with_extension("brep");
        Some(std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display())))
    };
    check(&occt_testkit::golden("mesh_corpus"), read);
}
