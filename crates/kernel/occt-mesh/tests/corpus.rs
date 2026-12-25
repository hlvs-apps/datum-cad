// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The meshes of many shapes are OCCT's to the last bit: nodes, parameters, triangles, polygons on the edges and
//! deflections, as they lie on the shape. Answers from oracle/mesh_corpus.cpp.

mod common;

use occt_topo::brep_tools;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

/// Compares the cases on several threads. `text`: the shape of a case, None where it is that of the case before.
fn check(cases: &[serde_json::Value], text: impl Fn(&serde_json::Value) -> Option<String> + Sync) {
    // The comparison is with OCCT itself, without what DEPARTURES.md lists.
    occt_mesh::AS_OCCT.store(true, Ordering::Relaxed);
    let next = AtomicUsize::new(0);
    let bad = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..8 {
            scope.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(c) = cases.get(i) else { break };
                let text = cases[..=i].iter().rev().find_map(&text).unwrap();
                let lines = common::compare(c, &brep_tools::read(&text).unwrap().shape).0;
                bad.lock().unwrap().extend(lines);
            });
        }
    });
    let parts: usize = cases.iter().map(|c| c["parts"].as_array().unwrap().len()).sum();
    println!("{} cases, {parts} faces and free edges", cases.len());
    let bad = bad.into_inner().unwrap();
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

/// (Without a relative deflection on some free-form faces: that takes a part of the face's box, which occt-bnd does not
/// make as OCCT does.)
#[test]
fn a_few_shapes() {
    check(&occt_testkit::golden("mesh_small"), |c| c["brep"].as_str().map(String::from));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_shapes() {
    let folder = occt_testkit::golden_path("mesh_corpus").with_extension("");
    let read = |c: &serde_json::Value| {
        let file = folder.join(format!("{}.brep", c["file"].as_str().unwrap()));
        Some(std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display())))
    };
    check(&occt_testkit::golden("mesh_corpus"), read);
}
