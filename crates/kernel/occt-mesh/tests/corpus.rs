// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The meshes of many shapes are OCCT's to the last bit: nodes, parameters, triangles, polygons on the edges and
//! deflections, as they lie on the shape. Answers from oracle/mesh_corpus.cpp.

mod common;

use occt_brepbuilder::brep_write;
use occt_topo::{brep::tool, brep_tools};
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

/// BRepTools::Write of a meshed shape and BRepTools::Read of the text. Answers from `mesh_corpus write`.
#[test]
fn meshes_in_brep_text() {
    occt_mesh::AS_OCCT.store(true, Ordering::Relaxed);
    let shapes = occt_testkit::golden("mesh_small");
    for c in occt_testkit::golden("mesh_write") {
        let (file, text) = (c["file"].as_str().unwrap(), c["text"].as_str().unwrap());
        let brep = shapes.iter().find(|s| s["file"] == file && s["brep"].is_string()).unwrap()["brep"].as_str().unwrap();
        let s = brep_tools::read(brep).unwrap().shape;
        common::mesh(&s, c["preset"].as_str().unwrap());
        assert!(brep_write::write(&s) == text, "{file}: written");
        for f in common::faces(&s) {
            if let Some(t) = tool::triangulation(&f).0 {
                t.write().compute_normals().unwrap();
            }
        }
        let is = |text: &str, what: &str| assert_eq!(common::hash(&format!("{text}\n")), c[what], "{file}: {what}");
        let normals = brep_write::write_with(&s, true, true);
        is(&normals, "normals");
        is(&brep_write::write_with(&s, false, false), "plain");
        let again = brep_tools::read(&normals).unwrap().shape;
        is(&brep_write::write_with(&again, true, true), "again");
    }
}

#[test]
fn a_node_outside_of_the_triangulation_is_an_error() {
    let text = occt_testkit::golden("mesh_write")[0]["text"].as_str().unwrap().to_string();
    let at = text.find("PolygonOnTriangulations").unwrap();
    let line = at + text[at..].find('\n').unwrap() + 1;
    let first_node = line + text[line..].find(' ').unwrap() + 1;
    for bad in ["99999 ", "0 ", "-1 "] {
        let end = first_node + text[first_node..].find(' ').unwrap() + 1;
        let changed = format!("{}{bad}{}", &text[..first_node], &text[end..]);
        assert!(brep_tools::read(&changed).is_err(), "{bad}");
    }
}
