// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Shapes of other kinds than those of tests/corpus.rs, meshed with random parameters, one or more times, and then copied,
//! moved, mirrored, written, read and cleaned in random order. What lies on them in the end is what lies on OCCT's, to
//! the last bit. Answers from `meshcheck golden`, shapes from oracle/meshcheck_gen.cpp and oracle/meshcheck_odd.cpp.

mod common;
#[path = "common/check.rs"]
mod check;

use occt_topo::brep_tools;
use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

/// Shapes that the port does not mesh as OCCT does. Tests of their own are in tests/meshcheck_faults.rs.
fn is_known_fault(file: &str) -> bool {
    // An ellipse or a spline on a plane without a curve in space: BRepBndLib gives up.
    let bare = ["bare-edge-1-", "bare-edge-2-"].iter().any(|kind| file.strip_prefix(kind).is_some_and(|s| ["plane", "part-of-plane"].contains(&s)));
    // An offset curve on a plane without a curve in its parameters.
    bare || file == "bare-edge-beside-a-box-0" || (file.starts_with("tilted-") && file.ends_with("-3"))
}

/// Texts that differ from OCCT's although no mesh does.
const OTHER_TEXTS: [&str; 5] = [
    // OCCT writes equal pcurves more than once, which the port shares between copies of a copy, or keeps with the edge.
    "rounded-box-4",
    "cylinder-5",
    "text-prism-11",
    // An offset surface that was moved in memory gives points that differ in the last digit.
    "trimmed-1-offset-cylinder",
    "trimmed-2-offset-left-torus",
];

fn check(golden: &str, text_of: impl Fn(&str) -> String + Sync) {
    occt_mesh::AS_OCCT.store(true, Ordering::Relaxed);
    let cases = occt_testkit::golden(golden);
    let next = AtomicUsize::new(0);
    let done = AtomicUsize::new(0);
    let bad = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..8 {
            scope.spawn(|| loop {
                let Some(c) = cases.get(next.fetch_add(1, Ordering::Relaxed)) else { break };
                let (file, Some(spec)) = (c["file"].as_str().unwrap(), c["spec"].as_str()) else { continue };
                if is_known_fault(file) || (c["text"].is_string() && OTHER_TEXTS.contains(&file)) {
                    continue;
                }
                let mut s = brep_tools::read(&text_of(file)).unwrap().shape;
                let status = check::run(&mut s, spec);
                let (ours, theirs) = match c["text"].as_str() {
                    Some(t) => (check::written(&s), t),
                    None => (check::part_hashes(&s), c["parts"].as_str().unwrap()),
                };
                if status as i64 != c["status"].as_i64().unwrap() || ours != theirs {
                    bad.lock().unwrap().push(format!("{file} {spec}: status {status} for {}", c["status"]));
                }
                done.fetch_add(1, Ordering::Relaxed);
            });
        }
    });
    let bad = bad.into_inner().unwrap();
    println!("{golden}: {} cases", done.into_inner());
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

fn embedded(golden: &str) {
    let texts: HashMap<String, String> = occt_testkit::golden(golden)
        .iter()
        .filter_map(|c| Some((c["file"].as_str()?.to_string(), c["brep"].as_str()?.to_string())))
        .collect();
    check(golden, |file| texts[file].clone());
}

fn in_a_folder(golden: &str) {
    let folder = occt_testkit::golden_path(golden).with_extension("");
    check(golden, |file| std::fs::read_to_string(folder.join(format!("{file}.brep"))).unwrap());
}

#[test]
fn bodies_with_random_parameters() {
    embedded("meshcheck_small");
}

#[test]
fn odd_shapes_with_random_parameters() {
    embedded("meshcheck_odd_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_bodies_with_random_parameters() {
    in_a_folder("meshcheck");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_odd_shapes_with_random_parameters() {
    in_a_folder("meshcheck_odd");
}
