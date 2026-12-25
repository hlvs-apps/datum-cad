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

/// The outline of these is the offset of an ellipse in the plane of the face. Its pcurve is exact here, and approximated in
/// OCCT (DEPARTURES.md, `trimmed_on_plane`): points differ by 1e-6. tests/meshcheck_faults.rs has their area.
const EXACT_PCURVE: [&str; 2] = ["tilted-0-3", "tilted-1-3"];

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
                if EXACT_PCURVE.contains(&file) {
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

fn in_folders(golden: &str, folders: &[&str]) {
    let folders: Vec<_> = folders.iter().map(|f| occt_testkit::golden_path(f).with_extension("")).collect();
    check(golden, |file| {
        let text = folders.iter().find_map(|f| std::fs::read_to_string(f.join(format!("{file}.brep"))).ok());
        text.unwrap_or_else(|| panic!("no {file}.brep"))
    });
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
    in_folders("meshcheck", &["meshcheck"]);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_odd_shapes_with_random_parameters() {
    in_folders("meshcheck_odd", &["meshcheck_odd"]);
}

/// Deflections relative to the size of each edge and face, which goes by their boxes.
#[test]
fn relative_deflections() {
    embedded("meshcheck_relative_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn relative_deflections_on_all_shapes() {
    in_folders("meshcheck_relative", &["meshcheck", "meshcheck_odd"]);
}
