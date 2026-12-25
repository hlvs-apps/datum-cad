// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Random bodies cut across seams, poles and tips, plates with holes that touch, housings, threads, and outlines with long
//! teeth, spirals and thin rings on curved surfaces. Shapes from oracle/meshcheck_cuts.cpp, answers from `meshcheck golden`.

mod common;
#[path = "common/check.rs"]
mod check;

use occt_topo::brep_tools;
use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

type Case = serde_json::Value;

/// Runs `wrong` on the cases on several threads and gives what it found.
fn all(cases: &[Case], wrong: impl Fn(&Case) -> Option<String> + Sync) -> Vec<String> {
    let next = AtomicUsize::new(0);
    let bad = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..8 {
            scope.spawn(|| loop {
                let Some(c) = cases.get(next.fetch_add(1, Ordering::Relaxed)) else { break };
                if let Some(w) = wrong(c) {
                    bad.lock().unwrap().push(w);
                }
            });
        }
    });
    bad.into_inner().unwrap()
}

/// What lies on the shapes in the end is OCCT's to the last bit.
fn compare(golden: &str, text_of: impl Fn(&str) -> String + Sync) {
    occt_mesh::AS_OCCT.store(true, Ordering::Relaxed);
    let cases = occt_testkit::golden(golden);
    let bad = all(&cases, |c| {
        let (file, spec) = (c["file"].as_str().unwrap(), c["spec"].as_str()?);
        let mut s = brep_tools::read(&text_of(file)).unwrap().shape;
        let status = check::run(&mut s, spec);
        let (ours, theirs) = match c["text"].as_str() {
            Some(t) => (check::written(&s), t),
            None => (check::part_hashes(&s), c["parts"].as_str().unwrap()),
        };
        (status as i64 != c["status"].as_i64().unwrap() || ours != theirs)
            .then(|| format!("{file} {spec}: status {status} for {}", c["status"]))
    });
    println!("{golden}: {} cases", cases.len());
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

#[test]
fn a_few_cut_bodies_with_random_parameters() {
    let cases = occt_testkit::golden("meshcheck_cuts_small");
    let texts: HashMap<&str, &str> = cases.iter().filter_map(|c| Some((c["file"].as_str()?, c["brep"].as_str()?))).collect();
    compare("meshcheck_cuts_small", |file| texts[file].to_string());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_cut_bodies_with_random_parameters() {
    let folder = occt_testkit::golden_path("meshcheck_cuts").with_extension("");
    compare("meshcheck_cuts", |file| std::fs::read_to_string(folder.join(format!("{file}.brep"))).unwrap());
}
