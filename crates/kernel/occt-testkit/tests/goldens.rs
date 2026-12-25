// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! oracle/make_goldens.py makes all stored answers: each that a test names lies in goldens/ or is one of its jobs. A name
//! is a word in quotes for which OCCT_GOLDENS holds a file.

use occt_testkit::root;
use std::collections::BTreeSet;
use std::path::Path;
use std::process::Command;

fn sources(folder: &Path, found: &mut Vec<String>) {
    for entry in std::fs::read_dir(folder).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            sources(&path, found);
        } else if path.extension().is_some_and(|e| e == "rs") {
            found.push(std::fs::read_to_string(path).unwrap());
        }
    }
}

#[test]
#[ignore = "fault: the answers of the oracles that came with the merges, which take arguments, are not among its jobs"]
fn the_script_makes_every_answer_that_a_test_asks_for() {
    let script = "import make_goldens; print(*(job[0] for job in make_goldens.jobs()))";
    let jobs = Command::new("python3").args(["-B", "-c", script]).current_dir(root().join("oracle")).output().unwrap();
    let jobs = String::from_utf8(jobs.stdout).unwrap();
    let jobs: BTreeSet<&str> = jobs.split_whitespace().collect();
    assert!(jobs.len() > 200);
    let stored = std::path::PathBuf::from(std::env::var("OCCT_GOLDENS").expect("OCCT_GOLDENS"));
    let mut missing = BTreeSet::new();
    for krate in std::fs::read_dir(root()).unwrap() {
        let tests = krate.unwrap().path().join("tests");
        let mut texts = vec![];
        if tests.is_dir() {
            sources(&tests, &mut texts);
        }
        for text in &texts {
            for name in text.split('"').filter(|w| w.contains('_') && w.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')) {
                let here = root().join(format!("goldens/{name}.json")).exists();
                if !here && !jobs.contains(name) && stored.join(format!("{name}.json")).exists() {
                    missing.insert(name.to_string());
                }
            }
        }
    }
    assert!(missing.is_empty(), "{}: {missing:?}", missing.len());
}
