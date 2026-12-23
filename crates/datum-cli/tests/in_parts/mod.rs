//! A check of many designs as many small tests. One test that loops over every example runs
//! on one machine, however many a CI run has; its parts spread over the test threads of one
//! machine and over the shards of a CI run (`.github/scripts/shard_tests.py`). `datum-occt`'s
//! tests include this file too.
#![allow(dead_code)]

use std::path::{Path, PathBuf};
use std::time::Instant;

/// Every example: each `.datum` file (recursively) and each module directory, sorted. A module's
/// `main.datum` is not listed again: it is the same design (`datum-occt/tests/build_ways.rs`
/// checks that). Nor are `examples/vendor` as a module (it holds imported assets and their
/// sources) and the probe files another test (`datum-core/tests/integration.rs`) may be writing
/// there right now.
pub fn examples() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
            .expect("read examples/")
            .map(|e| e.expect("dir entry").path())
            .collect();
        entries.sort();
        for p in entries {
            let name = p.file_name().and_then(|n| n.to_str()).unwrap_or("");
            if p.is_dir() {
                if name != "vendor" {
                    out.push(p.clone());
                }
                walk(&p, out);
            } else if p.extension().is_some_and(|x| x == "datum") && name != "main.datum" {
                out.push(p);
            }
        }
    }
    let mut out = Vec::new();
    walk(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples"),
        &mut out,
    );
    assert!(out.len() >= 65, "the example list looks wrong: {out:?}");
    out
}

/// The path of an [`examples`] entry below `examples/`.
pub fn example_name(path: &Path) -> String {
    let name = path.to_string_lossy();
    let below = name.split_once("/examples/").map(|(_, below)| below);
    below.unwrap_or(&name).to_string()
}

/// `check_in_parts!(name, check)` makes the tests `name::part_00`, `name::part_01`, … Each
/// calls `check(part, parts)`, which hands its whole case list to [`check_part`].
macro_rules! check_in_parts {
    ($name:ident, $check:ident) => {
        mod $name {
            check_in_parts!(@tests $check:
                part_00 0, part_01 1, part_02 2, part_03 3, part_04 4, part_05 5,
                part_06 6, part_07 7, part_08 8, part_09 9, part_10 10, part_11 11,
                part_12 12, part_13 13, part_14 14, part_15 15, part_16 16, part_17 17,
                part_18 18, part_19 19, part_20 20, part_21 21, part_22 22, part_23 23,
                part_24 24, part_25 25, part_26 26, part_27 27, part_28 28, part_29 29,
                part_30 30, part_31 31, part_32 32, part_33 33, part_34 34, part_35 35,
                part_36 36, part_37 37, part_38 38, part_39 39, part_40 40, part_41 41,
                part_42 42, part_43 43, part_44 44, part_45 45, part_46 46, part_47 47
            );
        }
    };
    (@tests $check:ident: $($test:ident $part:literal),*) => {
        const PARTS: &[usize] = &[$($part),*];
        // Every part is there once: no case is left out.
        const _: () = {
            let mut i = 0;
            while i < PARTS.len() {
                assert!(PARTS[i] == i);
                i += 1;
            }
        };
        $(
            #[test]
            fn $test() {
                super::$check($part, PARTS.len());
            }
        )*
    };
}

/// Runs `compare` on every `parts`-th case, starting at `part`. `compare` gets the case's
/// index in the whole list and returns the differences it found. Fails with every case that
/// differs, not only the first. `DATUM_TEST_ONLY=<text>` runs only the cases whose path has it.
pub fn check_part(
    what: &str,
    cases: &[PathBuf],
    part: usize,
    parts: usize,
    compare: impl Fn(usize, &Path) -> Vec<String>,
) {
    let only = std::env::var("DATUM_TEST_ONLY").unwrap_or_default();
    let mut failures = Vec::new();
    for (n, path) in cases.iter().enumerate().skip(part).step_by(parts) {
        if !path.to_string_lossy().contains(&only) {
            continue;
        }
        let start = Instant::now();
        let differences = compare(n, path);
        eprintln!(
            "CASE {:.1} s {what}: {}",
            start.elapsed().as_secs_f64(),
            path.display()
        );
        if !differences.is_empty() {
            let differences = differences.join("\n  ");
            failures.push(format!("{}\n  {differences}", path.display()));
        }
    }
    assert!(
        failures.is_empty(),
        "{what}: diverged from the reference:\n{}",
        failures.join("\n")
    );
}

/// Every example and every design below `tests/fixtures`, sorted. A folder with a `main.datum`
/// is one design.
#[allow(dead_code)]
pub fn designs() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let entries = std::fs::read_dir(dir).expect("read a folder of designs");
        let mut entries: Vec<PathBuf> = entries.map(|e| e.expect("an entry").path()).collect();
        entries.sort();
        for path in entries {
            if path.join("main.datum").is_file() {
                out.push(path);
            } else if path.is_dir() {
                walk(&path, out);
            } else if path.extension().is_some_and(|x| x == "datum") {
                out.push(path);
            }
        }
    }
    let here = Path::new(env!("CARGO_MANIFEST_DIR"));
    let mut out = Vec::new();
    walk(&here.join("../../examples"), &mut out);
    walk(&here.join("tests/fixtures"), &mut out);
    out
}
