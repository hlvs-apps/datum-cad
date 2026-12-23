//! A check of many designs as many small tests. One test that loops over every example runs
//! on one machine, however many a CI run has; its parts spread over the test threads of one
//! machine and over the shards of a CI run (`.github/scripts/shard_tests.py`).

use std::path::{Path, PathBuf};
use std::time::Instant;

/// `check_in_parts!(name, check)` makes the tests `name::part_00`, `name::part_01`, … Each
/// calls `check(part, parts)`, which hands its whole case list to [`check_part`].
macro_rules! check_in_parts {
    ($name:ident, $check:ident) => {
        mod $name {
            check_in_parts!(@tests $check:
                part_00 0, part_01 1, part_02 2, part_03 3, part_04 4, part_05 5,
                part_06 6, part_07 7, part_08 8, part_09 9, part_10 10, part_11 11,
                part_12 12, part_13 13, part_14 14, part_15 15, part_16 16, part_17 17,
                part_18 18, part_19 19, part_20 20, part_21 21, part_22 22, part_23 23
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
/// differs, not only the first.
pub fn check_part(
    what: &str,
    cases: &[PathBuf],
    part: usize,
    parts: usize,
    compare: impl Fn(usize, &Path) -> Vec<String>,
) {
    let mut failures = Vec::new();
    for (n, path) in cases.iter().enumerate().skip(part).step_by(parts) {
        let start = Instant::now();
        let differences = compare(n, path);
        eprintln!(
            "CASE {:.1} s {what}: {}",
            start.elapsed().as_secs_f64(),
            path.display()
        );
        if !differences.is_empty() {
            failures.push(format!("{}: {}", path.display(), differences.join("; ")));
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
