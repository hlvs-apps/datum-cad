// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `.brep` files, text and binary, with wrong things in random places. Reading one ends with a shape or an error, never
//! with a panic, and takes no more memory than the file has things.
use occt_testkit::golden;
use occt_topo::bin_tools::{self, FormatVersion};
use occt_topo::brep_tools;
use std::panic::{catch_unwind, AssertUnwindSafe};

/// Numbers from 0 to `n - 1`, the same in every run.
struct Random(u64);

impl Random {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n as u64) as usize
    }
}

const WORDS: [&str; 14] =
    ["0", "1", "-1", "2", "7", "2000000000", "-2147483648", "nan", "inf", "1e300", "*", "+99999", "Curves", "\n"];

/// Runs `read` and gives what it panicked with.
fn panic_of(read: impl FnOnce()) -> Option<String> {
    let e = catch_unwind(AssertUnwindSafe(read)).err()?;
    Some(e.downcast_ref::<String>().cloned().or(e.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default())
}

#[test]
fn a_broken_file_is_an_error_or_a_shape() {
    let mut r = Random(20261225);
    let mut panics = Vec::new();
    let (mut shapes, mut errors) = (0, 0);
    let mut count = |ok: bool| if ok { shapes += 1 } else { errors += 1 };
    for c in &golden("topo_bintools") {
        let text = c["brep"].as_str().unwrap();
        let words: Vec<&str> = text.split_inclusive([' ', '\n']).collect();
        let bytes = bin_tools::write(&brep_tools::read(text).unwrap().shape, true, true, FormatVersion::V4);
        for _ in 0..400 {
            let mut changed = words.clone();
            for _ in 0..=r.below(3) {
                // Places near the head of a table are as likely as those in a long row of numbers.
                let from = r.below(changed.len());
                let at = from + r.below((changed.len() - from).min(30));
                match r.below(4) {
                    0 => drop(changed.remove(at)),
                    1 => changed.truncate(at + 1),
                    _ => {
                        changed[at] = WORDS[r.below(WORDS.len())];
                        changed.insert(at + 1, " ");
                    }
                }
            }
            let changed = changed.concat();
            if let Some(e) = panic_of(|| count(brep_tools::read(&changed).is_ok())) {
                panics.push(format!("{}: {e}", c["name"]));
            }
            let mut changed = bytes.clone();
            for _ in 0..=r.below(3) {
                let at = r.below(changed.len());
                let to = [0, 1, 2, 7, 0x7f, 0xff][r.below(6)];
                let end = (at + 1 + r.below(8)).min(changed.len());
                changed[at..end].fill(to);
            }
            if let Some(e) = panic_of(|| count(bin_tools::read(&changed).is_ok())) {
                panics.push(format!("{} in bytes: {e}", c["name"]));
            }
        }
    }
    println!("{shapes} shapes, {errors} errors");
    assert!(panics.is_empty(), "{} panics:\n{}", panics.len(), panics.join("\n"));
}
