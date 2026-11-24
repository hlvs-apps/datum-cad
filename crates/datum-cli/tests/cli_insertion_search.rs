//! The PRUNED insertion-order search (`datum_core::insertion`, "The pruned search")
//! through the real CLI: `datum assembly` prints the same report, byte for byte, and
//! exits with the same code under the pruned search (the default) and the exhaustive
//! reference (`DATUM_INSERTION_EXHAUSTIVE=1`) — on every example, every W5 joint golden,
//! and the glued link chain / stair fixtures at N = 4, 8, 16. The one documented
//! difference (an unmeasurable sample on provably separated geometry is a proven clear
//! one) does not arise on any of them, so the reports must be identical.
//!
//! And it SCALES: a 64-link chain and a 64-link stair assemble within a generous bound
//! (the exhaustive search was O(N³·S) kernel booleans — ~7 minutes at N = 32 — so a
//! regression to it fails the bound by orders of magnitude). Requires the default
//! `occt` feature. Each `datum` run is its own process, so the runs are parallelized.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Every example program: each `.datum` file (recursively) and each module directory,
/// skipping the `vendor/` asset folder — the golden snapshot's case list.
fn example_programs() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
            .expect("read examples/")
            .map(|e| e.expect("dir entry").path())
            .collect();
        entries.sort();
        for p in entries {
            let name = p.file_name().and_then(|n| n.to_str()).unwrap_or("");
            if name.starts_with("_p5p3_probe_") {
                continue;
            }
            if p.is_dir() {
                if name != "vendor" {
                    out.push(p.clone());
                    walk(&p, out);
                }
            } else if p.extension().is_some_and(|x| x == "datum") {
                out.push(p);
            }
        }
    }
    let mut out = Vec::new();
    walk(&workspace().join("examples"), &mut out);
    out
}

/// Every W5 joint golden (positive and negative).
fn w5_goldens() -> Vec<PathBuf> {
    let mut out = Vec::new();
    for kind in ["positive", "negative"] {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("tests/golden")
            .join(kind);
        let mut v: Vec<PathBuf> = std::fs::read_dir(&dir)
            .expect("read the goldens")
            .map(|e| e.expect("dir entry").path())
            .filter(|p| {
                p.extension().is_some_and(|x| x == "datum")
                    && p.file_name()
                        .and_then(|n| n.to_str())
                        .is_some_and(|n| n.starts_with("w5_"))
            })
            .collect();
        v.sort();
        out.extend(v);
    }
    out
}

/// A process-unique scratch directory in the system temp dir.
fn scratch() -> PathBuf {
    static N: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_insertion_search_{}_{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// The committed link-chain fixture with `n` links: consecutive links glued head-to-tail
/// along +X (`stair == false`), or with the head pad lifted 3 mm so every link climbs
/// onto the previous one (`stair == true` — overlapping withdrawal sweeps). Written to
/// `dir`; returns the path.
fn link_fixture(dir: &Path, n: usize, stair: bool) -> PathBuf {
    let src = std::fs::read_to_string(
        workspace().join("crates/datum-occt/tests/fixtures/link_chain.datum"),
    )
    .expect("read the link-chain fixture");
    let chain_default = "n: Count = 128";
    let chain_head = "move(box(2.0mm, 2.0mm, 1.0mm), pitch + 8.0mm, 0.0mm, 0.0mm)";
    assert!(
        src.contains(chain_default) && src.contains(chain_head),
        "the link-chain fixture changed"
    );
    let mut src = src.replace(chain_default, &format!("n: Count = {n}"));
    if stair {
        src = src.replace(
            chain_head,
            "move(box(2.0mm, 2.0mm, 1.0mm), pitch, 0.0mm, 3.0mm)",
        );
    }
    let path = dir.join(format!(
        "{}{n}.datum",
        if stair { "stair" } else { "chain" }
    ));
    std::fs::write(&path, src).expect("write the fixture");
    path
}

/// One `datum assembly` run: (exit code, stdout, stderr, wall time).
fn assemble(path: &Path, exhaustive: bool) -> (Option<i32>, String, String, Duration) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg("assembly").arg(path).current_dir(workspace());
    if exhaustive {
        c.env("DATUM_INSERTION_EXHAUSTIVE", "1");
    } else {
        c.env_remove("DATUM_INSERTION_EXHAUSTIVE");
    }
    let started = Instant::now();
    let out = c.output().expect("run datum assembly");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
        started.elapsed(),
    )
}

/// The first line two texts differ on, for a readable failure.
fn first_difference(a: &str, b: &str) -> String {
    for (i, (x, y)) in a.lines().zip(b.lines()).enumerate() {
        if x != y {
            return format!("line {}: pruned `{x}`\n          exhaustive `{y}`", i + 1);
        }
    }
    format!("{} vs {} lines", a.lines().count(), b.lines().count())
}

/// Run every case under both searches (in parallel, each run its own process) and
/// return the mismatches.
fn compare_all(cases: &[PathBuf]) -> Vec<String> {
    let next = AtomicUsize::new(0);
    let failures = Mutex::new(Vec::new());
    let workers = std::thread::available_parallelism()
        .map_or(4, |n| n.get())
        .clamp(1, 12);
    std::thread::scope(|s| {
        for _ in 0..workers {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(path) = cases.get(i) else { break };
                let (pc, po, pe, pt) = assemble(path, false);
                let (ec, eo, ee, et) = assemble(path, true);
                eprintln!(
                    "insertion search {}: exit {pc:?}, pruned {pt:?}, exhaustive {et:?}",
                    path.display()
                );
                let mut f = Vec::new();
                if pc != ec {
                    f.push(format!("exit code {pc:?} vs {ec:?}"));
                }
                if po != eo {
                    f.push(format!("stdout differs: {}", first_difference(&po, &eo)));
                }
                if pe != ee {
                    f.push(format!("stderr differs: {}", first_difference(&pe, &ee)));
                }
                if !f.is_empty() {
                    failures
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .push(format!("{}: {}", path.display(), f.join("; ")));
                }
            });
        }
    });
    let mut failures = failures.into_inner().unwrap_or_else(|e| e.into_inner());
    failures.sort();
    failures
}

#[test]
fn the_pruned_search_reports_exactly_what_the_exhaustive_search_reports() {
    let dir = scratch();
    let mut cases = example_programs();
    assert!(cases.len() >= 20, "the example list looks wrong: {cases:?}");
    let goldens = w5_goldens();
    assert!(
        goldens.len() >= 3,
        "the W5 goldens are missing: {goldens:?}"
    );
    cases.extend(goldens);
    for n in [4, 8, 16] {
        cases.push(link_fixture(&dir, n, false));
        cases.push(link_fixture(&dir, n, true));
    }
    let failures = compare_all(&cases);
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        failures.is_empty(),
        "the pruned search diverged from the exhaustive reference:\n{}",
        failures.join("\n")
    );
}

#[test]
fn a_64_link_chain_and_stair_assemble_within_a_generous_bound() {
    // The exhaustive search needed ~1 h here (O(N³·S) booleans); the pruned one takes
    // seconds. 60 s per run (debug build) catches a regression to the cubic search with
    // a wide margin for a loaded machine.
    let dir = scratch();
    for stair in [false, true] {
        let path = link_fixture(&dir, 64, stair);
        let (code, out, err, took) = assemble(&path, false);
        eprintln!("{}: {took:?}", path.display());
        assert_eq!(code, Some(0), "{}: {out}\n{err}", path.display());
        assert!(
            out.lines().any(|l| l.starts_with("ORDERED: ")),
            "{}: no insertion order found:\n{out}",
            path.display()
        );
        assert!(
            took < Duration::from_secs(60),
            "{}: `datum assembly` took {took:?} (bound 60 s) — the insertion-order search \
             no longer scales",
            path.display()
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}
