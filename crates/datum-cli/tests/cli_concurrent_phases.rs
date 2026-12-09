//! `datum assembly` runs its independent checks side by side (`src/phases.rs`): the
//! collision check, the insertion-order search and the dovetail proofs each on their own
//! thread with their own kernel backend, while the main thread runs the motion check and
//! the retention proofs. `DATUM_CONCURRENT_PHASES=off` runs every check on the main thread
//! in report order, the reference. The report must be the same, byte for byte — stdout,
//! stderr and exit code — on every example, every W5 joint golden and the spring fixtures
//! (settled motion, printed springs, flexures, retention, dovetails, mechanisms). Requires
//! the default `occt` feature. Each `datum` run is its own process, so the runs are
//! parallelized.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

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

/// Every `.datum` file directly in `dir`, sorted.
fn datum_files(dir: &Path, filter: impl Fn(&str) -> bool) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("read {}: {e}", dir.display()))
        .map(|e| e.expect("dir entry").path())
        .filter(|p| {
            p.extension().is_some_and(|x| x == "datum")
                && p.file_name().and_then(|n| n.to_str()).is_some_and(&filter)
        })
        .collect();
    v.sort();
    v
}

/// The W5 joint goldens and the spring fixtures.
fn fixtures() -> Vec<PathBuf> {
    let tests = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests");
    let mut out = Vec::new();
    for kind in ["positive", "negative"] {
        out.extend(datum_files(&tests.join("golden").join(kind), |n| {
            n.starts_with("w5_")
        }));
    }
    for dir in [
        "spring-review",
        "spring-review-p2",
        "spring-statics",
        "spring_flexure",
        "spring_review",
    ] {
        out.extend(datum_files(&tests.join("fixtures").join(dir), |_| true));
    }
    out.extend(datum_files(&tests.join("fixtures"), |_| true));
    out
}

/// One `datum assembly` run with the checks concurrent or not: (exit code, stdout,
/// stderr).
fn assemble(path: &Path, concurrent: bool) -> (Option<i32>, String, String) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg("assembly").arg(path).current_dir(workspace());
    // Both modes must really compute (never a gate verdict cached by another test), and
    // print no profile lines (their order is the only thing concurrency changes).
    c.env("DATUM_GATE_CACHE", "off")
        .env_remove("DATUM_ASSEMBLY_PROFILE")
        .env(
            "DATUM_CONCURRENT_PHASES",
            if concurrent { "on" } else { "off" },
        );
    let out = c.output().expect("run datum assembly");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// The first line two texts differ on, for a readable failure.
fn first_difference(a: &str, b: &str) -> String {
    for (i, (x, y)) in a.lines().zip(b.lines()).enumerate() {
        if x != y {
            return format!(
                "line {}: concurrent `{x}`\n          sequential `{y}`",
                i + 1
            );
        }
    }
    format!("{} vs {} lines", a.lines().count(), b.lines().count())
}

// Value: protects=running `datum assembly`'s independent checks on their own threads and
// backends changes no byte of the report or the exit code; fails_when=a check reads state
// another check left on the shared backend (a memo that is not exact, a handle numbering
// that reaches a verdict), the report prints a job's result out of order, or a job is lost;
// why_new=the checks ran only sequentially before; seam=none; no_claim=the speed-up itself
#[test]
fn the_concurrent_checks_report_exactly_what_the_sequential_checks_report() {
    let mut cases = example_programs();
    assert!(cases.len() >= 20, "the example list looks wrong: {cases:?}");
    let fixtures = fixtures();
    assert!(
        fixtures.len() >= 15,
        "the fixtures are missing: {fixtures:?}"
    );
    cases.extend(fixtures);
    let next = AtomicUsize::new(0);
    let failures = Mutex::new(Vec::new());
    let workers = std::thread::available_parallelism()
        .map_or(4, |n| n.get())
        .clamp(1, 8);
    std::thread::scope(|s| {
        for _ in 0..workers {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(path) = cases.get(i) else { break };
                let (cc, co, ce) = assemble(path, true);
                let (sc, so, se) = assemble(path, false);
                let mut f = Vec::new();
                if cc != sc {
                    f.push(format!("exit code {cc:?} vs {sc:?}"));
                }
                if co != so {
                    f.push(format!("stdout differs: {}", first_difference(&co, &so)));
                }
                if ce != se {
                    f.push(format!("stderr differs: {}", first_difference(&ce, &se)));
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
    assert!(
        failures.is_empty(),
        "the concurrent checks diverged from the sequential reference:\n{}",
        failures.join("\n")
    );
}
