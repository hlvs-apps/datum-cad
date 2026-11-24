//! GOLDEN SNAPSHOT of `datum check` — the CLI-observable regression contract for the
//! units-algebra rewrite (eng-review plan W1, decision D9 / record R7).
//!
//! Every case runs the real `datum` binary as `datum check <path>` (cwd = the workspace
//! root, `<path>` relative to it, so no host path leaks into the output) and pins its
//! exit code, stdout and stderr in ONE [`insta`] snapshot file per case:
//!
//! - **`examples`** (`tests/golden/snapshots/examples/`): every `.datum` file under
//!   `examples/` (recursively, so module-folder files are checked as entry files too)
//!   and every directory under `examples/` checked as a module directory. A new
//!   example therefore fails this test until its snapshot is blessed.
//! - **`negative`** (`tests/golden/snapshots/negative/`): every fixture in
//!   `tests/golden/negative/` — a `.datum` file, or a directory checked as a module.
//!   These are the suite's existing NEGATIVE units/typeck cases, extracted
//!   byte-for-byte from the inline test sources (the inline tests stay unchanged):
//!   * `<module>__<test>[__n]` — a source a `crates/datum-core/src/<module>.rs` unit
//!     test fed to the pipeline that the TYPE CHECKER rejected (E01xx, …), or that the
//!     lexer rejected as an out-of-range numeric literal (E0004), or an eval-level test
//!     source whose `datum check` result is a units/type error (E01xx, E0301–E0306,
//!     E0317/E0319, E0328/E0329, E0392–E0399, E0485). `__n` numbers the distinct
//!     sources of one test; a source shared by several tests is kept once.
//!   * `integration__<test>[__n]` — the same, from `crates/datum-core/tests/integration.rs`.
//!   * `cli__<test>` — the same, from `crates/datum-cli/tests/cli_build.rs`.
//!   * `units__<test>[__n]` — source-level mirrors of the negative `units.rs` tests
//!     (those drive the `Quantity` API directly, so they have no source of their own),
//!     plus `units__comparison_needs_equal_dimensions` (an R7 preserved rule).
//!
//!   Deliberately NOT snapshotted: the two 5000-term `1 + 1 + …` cases
//!   (`eval::tests::deeply_nested_expression_is_rejected_not_a_stack_overflow`,
//!   `integration::deeply_nested_input_is_bounded_not_a_hang`). In-process they are a
//!   clean `E0100`/`E0330`, but `datum check` on them currently ABORTS with a main-thread
//!   stack overflow (debug build) — an open bug, and the abort text names an OS thread
//!   id, so it cannot be a stable golden.
//!
//! **Snapshot body.** The command, the exit status, then each stream's raw byte length +
//! SHA-256, then each stream with its ANSI styling stripped (ariadne colours every
//! character, which would make diffs unreadable). The hash covers the RAW bytes
//! (styling included; the canonical workspace root, if it ever appears, is first
//! replaced by `<ROOT>`), so the contract stays byte-for-byte while the diff stays
//! readable: a styling-only change shows up as a hash change with identical text.
//!
//! **On a mismatch** the test prints insta's diff for EVERY changed case, then fails
//! listing them. **Bless** (accept the new output, and delete snapshots whose case no
//! longer exists) with:
//!
//! ```sh
//! INSTA_UPDATE=always cargo test -p datum-cli --test golden_check
//! ```
//!
//! (or `cargo insta test -p datum-cli --test golden_check --review` if `cargo-insta` is
//! installed). Then REVIEW `git diff crates/datum-cli/tests/golden/` before committing:
//! W1 must leave every snapshot byte-identical except its reviewed intended-change list.

use sha2::{Digest, Sha256};
use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};
use std::process::Command;

/// One `datum check` invocation: `name` is the snapshot name, `arg` the path passed
/// to the CLI (relative to the workspace root, `/`-separated).
struct Case {
    name: String,
    arg: String,
}

/// The canonical workspace root (the CLI runs with this as its cwd).
fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .expect("canonicalize the workspace root")
}

/// `dir`'s entries, sorted by path (deterministic case order).
fn sorted_entries(dir: &Path) -> Vec<PathBuf> {
    let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", dir.display()))
        .map(|e| e.expect("read a directory entry").path())
        .collect();
    entries.sort();
    entries
}

fn is_datum_file(p: &Path) -> bool {
    p.is_file() && p.extension().and_then(|e| e.to_str()) == Some("datum")
}

/// `p` relative to `base`, `/`-separated.
fn rel(base: &Path, p: &Path) -> String {
    p.strip_prefix(base)
        .unwrap_or_else(|_| panic!("{} is not under {}", p.display(), base.display()))
        .components()
        .map(|c| c.as_os_str().to_string_lossy().into_owned())
        .collect::<Vec<_>>()
        .join("/")
}

/// Every example: each `.datum` file (recursively) and each sub-directory (as a
/// module). The snapshot name is the path under `examples/` with `/` → `__`
/// (`bad_fit.datum`, `gear_pair`, `gear_pair__main.datum`).
fn example_cases(root: &Path) -> Vec<Case> {
    fn walk(root: &Path, base: &Path, dir: &Path, out: &mut Vec<Case>) {
        for p in sorted_entries(dir) {
            let name = || rel(base, &p).replace('/', "__");
            if p.is_dir() {
                out.push(Case {
                    name: name(),
                    arg: rel(root, &p),
                });
                walk(root, base, &p, out);
            } else if is_datum_file(&p) && !is_test_scratch(&p) {
                out.push(Case {
                    name: name(),
                    arg: rel(root, &p),
                });
            }
        }
    }
    let base = root.join("examples");
    let mut out = Vec::new();
    walk(root, &base, &base, &mut out);
    out
}

/// A temp probe another test binary (`datum-core`'s integration tests) writes into
/// `examples/` for a moment — never a shipped example.
fn is_test_scratch(p: &Path) -> bool {
    p.file_name()
        .and_then(|n| n.to_str())
        .is_some_and(|n| n.starts_with("_p5p3_probe_"))
}

/// Every negative fixture: each top-level `.datum` file and each top-level directory
/// (checked as a module directory) in `tests/golden/negative/`.
fn negative_cases(root: &Path) -> Vec<Case> {
    let dir = root.join("crates/datum-cli/tests/golden/negative");
    let mut out = Vec::new();
    let mut mains = 0;
    for p in sorted_entries(&dir) {
        let file_name = p
            .file_name()
            .and_then(|n| n.to_str())
            .expect("UTF-8 fixture name")
            .to_string();
        if p.is_dir() {
            out.push(Case {
                name: file_name,
                arg: rel(root, &p),
            });
        } else if is_datum_file(&p) {
            let text = std::fs::read_to_string(&p).expect("read a fixture");
            if text.contains("fn main(") {
                mains += 1;
            }
            out.push(Case {
                name: file_name.trim_end_matches(".datum").to_string(),
                arg: rel(root, &p),
            });
        }
    }
    // The module loader PROMOTES a file to its whole directory when at most one file
    // there declares `fn main` (the Go-package rule in `module::resolve_entry`). With
    // two or more, each fixture loads alone — which is what every case relies on.
    assert!(
        mains >= 2,
        "tests/golden/negative must hold >= 2 files declaring `fn main` so each fixture \
         is checked alone (module::resolve_entry), found {mains}"
    );
    out
}

/// Replace the canonical workspace root wherever it appears as a whole path prefix
/// (preceded by a non-path character, followed by `/` or a non-path character), so a
/// host path can never make a snapshot machine-specific. A path that merely CONTAINS
/// the root's text (`crates/datum-cli` when the root is `/datum`) is left alone.
fn normalize_root(bytes: &[u8], root: &str) -> Vec<u8> {
    let is_path_byte = |b: u8| b.is_ascii_alphanumeric() || b"._-/~".contains(&b);
    let needle = root.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        let at_root = bytes[i..].starts_with(needle)
            && (i == 0 || !is_path_byte(bytes[i - 1]))
            && bytes
                .get(i + needle.len())
                .is_none_or(|&b| b == b'/' || !is_path_byte(b));
        if at_root && !needle.is_empty() {
            out.extend_from_slice(b"<ROOT>");
            i += needle.len();
        } else {
            out.push(bytes[i]);
            i += 1;
        }
    }
    out
}

/// Run `datum check <arg>` from the workspace root and render the snapshot body.
fn run_check(root: &Path, arg: &str) -> String {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("check")
        .arg(arg)
        .current_dir(root)
        .env_remove("DATUM_INFER_DEBUG")
        .output()
        .unwrap_or_else(|e| panic!("spawn `datum check {arg}`: {e}"));
    let root_str = root.to_string_lossy();
    let stdout = normalize_root(&output.stdout, &root_str);
    let stderr = normalize_root(&output.stderr, &root_str);
    let status = match output.status.code() {
        Some(code) => code.to_string(),
        None => output.status.to_string(),
    };

    let mut body = String::new();
    let _ = writeln!(body, "$ datum check {arg}");
    let _ = writeln!(body, "exit: {status}");
    for (label, bytes) in [("stdout", &stdout), ("stderr", &stderr)] {
        if bytes.is_empty() {
            let _ = writeln!(body, "{label}: 0 bytes");
        } else {
            let _ = writeln!(
                body,
                "{label}: {} bytes, sha256 {:x}",
                bytes.len(),
                Sha256::digest(bytes)
            );
        }
    }
    for (label, bytes) in [("stdout", &stdout), ("stderr", &stderr)] {
        let _ = writeln!(body, "----- {label} (ANSI styling stripped) -----");
        let text = String::from_utf8_lossy(bytes);
        let plain = console::strip_ansi_codes(&text);
        body.push_str(&plain);
        if !plain.is_empty() && !plain.ends_with('\n') {
            body.push('\n');
        }
    }
    body.push_str("----- end -----\n");
    body
}

/// Run every case (in parallel — each is an independent process) and return the
/// snapshot bodies in case order.
fn run_all(root: &Path, cases: &[Case]) -> Vec<String> {
    let workers = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4)
        .clamp(1, 16);
    let chunk = cases.len().div_ceil(workers).max(1);
    std::thread::scope(|s| {
        let handles: Vec<_> = cases
            .chunks(chunk)
            .map(|part| {
                s.spawn(move || {
                    part.iter()
                        .map(|c| run_check(root, &c.arg))
                        .collect::<Vec<String>>()
                })
            })
            .collect();
        handles
            .into_iter()
            .flat_map(|h| h.join().expect("a golden worker panicked"))
            .collect()
    })
}

/// Snapshot every case of `group`, collect ALL mismatches (insta prints each diff),
/// flag stale snapshots, and fail once with the full list.
fn assert_golden(group: &str, cases: Vec<Case>) {
    let root = workspace_root();
    let snap_dir = root
        .join("crates/datum-cli/tests/golden/snapshots")
        .join(group);
    assert!(!cases.is_empty(), "no `{group}` golden cases discovered");
    let names: BTreeSet<String> = cases.iter().map(|c| c.name.clone()).collect();
    assert_eq!(names.len(), cases.len(), "duplicate `{group}` case names");

    let bodies = run_all(&root, &cases);

    let mut settings = insta::Settings::clone_current();
    settings.set_snapshot_path(&snap_dir);
    settings.set_prepend_module_to_snapshot(false);
    settings.set_omit_expression(true);
    let mut changed = Vec::new();
    settings.bind(|| {
        for (case, body) in cases.iter().zip(&bodies) {
            let outcome = catch_unwind(AssertUnwindSafe(|| {
                insta::assert_snapshot!(case.name.as_str(), body);
            }));
            if outcome.is_err() {
                changed.push(case.name.clone());
            }
        }
    });

    // A snapshot whose case vanished (a renamed/removed example or fixture) is stale.
    let blessing = std::env::var("INSTA_UPDATE").is_ok_and(|v| v == "always" || v == "1");
    let mut stale = Vec::new();
    if snap_dir.is_dir() {
        for p in sorted_entries(&snap_dir) {
            let Some(file) = p.file_name().and_then(|n| n.to_str()) else {
                continue;
            };
            let Some(name) = file.strip_suffix(".snap") else {
                continue;
            };
            if !names.contains(name) {
                if blessing {
                    std::fs::remove_file(&p).expect("delete a stale snapshot");
                } else {
                    stale.push(file.to_string());
                }
            }
        }
    }

    assert!(
        changed.is_empty() && stale.is_empty(),
        "golden `datum check` snapshot mismatch ({group}).\n\
         changed or new ({}): {changed:?}\n\
         stale snapshots with no case ({}): {stale:?}\n\
         Each diff is printed above. If the change is INTENDED, bless it with\n    \
         INSTA_UPDATE=always cargo test -p datum-cli --test golden_check\n\
         and review `git diff crates/datum-cli/tests/golden/` (delete any *.snap.new files).",
        changed.len(),
        stale.len(),
    );
}

#[test]
fn golden_check_examples() {
    let root = workspace_root();
    assert_golden("examples", example_cases(&root));
}

#[test]
fn golden_check_negative_units_typeck() {
    let root = workspace_root();
    assert_golden("negative", negative_cases(&root));
}
