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
//!   * `w2__<case>` — negative cases written for the W2 process-settings / material
//!     codes (`E0700`–`E0709`), one per code path (plus the W2-review regressions).
//!   * `w3a__<case>` — negative cases for the W3a modeling vocabulary (`sphere`,
//!     `revolve(profile, …)`, point paths, list comprehensions, `asin`/`acos`/`hypot`/
//!     `min`/`max`): every eval-time E-code path (`E0428`, `E0485`, `E0492`, `E0494`,
//!     `E0497`, `E0300`) and the typeck shapes (`E0100`, `E0111`, `E0112`, `E0114`).
//!   * `w4b__<case>` — negative cases for the W4b FEM load cases (`E0800`–`E0805`, `E0313`
//!     for `safety_factor` outside an obligation, the typeck `E0100` shapes) and `concat`
//!     (`E0114`, `E0118`, `E0497`).
//!   * `w6__<case>` — negative cases for the W6b `ride` / `tensioner` connector (`E0750`
//!     arguments, `E0752` a missing neighbour joint, `E0753` a pitch mismatch, `E0755` a loop
//!     that cannot close inside the tensioner travel, `E0756` a joint out of range at the
//!     build phase), each a variant of `examples/stand_in_chain.datum`.
//!   * `b14__<case>` — negative cases for the physical-property metrics (`volume` /
//!     `mass` / `weight`: `E0709` a mass without a material, `E0313` outside an obligation).
//!   * `w7__<case>` — negative cases for the W7 language / CLI fixes (B4: joint features
//!     in two separately emitted deliverables, `E0723`; B5/B6: qualified struct names and
//!     struct field reads; B7: the per-part print orientation).
//!   * `dovetail__<case>` — negative cases for `dovetail_joint` / `joint(socket, tail)`: every
//!     check-time code (`E0793` arguments / fields, `E0794` operands / joins nothing, `E0795`
//!     pulled out, `E0796` loose / jams / unmakeable fit, `E0797` too weak, `E0798` not printable).
//!   * `connector__<case>` — connector-graph cases: `E0368` a connector from an emitted
//!     assembly's part to a shape in no emitted deliverable (issue #28: a second builder
//!     call, screwed but fused into nothing).
//!   * `text__<case>` — texts: the escapes of a string (`E0541`, `E0201` in a name), alone in the
//!     path of an import too, two interfaces with different texts (`E0410`), what a
//!     `Text` is not (`E0110`, `E0100`, `E0112`, `E0118`, `E0200`), what cannot be set on a part
//!     (`E0540`), the options (`E0542`) and sizes (`E0543`) of `text_profile`, and a text where one
//!     outline is needed (`E0545`).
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
//! - **`positive`** (`tests/golden/positive/`): small ACCEPTED programs written for the
//!   value contract — every unit suffix (`mm`, `deg`, `rad`), Count / ratio arithmetic,
//!   math builtins, derived parameter defaults, `require`/`ensure` outcomes, a solved
//!   assembly, (W2) process settings + materials, (W3a) the modeling vocabulary —
//!   sphere, general revolve, point paths, comprehensions — (W4b) FEM load cases and
//!   `concat`, and texts (values, `label`, its `W0542`, `text_profile`), so a change that shifts a NUMBER
//!   (not just a diagnostic) is caught.
//!
//! **Snapshot body.** The command, the exit status, then each stream's raw byte length +
//! SHA-256, then each stream with its ANSI styling stripped (ariadne colours every
//! character, which would make diffs unreadable). The hash covers the RAW bytes
//! (styling included; the canonical workspace root, if it ever appears, is first
//! replaced by `<ROOT>`), so the contract stays byte-for-byte while the diff stays
//! readable: a styling-only change shows up as a hash change with identical text.
//!
//! **Value dump.** A successful `datum check` prints only a headline, so a change that
//! silently shifts every computed length would leave stdout/stderr untouched. Whenever
//! the case EVALUATES (the in-process [`datum_core::pipeline::compile_path`] — the very
//! function `datum check` calls — yields a design), the body therefore also carries the
//! evaluated values: the default process, the deferred-obligation count, the `emit`
//! deliverables and each one's parameter values
//! ([`datum_core::configure::discover_args`]: literal and derived defaults), the full IR [`datum_core::ir::Design`] (every shape/feature parameter,
//! interface, connector, obligation predicate, and each `require`/`ensure`'s OUTCOME —
//! the IR keeps whether it holds plus its source text, NOT its operand values, so a value
//! a fixture must pin has to reach geometry or another IR field) and the kernel-free
//! assembly solve ([`datum_core::assembly::build_graph`] + [`datum_core::assembly::solve`]:
//! every member's derived placement), plus — only for a design that uses process
//! settings blocks or materials (W2) — every emitted part's RESOLVED manufacturing
//! ([`datum_core::ir::Design::part_manufacturing`]). All of it is rendered with Rust's `{:#?}` — the IR
//! is `Vec`/`BTreeMap`-only (deterministic order), and `f64` `Debug` prints the shortest
//! string that round-trips to the SAME bits, so any 1-ulp change in any value shows up.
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
            } else if is_datum_file(&p) {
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

/// Every fixture of `group`: each top-level `.datum` file and each top-level directory
/// (checked as a module directory) in `tests/golden/<group>/` (`negative`, `positive`).
fn fixture_cases(root: &Path, group: &str) -> Vec<Case> {
    let dir = root.join("crates/datum-cli/tests/golden").join(group);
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
        "tests/golden/{group} must hold >= 2 files declaring `fn main` so each fixture \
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

/// The evaluated-values section of a snapshot (see the module docs), or `None` when the
/// case does not evaluate (a lex/parse/typeck/eval rejection has no design). Compiled
/// in-process through the same [`datum_core::pipeline::compile_path`] `datum check`
/// uses, on the canonical absolute path (any appearance of the workspace root in the
/// dump is normalized to `<ROOT>` by the caller).
fn value_dump(root: &Path, arg: &str) -> Option<String> {
    let result = datum_core::pipeline::compile_path(&root.join(arg));
    let design = result.design.as_ref()?;
    let graph = datum_core::assembly::build_graph(design);
    let solved = datum_core::assembly::solve(design, &graph);
    let mut out = String::new();
    let _ = writeln!(out, "default_process: {:?}", result.default_process);
    let _ = writeln!(out, "deferred_obligations: {}", result.deferred_obligations);
    let _ = writeln!(out, "emits: {:#?}", result.emits);
    // Each emitted deliverable's PARAMETER values (literal + derived defaults, as the
    // `datum configure` / `--set` model folds them).
    for emit in &result.emits {
        let args = datum_core::configure::discover_args(&result.program, &emit.name);
        let _ = writeln!(out, "args of `{}`: {args:#?}", emit.name);
    }
    let _ = writeln!(out, "assembly_graph: {graph:#?}");
    let _ = writeln!(out, "assembly_solve: {solved:#?}");
    let _ = writeln!(out, "design: {design:#?}");
    // W2: each part's RESOLVED manufacturing (process, full FDM settings, material and
    // its properties) — only for designs that use settings blocks or materials, so
    // every other snapshot stays byte-identical.
    if design.manufacturing.uses_settings_or_materials() {
        for emit in &result.emits {
            let Some(root) = emit.shape else { continue };
            for part in datum_core::assembly::leaf_members(design, root) {
                let resolved = design.part_manufacturing(part);
                let _ = writeln!(
                    out,
                    "manufacturing of `{}` part {part:?}: {resolved:#?}",
                    emit.name
                );
            }
        }
    }
    Some(out)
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
    if let Some(dump) = value_dump(root, arg) {
        body.push_str("----- evaluated values (in-process compile_path, {:#?}) -----\n");
        let dump = normalize_root(dump.as_bytes(), &root_str);
        body.push_str(&String::from_utf8_lossy(&dump));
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
                // The in-process value dump runs the recursive-descent front end on this
                // thread: give it the main thread's headroom, not the 2 MiB default.
                std::thread::Builder::new()
                    .stack_size(64 * 1024 * 1024)
                    .spawn_scoped(s, move || {
                        part.iter()
                            .map(|c| run_check(root, &c.arg))
                            .collect::<Vec<String>>()
                    })
                    .expect("spawn a golden worker")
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
    assert_golden("negative", fixture_cases(&root, "negative"));
}

#[test]
fn golden_check_positive_values() {
    let root = workspace_root();
    assert_golden("positive", fixture_cases(&root, "positive"));
}
