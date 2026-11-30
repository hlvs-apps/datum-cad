//! Phase 2: every IR number has exactly one binding, and the perturbation check finds
//! no binding that is wrong.

use super::*;
use crate::pipeline::CompileInput;
use std::path::{Path, PathBuf};

fn workspace() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Every `.datum` file and module directory under `dir` (recursively), sorted.
fn inputs_under(dir: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let mut work = vec![dir.to_path_buf()];
    while let Some(dir) = work.pop() {
        let Ok(rd) = std::fs::read_dir(&dir) else {
            continue;
        };
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                out.push(p.clone());
                work.push(p);
            } else if p.extension().is_some_and(|x| x == "datum") {
                out.push(p);
            }
        }
    }
    out.sort();
    out
}

/// The corpus: every example and every accepted golden fixture.
fn corpus() -> Vec<PathBuf> {
    let mut out = inputs_under(&workspace().join("examples"));
    out.extend(inputs_under(
        &workspace().join("crates/datum-cli/tests/golden/positive"),
    ));
    out
}

/// Every function of `path` that `datum configure` can run without a pin: all its
/// parameters are numbers of a named dimension and none is required (`main` included).
fn configurable_fns(path: &Path) -> Vec<String> {
    let loaded = crate::module::load(path);
    if loaded.has_errors() {
        return Vec::new();
    }
    loaded
        .program
        .iter()
        .filter_map(|item| match item {
            crate::ast::Item::Fn(f) => Some(f.name.node.clone()),
            _ => None,
        })
        .filter(|name| {
            crate::configure::discover_args(&loaded.program, name)
                .is_ok_and(|m| !m.rows.iter().any(|r| r.is_required()))
        })
        .collect()
}

/// Every (input, function) of the corpus whose parametric compile succeeds.
fn compiled_corpus() -> Vec<(PathBuf, String, ParametricCompile)> {
    let mut out = Vec::new();
    for path in corpus() {
        for f in configurable_fns(&path) {
            let r = compile_parametric(CompileInput::Path(&path), Some(&f), &BTreeMap::new());
            if r.design.is_some() {
                out.push((path.clone(), f, r));
            }
        }
    }
    out
}

#[test]
fn every_ir_number_of_the_corpus_has_exactly_one_binding() {
    let mut problems = Vec::new();
    let mut runs = 0;
    let mut slots = 0;
    for (path, f, r) in compiled_corpus() {
        let design = r.design.as_ref().unwrap();
        let c = coverage(design);
        slots += ir_numbers(design).len();
        runs += 1;
        if !c.is_complete() {
            let show = |v: &[Slot]| {
                v.iter()
                    .take(6)
                    .map(|s| s.describe(design))
                    .collect::<Vec<_>>()
                    .join(", ")
            };
            problems.push(format!(
                "{} :: {f}: unbound [{}] duplicate [{}] stray [{}]",
                path.display(),
                show(&c.unbound),
                show(&c.duplicate),
                show(&c.stray)
            ));
        }
    }
    assert!(problems.is_empty(), "{}", problems.join("\n"));
    assert!(runs > 100, "only {runs} configurable functions compiled");
    assert!(slots > 1000, "only {slots} slots");
}
