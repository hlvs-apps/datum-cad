//! Pins the bytes of every file `datum export` writes for every example: each `.datum` file
//! and each folder directly under `examples/`, so a new example fails here until it is
//! blessed. One snapshot holds one line per file (example, file name, SHA-256), so the diff
//! names the example and the file that moved. An example that writes nothing has one line
//! with its exit code.
//!
//! Each example runs twice with its own geometry cache, first empty and then filled, and both
//! runs must write the same bytes.
//!
//! The bytes depend on the version of the kernel, so each version has its own snapshot,
//! `export_bytes_occt_<version>.snap`. With a kernel nobody recorded one for, only the two
//! runs are compared, and the test says so.
//!
//! After an INTENDED change, or to record a new kernel, bless and then review the diff. A
//! change moves the snapshots of the other versions too: bless each with its kernel.
//!
//! ```sh
//! INSTA_UPDATE=always cargo test -p datum-cli --test cli_export_bytes_golden
//! git status crates/datum-cli/tests/golden/snapshots/ && git diff crates/datum-cli/tests/golden/
//! ```
#![cfg(feature = "occt")]

use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Mutex;

/// What one export wrote: file name to SHA-256. Nothing written: the exit code.
type Export = Result<BTreeMap<String, String>, i32>;

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .expect("canonicalize the workspace root")
}

/// The names of the entries of `examples/` the CLI can be given, sorted.
fn examples(root: &Path) -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir(root.join("examples"))
        .expect("read examples/")
        .map(|e| e.expect("read an entry of examples/"))
        .filter(|e| e.path().is_dir() || e.path().extension().is_some_and(|x| x == "datum"))
        .map(|e| e.file_name().into_string().expect("UTF-8 example name"))
        .collect();
    names.sort();
    names
}

/// `datum export examples/<name>` into a fresh directory, with the geometry cache in `cache`.
fn export(root: &Path, name: &str, cache: &Path) -> Export {
    let out = tempfile::tempdir().expect("create the output directory");
    let mut datum = Command::new(env!("CARGO_BIN_EXE_datum"));
    // No switch of the developer's shell may change what runs.
    for (key, _) in std::env::vars_os() {
        if key.to_string_lossy().starts_with("DATUM_") {
            datum.env_remove(key);
        }
    }
    // The joint proofs and the obligations only decide whether the files are written, not
    // what is in them, and the proofs take minutes on the chain examples. Without its kernel
    // a proof is undecided, hence `--allow-indeterminate`.
    let run = datum
        .arg("export")
        .arg(format!("examples/{name}"))
        .arg("-o")
        .arg(out.path())
        .args(["--no-check-obligations", "--allow-indeterminate"])
        .env("DATUM_JOINT_KERNEL", "off")
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_FEM_CACHE", "off")
        .env("DATUM_GEOM_CACHE", cache)
        .current_dir(root)
        .output()
        .unwrap_or_else(|e| panic!("spawn `datum export examples/{name}`: {e}"));
    let code = run.status.code().unwrap_or_else(|| {
        panic!(
            "`datum export examples/{name}` died ({}):\n{}",
            run.status,
            String::from_utf8_lossy(&run.stderr)
        )
    });
    let files: BTreeMap<String, String> = std::fs::read_dir(out.path())
        .expect("read the output directory")
        .map(|e| {
            let e = e.expect("read an entry of the output directory");
            let file = e.file_name().into_string().expect("UTF-8 file name");
            let bytes = std::fs::read(e.path())
                .unwrap_or_else(|err| panic!("read {name}'s exported `{file}`: {err}"));
            (file, format!("{:x}", Sha256::digest(&bytes)))
        })
        .collect();
    if files.is_empty() {
        Err(code)
    } else {
        Ok(files)
    }
}

/// Every example's export with an empty geometry cache and again with the filled one, in
/// `names` order.
fn export_all(root: &Path, names: &[String]) -> Vec<(Export, Export)> {
    // Taken from the end: the two slowest examples (`torsion_spring`, `printed_coil_spring`)
    // are late in the alphabet and would otherwise start when the rest is done.
    let queue = Mutex::new(names.iter().enumerate().collect::<Vec<_>>());
    let done = Mutex::new(BTreeMap::new());
    let stored = AtomicBool::new(false);
    let workers = std::thread::available_parallelism().map_or(4, |n| n.get());
    std::thread::scope(|s| {
        for _ in 0..workers {
            s.spawn(|| loop {
                let Some((i, name)) = queue.lock().unwrap().pop() else {
                    return;
                };
                let cache = tempfile::tempdir().expect("create the cache directory");
                let cold = export(root, name, cache.path());
                if cache.path().read_dir().expect("read the cache").count() > 0 {
                    stored.store(true, Ordering::Relaxed);
                }
                let warm = export(root, name, cache.path());
                done.lock().unwrap().insert(i, (cold, warm));
            });
        }
    });
    assert!(
        stored.into_inner(),
        "no export stored a shape in its geometry cache, so the second runs tested nothing"
    );
    done.into_inner().unwrap().into_values().collect()
}

#[test]
fn every_example_exports_the_pinned_bytes_cold_and_warm() {
    let root = workspace_root();
    let names = examples(&root);
    let runs = export_all(&root, &names);

    // The kernel in Rust adds a hash of its sources to its version: that is not part of the name.
    let version = datum_occt::occt_version();
    let occt = version.split(' ').next().unwrap_or_default();
    let mut body = format!("OCCT {occt}\n");
    let mut warm_differs = Vec::new();
    for (name, (cold, warm)) in names.iter().zip(&runs) {
        match cold {
            Ok(files) => {
                for (file, sha) in files {
                    let _ = writeln!(body, "{name}  {file}  {sha}");
                }
            }
            Err(code) => {
                let _ = writeln!(body, "{name}  writes nothing, exit {code}");
            }
        }
        if cold != warm {
            warm_differs.push(format!("{name}\n  empty:  {cold:?}\n  filled: {warm:?}"));
        }
    }
    assert!(
        warm_differs.is_empty(),
        "the exported bytes depend on whether the geometry cache was empty or filled:\n{}",
        warm_differs.join("\n")
    );

    let snapshots = root.join("crates/datum-cli/tests/golden/snapshots");
    let name = format!("export_bytes_occt_{occt}");
    let recording = std::env::var("INSTA_UPDATE").is_ok_and(|v| v == "always" || v == "new");
    if !recording && !snapshots.join(format!("{name}.snap")).exists() {
        // Past the test harness, which shows what a passing test prints to nobody.
        let _ = writeln!(
            std::io::stderr(),
            "\nNOT CHECKED: the bytes `datum export` writes. No snapshot is recorded for \
             OpenCASCADE {occt} ({name}.snap); only the runs with an empty and a filled \
             geometry cache were compared, and they agree. To record one, at a commit whose \
             bytes are known to be good:\n  \
             INSTA_UPDATE=always cargo test -p datum-cli --test cli_export_bytes_golden\n"
        );
        return;
    }
    let mut settings = insta::Settings::clone_current();
    settings.set_snapshot_path(snapshots);
    settings.set_prepend_module_to_snapshot(false);
    settings.set_omit_expression(true);
    settings.bind(|| insta::assert_snapshot!(name, body));
}
