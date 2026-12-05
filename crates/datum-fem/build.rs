//! Build script: hash this crate's own source into `DATUM_FEM_SOURCE_HASH`
//! so the FEM result-cache key changes whenever the code that produces the
//! results changes (the workspace version is a constant `0.0.0`).
//!
//! Deterministic: files are hashed in sorted relative-path order, each as
//! (path length, path, content length, content), with `/` separators.

use std::path::{Path, PathBuf};
use std::process::Command;

use sha2::{Digest, Sha256};

fn collect(dir: &Path, out: &mut Vec<PathBuf>) {
    let entries = std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("datum-fem build: read {}: {e}", dir.display()));
    for entry in entries {
        let path = entry
            .unwrap_or_else(|e| panic!("datum-fem build: list {}: {e}", dir.display()))
            .path();
        if path.is_dir() {
            collect(&path, out);
        } else {
            out.push(path);
        }
    }
}

// Build the worker for the same target as the library, including Cargo's
// configured linker. Its source is independent of the workspace dependencies.
fn build_worker(source: &Path) {
    let filename = if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        "datum-gmsh-worker.exe"
    } else {
        "datum-gmsh-worker"
    };
    let output =
        PathBuf::from(std::env::var_os("OUT_DIR").expect("Cargo sets OUT_DIR")).join(filename);
    let mut rustc = Command::new(std::env::var_os("RUSTC").expect("Cargo sets RUSTC"));
    rustc
        .arg("--target")
        .arg(std::env::var_os("TARGET").expect("Cargo sets TARGET"))
        .args([
            "--edition=2021",
            "--crate-name",
            "datum_gmsh_worker",
            "-C",
            "strip=debuginfo",
        ])
        .arg(source)
        .arg("-o")
        .arg(output);
    if let Some(linker) = std::env::var_os("RUSTC_LINKER") {
        let mut option = std::ffi::OsString::from("linker=");
        option.push(linker);
        rustc.arg("-C").arg(option);
    }
    let status = rustc.status().expect("start rustc for the mesh worker");
    assert!(status.success(), "build the Gmsh worker");
}

fn main() {
    let root =
        PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").expect("cargo sets CARGO_MANIFEST_DIR"));
    let workspace = root
        .parent()
        .and_then(Path::parent)
        .expect("crate under crates/");
    let worker = root.join("worker/main.rs");
    build_worker(&worker);
    let mut files = vec![root.join("build.rs"), workspace.join("Cargo.lock"), worker];
    for dir in [root.clone(), workspace.join("crates/datum-cudss")] {
        files.push(dir.join("Cargo.toml"));
        let src = dir.join("src");
        collect(&src, &mut files);
        println!("cargo:rerun-if-changed={}", src.display());
    }
    let mut rel: Vec<_> = files
        .into_iter()
        .map(|path| {
            let name = path
                .strip_prefix(workspace)
                .expect("source in workspace")
                .components()
                .map(|c| c.as_os_str().to_string_lossy())
                .collect::<Vec<_>>()
                .join("/");
            (name, path)
        })
        .collect();
    rel.sort();
    let mut hasher = Sha256::new();
    for (name, path) in &rel {
        let bytes = std::fs::read(path)
            .unwrap_or_else(|e| panic!("datum-fem build: read {}: {e}", path.display()));
        hasher.update((name.len() as u64).to_le_bytes());
        hasher.update(name.as_bytes());
        hasher.update((bytes.len() as u64).to_le_bytes());
        hasher.update(&bytes);
        println!("cargo:rerun-if-changed={}", path.display());
    }
    let hex: String = hasher
        .finalize()
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    println!("cargo:rustc-env=DATUM_FEM_SOURCE_HASH={hex}");
}
