//! Build script: hash this crate's sources into `DATUM_CORE_SOURCE_HASH`
//! (`datum_core::SOURCE_HASH`), so a cache keyed by what the compiler COMPUTES — the
//! OpenCascade backend's persistent geometry cache (`datum-occt/src/geom_cache.rs`) — never
//! reuses an entry across a change to the code that produced it. Computed HERE, not in
//! `datum-occt`'s build script: that one compiles the whole C++ shim on every rerun, and a
//! rerun for each `datum-core` edit made every edit a full shim rebuild.
//!
//! Deterministic: every file of `src/` in sorted relative-path order, each as (path length,
//! path, content length, content), `/` separators.

use std::path::{Path, PathBuf};

use sha2::{Digest, Sha256};

fn collect(dir: &Path, out: &mut Vec<PathBuf>) {
    let entries = std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("datum-core build: read {}: {e}", dir.display()));
    for entry in entries {
        let path = entry
            .unwrap_or_else(|e| panic!("datum-core build: list {}: {e}", dir.display()))
            .path();
        if path.is_dir() {
            collect(&path, out);
        } else {
            out.push(path);
        }
    }
}

fn main() {
    let here =
        PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").expect("cargo sets CARGO_MANIFEST_DIR"));
    let src = here.join("src");
    let mut files = Vec::new();
    collect(&src, &mut files);
    let mut rel: Vec<(String, PathBuf)> = files
        .into_iter()
        .map(|p| {
            let r = p
                .strip_prefix(&here)
                .unwrap_or(&p)
                .components()
                .map(|c| c.as_os_str().to_string_lossy().into_owned())
                .collect::<Vec<_>>()
                .join("/");
            (r, p)
        })
        .collect();
    rel.sort();
    let mut hasher = Sha256::new();
    for (name, path) in &rel {
        let bytes = std::fs::read(path)
            .unwrap_or_else(|e| panic!("datum-core build: read {}: {e}", path.display()));
        hasher.update((name.len() as u64).to_le_bytes());
        hasher.update(name.as_bytes());
        hasher.update((bytes.len() as u64).to_le_bytes());
        hasher.update(&bytes);
    }
    let hex: String = hasher
        .finalize()
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    println!("cargo:rustc-env=DATUM_CORE_SOURCE_HASH={hex}");
    // A directory: any file under it (added, changed, removed) reruns this script.
    println!("cargo:rerun-if-changed=src");
}
