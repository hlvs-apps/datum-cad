//! Build script: hash the compiler sources that COMPUTE a pre-write gate verdict into
//! `DATUM_GATE_SOURCE_HASH`, part of every gate-verdict cache key (`src/gate_cache.rs`), so
//! a cached verdict is never reused across a change to the code that produced it — the
//! FEM cache's `DATUM_FEM_SOURCE_HASH` trust model (the workspace version is `0.0.0`).
//!
//! Hashed: every file of `datum-core/src` (the joint / insertion / ride / retention /
//! assembly / route / motion proofs AND the lowering, frames and IR they read — strict),
//! `datum-occt/src` (the kernel shim) + its `build.rs`, and this crate's `src` (the gate
//! itself), plus the workspace `Cargo.lock` and the manifests of these crates (the
//! dependency versions: the verdict cache stores reports RENDERED by them). Deterministic:
//! files in sorted relative-path order, each as (path length, path, content length,
//! content), `/` separators.
//!
//! It also builds the browser viewer that `src/web_assets.rs` embeds (`build_viewer.rs`).
//! The viewer computes no verdict and is not in the hash.

use std::path::{Path, PathBuf};

use sha2::{Digest, Sha256};

mod build_once;
mod build_viewer;

fn collect(dir: &Path, out: &mut Vec<PathBuf>) {
    let entries = std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("datum-cli build: read {}: {e}", dir.display()));
    for entry in entries {
        let path = entry
            .unwrap_or_else(|e| panic!("datum-cli build: list {}: {e}", dir.display()))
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
    let crates = here
        .parent()
        .expect("datum-cli lives in crates/")
        .to_path_buf();
    // First, because cargo repeats all output so far after the message of a failed script.
    if let Err(message) = build_viewer::build(&crates) {
        println!("cargo::error={message}");
        // Cargo would stop on that line alone, but a compiler cache then takes the run for a
        // good one and repeats the message after the cause is gone (seen with kache).
        std::process::exit(1);
    }
    let mut files = vec![crates.join("datum-occt/build.rs")];
    for dir in ["datum-core/src", "datum-occt/src", "datum-cli/src"] {
        collect(&crates.join(dir), &mut files);
        println!("cargo:rerun-if-changed={}", crates.join(dir).display());
    }
    let mut rel: Vec<(String, PathBuf)> = files
        .into_iter()
        .map(|p| {
            let r = p
                .strip_prefix(&crates)
                .unwrap_or(&p)
                .components()
                .map(|c| c.as_os_str().to_string_lossy().into_owned())
                .collect::<Vec<_>>()
                .join("/");
            (r, p)
        })
        .collect();
    // The dependency versions and features too: the verdict cache (`src/verdict_cache.rs`)
    // stores RENDERED reports (ariadne draws the diagnostics), so a dependency update must
    // miss as a source change does. A file that is absent (a packaged build without the
    // workspace lock) hashes as absent.
    let workspace = crates
        .parent()
        .expect("crates/ lives in the workspace")
        .to_path_buf();
    for (name, path) in [
        ("workspace/Cargo.lock", workspace.join("Cargo.lock")),
        ("workspace/Cargo.toml", workspace.join("Cargo.toml")),
        (
            "datum-core/Cargo.toml",
            crates.join("datum-core/Cargo.toml"),
        ),
        (
            "datum-occt/Cargo.toml",
            crates.join("datum-occt/Cargo.toml"),
        ),
        ("datum-cli/Cargo.toml", crates.join("datum-cli/Cargo.toml")),
    ] {
        println!("cargo:rerun-if-changed={}", path.display());
        rel.push((name.to_string(), path));
    }
    rel.sort();
    let mut hasher = Sha256::new();
    for (name, path) in &rel {
        let bytes = if name.starts_with("workspace/") && !path.exists() {
            b"absent".to_vec()
        } else {
            std::fs::read(path)
                .unwrap_or_else(|e| panic!("datum-cli build: read {}: {e}", path.display()))
        };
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
    println!("cargo:rustc-env=DATUM_GATE_SOURCE_HASH={hex}");
}
