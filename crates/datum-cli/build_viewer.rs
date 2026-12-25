//! The browser viewer inside the `datum` binary (called by `build.rs`):
//!
//! ```text
//! crates/datum-view ──cargo build --target wasm32──► datum_view.wasm
//!                   ──wasm-bindgen, as a library───► datum_view.js, datum_view_bg.wasm
//!                   ───────────────────────────────► OUT_DIR/viewer/, OUT_DIR/viewer_assets.rs
//! ```
//!
//! `src/web_assets.rs` includes `viewer_assets.rs`. Nothing has to be installed but the
//! compiler's wasm32 target.

use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use sha2::{Digest, Sha256};

use crate::build_once::make_once;

const TARGET: &str = "wasm32-unknown-unknown";

/// The release profile of the wasm build. The root manifest's profiles stay what the
/// `datum` binary needs. No `lto`: cargo ignores it for a library that is also an `rlib`, and
/// forced on it made the code 17 % larger and each rebuild 40 CPU seconds longer (2026-12-13).
const PROFILE: [&str; 4] = [
    "profile.release.opt-level=3",
    "profile.release.codegen-units=1",
    "profile.release.panic=\"abort\"",
    "profile.release.strip=\"debuginfo\"",
];

/// Everything that decides what the viewer is, so the script runs again when it changes.
/// The lock file and the root manifest are watched by `build.rs`.
const WATCHED: [&str; 6] = [
    "datum-view/src",
    "datum-view/Cargo.toml",
    "datum-render/src",
    "datum-render/Cargo.toml",
    "datum-view-proto/src",
    "datum-view-proto/Cargo.toml",
];

/// Served as they are. These decide it too.
const PAGES: [&str; 3] = ["index.html", "manifest.webmanifest", "icon.png"];

/// Builds the viewer into `OUT_DIR`. The error is one line for the user.
pub fn build(crates: &Path) -> Result<(), String> {
    let workspace = crates.parent().ok_or("crates/ lives in the workspace")?;
    for path in WATCHED {
        println!("cargo:rerun-if-changed={}", crates.join(path).display());
    }
    let page = |name| crates.join("datum-view").join(name);
    for name in PAGES {
        println!("cargo:rerun-if-changed={}", page(name).display());
    }
    let out_dir = PathBuf::from(variable("OUT_DIR")?);

    let bindgen_version = check_bindgen_versions(&workspace.join("Cargo.lock"))?;
    check_target_installed()?;
    let wasm = compile(workspace, &target_dir(&out_dir, workspace))?;
    // Read once: what is hashed is what is bound, whatever another build writes there now.
    let module = std::fs::read(&wasm).map_err(|e| failed("read", &wasm, &e))?;

    let pages = out_dir.join("viewer");
    bindgen(module, &bindgen_version, &pages)?;
    for name in PAGES {
        std::fs::copy(page(name), pages.join(name)).map_err(|e| failed("copy", &page(name), &e))?;
    }

    let table = out_dir.join("viewer_assets.rs");
    std::fs::write(&table, asset_table(&pages)?).map_err(|e| failed("write", &table, &e))
}

fn variable(name: &str) -> Result<OsString, String> {
    std::env::var_os(name).ok_or_else(|| format!("cargo did not set {name}"))
}

fn failed(what: &str, path: &Path, error: &std::io::Error) -> String {
    format!("viewer: cannot {what} {}: {error}", path.display())
}

/// The JavaScript that wasm-bindgen writes fits only a module compiled against the same
/// release of the `wasm-bindgen` crate. Cargo refuses most mismatches before we run, because
/// both sides want their own `wasm-bindgen-shared`; this says what to do about the rest.
fn check_bindgen_versions(lock: &Path) -> Result<String, String> {
    println!("cargo:rerun-if-changed={}", lock.display());
    let text = std::fs::read_to_string(lock).map_err(|e| failed("read", lock, &e))?;
    let versions = |package: &str| -> Vec<&str> {
        let name = format!("name = \"{package}\"");
        text.split("[[package]]")
            .filter(|entry| entry.lines().any(|line| line == name))
            .filter_map(|entry| entry.lines().find_map(|l| l.strip_prefix("version = ")))
            .collect()
    };
    let (library, tool) = (
        versions("wasm-bindgen"),
        versions("wasm-bindgen-cli-support"),
    );
    if let ([version], true) = (&library[..], library == tool) {
        return Ok(version.to_string());
    }
    Err(format!(
        "viewer: Cargo.lock has wasm-bindgen {} and wasm-bindgen-cli-support {}, which must be \
         the same version: set `wasm-bindgen` in crates/datum-view/Cargo.toml and \
         `wasm-bindgen-cli-support` in crates/datum-cli/Cargo.toml to one `=x.y.z`",
        library.join(" and "),
        tool.join(" and "),
    ))
}

fn check_target_installed() -> Result<(), String> {
    let rustc = variable("RUSTC")?;
    let output = Command::new(&rustc)
        .args(["--print", "target-libdir", "--target", TARGET])
        .output()
        .map_err(|e| failed("run", Path::new(&rustc), &e))?;
    // rustc names the folder whether or not it is there.
    let libraries = PathBuf::from(String::from_utf8_lossy(&output.stdout).trim());
    if output.status.success() && libraries.is_dir() {
        return Ok(());
    }
    Err(format!(
        "datum contains a viewer that runs in the browser, and Rust's {TARGET} target is not \
         installed. Install it with: rustup target add {TARGET}"
    ))
}

/// One folder for every profile and feature set of `datum-cli`, so `cargo check`, a debug and
/// a release build share one compiled viewer. It is never the folder this build itself is
/// in: cargo holds that one's lock until we return.
///
/// And one for each checkout, also where several share a target folder: cargo tells them
/// apart only by the times of their files, and took the viewer of one for the other's.
fn target_dir(out_dir: &Path, workspace: &Path) -> PathBuf {
    out_dir
        .ancestors()
        // <target folder>/<profile>/build/<one or two folders of this package>/out
        .find(|dir| dir.ends_with("build"))
        .and_then(|build| build.parent()?.parent())
        .unwrap_or(out_dir)
        .join("viewer-wasm")
        .join(hash([workspace.as_os_str().as_encoded_bytes()]))
}

fn compile(workspace: &Path, target_dir: &Path) -> Result<PathBuf, String> {
    let cargo = variable("CARGO")?;
    let mut command = Command::new(&cargo);
    command
        .current_dir(workspace)
        // The outer cargo has already settled the lock file.
        .args(["build", "--quiet", "--locked", "--release", "--lib"])
        .args(["--package", "datum-view", "--target", TARGET])
        .arg("--target-dir")
        .arg(target_dir)
        .args(PROFILE.iter().flat_map(|setting| ["--config", setting]))
        // Cargo reads this script's stdout as instructions.
        .stdout(Stdio::null());

    // A `build.build-dir` in the user's config would put both builds in one folder after all.
    command.env("CARGO_BUILD_BUILD_DIR", target_dir);
    // Set but empty: no flags at all, whether from the variables or from a config file. They
    // are meant for the host (a linker, a CPU, coverage) and break or needlessly rebuild this.
    command.env("CARGO_ENCODED_RUSTFLAGS", "");
    // Clippy works by putting itself here. (`RUSTC_WRAPPER`, a compiler cache, stays.)
    command.env("RUSTC_WORKSPACE_WRAPPER", "");
    // What cargo told THIS script about the host and about datum-cli's features would reach
    // the build scripts of the viewer's dependencies, which take it as said about them.
    for (name, _) in std::env::vars_os() {
        let text = name.to_string_lossy();
        // rust-analyzer's wrapper recognises a build script's compiler by this one, and
        // skips the compilation without it.
        let keep = text == "CARGO_CFG_TARGET_ARCH";
        if !keep && (text.starts_with("CARGO_CFG_") || text.starts_with("CARGO_FEATURE_")) {
            command.env_remove(&name);
        }
    }

    let status = command
        .status()
        .map_err(|e| failed("run", Path::new(&cargo), &e))?;
    if !status.success() {
        return Err("viewer: crates/datum-view did not compile for the browser".into());
    }
    Ok(target_dir.join(TARGET).join("release/datum_view.wasm"))
}

/// Skipped when `out` already comes from this module: the script also runs after every edit
/// of datum-core, and wasm-bindgen in a debug build takes 2 s.
fn bindgen(module: Vec<u8>, version: &str, out: &Path) -> Result<(), String> {
    let source = [
        &include_bytes!("build_viewer.rs")[..],
        version.as_bytes(),
        &module,
    ];
    make_once(out, &hash(source), |out| {
        wasm_bindgen_cli_support::Bindgen::new()
            .input_bytes("datum_view", module)
            // The script fetches the module from beside itself.
            .omit_default_module_path(false)
            .typescript(false)
            .web(true)
            .and_then(|bindgen| bindgen.generate(out))
            .map_err(|e| format!("viewer: wasm-bindgen: {e:#}"))
    })
}

/// Each part goes in with its length, so no two lists of parts read the same.
fn hash<'a>(parts: impl IntoIterator<Item = &'a [u8]>) -> String {
    let mut hasher = Sha256::new();
    for part in parts {
        hasher.update((part.len() as u64).to_le_bytes());
        hasher.update(part);
    }
    let digest = hasher.finalize();
    digest.iter().take(16).map(|b| format!("{b:02x}")).collect()
}

/// The Rust source `src/web_assets.rs` includes: every file of `pages` with its MIME type,
/// and one hash over all of them.
fn asset_table(pages: &Path) -> Result<String, String> {
    let mut files = Vec::new();
    crate::collect(pages, &mut files);
    files.sort();

    let mut hashes = String::new();
    let mut rows = String::new();
    for file in &files {
        let name = file
            .strip_prefix(pages)
            .unwrap_or(file)
            .components()
            .map(|c| c.as_os_str().to_string_lossy().into_owned())
            .collect::<Vec<_>>()
            .join("/");
        let mime = match file.extension().and_then(|e| e.to_str()) {
            Some("html") => "text/html; charset=utf-8",
            Some("js") => "text/javascript; charset=utf-8",
            // The browser compiles the module while it downloads only under this type.
            Some("wasm") => "application/wasm",
            Some("webmanifest") => "application/manifest+json",
            Some("png") => "image/png",
            _ => return Err(format!("viewer: no MIME type known for {name}")),
        };
        let bytes = std::fs::read(file).map_err(|e| failed("read", file, &e))?;
        hashes += &hash([name.as_bytes(), &bytes]);
        // Relative to the generated file: a compiler cache may put OUT_DIR back elsewhere.
        rows += &format!("    ({name:?}, {mime:?}, include_bytes!(\"viewer/{name}\")),\n");
    }
    Ok(format!(
        "const FILES: &[(&str, &str, &[u8])] = &[\n{rows}];\nconst HASH: &str = {:?};\n",
        hash([hashes.as_bytes()])
    ))
}
