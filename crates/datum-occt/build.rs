//! Build script for `datum-occt`.
//!
//! Compiles the C++ shim (`src/shim.cpp`) together with the cxx bridge
//! (`src/lib.rs`) and links against an installed OpenCascade.
//!
//! OCCT prefix resolution order (the headers are `<prefix>/include/opencascade`):
//!   1. `$DATUM_OCCT_PREFIX` (explicit override)
//!   2. `$OPENCASCADE_ROOT` (common convention)
//!   3. `brew --prefix opencascade` (Homebrew), if that prefix ships the headers —
//!      Linuxbrew prints an opt path even when the formula is not installed
//!   4. `/usr/local` (OCCT built from source, default CMake prefix), if it ships them
//!   5. `/usr` (Debian / Ubuntu `libocct-*-dev`), if it ships them
//!   6. `/usr/local/opt/opencascade` (Homebrew Intel default)
//!
//! The library directory is `$DATUM_OCCT_LIBDIR` when set; otherwise the first of
//! `<prefix>/lib`, `<prefix>/lib/<multiarch triplet>` (Debian/Ubuntu, e.g.
//! `/usr/lib/x86_64-linux-gnu` — the triplet comes from the cargo target, then
//! `dpkg-architecture -qDEB_HOST_MULTIARCH`) and `<prefix>/lib64` that holds
//! `libTKernel`, falling back to `<prefix>/lib`.

use std::env;
use std::path::Path;
use std::process::Command;

/// OCCT 7.8+ "DE" (Data Exchange) modularization renamed the STEP/STL toolkits:
/// `TKSTEP`/`TKSTL` became `TKDESTEP`/`TKDESTL`. These names target OCCT 7.9.x.
const TK_LIBS: &[&str] = &[
    "TKernel",
    "TKMath",
    "TKG2d",
    "TKG3d",
    "TKGeomBase",
    "TKGeomAlgo",
    "TKBRep",
    "TKTopAlgo",
    "TKHLR",     // HLRBRep_Algo (exact hidden-line silhouette for the swept-channel cutter)
    "TKV3d",     // V3d_Viewer / V3d_View / AIS_InteractiveContext (offscreen shaded render)
    "TKService", // Aspect_NeutralWindow / Aspect_DisplayConnection (the windowing service layer)
    "TKOpenGl",  // OpenGl_GraphicDriver (the GL renderer backing V3d_View::ToPixMap)
    "TKPrim",
    "TKOffset", // BRepOffsetAPI_ThruSections (helical gear loft)
    "TKFillet", // BRepFilletAPI_MakeFillet (the `fillet` builder, round all edges)
    "TKBO",
    "TKBool",
    "TKShHealing",
    "TKMesh",
    "TKXSBase",
    "TKDE",
    "TKDESTEP",
    "TKDESTL",
    // XCAF (named + coloured assembled STEP: STEPCAFControl_Writer, XCAFDoc_*,
    // TDocStd_Document, TDataStd_Name).
    "TKXCAF",
    "TKLCAF",
    "TKCAF",
    "TKCDF",
];

/// Toolkits to link ONLY IF the OCCT packaging actually ships them as distinct
/// dylibs. On OCCT 7.9.3 (the reference build) `BRepGProp`/`GProp` — used by
/// `common_volume` (volume properties) — resolve through already-linked toolkits
/// (e.g. TKBRep/TKMath) and there is NO separate `libTKGProp`, so requesting it
/// unconditionally fails the link. Other OCCT packagings DO split GProp into its
/// own toolkit. We link it iff it is present, so the dependency is satisfied on
/// both kinds of packaging without breaking the reference environment.
const OPTIONAL_TK_LIBS: &[&str] = &["TKGProp", "TKVCAF"];

/// Whether `prefix` ships the OCCT headers (`<prefix>/include/opencascade`).
fn has_headers(prefix: &str) -> bool {
    Path::new(prefix).join("include/opencascade").is_dir()
}

fn occt_prefix() -> String {
    if let Ok(p) = env::var("DATUM_OCCT_PREFIX") {
        return p;
    }
    if let Ok(p) = env::var("OPENCASCADE_ROOT") {
        return p;
    }
    if let Ok(out) = Command::new("brew")
        .args(["--prefix", "opencascade"])
        .output()
    {
        if out.status.success() {
            let p = String::from_utf8_lossy(&out.stdout).trim().to_string();
            // `brew --prefix <formula>` prints the opt path whether or not the formula is
            // installed (Linuxbrew on an apt host), so only a prefix with headers counts.
            if !p.is_empty() && has_headers(&p) {
                return p;
            }
        }
    }
    for p in ["/usr/local", "/usr"] {
        if has_headers(p) {
            return p.to_string();
        }
    }
    "/usr/local/opt/opencascade".to_string()
}

/// The Debian/Ubuntu multiarch triplet for the cargo TARGET (`x86_64-linux-gnu`,
/// `aarch64-linux-gnu`, `arm-linux-gnueabihf`, ...), or `None` off Linux / for an
/// architecture without a known Debian name.
fn target_multiarch() -> Option<String> {
    if env::var("CARGO_CFG_TARGET_OS").ok()? != "linux" {
        return None;
    }
    let arch = env::var("CARGO_CFG_TARGET_ARCH").ok()?;
    let little = env::var("CARGO_CFG_TARGET_ENDIAN").as_deref() == Ok("little");
    let arch = match arch.as_str() {
        "x86" => "i386",
        "powerpc64" if little => "powerpc64le",
        "x86_64" | "aarch64" | "arm" | "riscv64" | "s390x" | "loongarch64" => arch.as_str(),
        // Anything else: `dpkg_multiarch` (the host's own triplet) still covers it.
        _ => return None,
    };
    let target_env = env::var("CARGO_CFG_TARGET_ENV").unwrap_or_default();
    let abi = env::var("CARGO_CFG_TARGET_ABI").unwrap_or_default();
    Some(format!("{arch}-linux-{target_env}{abi}"))
}

/// The host's multiarch triplet as dpkg reports it (only on a Debian-family host).
fn dpkg_multiarch() -> Option<String> {
    let out = Command::new("dpkg-architecture")
        .args(["-qDEB_HOST_MULTIARCH"])
        .output()
        .ok()?;
    let t = String::from_utf8_lossy(&out.stdout).trim().to_string();
    (out.status.success() && !t.is_empty()).then_some(t)
}

/// The OCCT library directory for `prefix` (see the module doc for the order).
fn occt_libdir(prefix: &str) -> String {
    if let Ok(d) = env::var("DATUM_OCCT_LIBDIR") {
        return d;
    }
    let lib = format!("{prefix}/lib");
    let mut candidates = vec![lib.clone()];
    for triplet in [target_multiarch(), dpkg_multiarch()].into_iter().flatten() {
        candidates.push(format!("{prefix}/lib/{triplet}"));
    }
    candidates.push(format!("{prefix}/lib64"));
    candidates
        .into_iter()
        .find(|d| toolkit_present(d, "TKernel"))
        .unwrap_or(lib)
}

/// Whether the OCCT lib directory ships a dylib/archive for toolkit `tk` (e.g.
/// `libTKGProp.dylib`/`.so`/`.a`). Used to link an optional toolkit only when it
/// actually exists, so a packaging that folds its symbols into another toolkit
/// (no separate file) does not trip a "library not found" link error.
fn toolkit_present(libdir: &str, tk: &str) -> bool {
    ["dylib", "so", "a"]
        .iter()
        .any(|ext| Path::new(libdir).join(format!("lib{tk}.{ext}")).exists())
}

/// SHA-256 (hex) over the sources that decide FEM region selection, in a fixed
/// order, each as (name length, name, content length, content).
fn fem_source_hash(manifest: &str) -> String {
    use sha2::{Digest, Sha256};
    let mut hasher = Sha256::new();
    for name in ["src/shim.cpp", "src/shim.h", "src/fem.rs"] {
        let path = Path::new(manifest).join(name);
        let bytes = std::fs::read(&path)
            .unwrap_or_else(|e| panic!("datum-occt build: read {}: {e}", path.display()));
        hasher.update((name.len() as u64).to_le_bytes());
        hasher.update(name.as_bytes());
        hasher.update((bytes.len() as u64).to_le_bytes());
        hasher.update(&bytes);
    }
    hasher
        .finalize()
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect()
}

fn collect_files(dir: &Path, out: &mut Vec<std::path::PathBuf>) {
    let entries = std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("datum-occt build: read {}: {e}", dir.display()));
    for entry in entries {
        let path = entry
            .unwrap_or_else(|e| panic!("datum-occt build: list {}: {e}", dir.display()))
            .path();
        if path.is_dir() {
            collect_files(&path, out);
        } else {
            out.push(path);
        }
    }
}

/// SHA-256 (hex) over the sources that decide what a construction BUILDS — every file of
/// `datum-core/src` (the IR, the lowering, the content digest) and of this crate's `src`
/// (the shim) — in sorted relative-path order, each as (path length, path, content
/// length, content). Part of every geometry-cache entry's name (`src/geom_cache.rs`), so a
/// change to the code that built a shape never reads it back.
fn geom_source_hash(manifest: &str) -> String {
    use sha2::{Digest, Sha256};
    let crates = Path::new(manifest)
        .parent()
        .expect("datum-occt lives in crates/")
        .to_path_buf();
    let mut files = Vec::new();
    for dir in ["datum-core/src", "datum-occt/src"] {
        collect_files(&crates.join(dir), &mut files);
        println!("cargo:rerun-if-changed={}", crates.join(dir).display());
    }
    let mut rel: Vec<(String, std::path::PathBuf)> = files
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
    rel.sort();
    let mut hasher = Sha256::new();
    for (name, path) in &rel {
        let bytes = std::fs::read(path)
            .unwrap_or_else(|e| panic!("datum-occt build: read {}: {e}", path.display()));
        hasher.update((name.len() as u64).to_le_bytes());
        hasher.update(name.as_bytes());
        hasher.update((bytes.len() as u64).to_le_bytes());
        hasher.update(&bytes);
    }
    hasher
        .finalize()
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect()
}

fn main() {
    let prefix = occt_prefix();
    let include = format!("{prefix}/include/opencascade");
    let libdir = occt_libdir(&prefix);
    let manifest = env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR");

    cxx_build::bridge("src/lib.rs")
        .file("src/shim.cpp")
        .std("c++17")
        .include(&include)
        .include(&manifest) // so `include!("src/shim.h")` resolves
        .warnings(false)
        .compile("datum_occt_shim");

    println!("cargo:rustc-link-search=native={libdir}");
    for tk in TK_LIBS {
        println!("cargo:rustc-link-lib=dylib={tk}");
    }
    // Link optional toolkits only when the packaging ships them (see the
    // OPTIONAL_TK_LIBS doc): requesting a non-existent dylib is a hard link error,
    // so we probe the libdir first.
    for tk in OPTIONAL_TK_LIBS {
        if toolkit_present(&libdir, tk) {
            println!("cargo:rustc-link-lib=dylib={tk}");
        }
    }
    // The offscreen shaded render (TKOpenGl, used by `render_shaded`) needs the system
    // GL stack. On macOS that is the OpenGL + Cocoa frameworks (OCCT's GL driver talks
    // to the platform GL/windowing through them). Non-macOS GL linking (libGL / X11 /
    // EGL) is future work — gate the frameworks on macOS so the link is correct here and
    // the rest of the crate stays buildable on other platforms once their GL libs are
    // wired.
    if env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("macos") {
        println!("cargo:rustc-link-lib=framework=OpenGL");
        println!("cargo:rustc-link-lib=framework=Cocoa");
    }

    // So the binary finds the OCCT dylibs at runtime without DYLD_LIBRARY_PATH.
    println!("cargo:rustc-link-arg=-Wl,-rpath,{libdir}");

    // The FEM region-selection code (the classifier + overlap in the shim, the
    // Rust region rule in src/fem.rs) is hashed into every FEM region's cache key,
    // so any change to it invalidates cached FEM results automatically.
    println!(
        "cargo:rustc-env=DATUM_OCCT_FEM_SOURCE_HASH={}",
        fem_source_hash(&manifest)
    );
    println!("cargo:rerun-if-changed=src/fem.rs");
    println!(
        "cargo:rustc-env=DATUM_OCCT_GEOM_SOURCE_HASH={}",
        geom_source_hash(&manifest)
    );

    println!("cargo:rerun-if-changed=src/shim.cpp");
    println!("cargo:rerun-if-changed=src/shim.h");
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-env-changed=DATUM_OCCT_PREFIX");
    println!("cargo:rerun-if-env-changed=OPENCASCADE_ROOT");
    println!("cargo:rerun-if-env-changed=DATUM_OCCT_LIBDIR");
}
