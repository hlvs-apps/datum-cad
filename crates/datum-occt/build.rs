//! Build script for `datum-occt`.
//!
//! Without the feature `opencascade` the kernel is the one in Rust, and this only hashes the sources
//! ([`rust_kernel`]). With it, this compiles the C++ shim (`src/*.cpp`) together with the cxx bridges
//! (`src/lib.rs`, `src/viewer.rs`) and links against an installed OpenCascade.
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

#[cfg(not(feature = "opencascade"))]
use std::env;
#[cfg(not(feature = "opencascade"))]
use std::path::Path;
use std::path::PathBuf;

/// SHA-256 (hex) over files in their order, each as (name length, name, content length, content).
fn hash_of(files: impl IntoIterator<Item = (String, PathBuf)>) -> String {
    use sha2::{Digest, Sha256};
    let mut hasher = Sha256::new();
    for (name, path) in files {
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

/// The files of this crate whose change reruns this build script anyway (it compiles the
/// `*.cpp` with the bridges in `src/lib.rs` and `src/viewer.rs`, and hashes `src/fem.rs` for
/// the FEM cache):
/// the part of the geometry cache's source hash computed HERE
/// (`DATUM_OCCT_SHIM_SOURCE_HASH`). A rerun of this script recompiles the whole C++ shim,
/// so it must not rerun for the other sources that hash covers: `datum-core/src` is hashed
/// by datum-core's own build script (`datum_core::SOURCE_HASH`) and the rest of `src/` is
/// embedded by `src/geom_cache.rs` (whose test checks every `src/` file is covered).
const SHIM_SOURCES: &[&str] = &[
    "build.rs",
    "src/bounds.cpp",
    "src/bounds.h",
    "src/bounds_samples.cpp",
    "src/boolean.cpp",
    "src/boolean.h",
    "src/boxes.h",
    "src/carriers.cpp",
    "src/carriers.h",
    "src/chords.cpp",
    "src/chords.h",
    "src/cone_crossing.cpp",
    "src/cone_crossing.h",
    "src/crossings.cpp",
    "src/crossings.h",
    "src/doubts.cpp",
    "src/doubts.h",
    "src/facets.cpp",
    "src/facets.h",
    "src/fem.rs",
    "src/hulls.cpp",
    "src/hulls.h",
    "src/lib.rs",
    "src/lost_lines.cpp",
    "src/lost_lines.h",
    "src/measure.cpp",
    "src/measure.h",
    "src/mesh_part.cpp",
    "src/mesh_part.h",
    "src/meshed.cpp",
    "src/meshed.h",
    "src/near_filler.cpp",
    "src/near_filler.h",
    "src/nested.cpp",
    "src/nested.h",
    "src/overlap.cpp",
    "src/overlap.h",
    "src/rays.cpp",
    "src/rays.h",
    "src/shape_box.cpp",
    "src/shape_box.h",
    "src/shared_box.cpp",
    "src/sheet.cpp",
    "src/sheet.h",
    "src/shim.cpp",
    "src/shim.h",
    "src/skin.h",
    "src/splines.cpp",
    "src/splines.h",
    "src/step_file.cpp",
    "src/step_file.h",
    "src/step_solids.cpp",
    "src/step_solids.h",
    "src/triangle_bodies.cpp",
    "src/triangle_bodies.h",
    "src/viewer.h",
    "src/viewer.rs",
    "src/viewer_closest.cpp",
    "src/viewer_faces.cpp",
    "src/viewer_mesh.cpp",
    "src/viewer_point.cpp",
];

#[cfg(not(feature = "opencascade"))]
/// Every file below `dir` that a build of the Rust kernel reads: sources and manifests.
fn sources_below(dir: &Path, out: &mut Vec<PathBuf>) {
    // Neither the kernel's own tests and answers nor what cargo built there.
    const OTHER: &[&str] = &["target", "tests", "examples", "goldens", "oracle", "bench"];
    let entries =
        std::fs::read_dir(dir).unwrap_or_else(|e| panic!("datum-occt build: read {dir:?}: {e}"));
    for entry in entries {
        let path = entry.expect("a directory entry").path();
        let name = path.file_name().unwrap_or_default().to_string_lossy();
        if path.is_dir() {
            if !OTHER.contains(&name.as_ref()) {
                sources_below(&path, out);
            }
        } else if name.ends_with(".rs") || name == "Cargo.toml" {
            out.push(path);
        }
    }
}

/// The plain build: no C++ and no OpenCascade. What keys the caches is the
/// hash of the kernel, of `datum-kernel` and of those sources of this crate that the other build
/// hashes here too.
#[cfg(not(feature = "opencascade"))]
fn rust_kernel(manifest: &str) {
    let here = Path::new(manifest);
    let crates = here.parent().expect("datum-occt lives in crates/");
    let mut files = Vec::new();
    for dir in ["kernel", "datum-kernel"] {
        sources_below(&crates.join(dir), &mut files);
    }
    for own in ["build.rs", "src/fem.rs", "src/lib.rs", "src/viewer.rs"] {
        files.push(here.join(own));
    }
    files.sort();
    for path in &files {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    let named = files.iter().map(|path| {
        let name = path.strip_prefix(crates).unwrap_or(path);
        (name.to_string_lossy().into_owned(), path.clone())
    });
    let hash = hash_of(named);
    println!("cargo:rustc-env=DATUM_OCCT_FEM_SOURCE_HASH={hash}");
    println!("cargo:rustc-env=DATUM_OCCT_SHIM_SOURCE_HASH={hash}");
    // (A test asks whether every file of `src/` is in one of the hashes. The C++ is in the other build's.)
    println!(
        "cargo:rustc-env=DATUM_OCCT_SHIM_SOURCES={}",
        SHIM_SOURCES.join(",")
    );
}

/// The build with the feature `opencascade`: compiles the C++ shim and links OpenCASCADE.
#[cfg(feature = "opencascade")]
mod opencascade {
    use std::env;
    use std::path::Path;
    use std::process::Command;

    use super::{hash_of, SHIM_SOURCES};

    /// [`hash_of`] files of this crate.
    fn hash_of_own(manifest: &str, names: &[&str]) -> String {
        let path = |name: &&str| (name.to_string(), Path::new(manifest).join(name));
        hash_of(names.iter().map(path))
    }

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
        "TKHLR", // HLRBRep_Algo (exact hidden-line silhouette for the swept-channel cutter)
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

    /// [`hash_of`] the sources that decide FEM region selection.
    fn fem_source_hash(manifest: &str) -> String {
        hash_of_own(
            manifest,
            &[
                "src/shim.cpp",
                "src/shim.h",
                "src/boolean.cpp",
                "src/boolean.h",
                "src/bounds.cpp",
                "src/bounds.h",
                "src/carriers.cpp",
                "src/carriers.h",
                "src/chords.cpp",
                "src/chords.h",
                "src/cone_crossing.cpp",
                "src/cone_crossing.h",
                "src/crossings.cpp",
                "src/crossings.h",
                "src/hulls.cpp",
                "src/hulls.h",
                "src/lost_lines.cpp",
                "src/lost_lines.h",
                "src/measure.cpp",
                "src/measure.h",
                "src/near_filler.cpp",
                "src/near_filler.h",
                "src/overlap.cpp",
                "src/overlap.h",
                "src/rays.cpp",
                "src/rays.h",
                "src/shape_box.cpp",
                "src/shape_box.h",
                "src/sheet.cpp",
                "src/sheet.h",
                "src/skin.h",
                "src/step_file.cpp",
                "src/step_file.h",
                "src/fem.rs",
            ],
        )
    }

    /// [`hash_of`] the [`SHIM_SOURCES`].
    fn shim_source_hash(manifest: &str) -> String {
        hash_of_own(manifest, SHIM_SOURCES)
    }

    pub(super) fn build() {
        let prefix = occt_prefix();
        let include = format!("{prefix}/include/opencascade");
        let libdir = occt_libdir(&prefix);
        let manifest = env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR");

        cxx_build::bridges(["src/lib.rs", "src/viewer.rs"])
            .file("src/shim.cpp")
            .file("src/boolean.cpp")
            .file("src/bounds_samples.cpp")
            .file("src/cone_crossing.cpp")
            .file("src/doubts.cpp")
            .file("src/facets.cpp")
            .file("src/measure.cpp")
            .file("src/mesh_part.cpp")
            .file("src/meshed.cpp")
            .file("src/near_filler.cpp")
            .file("src/nested.cpp")
            .file("src/splines.cpp")
            .file("src/step_file.cpp")
            .file("src/step_solids.cpp")
            .file("src/triangle_bodies.cpp")
            .file("src/viewer_closest.cpp")
            .file("src/viewer_faces.cpp")
            .file("src/viewer_mesh.cpp")
            .file("src/viewer_point.cpp")
            .std("c++17")
            .include(&include)
            .include(&manifest) // so `include!("src/shim.h")` resolves
            .warnings(false)
            .compile("datum_occt_shim");
        // What searches and measures by itself, without the kernel, is optimised in a debug build too: the
        // tests spend their time in it (loops over the poles of splines are 25 times as slow otherwise).
        // After the shim, which needs it.
        cxx_build::bridges(Vec::<&str>::new())
            .file("src/bounds.cpp")
            .file("src/carriers.cpp")
            .file("src/chords.cpp")
            .file("src/crossings.cpp")
            .file("src/hulls.cpp")
            .file("src/lost_lines.cpp")
            .file("src/overlap.cpp")
            .file("src/rays.cpp")
            .file("src/shape_box.cpp")
            .file("src/shared_box.cpp")
            .file("src/sheet.cpp")
            .std("c++17")
            .opt_level(2)
            .include(&include)
            .include(&manifest)
            .warnings(false)
            .compile("datum_occt_search");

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

        // So the binary finds the OCCT dylibs at runtime without DYLD_LIBRARY_PATH.
        println!("cargo:rustc-link-arg=-Wl,-rpath,{libdir}");

        // The FEM region-selection code (the classifier + overlap in the shim, the
        // Rust region rule in src/fem.rs) is hashed into every FEM region's cache key,
        // so any change to it invalidates cached FEM results automatically.
        println!(
            "cargo:rustc-env=DATUM_OCCT_FEM_SOURCE_HASH={}",
            fem_source_hash(&manifest)
        );
        println!(
            "cargo:rustc-env=DATUM_OCCT_SHIM_SOURCE_HASH={}",
            shim_source_hash(&manifest)
        );
        println!(
            "cargo:rustc-env=DATUM_OCCT_SHIM_SOURCES={}",
            SHIM_SOURCES.join(",")
        );

        for source in SHIM_SOURCES {
            println!("cargo:rerun-if-changed={source}");
        }
        println!("cargo:rerun-if-env-changed=DATUM_OCCT_PREFIX");
        println!("cargo:rerun-if-env-changed=OPENCASCADE_ROOT");
        println!("cargo:rerun-if-env-changed=DATUM_OCCT_LIBDIR");
    }
}

fn main() {
    #[cfg(feature = "opencascade")]
    opencascade::build();
    #[cfg(not(feature = "opencascade"))]
    rust_kernel(&env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
}
