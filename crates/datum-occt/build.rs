//! Build script for `datum-occt`.
//!
//! Compiles the C++ shim (`src/shim.cpp`) together with the cxx bridge
//! (`src/lib.rs`) and links against an installed OpenCascade.
//!
//! OCCT location resolution order:
//!   1. `$DATUM_OCCT_PREFIX`            (explicit override)
//!   2. `$OPENCASCADE_ROOT`             (common convention)
//!   3. `brew --prefix opencascade`     (Homebrew, if available)
//!   4. `/usr/local/opt/opencascade`    (Homebrew Intel default)
//!
//! The prefix must contain `include/opencascade` and `lib`.

use std::env;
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
    "TKPrim",
    "TKBO",
    "TKBool",
    "TKShHealing",
    "TKMesh",
    "TKXSBase",
    "TKDE",
    "TKDESTEP",
    "TKDESTL",
];

fn occt_prefix() -> String {
    if let Ok(p) = env::var("DATUM_OCCT_PREFIX") {
        return p;
    }
    if let Ok(p) = env::var("OPENCASCADE_ROOT") {
        return p;
    }
    if let Ok(out) = Command::new("brew").args(["--prefix", "opencascade"]).output() {
        if out.status.success() {
            let p = String::from_utf8_lossy(&out.stdout).trim().to_string();
            if !p.is_empty() {
                return p;
            }
        }
    }
    "/usr/local/opt/opencascade".to_string()
}

fn main() {
    let prefix = occt_prefix();
    let include = format!("{prefix}/include/opencascade");
    let libdir = format!("{prefix}/lib");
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
    // So the binary finds the OCCT dylibs at runtime without DYLD_LIBRARY_PATH.
    println!("cargo:rustc-link-arg=-Wl,-rpath,{libdir}");

    println!("cargo:rerun-if-changed=src/shim.cpp");
    println!("cargo:rerun-if-changed=src/shim.h");
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-env-changed=DATUM_OCCT_PREFIX");
    println!("cargo:rerun-if-env-changed=OPENCASCADE_ROOT");
}
