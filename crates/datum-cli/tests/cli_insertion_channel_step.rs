//! Regression: `examples/insertion_channel.datum` must write STEP through both
//! `datum build -o x.step` and `datum export`. Its swept-channel cutter grows the spool's
//! HLR silhouette with a 2D offset, which turned the silhouette's B-spline segments into
//! `Geom_OffsetCurve`s — a curve type OCCT's STEP writer cannot translate (null-reference
//! entities, a failed write, once masked as "unknown C++ exception"). The shim now
//! approximates those offset curves as B-splines. Requires the default `occt` feature.

use std::path::PathBuf;
use std::process::Command;

fn example(name: &str) -> String {
    format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"))
}

fn scratch(stem: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!(
        "datum_cli_insertion_channel_{stem}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("scratch dir");
    d
}

fn run(args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

#[test]
fn insertion_channel_builds_to_step_deterministically() {
    let src = example("insertion_channel.datum");
    let (a, b) = (scratch("build_a"), scratch("build_b"));
    let (fa, fb) = (a.join("chan.step"), b.join("chan.step"));
    for f in [&fa, &fb] {
        let (code, out, err) = run(&["build", &src, "-o", f.to_str().unwrap()]);
        assert_eq!(
            code,
            Some(0),
            "build -o {f:?}\nstdout:\n{out}\nstderr:\n{err}"
        );
    }
    let bytes = std::fs::read(&fa).expect("STEP written");
    assert!(bytes.starts_with(b"ISO-10303-21;"), "a STEP part file");
    assert_eq!(bytes, std::fs::read(&fb).unwrap(), "byte-deterministic");
    let text = String::from_utf8_lossy(&bytes);
    assert!(
        !text.contains("OFFSET_CURVE"),
        "no untranslatable offset curves"
    );
    let _ = std::fs::remove_dir_all(a);
    let _ = std::fs::remove_dir_all(b);
}

#[test]
fn insertion_channel_exports_step_and_stl() {
    let src = example("insertion_channel.datum");
    let dir = scratch("export");
    let out_dir = dir.join("parts");
    let (code, out, err) = run(&["export", &src, "-o", out_dir.to_str().unwrap()]);
    assert_eq!(code, Some(0), "export\nstdout:\n{out}\nstderr:\n{err}");
    let step = std::fs::read(out_dir.join("carved.step")).expect("carved.step");
    assert!(step.starts_with(b"ISO-10303-21;"));
    let stl = std::fs::read(out_dir.join("carved.stl")).expect("carved.stl");
    assert!(!stl.is_empty());
    let _ = std::fs::remove_dir_all(dir);
}
