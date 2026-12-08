//! CLI tests for `datum calibrate` (LANGUAGE.md §11.4): the thread coupon is written as a
//! design `datum check` accepts and `datum build` prints; a file that is not a coupon is never
//! overwritten. The build needs the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

/// A process-unique scratch directory, created empty.
fn scratch(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let d = std::env::temp_dir().join(format!(
        "datum_cli_calibrate_{stem}_{}_{n}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("scratch dir");
    d
}

/// Run `datum <args...>` in `dir`: (exit code, stdout, stderr).
fn run(dir: &Path, args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", "off")
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

// Value: protects=`datum calibrate coupon` writes a coupon `datum check` accepts and `datum
// build` turns into a printable plate (every mark and chamfer a valid boolean, no two pieces
// touching), prints the legend and the skipped steps, and rewrites only its own coupon;
// fails_when=the generated source does not compile or build, a foreign file is overwritten, or
// a bad size / ladder is not refused with exit 2; why_new=the command is new; seam=CLI →
// calibration::coupon; no_claim=that the pieces fit (the printer decides).
#[test]
fn the_coupon_is_written_checked_and_built() {
    let dir = scratch("coupon");
    let coupon = [
        "calibrate",
        "coupon",
        "-o",
        "coupon.datum",
        "--size",
        "M6",
        "--steps",
        "3",
    ];
    let (code, out, err) = run(&dir, &coupon);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(
        out.contains("wrote `coupon.datum`: 8 pieces of M6 x 1"),
        "{out}"
    );
    assert!(
        out.contains("screw standing    -0.05mm      0mm        —"),
        "{out}"
    );
    assert!(
        err.contains("note: left out M6 x 1 screw standing with 3 grooves (0.05mm)"),
        "{err}"
    );
    let text = std::fs::read_to_string(dir.join("coupon.datum")).unwrap();
    assert!(text.starts_with("// datum calibrate coupon"), "{text}");
    let (code, out, err) = run(&dir, &["check", "coupon.datum"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    // the plate builds, and no two pieces touch (the coupon's interference obligation)
    let (code, out, err) = run(&dir, &["build", "coupon.datum", "-o", "coupon.stl"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(dir.join("coupon.stl").is_file());
    // its own coupon is rewritten (byte-identical for the same request)
    let (code, ..) = run(&dir, &coupon);
    assert_eq!(code, Some(0));
    assert_eq!(
        std::fs::read_to_string(dir.join("coupon.datum")).unwrap(),
        text
    );
    // a design that is no coupon is never overwritten
    std::fs::write(dir.join("mine.datum"), "fn main() {}\n").unwrap();
    let (code, _, err) = run(
        &dir,
        &["calibrate", "coupon", "-o", "mine.datum", "--size", "M6"],
    );
    assert_eq!(code, Some(2), "{err}");
    assert!(err.contains("is not a coupon datum wrote"), "{err}");
    assert_eq!(
        std::fs::read_to_string(dir.join("mine.datum")).unwrap(),
        "fn main() {}\n"
    );
    for args in [
        &["calibrate", "coupon", "-o", "c.datum", "--size", "M4"][..],
        &["calibrate", "coupon", "-o", "c.datum", "--size", "6mm"][..],
        &[
            "calibrate",
            "coupon",
            "-o",
            "c.datum",
            "--size",
            "M6",
            "--steps",
            "4",
        ][..],
        &[
            "calibrate",
            "coupon",
            "-o",
            "c.datum",
            "--size",
            "M6",
            "--step",
            "0.05",
        ][..],
        &["calibrate", "coupon", "-o", "c.stl", "--size", "M6"][..],
    ] {
        let (code, _, err) = run(&dir, args);
        assert_eq!(code, Some(2), "{args:?}: {err}");
        assert!(err.starts_with("error: "), "{args:?}: {err}");
    }
    assert!(!dir.join("c.datum").exists());
    // a ladder centred on a tighter clearance (a negative value is a value, not a flag)
    let (code, out, err) = run(
        &dir,
        &[
            "calibrate",
            "coupon",
            "-o",
            "tight.datum",
            "--size",
            "M6",
            "--center",
            "-0.1mm",
        ],
    );
    assert_eq!(
        code,
        Some(0),
        "{out}
{err}"
    );
    assert!(
        out.contains("screw standing     -0.2mm  -0.15mm   -0.1mm  -0.05mm      0mm"),
        "{out}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}
