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

// Value: protects=`datum calibrate record` turns the best pair's marks into the clearances of
// the coupon's OWN ladder and records them into a printer of the project's datum-printer.toml
// (created beside datum.toml), changing only what was measured; the printer is `--printer`,
// else datum.toml's default, else the only one — and a design below then builds with it;
// marks the coupon lacks, several printers and none named, are refused (exit 2, the file
// unchanged); fails_when=the marks map through another ladder, a record wipes other values,
// the file lands where no design finds it, or an ambiguous printer is guessed; why_new=the
// command is new; seam=CLI → coupon::fit_from_marks → ThreadCalibration::record →
// calibration::write; no_claim=the physical fit (the printer decides).
#[test]
fn a_coupon_s_best_pair_is_recorded_into_the_project_s_printer() {
    let dir = scratch("record");
    std::fs::create_dir_all(dir.join(".git")).unwrap();
    std::fs::write(dir.join("datum.toml"), "[project]\nname = \"p\"\n").unwrap();
    std::fs::create_dir_all(dir.join("cal")).unwrap();
    let (code, out, err) = run(
        &dir.join("cal"),
        &["calibrate", "coupon", "-o", "coupon.datum", "--size", "M6"],
    );
    assert_eq!(code, Some(0), "{out}\n{err}");
    let record = |args: &[&str]| {
        let mut all = vec!["calibrate", "record", "--coupon", "cal/coupon.datum"];
        all.extend_from_slice(args);
        run(&dir, &all)
    };
    // the owner's M6 result: 1 groove each, the tightest step
    let (code, out, err) = record(&[
        "--size",
        "M6",
        "--screw",
        "1",
        "--nut-standing",
        "1",
        "--nut-lying",
        "1",
        "--printer",
        "neu",
        "--name",
        "Neuer Drucker",
        "--date",
        "2026-12-08",
    ]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(
        out.contains(
            "recorded M6 x 1 into printer `neu` (new) of `datum-printer.toml` (basis pretuned):"
        ) && out.contains("  screw standing: -0.1mm (new)")
            && out.contains("  hole lying: -0.1mm (new)"),
        "{out}"
    );
    assert!(
        err.contains("note: the best of the M6 x 1 screws is the tightest on the coupon"),
        "{err}"
    );
    let file = dir.join("datum-printer.toml");
    let text = std::fs::read_to_string(&file).expect("written beside datum.toml");
    assert!(
        text.contains(
            "[printer.neu]\nname = \"Neuer Drucker\"\n\n[[printer.neu.thread]]\nsize = \"M6 x 1\"\n\
             screw = { standing = \"-0.1mm\" }\nhole = { standing = \"-0.1mm\", lying = \"-0.1mm\" }\n\
             measured_on = \"2026-12-08\"\nnote = \"best pair on the coupon: screw 1 groove, nut \
             standing 1 groove, nut lying 1 groove\"\n"
        ),
        "{text}"
    );
    // a re-measured lying nut: only that value changes, into the file's only printer
    let (code, out, err) = record(&["--size", "M6", "--nut-lying", "2", "--date", "2026-12-09"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(
        out.contains("  hole lying: -0.05mm (was -0.1mm)") && !out.contains("screw"),
        "{out}"
    );
    let text = std::fs::read_to_string(&file).unwrap();
    assert!(
        text.contains("screw = { standing = \"-0.1mm\" }\nhole = { standing = \"-0.1mm\", lying = \"-0.05mm\" }"),
        "{text}"
    );
    // a design below builds with it: its M6 hole is calibrated (no W0711), an M8 is not
    std::fs::create_dir_all(dir.join("parts")).unwrap();
    std::fs::write(
        dir.join("parts/nut.datum"),
        "fn main() {\n    process fdm;\n    let n = cut(box(20mm, 20mm, 12mm), \
         move(printed_thread_hole(6mm, 1mm, 14mm), 6mm, 10mm, -1mm));\n    let m = cut(n, \
         move(printed_thread_hole(8mm, 1.25mm, 14mm), 14mm, 10mm, -1mm));\n    emit m;\n}\n",
    )
    .unwrap();
    let (code, out, err) = run(&dir, &["check", "parts/nut.datum"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(
        err.contains("M8 x 1.25 hole is not in the calibration of printer `neu`")
            && !err.contains("M6 x 1 hole is not"),
        "{err}"
    );
    // a second printer: then a record must say which one — or datum.toml's default does
    let (code, out, err) = record(&["--size", "M6", "--nut-standing", "3", "--printer", "alt"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    let before = std::fs::read_to_string(&file).unwrap();
    let (code, _, err) = record(&["--size", "M6", "--nut-standing", "2"]);
    assert_eq!(code, Some(2), "{err}");
    assert!(
        err.contains("which printer measured this coupon?") && err.contains("`alt`, `neu`"),
        "{err}"
    );
    std::fs::write(
        dir.join("datum.toml"),
        "[project]\nname = \"p\"\n\n[printer]\ndefault = \"alt\"\n",
    )
    .unwrap();
    let (code, out, err) = record(&["--size", "M6", "--nut-standing", "2"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(out.contains("into printer `alt` of"), "{out}");
    // marks the coupon does not have, a size it does not hold: refused, the file unchanged
    let before_bad = std::fs::read_to_string(&file).unwrap();
    assert_ne!(before, before_bad);
    for args in [
        &["--size", "M6", "--screw", "4"][..],
        &["--size", "M8", "--screw", "1"][..],
        &["--size", "M6"][..],
        &["--size", "M6", "--screw", "1", "--date", "9.12.2026"][..],
        &["--size", "M6", "--screw", "1", "--printer", "neuer drucker"][..],
    ] {
        let (code, _, err) = record(args);
        assert_eq!(code, Some(2), "{args:?}: {err}");
        assert!(err.starts_with("error: "), "{args:?}: {err}");
    }
    assert_eq!(std::fs::read_to_string(&file).unwrap(), before_bad);
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=the ISO BASIS end to end: a coupon defaults to the basis of the project's
// default printer (`--basis` overrides it), its pieces call the ISO builders with their own
// clearances and record `basis=iso`; recording it into an ISO printer works, into a printer
// of the other basis is refused (exit 2, the file unchanged), a new printer takes the
// coupon's basis; a design below builds its plain calls on the ISO basis; fails_when=the
// default ignores the printer, a mismatched coupon is recorded (its values would change
// another thread), or the new printer is written without `basis = "iso"`; why_new=the basis
// is new; seam=CLI → coupon::generate_of / coupon_basis → calibration::write; no_claim=the
// physical fit.
#[test]
fn an_iso_coupon_is_recorded_only_into_an_iso_printer() {
    let dir = scratch("iso");
    std::fs::create_dir_all(dir.join(".git")).unwrap();
    std::fs::write(
        dir.join("datum.toml"),
        "[project]\nname = \"p\"\n\n[printer]\ndefault = \"neu\"\n",
    )
    .unwrap();
    std::fs::write(
        dir.join("datum-printer.toml"),
        "[printer.neu]\nbasis = \"iso\"\n\n[printer.alt]\n\n[[printer.alt.thread]]\n\
         size = \"M6 x 1\"\nhole = { standing = \"-0.1mm\" }\n",
    )
    .unwrap();
    // the default printer `neu` is on the ISO basis: so is the coupon (center +0.05 mm)
    let (code, out, err) = run(
        &dir,
        &[
            "calibrate",
            "coupon",
            "-o",
            "iso.datum",
            "--size",
            "M6",
            "--steps",
            "3",
        ],
    );
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(out.contains("(basis iso)"), "{out}");
    let text = std::fs::read_to_string(dir.join("iso.datum")).unwrap();
    assert!(
        text.contains("// datum-coupon M6x1 screw standing basis=iso 1=0mm 2=0.05mm 3=0.1mm"),
        "{text}"
    );
    assert!(text.contains("printed_thread_iso(d, p, len, c)"), "{text}");
    let (code, out, err) = run(&dir, &["check", "iso.datum"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    // `--basis` overrides it; a bad word is refused
    let (code, out, err) = run(
        &dir,
        &[
            "calibrate",
            "coupon",
            "-o",
            "pre.datum",
            "--size",
            "M6",
            "--basis",
            "pretuned",
        ],
    );
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(std::fs::read_to_string(dir.join("pre.datum"))
        .unwrap()
        .contains("basis=pretuned"));
    let (code, _, err) = run(
        &dir,
        &[
            "calibrate",
            "coupon",
            "-o",
            "x.datum",
            "--size",
            "M6",
            "--basis",
            "metric",
        ],
    );
    assert_eq!(code, Some(2), "{err}");
    assert!(err.contains("--basis: `metric` is no basis"), "{err}");
    // recorded into the ISO printer
    let record = |coupon: &str, printer: &str| {
        run(
            &dir,
            &[
                "calibrate",
                "record",
                "--coupon",
                coupon,
                "--size",
                "M6",
                "--screw",
                "2",
                "--nut-standing",
                "2",
                "--printer",
                printer,
                "--date",
                "2026-12-15",
            ],
        )
    };
    let (code, out, err) = record("iso.datum", "neu");
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(
        out.contains("(basis iso)") && out.contains("screw standing: 0.05mm (new)"),
        "{out}"
    );
    // … not into the pretuned one, nor a pretuned coupon into the ISO one
    let file = dir.join("datum-printer.toml");
    let before = std::fs::read_to_string(&file).unwrap();
    for (coupon, printer) in [("iso.datum", "alt"), ("pre.datum", "neu")] {
        let (code, out, err) = record(coupon, printer);
        assert_eq!(code, Some(2), "{coupon} → {printer}: {out}\n{err}");
        assert!(
            err.contains("a value is only meaningful against its own basis")
                && err.contains(&format!("printer `{printer}`")),
            "{err}"
        );
    }
    assert_eq!(std::fs::read_to_string(&file).unwrap(), before);
    // a new printer takes the coupon's basis
    let (code, out, err) = record("iso.datum", "drei");
    assert_eq!(code, Some(0), "{out}\n{err}");
    let text = std::fs::read_to_string(&file).unwrap();
    assert!(text.contains("[printer.drei]\nbasis = \"iso\"\n"), "{text}");
    assert!(text.contains("[printer.neu]\nbasis = \"iso\"\n"), "{text}");
    // a design below: its plain M6 screw is built on the ISO basis (+0.05 mm, accepted —
    // the pretuned M6 screw would not engage at +0.05 mm)
    std::fs::write(
        dir.join("screw.datum"),
        "fn main() {\n    process fdm;\n    emit printed_thread(6mm, 1mm, 10mm);\n}\n",
    )
    .unwrap();
    let (code, out, err) = run(&dir, &["check", "screw.datum"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    let _ = std::fs::remove_dir_all(&dir);
}
