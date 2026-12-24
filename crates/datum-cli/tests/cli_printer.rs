//! CLI tests for the PRINTER CALIBRATION a command builds with (LANGUAGE.md §11.4): the
//! nearest `datum-printer.toml` walking up from the design, its default printer from
//! `--printer` over datum.toml's `[printer] default` over the only printer, a part's own
//! `fdm { printer: … }` over all of them.

use std::path::{Path, PathBuf};
use std::process::Command;

/// A process-unique scratch REPOSITORY (`.git` at its root, so no walk leaves it).
fn scratch(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let d = std::env::temp_dir().join(format!(
        "datum_cli_printer_{stem}_{}_{n}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(d.join(".git")).expect("scratch repo");
    d
}

fn write(dir: &Path, rel: &str, text: &str) {
    let p = dir.join(rel);
    std::fs::create_dir_all(p.parent().expect("a parent")).expect("dirs");
    std::fs::write(p, text).expect("write");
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

/// Two printers; each measured M8 holes only, so a printed M10 hole names the printer that
/// prints it (`W0711`).
const PRINTERS: &str = "[printer.alt]\n[[printer.alt.thread]]\nsize = \"M8\"\n\
                        hole = { standing = \"0.05mm\" }\n\n[printer.neu]\n\
                        [[printer.neu.thread]]\nsize = \"M8\"\nhole = { standing = \"-0.05mm\" }\n";

/// A nut block with a printed M10 hole; `assign` is spliced into `main`.
fn nut(assign: &str) -> String {
    format!(
        "fn main() {{\n    process fdm;\n    let n = cut(box(20mm, 20mm, 12mm), \
         move(printed_thread_hole(10mm, 1.5mm, 14mm), 10mm, 10mm, -1mm));\n{assign}    emit n;\n}}\n"
    )
}

// Value: protects=every compiling command builds with the design's printer calibration: the
// nearest datum-printer.toml walking up, the project default, `--printer` over it, the
// source's `fdm { printer: … }` over both; a `--printer` the file lacks is exit 2 and a broken
// file rejects the design with a caret into the file; fails_when=a command compiles
// uncalibrated, the flag overrides the source, or a bad flag / file is silent; why_new=the
// owner's A+B+C decision; seam=CLI compile_input → calibration::discover::load →
// pipeline::compile_path_up_to_calibrated; no_claim=the per-part evaluation (core tests).
#[test]
fn the_commands_build_with_the_design_s_printer() {
    let dir = scratch("check");
    write(&dir, "datum-printer.toml", PRINTERS);
    write(&dir, "datum.toml", "[printer]\ndefault = \"neu\"\n");
    write(&dir, "parts/nut.datum", &nut(""));
    let (code, out, err) = run(&dir, &["check", "parts/nut.datum"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(
        err.contains("not in the calibration of printer `neu`"),
        "{err}"
    );
    let (code, out, err) = run(&dir, &["check", "parts/nut.datum", "--printer", "alt"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(
        err.contains("not in the calibration of printer `alt`"),
        "{err}"
    );
    // the source's printer wins over the flag
    write(
        &dir,
        "parts/fixed.datum",
        &nut("    n.process = fdm { printer: alt };\n"),
    );
    let (code, out, err) = run(&dir, &["check", "parts/fixed.datum", "--printer", "neu"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(
        err.contains("not in the calibration of printer `alt`"),
        "{err}"
    );
    // a printer the file does not hold: a usage error
    let (code, _, err) = run(&dir, &["check", "parts/nut.datum", "--printer", "prusa"]);
    assert_eq!(code, Some(2), "{err}");
    assert!(
        err.contains("has no printer `prusa` (it has `alt`, `neu`)"),
        "{err}"
    );
    // a broken file rejects the design, the caret in the file
    write(&dir, "datum-printer.toml", "[printer.neu]\nnmae = \"x\"\n");
    let (code, _, err) = run(&dir, &["check", "parts/nut.datum"]);
    assert_eq!(code, Some(1), "{err}");
    assert!(
        err.contains("[E0711]") && err.contains("datum-printer.toml:2:1"),
        "{err}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=`datum configure` evaluates the part function with the calibration (a
// printer the file lacks is the build's E0713, a known one builds), and a `--printer` the file lacks
// is a usage error (exit 2) that names the printers it has; fails_when=configure
// evaluates uncalibrated and accepts what the build refuses, or takes the default printer for one that
// is not there; why_new=configure takes the calibration; seam=CLI run_configure → eval::evaluate_for_configure_calibrated;
// no_claim=the GUI window.
#[test]
fn configure_builds_with_the_calibration() {
    let dir = scratch("configure");
    write(&dir, "datum-printer.toml", PRINTERS);
    let part = |printer: &str| {
        format!(
            "fn main() {{\n    process fdm;\n    emit nut(20mm);\n}}\nfn nut(w: Length = 20mm) -> \
             Solid {{\n    let n = cut(box(w, w, 12mm), move(printed_thread_hole(8mm, 1.25mm, \
             14mm), w / 2, w / 2, -1mm));\n    n.process = fdm {{ printer: {printer} }};\n    \
             return n;\n}}\n"
        )
    };
    write(&dir, "a/nut.datum", &part("prusa"));
    let (code, out, err) = run(
        &dir,
        &["configure", "a/nut.datum", "--headless", "-o", "a/w.datum"],
    );
    assert_eq!(code, Some(1), "{out}\n{err}");
    assert!(err.contains("[E0713]"), "{err}");
    write(&dir, "b/nut.datum", &part("alt"));
    let (code, out, err) = run(
        &dir,
        &["configure", "b/nut.datum", "--headless", "-o", "b/w.datum"],
    );
    assert_eq!(code, Some(0), "{out}\n{err}");
    let gone = "--printer prusa configure b/nut.datum --headless -o c.datum";
    let gone: Vec<&str> = gone.split(' ').collect();
    let (code, out, err) = run(&dir, &gone);
    assert_eq!(code, Some(2), "{out}\n{err}");
    assert!(
        err.contains("has no printer `prusa` (it has `alt`, `neu`)"),
        "{err}"
    );
    assert!(!dir.join("c.datum").exists());
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=`datum optimize` recompiles every probe with the calibration (a part on a
// printer of the file is feasible, as `datum build` builds it); fails_when=optimize compiles
// uncalibrated and every probe of such a part is E0713; why_new=review of PR #36 found
// optimize was the one command left uncalibrated; seam=CLI run_optimize →
// pipeline::CompileInput::CalibratedPath; no_claim=the optimum itself (optimize tests).
#[test]
fn optimize_builds_with_the_calibration() {
    let dir = scratch("optimize");
    write(&dir, "datum-printer.toml", PRINTERS);
    write(
        &dir,
        "nut.datum",
        "fn main() {\n    process fdm;\n    emit nut(20mm);\n}\nfn nut(w: Length = 20mm) -> \
         Solid {\n    let n = cut(box(w, w, 12mm), move(printed_thread_hole(8mm, 1.25mm, \
         14mm), w / 2, w / 2, -1mm));\n    n.process = fdm { printer: alt };\n    \
         return n;\n}\n",
    );
    let (code, out, err) = run(
        &dir,
        &[
            "optimize",
            "nut.datum",
            "--var",
            "w",
            "--range",
            "16..30",
            "--minimize",
            "param",
        ],
    );
    assert!(!err.contains("[E0713]"), "{out}\n{err}");
    assert_eq!(code, Some(0), "{out}\n{err}");
    let _ = std::fs::remove_dir_all(&dir);
}
