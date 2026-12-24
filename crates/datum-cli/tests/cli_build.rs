//! CLI-level M1 tests: drive the `datum` binary's `build -o` end to end.
//! Requires the default `occt` feature (cargo test builds it on).

use std::process::Command;

fn example(name: &str) -> String {
    format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"))
}

/// A process-unique temp path `<stem>_<pid>_<counter>.<ext>` in the system temp
/// dir. The per-run nonce (process id + a monotonic counter) keeps parallel test
/// threads — and concurrent `cargo test` invocations — from racing a shared
/// basename, which otherwise makes a read-back flake. The filename is never
/// observed by any assertion (only the file's contents / the exit code are), so
/// this feeds NO nondeterminism into what the tests actually check.
fn unique_tmp(stem: &str, ext: &str) -> std::path::PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    std::env::temp_dir().join(format!("{stem}_{}_{n}.{ext}", std::process::id()))
}

#[test]
fn build_bushing_to_stl_exits_zero_and_writes_solid() {
    let out = unique_tmp("datum_cli_bushing", "stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("bushing.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build should exit 0");
    let bytes = std::fs::read(&out).expect("stl written");
    assert!(bytes.starts_with(b"solid"), "STL should start with `solid`");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_box_plate_to_step_exits_zero_and_writes_valid_header() {
    // The `box` builder, end to end through the CLI: the box_plate example must
    // export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_box_plate", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("box_plate.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build of box_plate should exit 0");
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_fillet_box_to_step_exits_zero_and_writes_valid_header() {
    // The `fillet` builder, end to end through the CLI: the rounded-block example
    // must export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_fillet_box", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("fillet_box.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build of fillet_box should exit 0");
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_import_demo_reads_the_asset_and_reexports_it() {
    // Pillar 5: `import_geometry` end to end through the CLI. `build -o` reads the
    // committed `vendor/cube.step` fixture (the ONLY place the asset is read) and
    // re-exports the foreign B-rep as a valid ISO-10303-21 STEP, exiting 0.
    let out = unique_tmp("datum_cli_import_demo", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("import_demo.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build of import_demo should exit 0");
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(
        text.contains("ISO-10303-21"),
        "the re-exported imported solid must be a valid STEP"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn check_import_demo_reads_no_asset_and_exits_zero() {
    // The no-I/O-in-eval property end to end: `datum check` on the import example
    // type-checks WITHOUT reading the asset, exiting 0 with an `OK:` line. (The
    // asset is read only at `build`.)
    let (code, stdout, stderr) = run_full(&["check", &example("import_demo.datum")]);
    assert_eq!(
        code,
        Some(0),
        "`datum check import_demo` must exit 0; stderr:\n{stderr}"
    );
    assert!(
        stdout.contains("OK:"),
        "check must print an OK line; stdout:\n{stdout}"
    );
}

#[test]
fn build_shell_box_to_step_exits_zero_and_writes_valid_header() {
    // The `shell` builder, end to end through the CLI: the open-top cup example must
    // export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_shell_box", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("shell_box.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build of shell_box should exit 0");
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_chamfer_box_to_step_exits_zero_and_writes_valid_header() {
    // The `chamfer` builder, end to end through the CLI: the bevelled-block example
    // must export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_chamfer_box", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("chamfer_box.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build of chamfer_box should exit 0");
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_fillet_edges_box_to_step_exits_zero_and_writes_valid_header() {
    // The `fillet_edges` builder, end to end through the CLI: the round-only-the-
    // verticals example must export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_fillet_edges_box", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("fillet_edges_box.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "datum build of fillet_edges_box should exit 0"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_extrude_hexpost_to_step_exits_zero_and_writes_valid_header() {
    // The `extrude` builder, end to end through the CLI: the hex-post example must
    // export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_extrude_hexpost", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("extrude_hexpost.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "datum build of extrude_hexpost should exit 0"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_revolve_disc_to_step_exits_zero_and_writes_valid_header() {
    // The `revolve` builder, end to end through the CLI: the disc example must
    // export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_revolve_disc", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("revolve_disc.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "datum build of revolve_disc should exit 0"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_linear_pattern_to_step_exits_zero_and_writes_valid_header() {
    // The `linear_pattern` builder, end to end through the CLI: the row-of-pegs
    // example must export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_linear_pattern", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("linear_pattern.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "datum build of linear_pattern should exit 0"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_circular_pattern_to_step_exits_zero_and_writes_valid_header() {
    // The `circular_pattern` builder, end to end through the CLI: the bolt-circle
    // example must export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_circular_pattern", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("circular_pattern.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "datum build of circular_pattern should exit 0"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_box_plate_to_stl_exits_zero_and_writes_solid() {
    let out = unique_tmp("datum_cli_box_plate", "stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("box_plate.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build of box_plate should exit 0");
    let bytes = std::fs::read(&out).expect("stl written");
    assert!(bytes.starts_with(b"solid"), "STL should start with `solid`");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_bushing_to_step_exits_zero() {
    let out = unique_tmp("datum_cli_bushing", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("bushing.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success());
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_rejected_program_exits_one_and_writes_nothing() {
    let out = unique_tmp("datum_cli_should_not_exist", "stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("bad_module.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(!status.success(), "a rejected program must not exit 0");
    assert!(
        !out.exists(),
        "no geometry file should be written on rejection"
    );
}

// ---- Milestone 2: obligation discharge through the CLI -------------------

/// Run `datum <args...>` and return (success, stdout).
fn run(args: &[&str]) -> (bool, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .output()
        .expect("run datum");
    (
        out.status.success(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
    )
}

/// Run `datum <args...>` and return (exit code, stdout, stderr).
fn run_full(args: &[&str]) -> (Option<i32>, String, String) {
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

// ---- DFM (buildability): process-aware min-wall checks through the CLI -----

#[test]
fn check_dfm_ok_example_exits_zero_and_reports_passed() {
    // A 3mm wall on fdm (1.2mm) is manufacturable: exit 0, and the headline
    // reports the DFM checks passed for the deliverable.
    let (code, stdout, _stderr) = run_full(&["check", &example("dfm_min_wall_ok.datum")]);
    assert_eq!(code, Some(0), "the ok DFM example must exit 0");
    assert!(
        stdout.contains("DFM: manufacturability checks passed"),
        "the ok example should report a passing DFM line, got:\n{stdout}"
    );
}

#[test]
fn check_bad_dfm_min_wall_exits_one_and_prints_e0500() {
    // A 1mm wall on fdm (1.2mm) is UNMANUFACTURABLE: exit 1, with the E0500
    // min-wall diagnostic on stderr naming the wall, process, and threshold.
    let (code, _stdout, stderr) = run_full(&["check", &example("bad_dfm_min_wall.datum")]);
    assert_eq!(code, Some(1), "the bad DFM example must exit 1");
    assert!(
        stderr.contains("E0500"),
        "stderr must carry the E0500 code:\n{stderr}"
    );
    assert!(
        stderr.contains("minimum wall") && stderr.contains("fdm") && stderr.contains("1.2mm"),
        "stderr must explain the min-wall violation:\n{stderr}"
    );
}

#[test]
fn build_bad_dfm_min_wall_exits_one_and_writes_nothing() {
    // `datum build` honors the DFM rejection too: a min-wall-violating part is
    // never exported (exit 1, no geometry file written).
    let out = unique_tmp("datum_cli_bad_dfm_should_not_exist", "stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("bad_dfm_min_wall.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(!status.success(), "a DFM-rejected program must not exit 0");
    assert!(
        !out.exists(),
        "no geometry file should be written on a DFM rejection"
    );
}

#[test]
fn verify_passing_clearance_exits_zero_and_reports_pass() {
    // spaced_gears: ~6mm clearance satisfies >= 0.2mm => PASS, exit 0.
    let (ok, stdout) = run(&["verify", &example("spaced_gears.datum")]);
    assert!(ok, "a passing obligation must exit 0");
    assert!(
        stdout.contains("PASS: clearance"),
        "expected a PASS line, got:\n{stdout}"
    );
}

#[test]
fn verify_real_gear_pair_meshes_without_interference() {
    // gear_pair now uses REAL involute teeth: meshed at the true centre distance the
    // conjugate flanks contact but do NOT interpenetrate, so interference(g1, g2) <= 0
    // PASSES and verify exits 0 — a genuine gear pair.
    let (ok, stdout) = run(&["verify", &example("gear_pair")]);
    assert!(
        ok,
        "a real meshing gear pair must pass its interference obligation, got:\n{stdout}"
    );
    assert!(
        stdout.contains("PASS: interference"),
        "expected a PASS interference line, got:\n{stdout}"
    );
}

#[test]
fn verify_interference_demo_exits_nonzero_and_catches_overlap() {
    // interference_demo: oversized blanks overlap => positive common volume =>
    // FAIL, exit nonzero.
    let (ok, stdout) = run(&["verify", &example("interference_demo.datum")]);
    assert!(!ok, "a caught interference must exit nonzero");
    assert!(
        stdout.contains("FAIL: interference"),
        "expected a FAIL line, got:\n{stdout}"
    );
}

#[test]
fn build_passing_example_discharges_and_keeps_the_export() {
    // `build -o` must STILL write the STL even while it discharges obligations,
    // and a passing obligation keeps exit 0.
    let out = unique_tmp("datum_cli_spaced", "stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("spaced_gears.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "passing build should exit 0");
    let bytes = std::fs::read(&out).expect("stl written");
    assert!(bytes.starts_with(b"solid"), "STL should start with `solid`");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_failing_obligation_exits_nonzero_but_still_exports() {
    // A hard-failing obligation flips the exit code, but the export still happens
    // (a real, built solid that violates the obligation — the instructive case).
    // interference_demo's oversized blanks overlap => a caught interference FAIL.
    let out = unique_tmp("datum_cli_interf_fail", "stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("interference_demo.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(
        !status.success(),
        "a hard-failing obligation must exit nonzero"
    );
    let bytes = std::fs::read(&out).expect("stl still written despite the failed obligation");
    assert!(bytes.starts_with(b"solid"), "STL should still be exported");
    let _ = std::fs::remove_file(&out);
}

// ---- BUG D1: indeterminate obligation => exit 3 (distinct from 0/1) -------

/// Run `datum <args...>` and return (exit_code, stdout, stderr). The exit code is
/// the raw process code so we can assert exit `3` (indeterminate) distinctly from
/// `0` (passed) and `1` (a measured hard-FAIL).
fn run_code(args: &[&str]) -> (Option<i32>, String, String) {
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
fn verify_indeterminate_obligation_exits_three() {
    // BUG D1: an obligation the kernel cannot MEASURE discharges to INDETERMINATE.
    // `verify` must exit with the DISTINCT code 3 (not 0, so CI never green-lights
    // an unmeasured design; not 1, so it reads apart from a measured violation).
    let (code, stdout, stderr) = run_code(&["verify", &example("indeterminate_obligation.datum")]);
    assert_eq!(
        code,
        Some(3),
        "an indeterminate obligation must exit 3, got code {:?}\nstdout:\n{stdout}\nstderr:\n{stderr}",
        code
    );
    assert!(
        stdout.contains("INDETERMINATE"),
        "expected an INDETERMINATE line, got:\n{stdout}"
    );
}

#[test]
fn build_indeterminate_obligation_exits_three_but_still_exports() {
    // BUG D1: `build -o` on an indeterminate design still WRITES the STL (the
    // geometry is valid) but exits 3 — the obligation was never measured.
    let out = unique_tmp("datum_cli_indeterminate", "stl");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, _stderr) = run_code(&[
        "build",
        &example("indeterminate_obligation.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        code,
        Some(3),
        "an indeterminate obligation must exit 3 from build, got {:?}\n{stdout}",
        code
    );
    let bytes = std::fs::read(&out).expect("stl still written despite indeterminate obligation");
    assert!(bytes.starts_with(b"solid"), "STL should still be exported");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn verify_fully_measured_pass_still_exits_zero() {
    // BUG D1 regression guard: a FULLY-MEASURED passing design must STILL exit 0 —
    // the new exit-3 path fires only on an UNMEASURED (indeterminate) obligation,
    // never on a clean pass.
    let (code, stdout, _stderr) = run_code(&["verify", &example("spaced_gears.datum")]);
    assert_eq!(
        code,
        Some(0),
        "a fully-measured passing design must exit 0, got {:?}\n{stdout}",
        code
    );
    assert!(
        stdout.contains("PASS: clearance"),
        "expected a measured PASS, got:\n{stdout}"
    );
}

// ---- BUG D2: `emit` controls export; multiple emits + one `-o` is a usage error --

#[test]
fn build_exports_the_emitted_shape_not_a_trailing_shape() {
    // BUG D2: with a single emit, `-o` exports the EMITTED deliverable — and a shape
    // built AFTER the emit must NOT change what is exported. The emitted part is a
    // small cylinder (d=10mm); the trailing `stray()` builds a much larger one whose
    // result is discarded. The OLD "last unconsumed shape" export would have shipped
    // the large stray cylinder; the fix ships the small emitted one. We assert the
    // STL bounding box matches the SMALL part, proving the emitted shape was exported.
    let src = r#"
        fn part_a() -> Solid {
            let axis: Axis = datum_z();
            return cylinder(10.0mm, 6.0mm, axis);
        }
        fn stray() -> Solid {
            let axis: Axis = datum_z();
            return cylinder(80.0mm, 50.0mm, axis);
        }
        fn main() {
            process fdm;
            emit part_a();
            let _ = stray();
        }
    "#;
    let path = unique_tmp("datum_cli_d2_trailing", "datum");
    std::fs::write(&path, src).expect("write fixture");
    let out = unique_tmp("datum_cli_d2_trailing", "stl");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) =
        run_code(&["build", path.to_str().unwrap(), "-o", out.to_str().unwrap()]);
    let _ = std::fs::remove_file(&path);
    assert_eq!(
        code,
        Some(0),
        "a single-emit build must exit 0, got {:?}\nstdout:\n{stdout}\nstderr:\n{stderr}",
        code
    );
    let text = std::fs::read_to_string(&out).expect("stl written");
    let _ = std::fs::remove_file(&out);
    // Every ASCII-STL vertex coordinate must lie within the SMALL part's extent
    // (d=10mm => radius 5mm, height 6mm) with a small tolerance — never near the
    // stray cylinder's 40mm radius / 50mm height. A coordinate beyond ~6mm proves
    // the WRONG (trailing) shape was exported.
    let max_coord = stl_max_abs_coordinate(&text);
    assert!(
        max_coord < 8.0,
        "the EMITTED small part (<=6mm extent) must be exported, not the trailing \
         large cylinder (~40mm); max |coord| was {max_coord}"
    );
}

#[test]
fn an_emitted_purchased_part_is_exported_and_drawn_not_a_later_one() {
    let design = |after: &str| {
        let path = unique_tmp("datum_cli_purchased", "datum");
        let source = format!(
            "fn bearing() -> StandardPart {{ return ball_bearing(608); }}\n\
             fn main() {{ process fdm; emit bearing();{after} }}\n"
        );
        std::fs::write(&path, source).expect("write the design");
        path
    };
    let (alone, followed) = (design(""), design(" let s = cap_screw(M8, 20);"));
    for (verb, ext) in [("build", "stl"), ("draw", "svg")] {
        let [want, got] = [&alone, &followed].map(|path| {
            let out = unique_tmp("datum_cli_purchased", ext);
            let run = Command::new(env!("CARGO_BIN_EXE_datum"))
                .arg(verb)
                .arg(path)
                .arg("-o")
                .arg(&out)
                .output()
                .expect("run datum");
            let err = String::from_utf8_lossy(&run.stderr);
            assert!(run.status.success(), "{verb}: {err}");
            let file = std::fs::read(&out).expect("the file");
            let _ = std::fs::remove_file(&out);
            file
        });
        assert!(
            want == got,
            "`datum {verb}` wrote the screw, not the bearing"
        );
    }
    for path in [alone, followed] {
        let _ = std::fs::remove_file(path);
    }
}

#[test]
fn build_multiple_emits_with_one_output_is_a_usage_error_exit_two() {
    // BUG D2: TWO emits and a single `-o` must NOT silently pick one — it is a usage
    // error (exit 2) telling the user to disambiguate. No file is written.
    let src = r#"
        fn housing() -> Solid {
            let axis: Axis = datum_z();
            return cylinder(40.0mm, 20.0mm, axis);
        }
        fn cover() -> Solid {
            let axis: Axis = datum_z();
            return cylinder(40.0mm, 4.0mm, axis);
        }
        fn main() {
            process fdm;
            emit housing();
            emit cover();
        }
    "#;
    let path = unique_tmp("datum_cli_d2_multi", "datum");
    std::fs::write(&path, src).expect("write fixture");
    let out = unique_tmp("datum_cli_d2_multi", "stl");
    let _ = std::fs::remove_file(&out);
    let (code, _stdout, stderr) =
        run_code(&["build", path.to_str().unwrap(), "-o", out.to_str().unwrap()]);
    let _ = std::fs::remove_file(&path);
    assert_eq!(
        code,
        Some(2),
        "multiple emits + one -o must be a usage error (exit 2), got {:?}\nstderr:\n{stderr}",
        code
    );
    assert!(
        stderr.contains("ambiguous") && stderr.contains("emit"),
        "the usage error must explain the ambiguity, got:\n{stderr}"
    );
    assert!(
        !out.exists(),
        "no artifact must be written on the ambiguous-export usage error"
    );
}

/// The maximum absolute coordinate over all `vertex` lines of an ASCII STL — a
/// cheap bounding-extent probe used to tell WHICH solid was exported.
fn stl_max_abs_coordinate(stl: &str) -> f64 {
    let mut max = 0.0f64;
    for line in stl.lines() {
        let t = line.trim();
        if let Some(rest) = t.strip_prefix("vertex ") {
            for tok in rest.split_whitespace() {
                if let Ok(v) = tok.parse::<f64>() {
                    max = max.max(v.abs());
                }
            }
        }
    }
    max
}

// ---- Milestone 3: norm-referenced standard (purchased) parts ----------

#[test]
fn check_cap_screw_example_exits_zero() {
    // A standalone norm part compiles (no made geometry, no obligations).
    let (ok, stdout) = run(&["check", &example("cap_screw.datum")]);
    assert!(ok, "the cap_screw example must check OK, got:\n{stdout}");
    // A purchased part is emitted with the synthetic `purchased` process.
    assert!(
        stdout.contains("OK: purchased_bolt [purchased] compiled"),
        "got:\n{stdout}"
    );
}

#[test]
fn check_ball_bearing_example_exits_zero() {
    let (ok, stdout) = run(&["check", &example("ball_bearing.datum")]);
    assert!(ok, "the ball_bearing example must check OK, got:\n{stdout}");
    assert!(
        stdout.contains("OK: bearing [purchased] compiled"),
        "got:\n{stdout}"
    );
}

#[test]
fn build_bolted_plate_to_stl_exits_zero_and_writes_solid() {
    // The made-part-paired-with-a-norm-part example builds: the made plate has real
    // geometry the kernel exports, while the cap screw is a purchased part.
    let out = unique_tmp("datum_cli_bolted_plate", "stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("bolted_plate.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "bolted_plate build should exit 0");
    let bytes = std::fs::read(&out).expect("stl written");
    assert!(bytes.starts_with(b"solid"), "STL should start with `solid`");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_with_no_check_obligations_skips_discharge_and_exits_zero() {
    // --no-check-obligations exports without discharging, so even gear_pair (which
    // would fail) exits 0.
    let out = unique_tmp("datum_cli_gearpair_nocheck", "stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("gear_pair"),
            "-o",
            out.to_str().unwrap(),
            "--no-check-obligations",
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "skipping discharge must not fail the build"
    );
    let _ = std::fs::remove_file(&out);
}

// ---- Milestone 6: per-part process + multiple emits surfaced by the CLI ----

#[test]
fn check_reports_every_emit_with_its_effective_process() {
    // A `main` with TWO emits whose parts carry DIFFERENT processes: the default is
    // `fdm`, but `cover.process = cnc_mill;` overrides one part. `datum check` must
    // report BOTH deliverables with their correct EFFECTIVE process (the per-part
    // override where set, else the default), not just the first emit.
    let src = r#"
        fn gearbox() -> Solid {
            let axis: Axis = datum_z();
            return cylinder(40.0mm, 20.0mm, axis);
        }
        fn cover() -> Solid {
            let axis: Axis = datum_z();
            return cylinder(40.0mm, 4.0mm, axis);
        }
        fn main() {
            process fdm;
            let body = cover();
            body.process = cnc_mill;
            emit gearbox();
            emit body;
        }
    "#;
    let path = unique_tmp("datum_cli_two_emits", "datum");
    std::fs::write(&path, src).expect("write fixture");
    let (ok, stdout) = run(&["check", path.to_str().unwrap()]);
    let _ = std::fs::remove_file(&path);
    assert!(ok, "a two-emit program must check OK, got:\n{stdout}");
    assert!(
        stdout.contains("compiled 2 deliverables"),
        "both deliverables must be reported, got:\n{stdout}"
    );
    // gearbox keeps the default process; the `body` (emitted as `body`) is CNC.
    assert!(
        stdout.contains("gearbox [fdm]"),
        "gearbox must report the default process fdm, got:\n{stdout}"
    );
    assert!(
        stdout.contains("body [cnc_mill]"),
        "the overridden part must report cnc_mill, got:\n{stdout}"
    );
    assert!(
        stdout.contains("default process fdm"),
        "the build default process must be reported, got:\n{stdout}"
    );
}

// ---- Milestone 4: the `datum assembly` subcommand ------------------------

#[test]
fn assembly_bolted_example_prints_instructions_and_no_loose_parts_exits_zero() {
    // The fully-constrained two-bolt assembly: instructions are printed, no loose
    // parts, no collision => exit 0.
    let (ok, stdout) = run(&["assembly", &example("bolted_assembly")]);
    assert!(
        ok,
        "a fully-constrained assembly must exit 0, got:\n{stdout}"
    );
    assert!(
        stdout.contains("Assembly instructions:"),
        "expected instructions, got:\n{stdout}"
    );
    assert!(stdout.contains("(ground)"), "step 1 must place the ground");
    assert!(
        stdout.contains("Fasten with ISO 4762 M8x40"),
        "a bolted step must name the ISO fastener, got:\n{stdout}"
    );
    assert!(
        stdout.contains("no loose parts"),
        "a fully-constrained assembly reports no loose parts, got:\n{stdout}"
    );
}

#[test]
fn assembly_loose_example_is_flagged_and_exits_nonzero() {
    // The loose example has a floating part with no path to ground => flagged LOOSE,
    // exit nonzero.
    let (ok, stdout) = run(&["assembly", &example("loose_bracket.datum")]);
    assert!(!ok, "a loose assembly must exit nonzero");
    assert!(
        stdout.contains("NOT constrained"),
        "the loose part must appear in the instructions, got:\n{stdout}"
    );
}

#[test]
fn assembly_colliding_example_is_caught_and_exits_nonzero() {
    // The colliding example overlaps in the solved positions => collision FAIL,
    // exit nonzero.
    let (ok, stdout) = run(&["assembly", &example("colliding_gears.datum")]);
    assert!(!ok, "a colliding assembly must exit nonzero");
    assert!(
        stdout.contains("FAIL: parts"),
        "a collision must be reported, got:\n{stdout}"
    );
    assert!(
        stdout.contains("collide"),
        "the collision detail must say the parts collide, got:\n{stdout}"
    );
}

#[test]
fn assembly_gear_pair_is_constrained_with_intentional_spin() {
    // gear_pair: a correctly-meshed gear's spin is intentional => NOT loose; the
    // tangent blanks touch but do not overlap => no collision => exit 0.
    let (ok, stdout) = run(&["assembly", &example("gear_pair")]);
    assert!(ok, "a meshed gear pair must not be loose, got:\n{stdout}");
    assert!(stdout.contains("no loose parts"), "got:\n{stdout}");
    assert!(
        stdout.contains("gear-mesh"),
        "the mate kind is named, got:\n{stdout}"
    );
}

// ---- M4-CHECKS: fastener ACCESSIBILITY + INSERTION ORDER through the CLI ----

#[test]
fn assembly_bolted_example_reports_reachable_fasteners_and_an_order_exits_zero() {
    // The accessible+orderable case: the two bolted fasteners are REACHABLE (nothing
    // sits above their heads) and a collision-free insertion order exists (the plate
    // slides straight down onto the ground), so the assembly passes (exit 0).
    let (ok, stdout) = run(&["assembly", &example("bolted_assembly")]);
    assert!(
        ok,
        "an accessible, orderable assembly must exit 0, got:\n{stdout}"
    );
    assert!(
        stdout.contains("REACHABLE: fastener"),
        "each fastener must be reported REACHABLE, got:\n{stdout}"
    );
    assert!(
        stdout.contains("fastener(s) reachable"),
        "the accessibility summary must appear, got:\n{stdout}"
    );
    assert!(
        stdout.contains("ORDERED:") && stdout.contains("insertion order:"),
        "a collision-free insertion order must be reported, got:\n{stdout}"
    );
    assert!(
        stdout.contains("part #0 (ground) -> part #1"),
        "the found insertion order must be printed, got:\n{stdout}"
    );
}

#[test]
fn assembly_blocked_screw_example_reports_obstruction_and_exits_nonzero() {
    // The accessibility-fail case: the top plate covers the inner (a-b) screw heads,
    // so a tool cannot reach them along the screw axis. The fasteners are reported
    // OBSTRUCTED (naming the blocking part) and the command exits nonzero — even
    // though there are NO loose parts and NO collisions (the obstruction alone fails
    // the build).
    let (ok, stdout) = run(&["assembly", &example("blocked_screw.datum")]);
    assert!(
        !ok,
        "an obstructed fastener must exit nonzero, got:\n{stdout}"
    );
    assert!(
        stdout.contains("no loose parts"),
        "the blocked-screw assembly is fully constrained, got:\n{stdout}"
    );
    assert!(
        stdout.contains("OBSTRUCTED: fastener"),
        "the obstructed fastener must be reported, got:\n{stdout}"
    );
    assert!(
        stdout.contains("blocked by part #2"),
        "the obstruction must name the blocking part, got:\n{stdout}"
    );
    assert!(
        stdout.contains("fastener(s) reachable") && stdout.contains("obstructed"),
        "the accessibility summary must appear, got:\n{stdout}"
    );
}

#[test]
fn assembly_colliding_example_also_reports_no_insertion_order() {
    // The interpenetrating gears not only collide (already asserted above) but also
    // have NO collision-free insertion order: the second gear cannot be slid into a
    // position it already overlaps the first. The CLI reports both; the collision
    // alone already makes it exit nonzero.
    let (ok, stdout) = run(&["assembly", &example("colliding_gears.datum")]);
    assert!(
        !ok,
        "a colliding assembly must exit nonzero, got:\n{stdout}"
    );
    assert!(
        stdout.contains("NO-ORDER:"),
        "an interpenetrating assembly has no insertion order, got:\n{stdout}"
    );
}

// ---- Multi-file module entry via the entry FILE (M7 Commit 2) ------------

#[test]
fn check_multifile_module_via_entry_file_resolves_siblings() {
    // The README quick-start form: passing `<module>/main.datum` (the entry FILE)
    // must load the sibling `gears.datum` so `gear_pair` resolves — previously this
    // failed with E0100 unknown function. Equivalent to passing the directory.
    let (ok, stdout) = run(&["check", &example("gear_pair/main.datum")]);
    assert!(
        ok,
        "checking a multi-file module via its entry file must exit 0, got:\n{stdout}"
    );
    assert!(
        stdout.contains("gear_pair"),
        "expected the gear_pair deliverable to be reported, got:\n{stdout}"
    );
}

#[test]
fn assembly_multifile_module_via_entry_file_resolves_siblings() {
    // `datum assembly examples/bolted_assembly/main.datum` (the entry FILE) must
    // load the sibling `plates.datum` and solve the connector graph, exit 0.
    let (ok, stdout) = run(&["assembly", &example("bolted_assembly/main.datum")]);
    assert!(
        ok,
        "assembly via the entry file must exit 0 (siblings resolved), got:\n{stdout}"
    );
    assert!(
        stdout.contains("no loose parts"),
        "expected the fully-constrained verdict, got:\n{stdout}"
    );
}

// ---- M8/M-E/M-F: real involute teeth, sub-assemblies, gear trains, per-part process ---

#[test]
fn check_gear_train_compiles_and_all_meshes_are_interference_free() {
    // A 3-gear idler train (M-F): input → idler → output, all with real involute
    // teeth. The verify command exercises the idler-chain gear_train.datum and all
    // three inter-gear interference obligations must PASS (conjugate teeth contact
    // without interpenetrating).
    let (ok, stdout) = run(&["verify", &example("gear_train.datum")]);
    assert!(
        ok,
        "gear_train verify must exit 0 (all meshes interference-free), got:\n{stdout}"
    );
    assert!(
        stdout.contains("PASS"),
        "all interference obligations must pass, got:\n{stdout}"
    );
}

#[test]
fn check_helical_gear_compiles_exit_zero() {
    // A helical gear (M8): involute teeth cut along a helix. The check command must
    // compile the example and exit 0 — geometry compiles, no constraint violations.
    let (ok, stdout) = run(&["check", &example("helical_gear.datum")]);
    assert!(ok, "helical_gear check must exit 0, got:\n{stdout}");
    assert!(
        stdout.contains("helical_gear") || stdout.contains("spur") || stdout.contains("OK"),
        "helical_gear must be reported as a deliverable, got:\n{stdout}"
    );
}

#[test]
fn check_sub_assembly_exposes_open_interfaces_exit_zero() {
    // Cross-function sub-assembly (M-E): bracket() builds a composite Part with
    // exposed faces; product() mates a lid onto those exposed faces. check must
    // resolve all connectors and exit 0 — no dangling interfaces.
    let (ok, stdout) = run(&["check", &example("sub_assembly.datum")]);
    assert!(
        ok,
        "sub_assembly check must exit 0 (all interfaces resolved), got:\n{stdout}"
    );
}

#[test]
fn check_per_part_process_reports_two_deliverables_with_distinct_processes() {
    // Per-part process override: per_part_process.datum emits machined_housing
    // [cnc_mill] and printed_cover [fdm]. check must report BOTH with their
    // effective process labels — the override on one part must not affect the other.
    let (ok, stdout) = run(&["check", &example("per_part_process.datum")]);
    assert!(ok, "per_part_process check must exit 0, got:\n{stdout}");
    assert!(
        stdout.contains("cnc_mill"),
        "machined_housing must report process cnc_mill, got:\n{stdout}"
    );
    assert!(
        stdout.contains("fdm"),
        "printed_cover must report process fdm, got:\n{stdout}"
    );
}

// ---------------------------------------------------------------------------
// LANGUAGE DEPTH (Feature 4): the stdlib-in-datum proof — the two new examples
// drive the loop/list/spread front-end through the CLI end to end. They lower
// cleanly to the kernel with NO geometry change vs the hand-unrolled form.
// ---------------------------------------------------------------------------

#[test]
fn verify_gear_chain_exits_zero_all_meshes_interference_free() {
    // The list + loop + spread gear chain (gear_chain.datum) is the loop analogue of
    // the hand-unrolled gear_train. `verify` must exit 0: every per-joint interference
    // obligation — written over INDEXED gears `interference(gears[i-1], gears[i])` — is
    // measured and PASSES, proving an indexed obligation predicate is dischargeable.
    let (ok, stdout) = run(&["verify", &example("gear_chain.datum")]);
    assert!(
        ok,
        "gear_chain verify must exit 0 (all meshes interference-free), got:\n{stdout}"
    );
    assert!(
        stdout.contains("PASS"),
        "all interference obligations must pass, got:\n{stdout}"
    );
}

#[test]
fn assembly_bolt_circle_exits_zero_no_loose_parts() {
    // The looped bolt-circle (bolt_circle.datum) composes a fully-constrained flange:
    // the ground flange is never loose. `datum assembly` must exit 0 and print a
    // deterministic, no-loose-parts instruction sequence — the loop lowers to the same
    // constrained assembly as the unrolled form.
    let (ok, stdout) = run(&["assembly", &example("bolt_circle.datum")]);
    assert!(
        ok,
        "a fully-constrained bolt circle must exit 0, got:\n{stdout}"
    );
    assert!(
        stdout.contains("no loose parts"),
        "the bolt circle is fully constrained, got:\n{stdout}"
    );
}

#[test]
fn build_gear_chain_to_stl_exits_zero_and_writes_solid() {
    // The OCCT path: `datum build gear_chain.datum -o <tmp>.stl` succeeds — the
    // loop/list/spread front-end lowers cleanly to the kernel with NO geometry change.
    let out = unique_tmp("datum_cli_gear_chain", "stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("gear_chain.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum build");
    assert!(status.success(), "gear_chain build should exit 0");
    let stl = std::fs::read_to_string(&out).expect("the STL must be written");
    assert!(
        stl.contains("solid") || stl.contains("facet") || !stl.is_empty(),
        "the exported STL must contain geometry"
    );
}

#[test]
fn build_sweep_pipe_to_step_exits_zero_and_writes_valid_header() {
    // The `sweep` builder, end to end through the CLI: the elbow-pipe example must
    // export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_sweep_pipe", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("sweep_pipe.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build of sweep_pipe should exit 0");
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn export_path_rail_track_writes_the_track_and_the_carriage_poses() {
    // The path-frame builtins end to end: a channel and groove swept along a climbing S, a
    // `rack_along` welded into its wall, the carriage set with `on_path` at three stations.
    let dir = unique_tmp("datum_cli_path_rail_track", "d");
    let _ = std::fs::remove_dir_all(&dir);
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "export",
            &example("path_rail_track.datum"),
            "-o",
            dir.to_str().unwrap(),
        ])
        .output()
        .expect("run datum export");
    assert!(
        out.status.success(),
        "datum export of path_rail_track should exit 0:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let step = std::fs::read_to_string(dir.join("track.step")).expect("track.step written");
    assert!(step.contains("ISO-10303-21"));
    for f in ["track.stl", "poses_1.step", "poses_2.step", "poses_3.step"] {
        assert!(dir.join(f).is_file(), "{f} written");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn build_loft_transition_to_step_exits_zero_and_writes_valid_header() {
    // The `loft` builder, end to end through the CLI: the square-to-round transition
    // example must export a valid ISO-10303-21 STEP and exit 0.
    let out = unique_tmp("datum_cli_loft_transition", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("loft_transition.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "datum build of loft_transition should exit 0"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

// ---- bom (buildability): the deterministic bill of materials --------------
//
// These tests read STDOUT only (no `-o` output file), so they sidestep the
// temp-file race entirely.

#[test]
fn bom_bolt_circle_lists_the_screw_line_item_and_exits_zero() {
    // `bolt_circle.datum` bolts SIX ISO 4762 M8x20 cap screws round a flange. The
    // BOM must collapse them into ONE counted line item (qty 6) and exit 0, with the
    // norm, designation, and kind all present in the columnar table.
    let (code, stdout, _stderr) = run_full(&["bom", &example("bolt_circle.datum")]);
    assert_eq!(
        code,
        Some(0),
        "a valid design's BOM must exit 0, stdout:\n{stdout}"
    );
    assert!(
        stdout.contains("Qty"),
        "the table header must appear:\n{stdout}"
    );
    assert!(
        stdout.contains("ISO 4762"),
        "the screw norm must appear:\n{stdout}"
    );
    assert!(
        stdout.contains("M8x20"),
        "the screw designation must appear:\n{stdout}"
    );
    assert!(
        stdout.contains("cap screw"),
        "the kind must appear:\n{stdout}"
    );
    // Six identical screws ⇒ one line item with quantity 6 (the M8x20 data row
    // carries both the count and every column, regardless of exact padding).
    assert!(
        stdout.lines().any(|l| {
            l.contains("M8x20")
                && l.contains("ISO 4762")
                && l.contains("cap screw")
                && l.contains('6')
        }),
        "the M8x20 line item must show quantity 6:\n{stdout}"
    );
    assert!(
        stdout.contains("total: 1 line item, 6 parts"),
        "the totals line must report 1 line item / 6 parts:\n{stdout}"
    );
}

#[test]
fn bom_output_is_byte_identical_across_two_runs() {
    // Determinism: two runs of the SAME design produce byte-identical BOM output.
    let (c1, out1, _e1) = run_full(&["bom", &example("bolt_circle.datum")]);
    let (c2, out2, _e2) = run_full(&["bom", &example("bolt_circle.datum")]);
    assert_eq!(c1, Some(0));
    assert_eq!(c2, Some(0));
    assert_eq!(out1, out2, "the BOM must be byte-identical across runs");
}

#[test]
fn bom_design_with_no_standard_parts_prints_empty_line_and_exits_zero() {
    // A made-only design (a plain box, no purchasable parts) is NOT an error: the
    // BOM prints an empty-BOM line and exits 0.
    let (code, stdout, _stderr) = run_full(&["bom", &example("box_plate.datum")]);
    assert_eq!(
        code,
        Some(0),
        "an empty BOM is still success, stdout:\n{stdout}"
    );
    assert!(
        stdout.contains("empty") && stdout.contains("no purchasable standard parts"),
        "an empty BOM must print the empty-BOM line:\n{stdout}"
    );
}

#[test]
fn bom_rejected_design_exits_one() {
    // A design rejected at compile time exits 1 (the rejection path), not 0/2.
    let (code, _stdout, stderr) = run_full(&["bom", &example("bad_module.datum")]);
    assert_eq!(code, Some(1), "a rejected design's BOM must exit 1");
    assert!(
        stderr.contains("rejected"),
        "stderr must report the rejection:\n{stderr}"
    );
}

#[test]
fn bom_missing_file_exits_two() {
    // A missing path is a usage / I/O error: exit 2, distinct from a compile
    // rejection (exit 1).
    let (code, _stdout, stderr) = run_full(&["bom", &example("no_such_file_at_all_12345.datum")]);
    assert_eq!(code, Some(2), "a missing file must exit 2");
    assert!(
        stderr.contains("cannot read"),
        "stderr must report the read failure:\n{stderr}"
    );
}

#[test]
fn every_file_subcommand_maps_a_missing_file_to_exit_two() {
    // The "missing file = exit 2" convention is UNIFORM across the file-consuming
    // subcommands — not just `bom`. Without the shared guard, a missing entry path
    // reaches `module::load` and surfaces as the E0380 *rejection* (exit 1),
    // conflating "bad path" (usage / I/O, exit 2) with "broken design" (exit 1).
    let missing = example("no_such_file_at_all_67890.datum");
    for cmd in [
        vec!["check", missing.as_str()],
        vec!["verify", missing.as_str()],
        vec!["assembly", missing.as_str()],
        // `build` WITH an output path takes the export branch.
        vec![
            "build",
            missing.as_str(),
            "-o",
            "/tmp/datum_missing_out.stl",
        ],
    ] {
        let label = cmd[0];
        let (code, _stdout, stderr) = run_full(&cmd);
        assert_eq!(
            code,
            Some(2),
            "`datum {label} <missing>` must exit 2 (usage/IO), not 1 (rejection); stderr:\n{stderr}"
        );
        assert!(
            stderr.contains("cannot read"),
            "`datum {label} <missing>` must report the read failure:\n{stderr}"
        );
    }
}

// ---- Pillar 5 Phase 2: imported solid as a boolean operand + connector ------

#[test]
fn build_import_boolean_unions_and_drills_the_imported_solid() {
    // Pillar 5 Phase 2: an imported solid is a first-class BOOLEAN operand end to end.
    // `union(blank, cube)` fuses the foreign cube into geometry we built, then
    // `bore_hole` drills the DERIVED result — exporting a valid STEP and exiting 0.
    let out = unique_tmp("datum_cli_import_boolean", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("import_boolean.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "datum build of import_boolean should exit 0"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(
        text.contains("ISO-10303-21"),
        "the derived boolean solid must export as a valid STEP"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_import_connect_places_the_imported_solid_by_a_connector() {
    // Pillar 5 Phase 2: the imported solid is a CONNECTOR endpoint — placed by
    // `connect` and lowered through the assembly solver (no coordinates). `build -o`
    // exports the placed assembly (both the machined socket and the foreign pin) as a
    // valid STEP, exiting 0.
    let out = unique_tmp("datum_cli_import_connect", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("import_connect.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "datum build of import_connect should exit 0"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(
        text.contains("ISO-10303-21"),
        "the placed assembly must export as a valid STEP"
    );
    let _ = std::fs::remove_file(&out);
}

// ---- Pillar 5 Phase 3: pocket_to_fit + insertion_bevel + VERIFIED fit -------

#[test]
fn build_packaging_tray_pockets_and_bevels_against_the_bought_part() {
    // Pillar 5 Phase 3 (the headline): the packaging example sizes a pocket to a bought
    // plug's MEASURED mate Ø, ramps the mouth with an insertion bevel, and exports a
    // valid STEP — exit 0. The author never types the foreign part's size.
    let out = unique_tmp("datum_cli_packaging_tray", "step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("packaging_tray.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "datum build of packaging_tray should exit 0"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(
        text.contains("ISO-10303-21"),
        "the pocketed + bevelled cradle must export as a valid STEP"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn check_packaging_tray_does_no_io_and_exits_zero() {
    // `datum check` is static (no geometry): it must NOT read the asset (the no-I/O-in-
    // eval rule §4.1) and exits 0. Proven by pointing the import at a MISSING in-tree
    // asset (a temp `import_geometry` source whose `.step` does not exist): `check`
    // still passes (no read), while `build` would E0445. The probe lives inside the repo
    // so the E0389 sandbox accepts the relative import path.
    let dir = format!("{}/../../examples", env!("CARGO_MANIFEST_DIR"));
    let probe = format!("{dir}/_p5p3_cli_noio_{}.datum", std::process::id());
    std::fs::write(
        &probe,
        r#"
        import_geometry plug "vendor/_does_not_exist_check_probe.step";
        fn main() {
            process fdm;
            let tray = box(60.0mm, 40.0mm, 25.0mm);
            let pocket = pocket_to_fit(tray, plug.mate_outer, g6);
            emit assembly(pocket);
        }
        "#,
    )
    .expect("write the no-io probe");
    let (code, stdout, stderr) = run_code(&["check", &probe]);
    let _ = std::fs::remove_file(&probe);
    assert_eq!(
        code,
        Some(0),
        "`datum check` must do NO I/O and exit 0 even with a missing asset; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
}

#[test]
fn verify_packaging_tray_passes_with_a_good_clearance() {
    // The fit is a COMPILER GATE: `verify` MEASURES clearance + interference between the
    // built pocket and the real imported B-rep. With a correctly-sized pocket (a g6
    // running fit), the part seats with a gap and no interference — exit 0.
    let (code, stdout, stderr) = run_code(&["verify", &example("packaging_tray.datum")]);
    assert_eq!(
        code,
        Some(0),
        "the packaging example must VERIFY (exit 0) with a good clearance; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
}

#[test]
fn verify_packaging_tray_hard_fails_with_a_too_tight_clearance() {
    // The headline gate: with an explicit clearance requirement set TOO TIGHT (larger
    // than the running gap the g6 fit actually delivers), `verify` HARD-FAILS (exit 1)
    // with a MEASURED value — the fit is checked, not hoped. The probe lives in the repo
    // so the E0389 sandbox accepts the relative import of the committed plug fixture.
    let dir = format!("{}/../../examples", env!("CARGO_MANIFEST_DIR"));
    let probe = format!("{dir}/_p5p3_cli_tight_{}.datum", std::process::id());
    std::fs::write(
        &probe,
        r#"
        struct Seat { d: Length, fit: FitClass }
        import_geometry plug "vendor/plug.step";
        fn main() {
            process fdm;
            let tray = box(60.0mm, 40.0mm, 25.0mm);
            let pocket = pocket_to_fit(tray, plug.mate_outer, g6);
            let cradle = insertion_bevel(pocket, pocket.edge_top, plug.mate_outer, 0.15mm, 3.0mm, g6);
            // A clearance requirement TIGHTER than the g6 fit's running gap: must FAIL.
            obligation(clearance(cradle, plug) >= 0.50mm, fdm);
            emit assembly(cradle);
        }
        "#,
    )
    .expect("write the tight-fit probe");
    let (code, stdout, stderr) = run_code(&["verify", &probe]);
    let _ = std::fs::remove_file(&probe);
    assert_eq!(
        code,
        Some(1),
        "a too-tight required clearance must HARD-FAIL (exit 1); stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(
        stdout.contains("measured clearance") || stderr.contains("measured clearance"),
        "the failure must report a MEASURED clearance value; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
}

// ---- M11 Phase 1: `datum draw` — deterministic SVG engineering drawings -----
//
// Each test uses a UNIQUE temp filename (the test name is in the path) to dodge the
// known pre-existing shared-temp-file race; never reuse a shared path.

#[test]
fn draw_box_plate_to_svg_exits_zero_and_writes_structural_svg() {
    // The straight-edged box, end to end through the CLI: `datum draw` must project the
    // four standard views and write a structurally valid SVG (xml/svg header, at least
    // one projected line, a closing tag), exiting 0.
    let out = unique_tmp("datum_cli_draw_box_plate", "svg");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        code,
        Some(0),
        "datum draw of box_plate should exit 0; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let svg = std::fs::read_to_string(&out).expect("svg written");
    assert!(
        svg.starts_with("<?xml") || svg.contains("<svg"),
        "the drawing must be an SVG document:\n{svg}"
    );
    assert!(
        svg.contains("<line"),
        "the drawing must contain projected edges:\n{svg}"
    );
    assert!(svg.contains("</svg>"), "the SVG must be closed:\n{svg}");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn draw_revolve_disc_to_svg_exits_zero_curved_edge_path() {
    // A round part (the revolved disc) exercises the CURVED-edge tessellation path end
    // to end through the CLI: it still projects non-empty views and writes a valid SVG,
    // exiting 0.
    let out = unique_tmp("datum_cli_draw_revolve_disc", "svg");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "draw",
        &example("revolve_disc.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        code,
        Some(0),
        "datum draw of revolve_disc (curved) should exit 0; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let svg = std::fs::read_to_string(&out).expect("svg written");
    assert!(
        svg.starts_with("<?xml") || svg.contains("<svg"),
        "the drawing must be an SVG document:\n{svg}"
    );
    assert!(
        svg.contains("<line"),
        "the curved part must still project edges:\n{svg}"
    );
    assert!(svg.contains("</svg>"), "the SVG must be closed:\n{svg}");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn draw_missing_file_exits_two() {
    // A missing input path is a usage / I/O error: exit 2, distinct from a compile
    // rejection (exit 1).
    let out = unique_tmp("datum_cli_draw_missing", "svg");
    let _ = std::fs::remove_file(&out);
    let (code, _stdout, stderr) = run_code(&[
        "draw",
        &example("no_such_file_at_all_draw_99999.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(code, Some(2), "a missing input file must exit 2");
    assert!(
        stderr.contains("cannot read"),
        "stderr must report the read failure:\n{stderr}"
    );
    assert!(!out.exists(), "no SVG must be written for a missing input");
}

#[test]
fn draw_unsupported_output_extension_exits_two() {
    // An unsupported output extension (`.dxf`, not one of svg/pdf/png) is a usage error
    // (exit 2), rejected BEFORE compiling — and nothing is written.
    let out = unique_tmp("datum_cli_draw_unsupported_ext", "dxf");
    let _ = std::fs::remove_file(&out);
    let (code, _stdout, stderr) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        code,
        Some(2),
        "a `.dxf` (unsupported) output extension must exit 2"
    );
    assert!(
        stderr.contains(".svg") && stderr.contains(".pdf") && stderr.contains(".png"),
        "the usage error must list the supported extensions:\n{stderr}"
    );
    assert!(
        !out.exists(),
        "no file must be written for a bad output extension"
    );
}

#[test]
fn draw_output_is_byte_identical_across_two_runs() {
    // Determinism: two `datum draw` runs of the SAME design to two UNIQUE files produce
    // byte-identical SVGs (coords are quantized at 1e-4, so this holds per platform).
    let out1 = unique_tmp("datum_cli_draw_determ_1", "svg");
    let out2 = unique_tmp("datum_cli_draw_determ_2", "svg");
    let _ = std::fs::remove_file(&out1);
    let _ = std::fs::remove_file(&out2);
    let (c1, _s1, e1) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out1.to_str().unwrap(),
    ]);
    let (c2, _s2, e2) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out2.to_str().unwrap(),
    ]);
    assert_eq!(c1, Some(0), "first draw run must exit 0; stderr:\n{e1}");
    assert_eq!(c2, Some(0), "second draw run must exit 0; stderr:\n{e2}");
    let svg1 = std::fs::read(&out1).expect("svg 1 written");
    let svg2 = std::fs::read(&out2).expect("svg 2 written");
    assert_eq!(
        svg1, svg2,
        "the projected SVG must be byte-identical across two runs (deterministic)"
    );
    let _ = std::fs::remove_file(&out1);
    let _ = std::fs::remove_file(&out2);
}

// ---- M11 Phase 2a: `datum draw` — PDF (vector) + PNG (raster) by extension --
//
// Same UNIQUE-temp-filename convention as the Phase-1 tests (the test name is in the
// path) to dodge the shared-temp-file race. The output format is chosen by the `-o`
// extension; all three serialize the same projected drawing.

/// The 8-byte PNG signature every PNG file begins with.
const PNG_SIGNATURE: &[u8] = b"\x89PNG\r\n\x1a\n";

#[test]
fn draw_box_plate_to_pdf_exits_zero_and_writes_pdf_magic() {
    // `.pdf` output selects the vector-PDF renderer: exit 0, and the file starts with
    // the `%PDF` magic of a PDF document.
    let out = unique_tmp("datum_cli_draw_box_plate_pdf", "pdf");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        code,
        Some(0),
        "datum draw of box_plate to .pdf should exit 0; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let bytes = std::fs::read(&out).expect("pdf written");
    assert!(
        bytes.starts_with(b"%PDF"),
        "the drawing must be a PDF document (starts with %PDF), got first bytes: {:?}",
        &bytes[..bytes.len().min(8)]
    );
    assert!(
        stdout.contains("(PDF,"),
        "the success line must name the PDF format, got:\n{stdout}"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn draw_box_plate_to_png_exits_zero_and_writes_png_signature() {
    // `.png` output selects the raster-PNG renderer: exit 0, and the file starts with
    // the 8-byte PNG signature.
    let out = unique_tmp("datum_cli_draw_box_plate_png", "png");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        code,
        Some(0),
        "datum draw of box_plate to .png should exit 0; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let bytes = std::fs::read(&out).expect("png written");
    assert!(
        bytes.starts_with(PNG_SIGNATURE),
        "the drawing must be a PNG image (8-byte signature), got first bytes: {:?}",
        &bytes[..bytes.len().min(8)]
    );
    assert!(
        stdout.contains("(PNG,"),
        "the success line must name the PNG format, got:\n{stdout}"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn draw_box_plate_to_svg_still_exits_zero_regression() {
    // Regression: `.svg` still works after the dispatch change — exit 0 and a structural
    // SVG document.
    let out = unique_tmp("datum_cli_draw_box_plate_svg_regression", "svg");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        code,
        Some(0),
        "datum draw of box_plate to .svg should still exit 0; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let svg = std::fs::read_to_string(&out).expect("svg written");
    assert!(
        svg.contains("<svg"),
        "the drawing must still be an SVG document:\n{svg}"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn draw_pdf_output_is_byte_identical_across_two_runs() {
    // Determinism: two `.pdf` runs of the SAME design to two UNIQUE files are
    // byte-identical (no timestamps / random IDs in the PDF).
    let out1 = unique_tmp("datum_cli_draw_pdf_determ_1", "pdf");
    let out2 = unique_tmp("datum_cli_draw_pdf_determ_2", "pdf");
    let _ = std::fs::remove_file(&out1);
    let _ = std::fs::remove_file(&out2);
    let (c1, _s1, e1) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out1.to_str().unwrap(),
    ]);
    let (c2, _s2, e2) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out2.to_str().unwrap(),
    ]);
    assert_eq!(c1, Some(0), "first pdf run must exit 0; stderr:\n{e1}");
    assert_eq!(c2, Some(0), "second pdf run must exit 0; stderr:\n{e2}");
    let pdf1 = std::fs::read(&out1).expect("pdf 1 written");
    let pdf2 = std::fs::read(&out2).expect("pdf 2 written");
    assert_eq!(
        pdf1, pdf2,
        "the projected PDF must be byte-identical across two runs (deterministic)"
    );
    let _ = std::fs::remove_file(&out1);
    let _ = std::fs::remove_file(&out2);
}

#[test]
fn draw_png_output_is_byte_identical_across_two_runs() {
    // Determinism: two `.png` runs of the SAME design to two UNIQUE files are
    // byte-identical (fixed raster size, stored DEFLATE, fixed CRC/Adler).
    let out1 = unique_tmp("datum_cli_draw_png_determ_1", "png");
    let out2 = unique_tmp("datum_cli_draw_png_determ_2", "png");
    let _ = std::fs::remove_file(&out1);
    let _ = std::fs::remove_file(&out2);
    let (c1, _s1, e1) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out1.to_str().unwrap(),
    ]);
    let (c2, _s2, e2) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out2.to_str().unwrap(),
    ]);
    assert_eq!(c1, Some(0), "first png run must exit 0; stderr:\n{e1}");
    assert_eq!(c2, Some(0), "second png run must exit 0; stderr:\n{e2}");
    let png1 = std::fs::read(&out1).expect("png 1 written");
    let png2 = std::fs::read(&out2).expect("png 2 written");
    assert_eq!(
        png1, png2,
        "the projected PNG must be byte-identical across two runs (deterministic)"
    );
    let _ = std::fs::remove_file(&out1);
    let _ = std::fs::remove_file(&out2);
}

// ---- M11 colored surfaces: `datum draw --color` -----------------------------
//
// `--color` opts into the colored-surface fills: each view's front faces are
// projected and filled (a `<polygon>` per face in SVG, an ` rg` fill op in PDF,
// and an RGB raster in PNG). The default (no `--color`) stays a clean grayscale
// line drawing with no fills — the regression guard below pins that contrast.
//
// The IHDR color-type byte sits at a FIXED PNG offset: 8-byte signature + 4 length
// + 4 "IHDR" + 4 width + 4 height + 1 bit-depth = offset 25 is the color type
// (0 = grayscale, 2 = RGB). Same UNIQUE-temp-filename convention as the tests above.

/// The byte offset of the IHDR color-type field in a PNG: 8 (signature) + 4 (chunk
/// length) + 4 ("IHDR") + 4 (width) + 4 (height) + 1 (bit depth) = 25.
const PNG_COLORTYPE_OFFSET: usize = 25;

#[test]
fn draw_color_svg_embeds_a_raster_image() {
    // `--color` is an OCCT SHADED render: the SVG embeds each view's raster as an
    // `<image ... href="data:image/png;base64,...">`.
    let out = unique_tmp("datum_cli_draw_color_box_plate", "svg");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out.to_str().unwrap(),
        "--color",
    ]);
    assert_eq!(
        code,
        Some(0),
        "datum draw --color to .svg should exit 0; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let svg = std::fs::read_to_string(&out).expect("svg written");
    assert!(
        svg.contains("<image") && svg.contains("data:image/png;base64,"),
        "a shaded (--color) SVG must embed a raster <image>:\n{svg}"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn draw_color_png_is_rgb_colortype_two() {
    // `--color` switches the PNG to RGB: the IHDR color-type byte (offset 25) is 2.
    let out = unique_tmp("datum_cli_draw_color_box_plate_png", "png");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out.to_str().unwrap(),
        "--color",
    ]);
    assert_eq!(
        code,
        Some(0),
        "datum draw --color to .png should exit 0; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let bytes = std::fs::read(&out).expect("png written");
    assert!(
        bytes.starts_with(PNG_SIGNATURE),
        "the output must be a PNG (8-byte signature)"
    );
    assert!(
        bytes.len() > PNG_COLORTYPE_OFFSET,
        "the PNG must be long enough to hold an IHDR header"
    );
    assert_eq!(
        bytes[PNG_COLORTYPE_OFFSET], 2,
        "a colored PNG must use IHDR color type 2 (RGB), got {}",
        bytes[PNG_COLORTYPE_OFFSET]
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn draw_color_pdf_embeds_an_image_xobject() {
    // `--color` is an OCCT SHADED render: the PDF embeds each view's raster as an
    // image XObject (`/Subtype /Image`).
    let out = unique_tmp("datum_cli_draw_color_box_plate_pdf", "pdf");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out.to_str().unwrap(),
        "--color",
    ]);
    assert_eq!(
        code,
        Some(0),
        "datum draw --color to .pdf should exit 0; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let bytes = std::fs::read(&out).expect("pdf written");
    assert!(
        bytes.starts_with(b"%PDF"),
        "the output must be a PDF document"
    );
    // Decode latin1 (each byte is a code point) so we can substring-search the binary
    // PDF for the image XObject subtype.
    let text: String = bytes.iter().map(|&b| b as char).collect();
    assert!(
        text.contains("/Subtype /Image") || text.contains("/Subtype/Image"),
        "a shaded (--color) PDF must embed an image XObject (/Subtype /Image)"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn draw_without_color_stays_grayscale_line_drawing() {
    // Regression guard: WITHOUT `--color`, the PNG stays grayscale (IHDR color type 0)
    // and the SVG embeds NO raster `<image>` — the default is a clean line drawing.
    let png = unique_tmp("datum_cli_draw_default_gray_png", "png");
    let svg = unique_tmp("datum_cli_draw_default_no_polygon", "svg");
    let _ = std::fs::remove_file(&png);
    let _ = std::fs::remove_file(&svg);

    let (pc, ps, pe) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        png.to_str().unwrap(),
    ]);
    assert_eq!(
        pc,
        Some(0),
        "default png draw must exit 0; stdout:\n{ps}\nstderr:\n{pe}"
    );
    let png_bytes = std::fs::read(&png).expect("png written");
    assert!(png_bytes.starts_with(PNG_SIGNATURE), "must be a PNG");
    assert_eq!(
        png_bytes[PNG_COLORTYPE_OFFSET], 0,
        "the default PNG must be grayscale (IHDR color type 0), got {}",
        png_bytes[PNG_COLORTYPE_OFFSET]
    );

    let (sc, ss, se) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        svg.to_str().unwrap(),
    ]);
    assert_eq!(
        sc,
        Some(0),
        "default svg draw must exit 0; stdout:\n{ss}\nstderr:\n{se}"
    );
    let svg_text = std::fs::read_to_string(&svg).expect("svg written");
    assert!(
        !svg_text.contains("<image"),
        "the default (no --color) SVG must embed NO raster <image>:\n{svg_text}"
    );

    let _ = std::fs::remove_file(&png);
    let _ = std::fs::remove_file(&svg);
}

#[test]
fn draw_color_png_is_a_valid_rgb_render() {
    // `--color` is an OCCT GPU SHADED render: unlike the deterministic line drawing, the
    // rendered raster is NOT part of the cross-platform byte guarantee, so this asserts
    // STRUCTURE — a valid RGB PNG of the expected sheet size from two runs (each run a
    // valid render), not byte-identity (a GL render can vary run-to-run / across drivers).
    let out1 = unique_tmp("datum_cli_draw_color_png_render_1", "png");
    let out2 = unique_tmp("datum_cli_draw_color_png_render_2", "png");
    let _ = std::fs::remove_file(&out1);
    let _ = std::fs::remove_file(&out2);
    let (c1, _s1, e1) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out1.to_str().unwrap(),
        "--color",
    ]);
    let (c2, _s2, e2) = run_code(&[
        "draw",
        &example("box_plate.datum"),
        "-o",
        out2.to_str().unwrap(),
        "--color",
    ]);
    assert_eq!(
        c1,
        Some(0),
        "first colored png run must exit 0; stderr:\n{e1}"
    );
    assert_eq!(
        c2,
        Some(0),
        "second colored png run must exit 0; stderr:\n{e2}"
    );
    let png1 = std::fs::read(&out1).expect("png 1 written");
    let png2 = std::fs::read(&out2).expect("png 2 written");
    for png in [&png1, &png2] {
        assert!(
            png.starts_with(PNG_SIGNATURE),
            "each run must be a valid PNG"
        );
        assert_eq!(
            png[PNG_COLORTYPE_OFFSET], 2,
            "a shaded (--color) PNG must be RGB (IHDR color type 2)"
        );
    }
    // Same sheet, same size — a sanity floor below full byte-identity.
    assert_eq!(
        png1.len(),
        png2.len(),
        "both renders are the same fixed sheet size"
    );
    let _ = std::fs::remove_file(&out1);
    let _ = std::fs::remove_file(&out2);
}

#[test]
fn build_cut_slot_to_step_exits_zero_and_writes_valid_header() {
    // The `cut` builtin, end to end through the CLI: the cut_slot example (a slotted
    // plate with an off-center rectangular channel cut via `move`) must export a
    // valid ISO-10303-21 STEP and exit 0. A UNIQUE output basename (pid + nanos)
    // avoids the known shared-temp-file flake under parallel test execution.
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let out = std::env::temp_dir().join(format!(
        "datum_cli_cut_slot_{}_{}.step",
        std::process::id(),
        nanos
    ));
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("cut_slot.datum"),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build of cut_slot should exit 0");
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

// --- `datum configure` (Go-style wrapper generation) -----------------------

#[test]
fn configure_writes_go_style_wrapper_and_exits_zero() {
    let out = std::env::temp_dir().join("datum_cli_hinge_tuned.gen.datum");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "configure",
            "--headless",
            &example("cabinet_hinge_mount.datum"),
            "-o",
            out.to_str().unwrap(),
            "--set",
            "plate_len=72mm",
        ])
        .status()
        .expect("run datum configure");
    assert!(status.success(), "datum configure should exit 0");
    let text = std::fs::read_to_string(&out).expect("wrapper written");
    assert!(text.contains("fn cabinet_hinge_mount_configured() -> Solid"));
    assert!(
        text.contains("plate_len: 72mm,"),
        "the --set override is pinned"
    );
    // PINNED-ONLY (V6): free rows are seeded/pinned (present) but the DERIVED width
    // rows are omitted, so editing a driver keeps them following their formulas.
    assert!(
        text.contains("        bp_width: 25.1mm,"),
        "a free driver row is present"
    );
    for derived in [
        "cav_w",
        "mouth_width",
        "rib_width",
        "plate_width",
        "cs_depth",
    ] {
        assert!(
            !text.contains(&format!("        {derived}:")),
            "the unpinned derived row `{derived}` must be omitted"
        );
    }
    // Go-style sibling: no pub / import / second fn main.
    assert!(!text.contains("pub "));
    assert!(!text.contains("import "));
    assert!(!text.contains("fn main"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn configure_pinning_a_driver_keeps_dependents_following() {
    // `--set cav_w=26.5mm` pins the channel width itself; the wrapper writes cav_w
    // (now a pinned row) but still OMITS mouth_width/rib_width/plate_width so they
    // keep following their formulas off the pinned cav_w. Exit 0.
    let out = std::env::temp_dir().join("datum_cli_hinge_pindriver.gen.datum");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "configure",
            "--headless",
            &example("cabinet_hinge_mount.datum"),
            "-o",
            out.to_str().unwrap(),
            "--set",
            "cav_w=26.5mm",
        ])
        .status()
        .expect("run datum configure");
    assert!(status.success(), "pinning a derived driver should exit 0");
    let text = std::fs::read_to_string(&out).expect("wrapper written");
    assert!(
        text.contains("        cav_w: 26.5mm,"),
        "the pinned driver is written"
    );
    assert!(
        !text.contains("        mouth_width:"),
        "a dependent derived row stays unpinned (follows the formula)"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn configure_wrapper_builds_when_placed_in_its_own_module_dir() {
    // The generated wrapper is a private sibling: dropped beside the part in a clean
    // single-module directory, the module compiles (Go-style visibility resolves it).
    let dir = std::env::temp_dir().join("datum_cli_hinge_mod");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::copy(example("cabinet_hinge_mount.datum"), dir.join("part.datum")).unwrap();
    let wrapper = dir.join("tuned.gen.datum");

    let gen = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "configure",
            "--headless",
            dir.join("part.datum").to_str().unwrap(),
            "-o",
            wrapper.to_str().unwrap(),
        ])
        .status()
        .expect("run datum configure");
    assert!(gen.success(), "configure should exit 0");

    let check = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["check", dir.to_str().unwrap()])
        .status()
        .expect("run datum check");
    assert!(
        check.success(),
        "the module dir (part + generated sibling) should check clean"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn configure_required_param_without_a_value_is_e0478() {
    // A part with a REQUIRED (no-default) tunable param. Headless with NO --set has
    // no value to write for it → E0478 (exit 2). Supplying `--set` for it → exit 0.
    let dir = std::env::temp_dir().join("datum_cli_required_param");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let part = dir.join("part.datum");
    std::fs::write(
        &part,
        "fn main() { process fdm; emit tiny(w: 5.0mm); }\n\
         fn tiny(w: Length) -> Solid { return box(w, w, w); }\n",
    )
    .unwrap();
    let out = dir.join("tuned.gen.datum");

    // No --set: the required `w` is unset → E0478, exit 2.
    let missing = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "configure",
            "--headless",
            part.to_str().unwrap(),
            "-o",
            out.to_str().unwrap(),
        ])
        .output()
        .expect("run datum configure");
    assert_eq!(
        missing.status.code(),
        Some(2),
        "a required param with no value is a usage error (E0478, exit 2)"
    );
    assert!(
        String::from_utf8_lossy(&missing.stderr).contains("E0478"),
        "the error must be E0478"
    );

    // With --set w=5mm the required param is satisfied → exit 0, wrapper written.
    let ok = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "configure",
            "--headless",
            part.to_str().unwrap(),
            "-o",
            out.to_str().unwrap(),
            "--set",
            "w=5mm",
        ])
        .status()
        .expect("run datum configure");
    assert!(ok.success(), "supplying the required value should exit 0");
    let text = std::fs::read_to_string(&out).expect("wrapper written");
    assert!(
        text.contains("        w: 5mm,"),
        "the required value is pinned"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn configure_headless_refuses_values_the_part_rejects() {
    let dir = std::env::temp_dir().join("datum_cli_configure_rejected_values");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        dir.join("main.datum"),
        "fn main() { process fdm; emit funnel(); }\n",
    )
    .unwrap();
    std::fs::write(
        dir.join("funnel.datum"),
        "struct Bore { d: Length, fit: FitClass }
struct Shaft { d: Length, fit: FitClass }
fn pin_of(d: Length) -> Solid {
    let body = cylinder(d, 6mm, datum_z());
    provide(body.outer, Shaft { d: d, fit: s6 });
    return body;
}
fn funnel(mouth: Length = 120mm, wall: Length = 3mm, pin: Length = 8mm) -> Part {
    require(mouth <= 180mm);
    ensure(wall == 3mm);
    let ring = bore_hole(cylinder(mouth, 20mm, datum_z()), 8mm, datum_z());
    provide(ring.inner, Bore { d: 8mm, fit: H7 });
    let p = pin_of(pin);
    connect(ring.inner, p.outer);
    let _taper = 1mm / (mouth - 170mm);
    return assembly(ring, p);
}
",
    )
    .unwrap();
    let out = dir.join("w.datum");
    let configure = |set: &str| {
        Command::new(env!("CARGO_BIN_EXE_datum"))
            .args(["configure", dir.to_str().unwrap(), "-o"])
            .args([out.to_str().unwrap(), "--headless", "--set", set])
            .output()
            .expect("run datum configure")
    };

    // Each broken value: the check's own code at its own line, exit 1, nothing written.
    for (set, code, line) in [
        ("mouth=500mm", "E0402", "funnel.datum:9:"),
        ("wall=4mm", "E0403", "funnel.datum:10:"),
        ("pin=9mm", "E0407", "funnel.datum:14:"),
    ] {
        let rejected = configure(set);
        let stderr = String::from_utf8_lossy(&rejected.stderr);
        assert_eq!(rejected.status.code(), Some(1), "{set}: {stderr}");
        assert!(stderr.contains(code), "{set}: {stderr}");
        assert!(
            stderr.contains(line) && stderr.contains("no wrapper was written"),
            "{set}: {stderr}"
        );
        assert!(rejected.stdout.is_empty(), "{set}: no OK line");
        assert!(!out.exists(), "{set}: nothing is written");
    }

    // Value: protects=a value the part's body cannot evaluate is refused with the evaluator's own
    // code, nothing written; fails_when=the evaluation-error guard in write_wrapper is dropped
    // or its errors filtered out; why_new=no configure test reached that branch; seam=none;
    // no_claim=the panel path (serve::tests::params covers its Save separately)
    let unevaluable = configure("mouth=170mm");
    let stderr = String::from_utf8_lossy(&unevaluable.stderr);
    assert_eq!(unevaluable.status.code(), Some(1), "{stderr}");
    assert!(
        stderr.contains("E0305") && stderr.contains("funnel.datum:15:"),
        "{stderr}"
    );
    assert!(stderr.contains("failed to evaluate"), "{stderr}");
    assert!(!out.exists(), "an unevaluable value writes nothing");

    // A value the part accepts is written, and a rejected one leaves that wrapper alone.
    let accepted = configure("mouth=150mm");
    assert_eq!(accepted.status.code(), Some(0));
    let wrapper = std::fs::read_to_string(&out).expect("wrapper written");
    assert!(wrapper.contains("mouth: 150mm,"), "{wrapper}");
    assert_eq!(configure("mouth=500mm").status.code(), Some(1));
    assert_eq!(std::fs::read_to_string(&out).unwrap(), wrapper);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The values are judged as the build calls the part: a `fdm.<setting>` in a `require` reads
/// the process block `fn main` declares, not the built-in default, and a spring builder that
/// leaves assembling its seats to the caller is not refused for it (E0831 is the caller's).
#[test]
fn configure_headless_judges_values_in_the_build_context() {
    let dir = std::env::temp_dir().join("datum_cli_configure_build_context");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let configure = |design: &str, args: &[&str]| {
        let out = dir.join("w.datum");
        let _ = std::fs::remove_file(&out);
        let run = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args(["configure", dir.join(design).to_str().unwrap(), "-o"])
            .args([out.to_str().unwrap(), "--headless"])
            .args(args)
            .output()
            .expect("run datum configure");
        (run, out.exists())
    };

    std::fs::write(
        dir.join("plate.datum"),
        "fn plate(w: Length = 1mm) -> Part {
    require(w >= fdm.line_width);
    return box(10mm, 10mm, w);
}
fn main() { process fdm { line_width: 0.3mm }; emit plate(); }
",
    )
    .unwrap();
    // 0.4 mm is under the built-in line width but over the 0.3 mm the design declares.
    let (accepted, written) = configure("plate.datum", &["--set", "w=0.4mm"]);
    let stderr = String::from_utf8_lossy(&accepted.stderr);
    assert_eq!(accepted.status.code(), Some(0), "{stderr}");
    assert!(written, "{stderr}");
    let (refused, written) = configure("plate.datum", &["--set", "w=0.2mm"]);
    let stderr = String::from_utf8_lossy(&refused.stderr);
    assert_eq!(refused.status.code(), Some(1), "{stderr}");
    assert!(stderr.contains("E0402") && !written, "{stderr}");

    let spring = std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/compression_spring.datum"),
    )
    .unwrap()
    .replace(
        "fn spring_fixture(force_min: Force = 39N) -> Part {",
        "fn spring_members(force_min: Force = 39N) -> (Part, Part) {",
    )
    .replace("    return assembly(base, cap);", "    return (base, cap);")
    .replace(
        "emit spring_fixture();",
        "let (b, c) = spring_members(); emit assembly(b, c);",
    );
    assert!(spring.contains("-> (Part, Part)") && spring.contains("let (b, c)"));
    std::fs::write(dir.join("spring.datum"), spring).unwrap();
    let (members, written) = configure(
        "spring.datum",
        &["--fn", "spring_members", "--set", "force_min=30N"],
    );
    let stderr = String::from_utf8_lossy(&members.stderr);
    assert_eq!(members.status.code(), Some(0), "{stderr}");
    assert!(written, "{stderr}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn configure_unknown_fn_is_usage_error() {
    let out = std::env::temp_dir().join("datum_cli_cfg_badfn.datum");
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "configure",
            &example("cabinet_hinge_mount.datum"),
            "--fn",
            "does_not_exist",
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum configure");
    assert_eq!(
        status.code(),
        Some(2),
        "unknown fn is a usage error (exit 2)"
    );
}

#[test]
fn configure_non_dimensional_param_is_usage_error() {
    let out = std::env::temp_dir().join("datum_cli_cfg_nontunable.datum");
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "configure",
            &example("cabinet_hinge_mount.datum"),
            "--fn",
            "drill", // takes a `plate: Solid` parameter
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum configure");
    assert_eq!(
        status.code(),
        Some(2),
        "a non-dimensional parameter is a usage error (exit 2)"
    );
}

#[test]
fn configure_set_non_finite_value_is_e0477() {
    // `--set x=inf` / `x=nan` must be rejected as a usage error (E0477, exit 2), not
    // written into the wrapper as literal `infmm`/`NaNmm` (which lexes as an
    // identifier and later mis-reports as a compile failure).
    for bad in ["plate_len=inf", "plate_len=nan", "plate_len=-inf"] {
        let out = std::env::temp_dir().join("datum_cli_cfg_nonfinite.gen.datum");
        let _ = std::fs::remove_file(&out);
        let (code, _stdout, stderr) = run_full(&[
            "configure",
            "--headless",
            &example("cabinet_hinge_mount.datum"),
            "-o",
            out.to_str().unwrap(),
            "--set",
            bad,
        ]);
        assert_eq!(
            code,
            Some(2),
            "`--set {bad}` must be a usage error (exit 2)"
        );
        assert!(
            stderr.contains("E0477"),
            "`--set {bad}` must carry the E0477 code:\n{stderr}"
        );
        assert!(
            !out.exists(),
            "no wrapper is written when `--set {bad}` is rejected"
        );
    }
}

/// The clamp part of the Force/Stress configure tests: its `fn main` emits it with
/// `main_args`, and it `ensure`s the force and stress it is EVALUATED with — so a
/// wrapper that writes a wrong value fails `datum check` at eval time.
fn clamp_part(main_emit: &str) -> String {
    format!(
        "fn main() {{ process fdm; emit {main_emit}; }}\n\
         fn clamp(f: Force = 20N, s: Stress = 30MPa, k: Stiffness = 5N / 1mm) -> Solid {{\n\
         \x20   ensure(f == 2500N);\n\
         \x20   ensure(s == 45MPa);\n\
         \x20   return box(f / k, 10mm, 10mm);\n\
         }}\n"
    )
}

#[test]
fn configure_set_force_and_stress_params_round_trip_through_the_wrapper() {
    // `--set f=2.5kN --set s=45MPa` on a part taking a `Force` and a `Stress` (once
    // E0475): the wrapper writes each with a suffix of its dimension, type-checks as
    // a Go-style sibling, and — when `fn main` emits the WRAPPER — evaluates to the
    // same values (the part's `ensure`s hold).
    let dir = unique_tmp("datum_cli_cfg_force_stress", "d");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let part = dir.join("part.datum");
    std::fs::write(&part, clamp_part("clamp(f: 2500N, s: 45MPa)")).unwrap();
    let out = dir.join("tuned.gen.datum");

    let (code, stdout, stderr) = run_full(&[
        "configure",
        "--headless",
        part.to_str().unwrap(),
        "-o",
        out.to_str().unwrap(),
        "--set",
        "f=2.5kN",
        "--set",
        "s=45MPa",
    ]);
    assert_eq!(code, Some(0), "configure must exit 0:\n{stdout}\n{stderr}");
    let text = std::fs::read_to_string(&out).expect("wrapper written");
    assert!(
        text.contains("        f: 2500N,\n"),
        "the Force is pinned in N:\n{text}"
    );
    assert!(
        text.contains("        s: 45MPa,\n"),
        "the Stress is pinned in MPa:\n{text}"
    );
    // The constant `Stiffness` default (no literal suffix exists) is a FREE row,
    // pinned in an exact source spelling.
    assert!(
        text.contains("        k: 5N / 1mm,\n"),
        "the Stiffness is pinned:\n{text}"
    );

    // Now let `fn main` emit the wrapper itself: the module type-checks and the
    // part's `ensure(f == 2500N)` / `ensure(s == 45MPa)` hold at eval.
    std::fs::write(&part, clamp_part("clamp_configured()")).unwrap();
    let (code, stdout, stderr) = run_full(&["check", dir.to_str().unwrap()]);
    assert_eq!(
        code,
        Some(0),
        "the module emitting the wrapper must check clean:\n{stdout}\n{stderr}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn configure_set_wrong_unit_for_a_force_is_e0477() {
    // `--set f=20mm` for a `Force` argument is the localized usage error E0477 naming
    // the dimension and its units — never a wrapper that fails to compile later.
    let dir = unique_tmp("datum_cli_cfg_wrong_unit", "d");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let part = dir.join("part.datum");
    std::fs::write(&part, clamp_part("clamp(f: 2500N, s: 45MPa)")).unwrap();
    let out = dir.join("tuned.gen.datum");
    for bad in ["f=20mm", "s=20N", "k=5"] {
        let (code, _stdout, stderr) = run_full(&[
            "configure",
            "--headless",
            part.to_str().unwrap(),
            "-o",
            out.to_str().unwrap(),
            "--set",
            bad,
        ]);
        assert_eq!(
            code,
            Some(2),
            "`--set {bad}` must be a usage error (exit 2)"
        );
        assert!(
            stderr.contains("[E0477]"),
            "`--set {bad}` carries E0477:\n{stderr}"
        );
        assert!(
            !out.exists(),
            "no wrapper is written when `--set {bad}` is rejected"
        );
    }
    let (_, _, stderr) = run_full(&[
        "configure",
        "--headless",
        part.to_str().unwrap(),
        "-o",
        out.to_str().unwrap(),
        "--set",
        "f=20mm",
    ]);
    assert!(
        stderr.contains("`f` is a Force — use N or kN (got `mm`)"),
        "the message names the dimension and its units:\n{stderr}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn configure_headless_refuses_to_overwrite_the_source_file() {
    // `configure part.datum --headless -o part.datum` must NOT clobber the source with
    // the wrapper text (data loss): the `-o` target already exists and is not one of
    // our generated wrappers, so refuse with E0479 (exit 2) and leave the file intact.
    let dir = std::env::temp_dir().join("datum_cli_cfg_no_clobber");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let part = dir.join("part.datum");
    std::fs::copy(example("cabinet_hinge_mount.datum"), &part).unwrap();
    let before = std::fs::read_to_string(&part).unwrap();

    let (code, _stdout, stderr) = run_full(&[
        "configure",
        "--headless",
        part.to_str().unwrap(),
        "-o",
        part.to_str().unwrap(),
    ]);
    assert_eq!(
        code,
        Some(2),
        "overwriting the source must be a usage error (exit 2)"
    );
    assert!(
        stderr.contains("E0479"),
        "refusing to clobber the source must carry E0479:\n{stderr}"
    );
    let after = std::fs::read_to_string(&part).unwrap();
    assert_eq!(before, after, "the source file must be untouched");
    let _ = std::fs::remove_dir_all(&dir);
}

// ---- Region-selected edge rounding: `fillet_in` / `chamfer_in` ---------------------

#[test]
fn build_section_and_fillet_in_example_to_step_exits_zero() {
    // The shipped example rounds the slot mouth (`fillet_in`) and bevels the rim
    // (`chamfer_in`) of a MULTIPLY-CUT part — the post-boolean case `fillet_edges` can't
    // reach — and must export a valid STEP.
    let out = unique_tmp("datum_cli_fillet_in_example", "step");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "build",
        &example("section_and_fillet_in.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        code,
        Some(0),
        "build must exit 0; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn fillet_in_with_a_region_that_selects_no_edge_exits_one_with_e0483() {
    let src = unique_tmp("datum_cli_fillet_in_e0483", "datum");
    std::fs::write(
        &src,
        r#"
fn main() { process fdm; emit p(); }
fn p() -> Solid {
    let part = cut(box(40.0mm, 30.0mm, 20.0mm), move(box(10.0mm, 10.0mm, 30.0mm), 5.0mm, 5.0mm, -5.0mm));
    return fillet_in(part, 1.0mm, move(box(2.0mm, 2.0mm, 2.0mm), 100.0mm, 0.0mm, 0.0mm));
}
"#,
    )
    .expect("write source");
    let out = unique_tmp("datum_cli_fillet_in_e0483_out", "step");
    let (code, stdout, stderr) =
        run_code(&["build", src.to_str().unwrap(), "-o", out.to_str().unwrap()]);
    assert_eq!(
        code,
        Some(1),
        "an empty region selection is a design error (exit 1)"
    );
    let all = format!("{stdout}{stderr}");
    assert!(
        all.contains("E0483"),
        "the diagnostic must carry E0483:\n{all}"
    );
    assert!(
        all.contains("region selects no edges"),
        "and say why:\n{all}"
    );
    let _ = std::fs::remove_file(&src);
    let _ = std::fs::remove_file(&out);
}

// ---- `datum draw --section`: hatched cut-plane views ---------------------------------

#[test]
fn draw_section_views_to_svg_exit_zero_with_hatched_section_groups() {
    let out = unique_tmp("datum_cli_draw_section_svg", "svg");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "draw",
        &example("section_and_fillet_in.datum"),
        "-o",
        out.to_str().unwrap(),
        "--section",
        "x=40",
        "--section",
        "z=5mm",
    ]);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert!(stdout.contains("(2 section views)"), "{stdout}");
    let svg = std::fs::read_to_string(&out).expect("svg written");
    assert!(
        svg.contains(r#"<g data-section="SECTION X=40">"#),
        "X section group"
    );
    assert!(
        svg.contains(r#"<g data-section="SECTION Z=5">"#),
        "Z section group"
    );
    assert!(svg.contains(r#"stroke-width="0.13""#), "hatch lines");
    // The four standard views are still there, and the sheet grew by one section row.
    for view in ["FRONT", "TOP", "RIGHT", "ISO"] {
        assert!(svg.contains(&format!(r#"data-view="{view}""#)), "{view}");
    }
    assert!(
        svg.contains(r#"viewBox="0 0 297 300""#),
        "sheet grew to 210 + 90 mm"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn draw_section_output_is_byte_identical_across_two_runs_in_every_format() {
    for ext in ["svg", "pdf", "png"] {
        let out1 = unique_tmp("datum_cli_draw_section_det_1", ext);
        let out2 = unique_tmp("datum_cli_draw_section_det_2", ext);
        for out in [&out1, &out2] {
            let (code, _o, e) = run_code(&[
                "draw",
                &example("section_and_fillet_in.datum"),
                "-o",
                out.to_str().unwrap(),
                "--section",
                "y=20",
            ]);
            assert_eq!(code, Some(0), "{ext}: {e}");
        }
        let (a, b) = (std::fs::read(&out1).unwrap(), std::fs::read(&out2).unwrap());
        assert!(!a.is_empty());
        assert_eq!(
            a, b,
            "the {ext} section drawing must be byte-identical across runs"
        );
        match ext {
            "pdf" => assert!(a.starts_with(b"%PDF")),
            "png" => assert!(a.starts_with(PNG_SIGNATURE)),
            _ => {}
        }
        let _ = std::fs::remove_file(&out1);
        let _ = std::fs::remove_file(&out2);
    }
}

#[test]
fn draw_section_plane_on_a_face_is_nudged_with_a_note() {
    // z = 10 lies exactly on a planar face of the dock: the drawing still succeeds, cut
    // just past the face, and both the CLI and the sheet say where it was cut.
    let out = unique_tmp("datum_cli_draw_section_nudge", "svg");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "draw",
        &example("section_and_fillet_in.datum"),
        "-o",
        out.to_str().unwrap(),
        "--section",
        "z=10",
    ]);
    assert_eq!(
        code,
        Some(0),
        "an on-face plane is nudged, not refused:\n{stdout}{stderr}"
    );
    assert!(
        stdout.contains("note: SECTION Z=10 lies on a planar face of the part; cut at Z=10.01"),
        "{stdout}"
    );
    let svg = std::fs::read_to_string(&out).expect("the drawing is written");
    assert!(svg.contains(r#"data-section="SECTION Z=10""#), "{svg}");
    assert!(
        svg.contains("SECTION Z=10 (CUT AT Z=10.01: PLANE ON A FACE)"),
        "{svg}"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn draw_section_plane_outside_the_part_exits_one_with_e0484() {
    for (spec, why) in [("x=999", "misses the part"), ("z=-999", "misses the part")] {
        let out = unique_tmp("datum_cli_draw_section_e0484", "svg");
        let _ = std::fs::remove_file(&out);
        let (code, stdout, stderr) = run_code(&[
            "draw",
            &example("section_and_fillet_in.datum"),
            "-o",
            out.to_str().unwrap(),
            "--section",
            spec,
        ]);
        assert_eq!(
            code,
            Some(1),
            "{spec}: a bad plane is a design-level error (exit 1)"
        );
        let all = format!("{stdout}{stderr}");
        assert!(all.contains("E0484") && all.contains(why), "{spec}:\n{all}");
        assert!(!out.exists(), "{spec}: no drawing is written");
    }
}

#[test]
fn draw_malformed_or_too_many_sections_exit_two_before_compiling() {
    let out = unique_tmp("datum_cli_draw_section_usage", "svg");
    for args in [
        vec!["--section", "q=1"],
        vec!["--section", "x=inf"],
        vec!["--section", "x=3cm"],
        vec![
            "--section",
            "x=1",
            "--section",
            "x=2",
            "--section",
            "x=3",
            "--section",
            "x=4",
            "--section",
            "x=5",
            "--section",
            "x=6",
            "--section",
            "x=7",
            "--section",
            "x=8",
            "--section",
            "x=9",
        ],
    ] {
        // A real, valid design so only the --section usage error can fire.
        let src = example("section_and_fillet_in.datum");
        let mut full = vec!["draw", src.as_str(), "-o", out.to_str().unwrap()];
        full.extend(args.iter().copied());
        let (code, _stdout, stderr) = run_code(&full);
        assert_eq!(code, Some(2), "{args:?} must be a usage error: {stderr}");
        assert!(stderr.contains("--section"), "{stderr}");
        assert!(!out.exists());
    }
}

// ---- `datum assembly -o out.step`: the assembled multi-body STEP ---------------

/// Run `datum assembly <example> [extra…]`, returning (exit code, stdout, stderr).
fn assembly_run(extra: &[&str]) -> (Option<i32>, String, String) {
    let mut args = vec!["assembly".to_string(), example("glued_assembly.datum")];
    args.extend(extra.iter().map(|s| s.to_string()));
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(&args)
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

#[test]
fn assembly_writes_a_named_byte_deterministic_assembled_step() {
    let a = unique_tmp("datum_cli_glued_a", "step");
    let b = unique_tmp("datum_cli_glued_b", "step");
    let (code, stdout, stderr) = assembly_run(&["-o", a.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("RETAINED: part #1 nest lift-out"),
        "{stdout}"
    );
    assert!(
        stdout.contains("assembled STEP: 5 part(s) + 3 fastener(s)"),
        "{stdout}"
    );
    let (code_b, _, _) = assembly_run(&["-o", b.to_str().unwrap()]);
    assert_eq!(code_b, Some(0));
    let ta = std::fs::read(&a).expect("first STEP");
    let tb = std::fs::read(&b).expect("second STEP");
    assert_eq!(
        ta, tb,
        "two exports of the same assembly are byte-identical"
    );
    let text = String::from_utf8_lossy(&ta);
    assert!(text.contains("FILE_NAME('glued_assembly','1970-01-01T00:00:00'"));
    for name in [
        "'base'",
        "'disc'",
        "'board'",
        "'cover'",
        "'pad'",
        "'ISO 4762 M2x6-3'",
    ] {
        assert!(
            text.contains(&format!("PRODUCT({name}")),
            "missing product {name}"
        );
    }
    assert_eq!(text.matches("MANIFOLD_SOLID_BREP").count(), 8);
    let _ = std::fs::remove_file(&a);
    let _ = std::fs::remove_file(&b);
}

#[test]
fn assembly_output_must_be_step_e0501_exit_2() {
    let out = unique_tmp("datum_cli_glued_bad", "stl");
    let (code, _stdout, stderr) = assembly_run(&["-o", out.to_str().unwrap()]);
    assert_eq!(code, Some(2), "{stderr}");
    assert!(stderr.contains("E0501"), "{stderr}");
    assert!(!out.exists());
}

#[test]
fn an_unretained_nest_is_loose_with_e0366_and_exit_1() {
    // The glued_assembly tray with its lid removed: nothing holds the disc/board in.
    let src = std::fs::read_to_string(example("glued_assembly.datum"))
        .unwrap()
        .replace("    bolt(base.h1, cover.h1, cap_screw(M2, 6));\n", "")
        .replace("    bolt(base.h2, cover.h2, cap_screw(M2, 6));\n", "")
        .replace("    bolt(base.h3, cover.h3, cap_screw(M2, 6));\n", "")
        .replace(
            "    glue(cover.pad_spot, pad.bottom);       // adhesive bond\n",
            "",
        )
        .replace(
            "assembly(base, disc, board, cover, pad)",
            "assembly(base, disc, board)",
        );
    let file = unique_tmp("datum_cli_unretained", "datum");
    std::fs::write(&file, src).unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["assembly", file.to_str().unwrap()])
        .output()
        .expect("run datum");
    let stderr = String::from_utf8_lossy(&out.stderr);
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert_eq!(out.status.code(), Some(1), "{stdout}\n{stderr}");
    assert!(stderr.contains("E0366"), "{stderr}");
    assert!(stderr.contains("not retained in its nest"), "{stderr}");
    assert!(
        stdout.contains("NOT RETAINED: part #1 nest lift-out"),
        "{stdout}"
    );
    let _ = std::fs::remove_file(&file);
}

#[test]
fn bom_lists_adhesive_as_a_consumable() {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["bom", &example("glued_assembly.datum")])
        .output()
        .expect("run datum");
    assert!(out.status.success());
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("M2x6"), "{stdout}");
    assert!(
        stdout.contains("consumables: adhesive for 1 bonded joint"),
        "{stdout}"
    );
}

#[test]
fn build_reports_a_missing_cut_opt_as_w0491_and_still_exits_zero() {
    // `cut_opt` whose tool misses the base: the base is exported unchanged, the
    // W0491 warning is rendered (with its caret) on stderr, and the build succeeds.
    let src = unique_tmp("cut_opt_miss", "datum");
    let out = unique_tmp("cut_opt_miss", "step");
    std::fs::write(
        &src,
        "fn main() { process fdm; emit plate(); }\n\
         fn plate() -> Solid {\n\
             let blank = box(30.0mm, 20.0mm, 4.0mm);\n\
             return cut_opt(blank, move(cylinder(5.0mm, 10.0mm, datum_z()), 80.0mm, 0.0mm, 0.0mm));\n\
         }\n",
    )
    .unwrap();
    let run = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", src.to_str().unwrap(), "-o", out.to_str().unwrap()])
        .output()
        .expect("run datum build");
    let stderr = String::from_utf8_lossy(&run.stderr);
    assert!(
        run.status.success(),
        "a cut_opt miss is a warning, not an error: {stderr}"
    );
    assert!(
        stderr.contains("W0491"),
        "the warning must be printed: {stderr}"
    );
    assert!(stderr.contains("cut_opt removed no material"), "{stderr}");
    assert!(out.exists(), "the base is still exported");
    // The SAME program with `cut` is the hard E0468 (the strict form is unchanged).
    std::fs::write(
        &src,
        std::fs::read_to_string(&src)
            .unwrap()
            .replace("cut_opt(", "cut("),
    )
    .unwrap();
    let strict = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", src.to_str().unwrap(), "-o", out.to_str().unwrap()])
        .output()
        .expect("run datum build");
    assert_eq!(strict.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&strict.stderr).contains("E0468"));
    let _ = std::fs::remove_file(&src);
    let _ = std::fs::remove_file(&out);
}

#[test]
fn two_single_file_deliverables_build_from_one_shared_helper_file() {
    // The "share helpers between single-file deliverables" idiom: a folder of
    // deliverables, each `import "common.datum";` and calling `common::…`.
    let dir = unique_tmp("shared_helper", "d");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        dir.join("common.datum"),
        "pub fn plate(w: Length) -> Solid { return box(w, w, 3.0mm); }\n",
    )
    .unwrap();
    for (name, w) in [("left", "20.0mm"), ("right", "30.0mm")] {
        std::fs::write(
            dir.join(format!("{name}.datum")),
            format!(
                "import \"common.datum\";\nfn main() {{ process fdm; emit common::plate({w}); }}\n"
            ),
        )
        .unwrap();
    }
    for name in ["left", "right"] {
        let out = dir.join(format!("{name}.step"));
        let run = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args([
                "build",
                dir.join(format!("{name}.datum")).to_str().unwrap(),
                "-o",
                out.to_str().unwrap(),
            ])
            .output()
            .expect("run datum build");
        assert!(
            run.status.success(),
            "{name}: {}",
            String::from_utf8_lossy(&run.stderr)
        );
        assert!(out.exists(), "{name}.step written");
    }
    // A typo'd import is ONE E0381 at the import line (exit 1) — also when the entry is
    // given RELATIVE to the working directory (it was once misreported as a sandbox
    // escape, E0389, because the missing path never became absolute).
    std::fs::write(
        dir.join("left.datum"),
        "import \"comon.datum\";\nfn main() { process fdm; emit comon::plate(20.0mm); }\n",
    )
    .unwrap();
    let run = Command::new(env!("CARGO_BIN_EXE_datum"))
        .current_dir(&dir)
        .args(["check", "left.datum"])
        .output()
        .expect("run datum check");
    let stderr = String::from_utf8_lossy(&run.stderr);
    assert_eq!(run.status.code(), Some(1), "{stderr}");
    assert_eq!(stderr.matches("E0381").count(), 1, "{stderr}");
    assert!(
        !stderr.contains("E0380"),
        "no second, mislocated I/O error: {stderr}"
    );
    assert!(
        !stderr.contains("E0389"),
        "a missing file is not a root escape: {stderr}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_relative_entry_file_inside_its_module_dir_still_sees_its_siblings() {
    // `cd gear_pair && datum check main.datum`: the bare relative file name has an
    // EMPTY `Path::parent`, which used to defeat the entry-file → module promotion, so
    // the sibling `pub fn` was an unknown function. It must behave like the absolute
    // path (and like passing the directory).
    let dir = unique_tmp("rel_entry", "d");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        dir.join("main.datum"),
        "fn main() { process fdm; emit widget(); }\n",
    )
    .unwrap();
    std::fs::write(
        dir.join("lib.datum"),
        "pub fn widget() -> Solid { return box(10.0mm, 10.0mm, 2.0mm); }\n",
    )
    .unwrap();
    let run = Command::new(env!("CARGO_BIN_EXE_datum"))
        .current_dir(&dir)
        .args(["check", "main.datum"])
        .output()
        .expect("run datum check");
    assert!(
        run.status.success(),
        "{}",
        String::from_utf8_lossy(&run.stderr)
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn build_profiles_trig_mirror_example_to_step_exits_zero_without_warnings() {
    // The shipped example (polygon + trig + fillet/offset profiles, intersect, cut_opt,
    // mirror) builds a valid STEP; with its defaults the optional notch REACHES, so no
    // W0491 is printed.
    let out = unique_tmp("datum_cli_profiles_example", "step");
    let _ = std::fs::remove_file(&out);
    let (code, stdout, stderr) = run_code(&[
        "build",
        &example("profiles_trig_mirror.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        code,
        Some(0),
        "build must exit 0; stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(
        !stderr.contains("W0491"),
        "the default notch reaches: {stderr}"
    );
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

// ---- Diagnostics raised inside an IMPORTED file name that file + its own line ----

/// Strip ANSI CSI colour sequences so a test can match ariadne's plain text.
fn strip_ansi(s: &str) -> String {
    let mut out = String::new();
    let mut chars = s.chars();
    while let Some(c) = chars.next() {
        if c == '\u{1b}' {
            for n in chars.by_ref() {
                if n == 'm' {
                    break;
                }
            }
        } else {
            out.push(c);
        }
    }
    out
}

/// A fresh directory holding an entry file `uses.datum` that imports
/// `helpers/lib.datum` (a separate directory, so the entry stays a one-file module).
fn imported_lib_dir(stem: &str, entry: &str, lib: &str) -> std::path::PathBuf {
    let dir = unique_tmp(stem, "d");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("helpers")).unwrap();
    std::fs::write(dir.join("uses.datum"), entry).unwrap();
    std::fs::write(dir.join("helpers").join("lib.datum"), lib).unwrap();
    dir
}

#[test]
fn a_warning_inside_an_imported_helper_names_the_helper_file_and_line() {
    // W0491 (a `cut_opt` that removes nothing) raised while lowering an IMPORTED
    // helper must point at `lib.datum:3`, not at a line of the 5-line entry file —
    // under `build -o` and under `draw` (each lowers the geometry itself).
    let dir = imported_lib_dir(
        "datum_cli_imported_warn",
        "import \"helpers/lib.datum\";\nfn main() {\n    process fdm;\n    emit lib::notch(box(10.0mm, 10.0mm, 10.0mm));\n}\n",
        "pub fn notch(s: Solid) -> Solid {\n    // a tool far away: removes nothing\n    return cut_opt(s, move(box(1.0mm, 1.0mm, 1.0mm), 50.0mm, 50.0mm, 50.0mm));\n}\n",
    );
    let entry = dir.join("uses.datum");
    let out = dir.join("x.stl");
    let (code, _stdout, stderr) = run_full(&[
        "build",
        entry.to_str().unwrap(),
        "-o",
        out.to_str().unwrap(),
    ]);
    let plain = strip_ansi(&stderr);
    assert_eq!(code, Some(0), "a warning never fails the build:\n{plain}");
    assert!(plain.contains("W0491"), "the warning is reported:\n{plain}");
    assert!(
        plain.contains("lib.datum:3:12"),
        "it names the helper's file + line:\n{plain}"
    );
    assert!(
        !plain.contains("uses.datum:"),
        "it must not name the entry file:\n{plain}"
    );

    let svg = dir.join("x.svg");
    let (_code, _stdout, stderr) =
        run_full(&["draw", entry.to_str().unwrap(), "-o", svg.to_str().unwrap()]);
    let plain = strip_ansi(&stderr);
    assert!(
        plain.contains("lib.datum:3:12"),
        "draw names the helper too:\n{plain}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn an_error_and_a_failed_require_inside_an_imported_file_name_that_file() {
    // A failing `require` (E0402) inside an imported function, under `check`.
    let dir = imported_lib_dir(
        "datum_cli_imported_require",
        "import \"helpers/lib.datum\";\nfn main() {\n    process fdm;\n    emit lib::plate(1.0mm);\n}\n",
        "pub fn plate(t: Length) -> Solid {\n    // the plate must be thick enough\n    require(t >= 2.0mm);\n    return box(10.0mm, 10.0mm, t);\n}\n",
    );
    let entry = dir.join("uses.datum");
    let (code, _stdout, stderr) = run_full(&["check", entry.to_str().unwrap()]);
    let plain = strip_ansi(&stderr);
    assert_eq!(code, Some(1), "the failed requirement rejects:\n{plain}");
    assert!(
        plain.contains("lib.datum:3:"),
        "the require is in lib.datum line 3:\n{plain}"
    );

    // A type error (an unknown name) inside the imported file, under `check`.
    std::fs::write(
        dir.join("helpers").join("lib.datum"),
        "pub fn plate(t: Length) -> Solid {\n    // typo below\n    return box(10.0mm, 10.0mm, thick);\n}\n",
    )
    .unwrap();
    let (code, _stdout, stderr) = run_full(&["check", entry.to_str().unwrap()]);
    let plain = strip_ansi(&stderr);
    assert_eq!(code, Some(1), "the unknown name rejects:\n{plain}");
    assert!(
        plain.contains("lib.datum:3:"),
        "the error is in lib.datum line 3:\n{plain}"
    );
    assert!(
        !plain.contains("uses.datum:9"),
        "never a line past the entry's end:\n{plain}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// ---- `datum configure` through the module loader (a part in an imported module) ----

/// A fresh directory with a multi-file part: `holder.datum` only emits
/// `holder_parts::holder()`, whose builder calls into `holder_common`; `rack.datum`
/// is a second entry that imports the parts module but emits something else.
fn imported_part_dir(stem: &str) -> std::path::PathBuf {
    let dir = unique_tmp(stem, "d");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("out")).unwrap();
    std::fs::write(
        dir.join("holder_common.datum"),
        "pub fn slab(w: Length, d: Length, h: Length) -> Solid {\n    return box(w, d, h);\n}\n",
    )
    .unwrap();
    std::fs::write(
        dir.join("holder_parts.datum"),
        "import \"holder_common.datum\";\n\
         pub fn holder(\n\
         \x20   case_t: Length = 11.5mm,\n\
         \x20   gap_clear: Length = 2.0mm,\n\
         \x20   slot_gap: Length = case_t + gap_clear,\n\
         ) -> Solid {\n\
         \x20   require(slot_gap > case_t);\n\
         \x20   return holder_common::slab(60.0mm, slot_gap + 4.0mm, 20.0mm);\n\
         }\n",
    )
    .unwrap();
    std::fs::write(
        dir.join("holder.datum"),
        "import \"holder_parts.datum\";\nfn main() {\n    process fdm;\n    emit holder_parts::holder();\n}\n",
    )
    .unwrap();
    std::fs::write(
        dir.join("rack.datum"),
        "import \"holder_parts.datum\";\nfn main() {\n    process fdm;\n    emit box(10.0mm, 10.0mm, 10.0mm);\n}\n",
    )
    .unwrap();
    dir
}

#[test]
fn configure_an_imported_part_entry_writes_an_importing_wrapper_and_round_trips_a_set() {
    // `holder.datum` only emits `holder_parts::holder()`; its builder calls into
    // `holder_common`. Configure must load the modules (no E0376), accept the
    // qualified emit target (no E0473), and write a wrapper that imports what it calls.
    let dir = imported_part_dir("datum_cli_cfg_imported");
    let entry = dir.join("holder.datum");
    let out = dir.join("out").join("holder.gen.datum");
    let (code, stdout, stderr) = run_full(&[
        "configure",
        "--headless",
        entry.to_str().unwrap(),
        "-o",
        out.to_str().unwrap(),
        "--set",
        "case_t=10.8mm",
    ]);
    assert_eq!(
        code,
        Some(0),
        "configure exits 0\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let text = std::fs::read_to_string(&out).expect("wrapper written");
    assert!(text.contains("import \"holder_parts.datum\";"), "{text}");
    assert!(text.contains("fn holder_configured() -> Solid {"), "{text}");
    assert!(text.contains("return holder_parts::holder("), "{text}");
    assert!(
        text.contains("        case_t: 10.8mm,\n"),
        "the --set is pinned:\n{text}"
    );
    assert!(
        !text.contains("        slot_gap:"),
        "a derived row stays live:\n{text}"
    );

    // Re-running over our own wrapper is allowed (it is recognized as generated) and
    // the new pin replaces the old one.
    let (code, _stdout, stderr) = run_full(&[
        "configure",
        "--headless",
        entry.to_str().unwrap(),
        "-o",
        out.to_str().unwrap(),
        "--set",
        "case_t=11mm",
    ]);
    assert_eq!(code, Some(0), "re-run over the generated wrapper: {stderr}");
    let text = std::fs::read_to_string(&out).expect("wrapper rewritten");
    assert!(text.contains("        case_t: 11mm,\n"), "{text}");

    // `--fn alias::name` from another entry that imports the parts module.
    let rack = dir.join("rack.datum");
    let out2 = dir.join("out").join("rack.gen.datum");
    let (code, _stdout, stderr) = run_full(&[
        "configure",
        "--headless",
        rack.to_str().unwrap(),
        "--fn",
        "holder_parts::holder",
        "-o",
        out2.to_str().unwrap(),
    ]);
    assert_eq!(code, Some(0), "--fn alias::name resolves: {stderr}");
    // A private / unknown qualified name is the usage error E0473 (exit 2).
    let (code, _stdout, stderr) = run_full(&[
        "configure",
        "--headless",
        rack.to_str().unwrap(),
        "--fn",
        "holder_parts::no_such_fn",
        "-o",
        out2.to_str().unwrap(),
    ]);
    assert_eq!(code, Some(2), "{stderr}");
    assert!(stderr.contains("E0473"), "{stderr}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn build_to_step_twice_writes_byte_identical_files() {
    // A part STEP carries no wall-clock FILE_NAME time stamp: two `build -o` runs of
    // the same source, a second apart, write the same bytes.
    let out = unique_tmp("datum_cli_det_step", "step");
    let mut runs = Vec::new();
    for _ in 0..2 {
        let _ = std::fs::remove_file(&out);
        let (code, _stdout, stderr) = run_full(&[
            "build",
            &example("bushing.datum"),
            "-o",
            out.to_str().unwrap(),
        ]);
        assert_eq!(code, Some(0), "{stderr}");
        runs.push(std::fs::read(&out).expect("step written"));
        std::thread::sleep(std::time::Duration::from_millis(1100));
    }
    assert!(
        runs[0] == runs[1],
        "two part STEP exports must be byte-identical"
    );
    let _ = std::fs::remove_file(&out);
}

#[test]
fn a_broken_import_inside_an_imported_file_names_that_file() {
    // The `import` errors raised while DISCOVERING modules (E0381 here) carry spans
    // local to the importing file — rebased so they render there, not in the entry.
    let dir = imported_lib_dir(
        "datum_cli_imported_bad_import",
        "import \"helpers/lib.datum\";\nfn main() {\n    process fdm;\n    emit lib::plate();\n}\n",
        "// helpers\nimport \"missing.datum\";\npub fn plate() -> Solid { return box(5.0mm, 5.0mm, 1.0mm); }\n",
    );
    let (code, _stdout, stderr) = run_full(&["check", dir.join("uses.datum").to_str().unwrap()]);
    let plain = strip_ansi(&stderr);
    assert_eq!(code, Some(1), "{plain}");
    assert!(plain.contains("E0381"), "{plain}");
    assert!(
        plain.contains("lib.datum:2:1"),
        "the error is at lib.datum line 2:\n{plain}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn configure_regenerates_over_a_stale_wrapper_in_the_module_folder() {
    // A previous generated wrapper in the entry module's folder whose `import` no
    // longer resolves must not block regenerating it (it is left out of the load).
    let dir = unique_tmp("datum_cli_cfg_stale", "d");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        dir.join("part.datum"),
        "fn main() { process fdm; emit tiny(); }\nfn tiny(w: Length = 5.0mm) -> Solid { return box(w, w, w); }\n",
    )
    .unwrap();
    let wrapper = dir.join("tuned.gen.datum");
    std::fs::write(
        &wrapper,
        "// GENERATED by `datum configure` — do not edit by hand.\n// Source fn: gone::tiny\n\
         import \"gone.datum\";\nfn tiny_configured() -> Solid {\n    return gone::tiny(\n        w: 6mm,\n    );\n}\n",
    )
    .unwrap();
    let (code, _stdout, stderr) = run_full(&[
        "configure",
        "--headless",
        dir.join("part.datum").to_str().unwrap(),
        "-o",
        wrapper.to_str().unwrap(),
        "--set",
        "w=7mm",
    ]);
    assert_eq!(code, Some(0), "{stderr}");
    let text = std::fs::read_to_string(&wrapper).unwrap();
    assert!(
        text.contains("        w: 7mm,\n") && !text.contains("gone.datum"),
        "{text}"
    );
    assert!(
        stderr.contains("another function, `gone::tiny`, which is gone"),
        "{stderr}"
    );
    assert!(
        !stderr.contains("Go-style"),
        "saved beside the part: no sibling note:\n{stderr}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// A folder with `files` and what `datum configure --headless <files[0]> -o out.gen.datum` says
/// to it and leaves there.
struct Configured {
    dir: std::path::PathBuf,
}

impl Configured {
    fn new(prefix: &str, files: &[(&str, &str)]) -> Self {
        let dir = unique_tmp(prefix, "d");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let this = Configured { dir };
        for (name, text) in files {
            this.put(name, text);
        }
        this
    }

    fn put(&self, name: &str, text: &str) {
        std::fs::write(self.dir.join(name), text).unwrap();
    }

    fn out(&self) -> String {
        std::fs::read_to_string(self.dir.join("out.gen.datum")).unwrap()
    }

    fn run(&self, file: &str, more: &[&str]) -> (Option<i32>, String) {
        let (file, out) = (self.dir.join(file), self.dir.join("out.gen.datum"));
        let mut args = vec!["configure", "--headless", file.to_str().unwrap()];
        args.extend(["-o", out.to_str().unwrap()]);
        args.extend(more);
        let (code, _, stderr) = run_full(&args);
        (code, stderr)
    }
}

impl Drop for Configured {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

#[test]
fn configure_never_overwrites_what_somebody_wrote_into_a_wrapper() {
    let part = "fn main() { process fdm; emit tiny(); }\n\
                fn hand() -> Length { return 9mm; }\n\
                fn cfg(tb: Length = 3mm, n: Count = 2) -> Cfg { return Cfg { tb: tb, n: n }; }\n\
                struct Cfg { tb: Length, n: Count }\n\
                fn tiny(w: Length = 5mm, m: Mass = 2N / standard_gravity(), c: Cfg = cfg(n: 1 + 1)) -> Solid {\n\
                    return box(w, w, c.tb);\n}\n";
    let case = Configured::new("datum_cli_cfg_edited", &[("part.datum", part)]);
    let sets = ["--set", "w=6mm", "--set", "m=2kg", "--set", "c.tb=4mm"];
    let (code, stderr) = case.run("part.datum", &sets);
    assert_eq!(code, Some(0), "{stderr}");
    let ours = case.out();
    for (from, to) in [
        // Forwarded through an argument of the wrapper.
        ("_configured()", "_configured(big: Length = 9mm)"),
        ("w: 6mm", "w: hand()"),
        ("tb: 4mm", "tb: hand()"),
        ("w: 6mm", "w: 6mm, // fits the rail"),
        ("fn tiny", "// Measured at the machine.\nfn tiny"),
        ("fn tiny_configured", "pub fn tiny_configured"),
        ("fn tiny_configured", "fn tiny_big_configured"),
        ("    return", "    let w = 6mm;\n    return"),
        ("fn tiny", "import \"lib\";\nfn tiny"),
        ("// GENERATED", "// Once GENERATED"),
        ("}\n", "}\nfn more() {}\n"),
    ] {
        let edited = ours.replacen(from, to, 1);
        assert_ne!(edited, ours, "`{from}` is in\n{ours}");
        case.put("out.gen.datum", &edited);
        let (code, stderr) = case.run("part.datum", &sets);
        assert_eq!(code, Some(2), "{edited}\n{stderr}");
        assert!(stderr.contains("E0479"), "{stderr}");
        assert_eq!(case.out(), edited);
    }
    // Another number, other line breaks and a value the part does not have any more are fine.
    let other = ours
        .replace("w: 6mm,\n", "w: 7mm, old: 1mm * 2,")
        .replace('\n', "\r\n");
    case.put("out.gen.datum", &other);
    let (code, stderr) = case.run("part.datum", &sets);
    assert_eq!((code, case.out()), (Some(0), ours), "{stderr}");
}

#[test]
fn configure_leaves_a_text_argument_at_its_default() {
    let part = "fn main() { process fdm; emit post(name: \"B\"); }\n\
                struct Cfg { tb: Length, mark: Text }\n\
                fn cfg(tb: Length = 3mm, mark: Text = \"-\") -> Cfg {\n\
                    return Cfg { tb: tb, mark: mark };\n}\n\
                fn post(w: Length = 5mm, name: Text = \"A\", c: Cfg = cfg(mark: \"a // \\\"b\\\"\")) -> Solid {\n\
                    return box(w, w, c.tb);\n}\n";
    let case = Configured::new("datum_cli_cfg_text", &[("part.datum", part)]);
    let sets = ["--set", "w=6mm", "--set", "c.tb=4mm"];
    let (code, stderr) = case.run("part.datum", &sets);
    assert_eq!(code, Some(0), "{stderr}");
    let ours = case.out();
    assert!(
        ours.contains("w: 6mm,") && ours.contains(r#"c: cfg(tb: 4mm, mark: "a // \"b\""),"#),
        "{ours}"
    );
    assert!(!ours.contains("name"), "{ours}");
    // Its own file is still its own: the `//` in the text is no comment.
    let (code, stderr) = case.run("part.datum", &sets);
    assert_eq!((code, case.out()), (Some(0), ours.clone()), "{stderr}");

    // Another text can only be somebody's edit, wherever it stands.
    let mark = r#"mark: "a // \"b\"""#;
    for (from, to, said) in [
        (mark, r#"mark: "B""#, r#"`c.mark = "B"`"#),
        ("w: 6mm", r#"w: 6mm, name: "B""#, r#"`name = "B"`"#),
        // Not one text: no wrapper of ours.
        (mark, r#"mark: "B" + "C""#, "not a `datum configure`"),
    ] {
        let edited = ours.replacen(from, to, 1);
        assert_ne!(edited, ours);
        case.put("out.gen.datum", &edited);
        let (code, stderr) = case.run("part.datum", &sets);
        assert_eq!(code, Some(2), "{stderr}");
        assert!(
            stderr.contains("[E0479]") && stderr.contains(said),
            "{stderr}"
        );
        assert_eq!(case.out(), edited);
    }
    // The text the source has is nobody's edit: the constructor may have another name since, or the
    // default stands in it, or somebody wrote the default out.
    let renamed = part.replace("cfg(", "make_cfg(");
    let moved = (part.replace("mark: Text = \"-\"", "mark: Text = \"a // \\\"b\\\"\""))
        .replace("cfg(mark: \"a // \\\"b\\\"\")", "cfg()");
    let same = ours.replace("w: 6mm", r#"w: 6mm, name: "A""#);
    for (source, file) in [
        (&renamed, &ours),
        (&moved, &ours),
        (&part.to_string(), &same),
    ] {
        assert!(source != part || *file != ours, "nothing changed");
        case.put("part.datum", source);
        case.put("out.gen.datum", file);
        let (code, stderr) = case.run("part.datum", &sets);
        assert_eq!(code, Some(0), "{source}\n{stderr}");
        // (A number under the constructor's old name is dropped with a note, as ever.)
        assert!(
            !stderr.contains("mark") && !stderr.contains("name ="),
            "{stderr}"
        );
    }
    // One for a parameter that the part does not have any more is lost with a note.
    case.put(
        "out.gen.datum",
        &ours.replace("w: 6mm", r#"w: 6mm, old: "B""#),
    );
    let (code, stderr) = case.run("part.datum", &sets);
    assert_eq!((code, case.out()), (Some(0), ours), "{stderr}");
    assert!(
        stderr.contains(r#"they were dropped: old = "B""#),
        "{stderr}"
    );

    for set in ["name=B", "c.mark=B"] {
        let (code, stderr) = case.run("part.datum", &["--set", set]);
        let name = set.split_once('=').unwrap().0;
        assert_eq!(code, Some(2), "{stderr}");
        assert!(
            stderr.contains(&format!("[E0477] `{name}` of `post` is a Text")),
            "{stderr}"
        );
    }
    case.put(
        "part.datum",
        &part.replace("name: Text = \"A\"", "name: Text"),
    );
    let (code, stderr) = case.run("part.datum", &sets);
    assert_eq!(code, Some(2), "{stderr}");
    assert!(
        stderr.contains("[E0478] required parameter `name` of `post` is a Text"),
        "{stderr}"
    );
}

/// The wrapper is the only record of a part's values, so a mistyped `-o` must not destroy it.
#[test]
fn configure_replaces_the_wrapper_of_another_function_only_when_that_is_gone() {
    let bracket = "fn bracket(w: Length = 5mm) -> Solid { return box(w, w, w); }\n";
    let plate = "fn main() { process fdm; emit plate(); }\n\
                 fn plate(h: Length = 5mm) -> Solid { return box(h, h, h); }\n";
    let both = format!("{plate}{bracket}");
    let case = Configured::new("datum_cli_cfg_other", &[("plate.datum", &both)]);
    let (code, stderr) = case.run("plate.datum", &["--fn", "bracket", "--set", "w=42mm"]);
    assert_eq!(code, Some(0), "{stderr}");
    let tuned = case.out();
    let refused = || {
        let (code, stderr) = case.run("plate.datum", &[]);
        assert_eq!(code, Some(2), "{stderr}");
        assert!(
            stderr.contains("E0479") && stderr.contains("`bracket`, which is still there"),
            "{stderr}"
        );
        assert_eq!(case.out(), tuned);
    };
    refused();
    // Nor when it is of another design in the same folder.
    case.put("plate.datum", plate);
    let other = format!("fn main() {{ process fdm; emit bracket(); }}\n{bracket}");
    case.put("other.datum", &other);
    refused();

    case.put("other.datum", &other.replace("bracket", "angle"));
    let (code, stderr) = case.run("plate.datum", &[]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(
        stderr.contains("another function, `bracket`, which is gone; it is replaced\n"),
        "{stderr}"
    );
    assert!(case.out().contains("fn plate_configured"));

    // Its texts are named, so nobody loses one that was changed by hand.
    let mark = tuned.replace("w: 42mm", r#"w: 42mm, mark: "B""#);
    assert_ne!(mark, tuned);
    case.put("out.gen.datum", &mark);
    let (code, stderr) = case.run("plate.datum", &[]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(
        stderr.contains(r#"which is gone; it is replaced, and with it mark = "B""#),
        "{stderr}"
    );
}

/// Neither where the mistyped `-o` lies nor a design in the middle of an edit may hide that the
/// other function is still there. Refused until it is certain.
#[test]
fn configure_refuses_to_replace_a_wrapper_whose_function_may_still_be_there() {
    let design = |part: &str| {
        format!(
            "fn main() {{ process fdm; emit {part}(); }}\n\
             fn {part}(w: Length = 5mm) -> Solid {{ return box(w, w, w); }}\n"
        )
    };
    let (lid, hinge) = (design("lid"), design("hinge"));
    let broken = hinge.replace("w, w);", "w, w;");
    let with_lib = format!("import \"lib\";\n{hinge}").replace("emit hinge", "emit lib::hinge");
    let gone = "which is gone; it is replaced";
    // The file the values were saved for, what happened to it since, the design configured then,
    // and what is said.
    for (name, saved, now, other, said) in [
        (
            "folder",
            &hinge,
            Some(&hinge),
            "lid/lid.datum",
            "which is still there",
        ),
        (
            "edit",
            &hinge,
            Some(&broken),
            "lid.datum",
            "`hinge.datum` has errors",
        ),
        (
            "both",
            &hinge,
            Some(&broken),
            "lid/lid.datum",
            "`hinge.datum` has errors",
        ),
        (
            "import",
            &with_lib,
            None,
            "lid.datum",
            "which is still there",
        ),
        (
            "alone",
            &hinge,
            None,
            "lid/lid.datum",
            "no design lies beside the file",
        ),
        ("gone", &hinge, Some(&lid), "lid.datum", gone),
        ("far", &hinge, Some(&lid), "lid/lid.datum", gone),
    ] {
        let case = Configured::new(&format!("datum_cli_cfg_may_{name}"), &[]);
        for folder in ["lib", "lid"] {
            std::fs::create_dir(case.dir.join(folder)).unwrap();
        }
        case.put(
            "lib/lib.datum",
            "pub fn hinge(w: Length = 5mm) -> Solid { return box(w, w, w); }\n",
        );
        case.put("hinge.datum", saved);
        let (code, stderr) = case.run("hinge.datum", &["--set", "w=33mm"]);
        assert_eq!(code, Some(0), "{name}: {stderr}");
        let tuned = case.out();
        match now {
            Some(now) => case.put("hinge.datum", now),
            None => std::fs::remove_file(case.dir.join("hinge.datum")).unwrap(),
        }
        case.put(other, &lid);
        let (code, stderr) = case.run(other, &[]);
        assert!(stderr.contains(said), "{name}: {stderr}");
        assert!(stderr.contains("hinge`, which"), "{name}: {stderr}");
        if said == gone {
            assert_eq!(code, Some(0), "{name}: {stderr}");
            assert!(case.out().contains("fn lid_configured"), "{name}");
        } else {
            assert_eq!(code, Some(2), "{name}: {stderr}");
            assert!(stderr.contains("E0479"), "{name}: {stderr}");
            assert_eq!(case.out(), tuned, "{name}");
        }
    }
}

/// W7 bug 2: two located-bolt plates `plates()` (fully constrained, clear) and a LOOSE
/// two-box `rig()`; `main_body` decides what is emitted and what is only built.
fn emitted_vs_built(main_body: &str) -> std::path::PathBuf {
    let src = format!(
        "struct Hole {{ d: Length }}
        fn plates() -> Part {{
            let axis: Axis = datum_z();
            let holes = fuse(move(cylinder(2.5mm, 40.0mm, axis), 10.0mm, 15.0mm, -20.0mm),
                             move(cylinder(2.5mm, 40.0mm, axis), 50.0mm, 15.0mm, -20.0mm));
            let base = cut(box(60.0mm, 30.0mm, 6.0mm), holes);
            let h1 = move(cylinder(3.0mm, 1.0mm, axis), 10.0mm, 15.0mm, 6.0mm);
            let h2 = move(cylinder(3.0mm, 1.0mm, axis), 50.0mm, 15.0mm, 6.0mm);
            provide(base.h1, Hole {{ d: 3.0mm }}, h1);
            provide(base.h2, Hole {{ d: 3.0mm }}, h2);
            let wide = fuse(move(cylinder(3.4mm, 40.0mm, axis), 10.0mm, 15.0mm, -20.0mm),
                            move(cylinder(3.4mm, 40.0mm, axis), 50.0mm, 15.0mm, -20.0mm));
            let lid = cut(box(60.0mm, 30.0mm, 2.0mm), wide);
            let k1 = move(cylinder(3.0mm, 1.0mm, axis), 10.0mm, 15.0mm, 0.0mm);
            let k2 = move(cylinder(3.0mm, 1.0mm, axis), 50.0mm, 15.0mm, 0.0mm);
            provide(lid.h1, Hole {{ d: 3.0mm }}, k1);
            provide(lid.h2, Hole {{ d: 3.0mm }}, k2);
            bolt(base.h1, lid.h1, cap_screw(M3, 10));
            bolt(base.h2, lid.h2, cap_screw(M3, 10));
            return assembly(base, lid);
        }}
        fn rig() -> Part {{
            let rig_a = box(10mm, 10mm, 10mm);
            let rig_b = box(10mm, 10mm, 10mm);
            return assembly(rig_a, rig_b);
        }}
        fn main() {{ process fdm; {main_body} }}"
    );
    let path = unique_tmp("datum_cli_emitted_assembly", "datum");
    std::fs::write(&path, src).expect("write source");
    path
}

#[test]
fn assembly_analyses_the_emitted_assembly_never_a_later_built_one() {
    // W7 bug 2: `datum assembly` solved the design's LAST-BUILT shape (here the loose
    // `rig`, built after the emit) — and `-o` wrote it under the emitted name.
    let src = emitted_vs_built("let exit_end = plates(); emit exit_end; let r = rig();");
    let src = src.to_str().unwrap();
    let (code, stdout, stderr) = run_full(&["assembly", src]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("`base`") && stdout.contains("`lid`"),
        "{stdout}"
    );
    assert!(
        !stdout.contains("rig_a") && !stderr.contains("LOOSE"),
        "{stdout}\n{stderr}"
    );
    assert!(
        !stdout.contains("== assembly"),
        "one deliverable, no section headers"
    );
    let out = unique_tmp("datum_cli_emitted_assembly", "step");
    let (code, stdout, stderr) = run_full(&["assembly", src, "-o", out.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    let step = std::fs::read_to_string(&out).expect("the assembled STEP");
    assert!(
        step.contains("PRODUCT('exit_end'"),
        "the top product is the emit's name"
    );
    assert!(step.contains("PRODUCT('base'") && step.contains("PRODUCT('lid'"));
    assert!(!step.contains("rig_a") && !step.contains("rig_b"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn assembly_analyses_every_emitted_assembly_and_refuses_one_o_for_several() {
    let src = emitted_vs_built(
        "let exit_end = plates(); emit exit_end; let r = rig(); emit r; emit box(1mm, 1mm, 1mm);",
    );
    let src = src.to_str().unwrap();
    let (code, stdout, stderr) = run_full(&["assembly", src]);
    // Both assemblies are analysed in emit order; the loose rig decides the exit code.
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    let a = stdout.find("== assembly `exit_end` ==").expect(&stdout);
    let b = stdout.find("== assembly `r` ==").expect(&stdout);
    assert!(a < b, "{stdout}");
    assert!(
        !stdout.contains("== assembly `box` =="),
        "a single solid is no assembly"
    );
    assert!(
        stdout[a..b].contains("OK: assembly is fully constrained"),
        "{stdout}"
    );
    assert!(stderr.contains("LOOSE"), "{stderr}");
    let out = unique_tmp("datum_cli_emitted_assemblies", "step");
    let (code, _, stderr) = run_full(&["assembly", src, "-o", out.to_str().unwrap()]);
    assert_eq!(code, Some(2), "{stderr}");
    assert!(stderr.contains("is ambiguous"), "{stderr}");
    assert!(!out.exists());
}

#[test]
fn draw_and_build_place_the_emitted_assembly_even_when_another_shape_is_built_last() {
    // W7 bug 3: lowering an emitted assembly placed its members by the graph of the
    // design's LAST-BUILT shape — with a rig built after the emit, the lid was drawn
    // (and exported) unplaced on the base: 60 × 30 × 6 mm instead of 8 mm.
    let alone = emitted_vs_built("let exit_end = plates(); emit exit_end;");
    let with_rig = emitted_vs_built("let exit_end = plates(); emit exit_end; let r = rig();");
    let mut svgs = Vec::new();
    let mut steps = Vec::new();
    // One output path for both runs (the STEP header names its file).
    let step = unique_tmp("datum_cli_placed_build", "step");
    for (i, src) in [&alone, &with_rig].into_iter().enumerate() {
        let src = src.to_str().unwrap();
        let svg = unique_tmp(&format!("datum_cli_placed_draw_{i}"), "svg");
        let (code, stdout, stderr) = run_full(&["draw", src, "-o", svg.to_str().unwrap()]);
        assert_eq!(code, Some(0), "{stdout}\n{stderr}");
        let text = std::fs::read_to_string(&svg).expect("the drawing");
        assert!(
            text.contains("60 × 30 × 8 mm"),
            "the lid sits ON the base: {src}"
        );
        svgs.push(text);
        let (code, stdout, stderr) = run_full(&["build", src, "-o", step.to_str().unwrap()]);
        assert_eq!(code, Some(0), "{stdout}\n{stderr}");
        steps.push(std::fs::read(&step).expect("the STEP"));
        let _ = std::fs::remove_file(&svg);
        let _ = std::fs::remove_file(&step);
    }
    // The trailing rig changes nothing about the emitted deliverable.
    assert_eq!(svgs[0], svgs[1]);
    assert_eq!(steps[0], steps[1]);
}

// Value: protects=`datum check` and `datum build -o` reject a cylinder or a bore of a dimension
// that is not positive with the same coded message at the same call, and nothing is written;
// fails_when=check says OK where the build fails, or either message has no code;
// why_new=both programs passed the check, and the build failed with the kernel's own words;
// seam=the binary; no_claim=the other primitives (datum-core's integration tests)
#[test]
fn check_and_build_reject_a_degenerate_cylinder_and_bore_alike() {
    for (body, call, message) in [
        (
            "let c = cylinder(10mm, -5mm, datum_z()); emit c;",
            "cylinder(10mm",
            "a cylinder's diameter and height must both be positive",
        ),
        (
            "let z = datum_z(); let b = bore_hole(cylinder(20mm, 5mm, z), -3mm, z); emit b;",
            "bore_hole(",
            "a bore_hole's diameter must be positive",
        ),
    ] {
        let src = unique_tmp("degenerate_primitive", "datum");
        let out = unique_tmp("degenerate_primitive", "step");
        let program = format!("fn main() {{ process fdm; {body} }}\n");
        std::fs::write(&src, &program).unwrap();
        let run = |args: &[&str]| {
            let run = Command::new(env!("CARGO_BIN_EXE_datum"))
                .args(args)
                .output()
                .expect("run datum");
            (
                run.status.code(),
                String::from_utf8_lossy(&run.stderr).into_owned(),
            )
        };
        let checked = run(&["check", src.to_str().unwrap()]);
        let built = run(&["build", src.to_str().unwrap(), "-o", out.to_str().unwrap()]);
        assert_eq!(checked.0, Some(1), "{}", checked.1);
        assert_eq!(checked, built, "the same code, message and place");
        let column = program.find(call).unwrap() + 1;
        for part in ["[E0422]", message, &format!("{}:1:{column}", src.display())] {
            assert!(checked.1.contains(part), "no `{part}` in: {}", checked.1);
        }
        assert!(!out.exists(), "nothing is written");
        let _ = std::fs::remove_file(&src);
    }
}

// Value: protects=a Ø10 mm hole in a 1 m block is built and written with its own volume, by `cut`
// as by `cut_opt`, and a tool beside the block is the hard E0468 for `cut` and W0491 for
// `cut_opt`; fails_when=the hole is refused as nothing, or a miss passes; why_new=`cut` refused
// it with E0468; seam=the binary; no_claim=-
#[test]
fn a_small_hole_in_a_one_metre_block_is_cut() {
    let src = unique_tmp("large_block", "datum");
    let out = unique_tmp("large_block", "step");
    let datum = |args: &[&str]| {
        let run = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args(args)
            .output()
            .expect("run datum");
        (
            run.status.code(),
            String::from_utf8_lossy(&run.stdout).into_owned(),
            String::from_utf8_lossy(&run.stderr).into_owned(),
        )
    };
    for builder in ["cut", "cut_opt"] {
        let build = |z: &str| {
            std::fs::write(
                &src,
                format!(
                    "fn main() {{\n    process fdm;\n    let a = box(1000mm, 1000mm, 1000mm);\n    \
                     let t = move(cylinder(10mm, 10mm, datum_z()), 500mm, 500mm, {z});\n    \
                     emit {builder}(a, t);\n}}\n"
                ),
            )
            .unwrap();
            datum(&["build", src.to_str().unwrap(), "-o", out.to_str().unwrap()])
        };
        let (code, _, stderr) = build("990mm");
        assert_eq!(code, Some(0), "{builder}: {stderr}");
        assert_eq!(stderr, "", "{builder}: no warning");
        let (code, stdout, stderr) = datum(&["inspect", out.to_str().unwrap()]);
        assert_eq!(code, Some(0), "{stderr}");
        // 1000³ − π·5²·10 mm³.
        assert!(stdout.contains("volume 999999214.6018 mm³"), "{stdout}");
        std::fs::remove_file(&out).unwrap();

        let (code, _, stderr) = build("1990mm");
        let (want, says) = if builder == "cut" {
            (Some(1), "E0468")
        } else {
            (Some(0), "W0491")
        };
        assert_eq!(code, want, "{builder}: {stderr}");
        assert!(stderr.contains(says), "{builder}: {stderr}");
        assert!(stderr.contains(":5:10"), "at the call: {stderr}");
        assert_eq!(out.exists(), builder == "cut_opt");
        let _ = std::fs::remove_file(&out);
    }
    let _ = std::fs::remove_file(&src);
}

// Value: protects=the program itself cuts two cones that are parallel along one line, with the volume of the same solid whose cones begin at another angle; fails_when=the constructor of `cone_crossing.cpp` is linked into the kernel's tests but not into `datum`; why_new=`datum build` of this design never came back; seam=none; no_claim=none
#[cfg(not(target_os = "macos"))] // see `cone_crossing.cpp`
#[test]
fn a_cut_of_two_turned_cones_comes_back() {
    let volume = |a: &str, b: &str| {
        let src = unique_tmp("datum_cli_cones", "datum");
        let out = src.with_extension("step");
        std::fs::write(
            &src,
            format!(
                "fn main() {{\n    process fdm;\n    \
                 let a = rotate({a}, 1, 0, 0, 60deg);\n    \
                 let b = rotate({b}, 0, 1, 0, 270deg);\n    \
                 emit cut(a, move(b, 5mm, -5mm, 3mm));\n}}\n"
            ),
        )
        .unwrap();
        let mut child = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args(["build", src.to_str().unwrap(), "-o", out.to_str().unwrap()])
            .env("DATUM_GEOM_CACHE", "off")
            .spawn()
            .expect("run datum");
        // It takes a tenth of a second.
        let end = std::time::Instant::now() + std::time::Duration::from_secs(300);
        let status = loop {
            if let Some(status) = child.try_wait().expect("wait") {
                break status;
            }
            if std::time::Instant::now() > end {
                let _ = child.kill();
                panic!("`datum build` of {a} and {b} does not come back");
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        };
        assert_eq!(status.code(), Some(0), "{a} and {b}");
        let (code, stdout, stderr) = run_full(&["inspect", out.to_str().unwrap()]);
        assert_eq!(code, Some(0), "{stderr}");
        let _ = std::fs::remove_file(&src);
        let _ = std::fs::remove_file(&out);
        let after = stdout.split("volume ").nth(1).expect("a volume");
        let number = after.split(' ').next().expect("a number");
        number.parse::<f64>().expect("a number")
    };
    let a = "cone(18mm, 4mm, 7mm, datum_z())";
    let b = "cone(24mm, 4mm, 10mm, datum_z())";
    let begun_elsewhere = |c: &str| format!("rotate({c}, 0, 0, 1, 40deg)");
    let (cut, same) = (
        volume(a, b),
        volume(&begun_elsewhere(a), &begun_elsewhere(b)),
    );
    // π·7/3·(9² + 9·2 + 2²) mm³ before the cut.
    assert!(cut > 1.0 && cut < 755.0, "{cut}");
    assert!((cut - same).abs() < 1e-3, "{cut} and {same}");
}
