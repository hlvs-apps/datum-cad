//! CLI-level M1 tests: drive the `datum` binary's `build -o` end to end.
//! Requires the default `occt` feature (cargo test builds it on).

use std::process::Command;

fn example(name: &str) -> String {
    format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"))
}

#[test]
fn build_bushing_to_stl_exits_zero_and_writes_solid() {
    let out = std::env::temp_dir().join("datum_cli_bushing.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("bushing.datum"), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build should exit 0");
    let bytes = std::fs::read(&out).expect("stl written");
    assert!(bytes.starts_with(b"solid"), "STL should start with `solid`");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_bushing_to_step_exits_zero() {
    let out = std::env::temp_dir().join("datum_cli_bushing.step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("bushing.datum"), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum");
    assert!(status.success());
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_rejected_program_exits_one_and_writes_nothing() {
    let out = std::env::temp_dir().join("datum_cli_should_not_exist.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("bad_module.datum"), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum");
    assert!(!status.success(), "a rejected program must not exit 0");
    assert!(!out.exists(), "no geometry file should be written on rejection");
}

// ---- Milestone 2: obligation discharge through the CLI -------------------

/// Run `datum <args...>` and return (success, stdout).
fn run(args: &[&str]) -> (bool, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .output()
        .expect("run datum");
    (out.status.success(), String::from_utf8_lossy(&out.stdout).into_owned())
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
fn verify_tangent_gear_pair_exits_nonzero_and_does_not_pass() {
    // gear_pair: tangent blanks measure ~0 clearance => hard FAIL, exit nonzero.
    // It must NOT silently pass the >= 0.2mm obligation.
    let (ok, stdout) = run(&["verify", &example("gear_pair.datum")]);
    assert!(!ok, "a tangent gear pair must not exit 0 on >= 0.2mm clearance");
    assert!(
        stdout.contains("FAIL: clearance"),
        "expected a FAIL line, got:\n{stdout}"
    );
    assert!(
        !stdout.contains("PASS: clearance"),
        "tangent blanks must never report PASS"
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
    let out = std::env::temp_dir().join("datum_cli_spaced.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("spaced_gears.datum"), "-o", out.to_str().unwrap()])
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
    let out = std::env::temp_dir().join("datum_cli_gearpair_fail.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("gear_pair.datum"), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum");
    assert!(!status.success(), "a hard-failing obligation must exit nonzero");
    let bytes = std::fs::read(&out).expect("stl still written despite the failed obligation");
    assert!(bytes.starts_with(b"solid"), "STL should still be exported");
    let _ = std::fs::remove_file(&out);
}

// ---- Milestone 3: norm-referenced standard (purchased) parts ----------

#[test]
fn check_cap_screw_example_exits_zero() {
    // A standalone norm part compiles (no made geometry, no obligations).
    let (ok, stdout) = run(&["check", &example("cap_screw.datum")]);
    assert!(ok, "the cap_screw example must check OK, got:\n{stdout}");
    assert!(stdout.contains("OK: bolt compiled"), "got:\n{stdout}");
}

#[test]
fn check_ball_bearing_example_exits_zero() {
    let (ok, stdout) = run(&["check", &example("ball_bearing.datum")]);
    assert!(ok, "the ball_bearing example must check OK, got:\n{stdout}");
    assert!(stdout.contains("OK: bearing compiled"), "got:\n{stdout}");
}

#[test]
fn build_bolted_plate_to_stl_exits_zero_and_writes_solid() {
    // The made-part-paired-with-a-norm-part example builds: the made plate has real
    // geometry the kernel exports, while the cap screw is a purchased part.
    let out = std::env::temp_dir().join("datum_cli_bolted_plate.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("bolted_plate.datum"), "-o", out.to_str().unwrap()])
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
    let out = std::env::temp_dir().join("datum_cli_gearpair_nocheck.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("gear_pair.datum"),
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
