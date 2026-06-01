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
