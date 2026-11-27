//! The OpenCascade shaded render (`datum draw --color`, the robot-plan sheets) needs an X
//! display only because OCCT's GL driver is GLX: with no `DISPLAY`, datum starts its own
//! private Xvfb (`datum-occt/src/display.rs`), so nothing has to run under `xvfb-run`. Without
//! Xvfb the render is the coded `E0471` naming the install — never a silent grey drawing.
//! Each case runs `datum` as its own process, so the private server's once-per-process
//! decision is fresh.

use std::process::Command;

fn bushing() -> String {
    format!(
        "{}/../../examples/bushing.datum",
        env!("CARGO_MANIFEST_DIR")
    )
}

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_render_display_{name}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir.join("bushing.png")
}

#[test]
fn a_colour_drawing_renders_with_no_display_set() {
    let out = scratch("headless");
    let run = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "draw",
            &bushing(),
            "-o",
            out.to_str().expect("utf-8"),
            "--color",
        ])
        .env_remove("DISPLAY")
        .env_remove("DATUM_XVFB")
        .output()
        .expect("run datum");
    let stderr = String::from_utf8_lossy(&run.stderr);
    assert_eq!(run.status.code(), Some(0), "stderr:\n{stderr}");
    let png = std::fs::read(&out).expect("the PNG");
    // an RGB PNG (colour type 2): the shaded raster made it in
    assert_eq!(&png[1..4], b"PNG");
    assert_eq!(png[25], 2, "colour type");
}

#[test]
fn without_xvfb_the_render_is_e0471_naming_the_install() {
    let out = scratch("missing");
    let run = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "draw",
            &bushing(),
            "-o",
            out.to_str().expect("utf-8"),
            "--color",
        ])
        .env_remove("DISPLAY")
        .env("DATUM_XVFB", "/nonexistent/Xvfb")
        .output()
        .expect("run datum");
    let stderr = String::from_utf8_lossy(&run.stderr);
    assert_eq!(run.status.code(), Some(1), "stderr:\n{stderr}");
    assert!(stderr.contains("E0471"), "{stderr}");
    assert!(stderr.contains("apt install xvfb"), "{stderr}");
    assert!(!out.exists(), "no grey drawing may be written");
}
