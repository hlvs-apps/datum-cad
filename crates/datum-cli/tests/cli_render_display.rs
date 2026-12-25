//! The pictures datum draws (`datum draw --color` and `--color-by`, `datum configure --render`,
//! the robot-plan sheets) need a graphics device and nothing else: no screen, no X server. A
//! machine without one is told what to install, never given a grey drawing.

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

fn example(name: &str) -> String {
    format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"))
}

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_render_display_{name}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// `datum`, with no screen to draw on.
fn datum(args: &[&str], out: &Path) -> Command {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_datum"));
    cmd.args(args)
        .arg("-o")
        .arg(out)
        .env_remove("DISPLAY")
        .env_remove("WAYLAND_DISPLAY");
    cmd
}

fn stderr(run: &Output) -> String {
    String::from_utf8_lossy(&run.stderr).into_owned()
}

// Value: protects=a coloured drawing needs no screen, and stderr stays datum's own; fails_when=the
// renderer opens a window or connects to a display server, or Mesa's drivers write to stderr about
// the graphics cards that are not theirs; why_new=the renderer before this one needed an X server;
// seam=none; no_claim=what the picture looks like (datum-render/tests/pictures.rs).
#[test]
fn a_colour_drawing_needs_no_display() {
    let dir = scratch("headless");
    let out = dir.join("bushing.png");
    let run = datum(&["draw", &example("bushing.datum"), "--color"], &out)
        .output()
        .expect("run datum");
    assert_eq!(run.status.code(), Some(0), "stderr:\n{}", stderr(&run));
    assert_eq!(stderr(&run), "");
    let png = std::fs::read(&out).expect("the PNG");
    // an RGB PNG (colour type 2): the shaded raster made it in
    assert_eq!(&png[1..4], b"PNG");
    assert_eq!(png[25], 2, "colour type");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=without a graphics device every command that draws says so with E0471 and names
// the package, and writes no picture; fails_when=one of them panics, falls back to a grey drawing or
// drops the code; why_new=the missing thing used to be an X server; seam=WGPU_BACKEND and
// VK_DRIVER_FILES, which hide every driver of the machine; no_claim=a driver that is there and fails.
#[test]
fn without_a_graphics_device_it_is_e0471_naming_the_package() {
    let dir = scratch("missing");
    let render = dir.join("pictures");
    let render = render.to_str().expect("utf-8");
    let hinge = example("cabinet_hinge_mount.datum");
    let (bushing, bayonet) = (example("bushing.datum"), example("bayonet_mount.datum"));
    for (what, args, out, code) in [
        ("sheet", vec!["draw", &bushing, "--color"], "a.png", 1),
        (
            "legend",
            vec!["draw", &bushing, "--color-by", "part"],
            "b.png",
            3,
        ),
        (
            "configure",
            vec!["configure", &hinge, "--render", render],
            "c.gen.datum",
            1,
        ),
        ("robot plan", vec!["robot-plan", &bayonet], "plan", 1),
    ] {
        let out = dir.join(out);
        let run = datum(&args, &out)
            .env("WGPU_BACKEND", "vulkan")
            .env("VK_DRIVER_FILES", "/nonexistent")
            .env("VK_ICD_FILENAMES", "/nonexistent")
            .output()
            .expect("run datum");
        let stderr = stderr(&run);
        assert_eq!(run.status.code(), Some(code), "{what}:\n{stderr}");
        assert!(stderr.contains("E0471"), "{what}:\n{stderr}");
        assert!(stderr.contains("mesa-vulkan-drivers"), "{what}:\n{stderr}");
        assert!(!out.exists(), "{what}: nothing may be written");
    }
    let _ = std::fs::remove_dir_all(&dir);
}
