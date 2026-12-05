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

// Value: protects=a private X server that never reports its display (a wedged Xvfb, a
// `DATUM_XVFB` that neither prints nor exits) is killed after the display timeout and the
// render is `E0471` — never a render that hangs; fails_when=the `-displayfd` pipe is read
// without a timeout (datum waits on the sleeping server for ever); why_new=only a server that
// cannot start (EOF at once) was tested; seam=none; no_claim=a server that prints its number
// and then never accepts the connection (the connect has its own 10 s socket timeout)
#[test]
fn a_server_that_never_reports_its_display_is_killed_and_e0471() {
    use std::os::unix::fs::PermissionsExt;
    let out = scratch("wedged");
    let dir = out.parent().expect("scratch dir").to_path_buf();
    let pid_file = dir.join("server.pid");
    let fake = dir.join("wedged-xvfb");
    std::fs::write(
        &fake,
        format!(
            "#!/bin/sh\necho $$ > '{}'\nexec sleep 600\n",
            pid_file.display()
        ),
    )
    .expect("write the fake server");
    std::fs::set_permissions(&fake, std::fs::Permissions::from_mode(0o755)).expect("chmod");
    let started = std::time::Instant::now();
    let mut child = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "draw",
            &bushing(),
            "-o",
            out.to_str().expect("utf-8"),
            "--color",
        ])
        .env_remove("DISPLAY")
        .env("DATUM_XVFB", &fake)
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::piped())
        .spawn()
        .expect("run datum");
    let mut err_pipe = child.stderr.take().expect("stderr");
    let reader = std::thread::spawn(move || {
        let mut s = String::new();
        let _ = std::io::Read::read_to_string(&mut err_pipe, &mut s);
        s
    });
    // Bounded here too: a hang fails the test instead of hanging it.
    let status = loop {
        if let Some(s) = child.try_wait().expect("wait") {
            break s;
        }
        if started.elapsed() > std::time::Duration::from_secs(120) {
            let _ = child.kill();
            let _ = child.wait();
            panic!("datum still waits on a server that never reports its display");
        }
        std::thread::sleep(std::time::Duration::from_millis(100));
    };
    let stderr = reader.join().expect("stderr reader");
    assert_eq!(status.code(), Some(1), "stderr:\n{stderr}");
    assert!(stderr.contains("E0471"), "{stderr}");
    assert!(
        stderr.contains("did not open a display within 10 s"),
        "{stderr}"
    );
    assert!(!out.exists(), "no grey drawing may be written");
    // The fake server was killed (and reaped), not left sleeping.
    let pid = std::fs::read_to_string(&pid_file).expect("the fake server ran");
    assert!(
        !std::path::Path::new(&format!("/proc/{}", pid.trim())).exists(),
        "the wedged server {} is still running",
        pid.trim()
    );
}
