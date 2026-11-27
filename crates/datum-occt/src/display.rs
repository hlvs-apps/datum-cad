//! The X display OpenCascade's shaded render (`render_shaded`: `datum draw --color`, the
//! `datum robot-plan` sheets) draws on. OCCT's OpenGL driver is GLX, so it needs an X server
//! even though it renders offscreen into a framebuffer object and never shows a window.
//!
//! - `DISPLAY` set: that display is used, as any X program would.
//! - `DISPLAY` unset (a headless box, CI, `cargo test` over ssh): datum starts ONE private
//!   virtual X server for the process — `Xvfb` (or the executable `DATUM_XVFB` names) with
//!   `-displayfd`, so it picks a free display number itself and parallel processes never
//!   collide — and renders on it. Nothing has to wrap the command in `xvfb-run`.
//!
//! The private server runs with `-terminate`: it exits when its last client disconnects. The
//! render keeps its one display connection open for the life of the process (see
//! `render_display` in the shim), so the server lives exactly as long as this process — and
//! goes with it however the process ends, since the OS closes that connection. It never
//! listens on TCP.
//!
//! No Xvfb (and no `DISPLAY`) is an `Err` naming the fix (`apt install xvfb`), which the
//! drawing reports as `E0471` — never a silent grey drawing.

use std::io::{BufRead, BufReader};
use std::process::{Command, Stdio};
use std::sync::OnceLock;

/// The private server's display (`":N"`), or why it could not be started — decided once per
/// process.
static PRIVATE: OnceLock<Result<String, String>> = OnceLock::new();

/// The X display name to render on: `DISPLAY` when set, else this process's private Xvfb
/// (started on first use).
pub(crate) fn render_display() -> Result<String, String> {
    if let Some(d) = std::env::var_os("DISPLAY").filter(|d| !d.is_empty()) {
        return Ok(d.to_string_lossy().into_owned());
    }
    PRIVATE.get_or_init(start_private_xvfb).clone()
}

/// Start `Xvfb -displayfd 1 …` and read the display number it prints once it accepts
/// connections.
fn start_private_xvfb() -> Result<String, String> {
    let exe = std::env::var_os("DATUM_XVFB")
        .filter(|v| !v.is_empty())
        .unwrap_or_else(|| "Xvfb".into());
    let shown = exe.to_string_lossy().into_owned();
    let mut child = Command::new(&exe)
        .args([
            "-displayfd",
            "1",
            "-screen",
            "0",
            "1920x1080x24",
            "-nolisten",
            "tcp",
            "-terminate",
        ])
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .map_err(|e| {
            format!(
                "no X display for the OpenCascade render: DISPLAY is not set and `{shown}` could \
                 not be started ({e}); install Xvfb (`sudo apt install xvfb`) — datum starts it \
                 itself — or set DISPLAY / DATUM_XVFB"
            )
        })?;
    let Some(stdout) = child.stdout.take() else {
        let _ = child.kill();
        return Err(format!("`{shown}` started without its display pipe"));
    };
    let mut reader = BufReader::new(stdout);
    let mut line = String::new();
    // Xvfb writes the number when it is ready, or exits (EOF) when it cannot start.
    let read = reader.read_line(&mut line);
    let number = match (read, line.trim().parse::<u32>()) {
        (Ok(_), Ok(n)) => n,
        _ => {
            let _ = child.kill();
            let _ = child.wait();
            return Err(format!(
                "`{shown}` exited without opening a display (got {:?})",
                line.trim()
            ));
        }
    };
    // Keep the pipe's read end open (a later write by the server must not raise SIGPIPE in
    // it) and the child un-waited: the server ends itself with this process (`-terminate`).
    std::mem::forget(reader);
    std::mem::forget(child);
    Ok(format!(":{number}"))
}
