//! datum's private Xvfb (`src/display.rs`) must never outlive the process that started it.
//! The case that used to leak one: a render refused by a guard AFTER the server was started
//! but BEFORE the shim connected — a `-terminate` server that never had a client never
//! terminates. The render runs in a fresh child process (this test binary re-run for
//! `child_refused_render`), with `DATUM_XVFB` naming a wrapper that records the server's
//! PID and arguments; once the child is gone the server must be gone too.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{Duration, Instant};

use datum_core::geom::GeometryBackend;
use datum_occt::OcctBackend;

/// Set in the child process only.
const CHILD: &str = "DATUM_TEST_PRIVATE_DISPLAY_CHILD";

/// Not a check of its own: the child half of
/// `a_refused_render_leaves_no_private_xvfb_behind` (a no-op in a normal run).
#[test]
fn child_refused_render() {
    if std::env::var_os(CHILD).is_none() {
        return;
    }
    let mut b = OcctBackend::new();
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    // A zero view direction: the shim refuses it before it opens the display — after the
    // backend started the private server for it.
    let err = b
        .render_shaded(cube, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 8, 8)
        .expect_err("a degenerate view direction is refused");
    assert!(err.message.contains("degenerate"), "{}", err.message);
}

/// `Xvfb` on `PATH`.
fn xvfb() -> PathBuf {
    std::env::var_os("PATH")
        .into_iter()
        .flat_map(|p| std::env::split_paths(&p).collect::<Vec<_>>())
        .map(|d| d.join("Xvfb"))
        .find(|p| p.is_file())
        .expect("the render tests need Xvfb: sudo apt install xvfb")
}

/// Whether process `pid` still runs (a zombie waiting for its new parent to reap it does
/// not count).
fn running(pid: u32) -> bool {
    match std::fs::read_to_string(format!("/proc/{pid}/stat")) {
        Ok(stat) => stat
            .rsplit_once(')')
            .and_then(|(_, rest)| rest.split_whitespace().next())
            .is_some_and(|state| state != "Z" && state != "X"),
        Err(_) => false,
    }
}

fn scratch() -> PathBuf {
    let dir = std::env::temp_dir().join(format!("datum_private_display_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn wrapper(dir: &Path) -> PathBuf {
    use std::os::unix::fs::PermissionsExt;
    let path = dir.join("xvfb.sh");
    std::fs::write(
        &path,
        "#!/bin/sh\n\
         printf '%s\\n' \"$$\" > \"$DATUM_TEST_XVFB_PID\"\n\
         printf '%s\\n' \"$@\" > \"$DATUM_TEST_XVFB_ARGS\"\n\
         exec \"$DATUM_TEST_XVFB_REAL\" \"$@\"\n",
    )
    .expect("write the wrapper");
    std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o755)).expect("chmod");
    path
}

// Value: protects=the private Xvfb ends with its process even when no render ever connected to it, and is started private (-auth reading the cookie from the server's own stdin — no cookie file anyone could plant again — and -nolisten tcp); fails_when=the server is spawned before anything connects to it (a refused render orphans one Xvfb per run), is started without -auth, or reads its cookie from a path in a shared directory; why_new=the existing render tests only cover a render that connects; seam=none; no_claim=a process killed in the microseconds between the server reporting its display and datum connecting.
#[test]
fn a_refused_render_leaves_no_private_xvfb_behind() {
    let dir = scratch();
    let (pid_file, args_file) = (dir.join("pid"), dir.join("args"));
    let run = Command::new(std::env::current_exe().expect("this test binary"))
        .args(["--exact", "child_refused_render", "--test-threads=1"])
        .env(CHILD, "1")
        .env_remove("DISPLAY")
        .env("DATUM_XVFB", wrapper(&dir))
        .env("DATUM_TEST_XVFB_REAL", xvfb())
        .env("DATUM_TEST_XVFB_PID", &pid_file)
        .env("DATUM_TEST_XVFB_ARGS", &args_file)
        .output()
        .expect("run the child");
    assert!(
        run.status.success(),
        "the child failed:\n{}\n{}",
        String::from_utf8_lossy(&run.stdout),
        String::from_utf8_lossy(&run.stderr)
    );
    let pid: u32 = std::fs::read_to_string(&pid_file)
        .expect("the wrapper ran: the backend started a private server")
        .trim()
        .parse()
        .expect("a pid");
    let deadline = Instant::now() + Duration::from_secs(10);
    while running(pid) && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(50));
    }
    let orphaned = running(pid);
    if orphaned {
        // This test started it: do not leave it behind either way.
        let _ = Command::new("kill").arg(pid.to_string()).status();
    }
    assert!(
        !orphaned,
        "the private Xvfb (pid {pid}) outlived its process"
    );

    let args: Vec<String> = std::fs::read_to_string(&args_file)
        .expect("the server's arguments")
        .lines()
        .map(str::to_owned)
        .collect();
    let after = |flag: &str| {
        args.iter()
            .position(|a| a == flag)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    assert_eq!(after("-nolisten").as_deref(), Some("tcp"), "{args:?}");
    // The cookie never reaches the filesystem: `-auth` names the server's own stdin (a pipe
    // only it reads), not a path in a shared directory that anyone could create again.
    let auth = after("-auth").unwrap_or_else(|| panic!("no -auth: {args:?}"));
    assert_eq!(auth, "/proc/self/fd/0", "{args:?}");
    let _ = std::fs::remove_dir_all(&dir);
}
