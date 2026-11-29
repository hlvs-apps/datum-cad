//! The X display OpenCascade's shaded render (`render_shaded`: `datum draw --color`, the
//! `datum robot-plan` sheets) draws on. On Linux and FreeBSD OCCT's OpenGL driver is GLX, so
//! it needs an X server even though it renders offscreen into a framebuffer object and never
//! shows a window. Where the shim does not render through X11 (`ffi::render_uses_x11`, the
//! shim's `DATUM_RENDER_XW`; macOS draws through Cocoa / CGL) nothing here runs: no
//! `DISPLAY` is needed and no Xvfb is started ([`for_render`]).
//!
//! - `DISPLAY` set: that display is used, as any X program would.
//! - `DISPLAY` unset (a headless box, CI, `cargo test` over ssh): datum starts ONE private
//!   virtual X server for the process — `Xvfb` (or the executable `DATUM_XVFB` names) with
//!   `-displayfd`, so it picks a free display number itself and parallel processes never
//!   collide — and renders on it. Nothing has to wrap the command in `xvfb-run`.
//!
//! The private server is private: it never listens on TCP (`-nolisten tcp`) and admits only
//! clients that present a fresh random MIT-MAGIC-COOKIE-1 (`-auth`). The cookie goes to the
//! server through its OWN STDIN — a pipe holding one Xauthority entry (the format written
//! here, no `xauth` needed) whose write end is closed before the server starts — and `-auth`
//! names that stdin (`/proc/self/fd/0`; `/dev/fd/0` off Linux), never a file. The server
//! stats its `-auth` path at EVERY connection and reloads it when it changed (an empty or
//! missing-then-recreated file with no entry enables local access for everyone; one with
//! another cookie admits its owner), so the path must be one nobody else can ever create or
//! change while it runs: a cookie FILE in the shared temp directory, deleted after the first
//! connection while its path stays visible in the server's argv, could be planted again by
//! any local user. A pipe nobody holds a write end of never changes, resolves to the
//! server's own descriptor, and leaves nothing on disk. The render's own connection
//! presents the cookie through Xlib (`XSetAuthorization` in the shim), never through
//! `XAUTHORITY`. No other local user can connect.
//!
//! The server lives exactly as long as this process. As soon as it reports its display this
//! module connects to it and keeps that connection open for the life of the process, and the
//! server runs with `-terminate`: it exits when its last client disconnects — when the OS
//! closes this process's connections, however the process ends (a render refused by a guard
//! before the shim ever connected, a panic, a signal). Before it reports its display it
//! cannot outlive this process either: writing the display number into the closed pipe of a
//! process that is gone is fatal to it.
//!
//! No Xvfb (and no `DISPLAY`) is an `Err` naming the fix (`apt install xvfb`), which the
//! drawing reports as `E0471` — never a silent grey drawing.

use std::sync::OnceLock;

/// This process's private server, or why it could not be started — decided once per process.
static PRIVATE: OnceLock<Result<private::Server, String>> = OnceLock::new();

/// The display name `render_shaded` hands the shim: an X display where the shim renders
/// through X11 ([`render_display`]), else none (empty) — without asking for `DISPLAY` or an
/// Xvfb, which a macOS session does not have.
pub(crate) fn for_render() -> Result<String, String> {
    display_if(crate::ffi::render_uses_x11())
}

fn display_if(uses_x11: bool) -> Result<String, String> {
    if !uses_x11 {
        return Ok(String::new());
    }
    render_display()
}

/// The X display name to render on: `DISPLAY` when set, else this process's private Xvfb
/// (started on first use).
fn render_display() -> Result<String, String> {
    if let Some(d) = std::env::var_os("DISPLAY").filter(|d| !d.is_empty()) {
        return Ok(d.to_string_lossy().into_owned());
    }
    PRIVATE
        .get_or_init(|| {
            let exe = std::env::var_os("DATUM_XVFB")
                .filter(|v| !v.is_empty())
                .unwrap_or_else(|| "Xvfb".into());
            let server = private::start(&exe)?;
            crate::ffi::set_x_authorization(&server.cookie);
            Ok(server)
        })
        .as_ref()
        .map(|s| s.display.clone())
        .map_err(Clone::clone)
}

#[cfg(unix)]
mod private {
    use std::ffi::OsStr;
    use std::io::{BufRead, BufReader, Read, Write};
    use std::os::unix::net::UnixStream;
    use std::process::{Child, ChildStdout, Command, Stdio};
    use std::time::Duration;

    /// The authorization protocol the cookie is for.
    const COOKIE_NAME: &[u8] = b"MIT-MAGIC-COOKIE-1";

    /// How long a started server may take to report its display (Xvfb needs well under a
    /// second): past it, it is killed and the render is refused.
    const DISPLAY_TIMEOUT: Duration = Duration::from_secs(10);

    /// A started private server, kept for the life of the process (see the module docs).
    pub(super) struct Server {
        /// `":N"`.
        pub(super) display: String,
        /// The cookie it admits.
        pub(super) cookie: [u8; 16],
        /// The server process: never waited — it ends itself once this process is gone.
        pub(super) _child: Child,
        /// The connection that keeps the server alive exactly as long as this process.
        _keepalive: UnixStream,
        /// The read end of the server's display pipe, kept open so that a later write by
        /// the server never meets a closed pipe.
        _pipe: BufReader<ChildStdout>,
    }

    /// The server's `-auth` path: its own standard input, resolved by the server itself.
    #[cfg(target_os = "linux")]
    pub(super) const AUTH_PATH: &str = "/proc/self/fd/0";
    #[cfg(not(target_os = "linux"))]
    pub(super) const AUTH_PATH: &str = "/dev/fd/0";

    /// Start `exe -displayfd 1 … -auth <its stdin>` with the cookie in its stdin pipe, read
    /// the display number it prints once it accepts connections, and connect to it at once.
    pub(super) fn start(exe: &OsStr) -> Result<Server, String> {
        let shown = exe.to_string_lossy().into_owned();
        let cookie = random_cookie()?;
        // The whole entry is written and the write end closed BEFORE the server starts: the
        // pipe (and its stat) never changes again, so the server loads the cookie exactly
        // once (at its first connection) and never reloads it. The entry is far below the
        // pipe's capacity, so the write never waits for a reader.
        let auth = std::io::pipe()
            .and_then(|(reader, mut writer)| {
                writer.write_all(&xauthority_entry(&cookie))?;
                drop(writer);
                Ok(reader)
            })
            .map_err(|e| format!("cannot hand the private X server its cookie ({e})"))?;
        let mut child = Command::new(exe)
            .args([
                "-displayfd",
                "1",
                "-screen",
                "0",
                "1920x1080x24",
                "-nolisten",
                "tcp",
                "-terminate",
                "-auth",
                AUTH_PATH,
            ])
            .stdin(auth)
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .map_err(|e| {
                format!(
                    "no X display for the OpenCascade render: DISPLAY is not set and `{shown}` \
                     could not be started ({e}); install Xvfb (`sudo apt install xvfb`) — datum \
                     starts it itself — or set DISPLAY / DATUM_XVFB"
                )
            })?;
        let Some(stdout) = child.stdout.take() else {
            let _ = child.kill();
            let _ = child.wait();
            return Err(format!("`{shown}` started without its display pipe"));
        };
        // Xvfb writes the number when it is ready, or exits (EOF) when it cannot start — or,
        // wedged (or a `DATUM_XVFB` that neither prints nor exits), does neither: the line is
        // read on a thread and waited for at most `DISPLAY_TIMEOUT`, then the server is
        // killed. Never a render that hangs.
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut reader = BufReader::new(stdout);
            let mut line = String::new();
            let read = reader.read_line(&mut line).map(|_| ());
            // The receiver is gone when the wait timed out: nothing to report.
            let _ = tx.send((read, line, reader));
        });
        let (read, line, reader) = match rx.recv_timeout(DISPLAY_TIMEOUT) {
            Ok(got) => got,
            Err(_) => {
                // Killing the server closes its end of the pipe: the reader thread ends.
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!(
                    "`{shown}` did not open a display within {} s (no display number on its \
                     -displayfd pipe); killed it",
                    DISPLAY_TIMEOUT.as_secs()
                ));
            }
        };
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
        // From this connection on, the server lives exactly as long as this process.
        let keepalive = match connect(number, Some(&cookie)) {
            Ok(s) => s,
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!(
                    "`{shown}` opened display :{number} but datum could not connect to it ({e})"
                ));
            }
        };
        Ok(Server {
            display: format!(":{number}"),
            cookie,
            _child: child,
            _keepalive: keepalive,
            _pipe: reader,
        })
    }

    /// 16 random bytes from the OS.
    fn random_cookie() -> Result<[u8; 16], String> {
        let mut c = [0u8; 16];
        std::fs::File::open("/dev/urandom")
            .and_then(|mut f| f.read_exact(&mut c))
            .map_err(|e| {
                format!("no random bytes for the private X server's cookie (/dev/urandom: {e})")
            })?;
        Ok(c)
    }

    /// One Xauthority entry (the `Xau` file format: family, address, display number,
    /// protocol name, data — each a big-endian `u16` length and its bytes). FamilyWild
    /// (0xFFFF) with an empty address and number: the display number is not known before
    /// the server runs (the server itself reads only the name and the data).
    pub(super) fn xauthority_entry(cookie: &[u8]) -> Vec<u8> {
        let mut out = 0xFFFFu16.to_be_bytes().to_vec();
        for field in [&b""[..], &b""[..], COOKIE_NAME, cookie] {
            out.extend_from_slice(&(field.len() as u16).to_be_bytes());
            out.extend_from_slice(field);
        }
        out
    }

    /// A completed X connection to local display `number`, presenting `cookie` (none:
    /// no authorization), or why the server refused it.
    pub(super) fn connect(number: u32, cookie: Option<&[u8]>) -> Result<UnixStream, String> {
        let path = format!("/tmp/.X11-unix/X{number}");
        let mut stream = UnixStream::connect(&path)
            .or_else(|e| connect_abstract(&path).map_err(|_| e))
            .map_err(|e| format!("{path}: {e}"))?;
        let timeout = Some(Duration::from_secs(10));
        stream
            .set_read_timeout(timeout)
            .and_then(|()| stream.set_write_timeout(timeout))
            .map_err(|e| format!("{path}: {e}"))?;
        setup(&mut stream, cookie)?;
        Ok(stream)
    }

    /// Linux also has the server's abstract-namespace socket of the same name.
    #[cfg(target_os = "linux")]
    fn connect_abstract(path: &str) -> std::io::Result<UnixStream> {
        use std::os::linux::net::SocketAddrExt;
        let addr = std::os::unix::net::SocketAddr::from_abstract_name(path.as_bytes())?;
        UnixStream::connect_addr(&addr)
    }

    #[cfg(not(target_os = "linux"))]
    fn connect_abstract(_path: &str) -> std::io::Result<UnixStream> {
        Err(std::io::ErrorKind::NotFound.into())
    }

    /// The X11 connection setup (protocol 11.0, little-endian), reading the whole reply.
    fn setup(stream: &mut UnixStream, cookie: Option<&[u8]>) -> Result<(), String> {
        let (name, data) = cookie.map_or((&b""[..], &b""[..]), |c| (COOKIE_NAME, c));
        let pad = |n: usize| (4 - n % 4) % 4;
        let mut req = vec![b'l', 0];
        req.extend_from_slice(&11u16.to_le_bytes());
        req.extend_from_slice(&0u16.to_le_bytes());
        req.extend_from_slice(&(name.len() as u16).to_le_bytes());
        req.extend_from_slice(&(data.len() as u16).to_le_bytes());
        req.extend_from_slice(&[0, 0]);
        for field in [name, data] {
            req.extend_from_slice(field);
            req.resize(req.len() + pad(field.len()), 0);
        }
        let io = |e: std::io::Error| format!("the X connection setup failed ({e})");
        stream.write_all(&req).map_err(io)?;
        let mut head = [0u8; 8];
        stream.read_exact(&mut head).map_err(io)?;
        let mut rest = vec![0u8; 4 * u16::from_le_bytes([head[6], head[7]]) as usize];
        stream.read_exact(&mut rest).map_err(io)?;
        match head[0] {
            1 => Ok(()),
            0 => {
                let n = (head[1] as usize).min(rest.len());
                Err(format!(
                    "the X server refused the connection: {}",
                    String::from_utf8_lossy(&rest[..n]).trim()
                ))
            }
            _ => Err("the X server asked for further authentication".to_string()),
        }
    }
}

#[cfg(not(unix))]
mod private {
    /// No private server off Unix (no Xvfb there).
    pub(super) struct Server {
        pub(super) display: String,
        pub(super) cookie: [u8; 16],
    }

    pub(super) fn start(_exe: &std::ffi::OsStr) -> Result<Server, String> {
        Err("no X display for the OpenCascade render: DISPLAY is not set".to_string())
    }
}

#[cfg(test)]
mod gate_tests {
    // Value: protects=a renderer that does not draw through X11 (macOS) never needs DISPLAY or an Xvfb — the render reaches the shim; where it does (Linux, FreeBSD) the X bootstrap stays; fails_when=`render_shaded` starts the X display bootstrap unconditionally (a macOS session without DISPLAY / Xvfb fails `draw --color` and the robot-plan sheets before the shim's own renderer), or the Rust gate and the shim's `DATUM_RENDER_XW` (and build.rs's libX11 link) disagree; why_new=nothing checked where the X bootstrap runs; seam=the macOS branch is the same function called with false (no macOS runner here); no_claim=that the macOS render itself works.
    #[test]
    fn the_x_bootstrap_runs_only_where_the_shim_renders_through_x11() {
        assert_eq!(
            crate::ffi::render_uses_x11(),
            cfg!(any(target_os = "linux", target_os = "freebsd")),
            "the shim's DATUM_RENDER_XW disagrees with the targets build.rs links libX11 for"
        );
        // Without X11 no display is asked for: no DISPLAY lookup, no private Xvfb (an unset
        // DISPLAY and a missing Xvfb would be an Err here).
        assert_eq!(super::display_if(false), Ok(String::new()));
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::private;

    // Value: protects=the private Xvfb admits only datum's own cookie and never listens on TCP, also after its first connection loaded the cookie; fails_when=the server starts without -auth (any local user connects) or with TCP listening, or a later reload of its auth source re-opens it; why_new=nothing checked who may connect to the private server; seam=none; no_claim=a server binary other than Xvfb (DATUM_XVFB).
    #[test]
    fn the_private_server_admits_only_its_own_cookie() {
        let mut server = private::start("Xvfb".as_ref())
            .unwrap_or_else(|e| panic!("{e} (the render tests need Xvfb: sudo apt install xvfb)"));
        let number: u32 = server.display[1..].parse().expect("display number");
        let admitted = private::connect(number, Some(&server.cookie));
        let anonymous = private::connect(number, None);
        let mut wrong = server.cookie;
        wrong[0] ^= 1;
        let forged = private::connect(number, Some(&wrong));
        let tcp = std::net::TcpStream::connect(("127.0.0.1", (6000 + number) as u16));
        // This test started the server: stop it before judging.
        let _ = server._child.kill();
        let _ = server._child.wait();
        assert!(admitted.is_ok(), "{:?}", admitted.err());
        assert!(
            anonymous.is_err(),
            "a client without the cookie was admitted"
        );
        assert!(forged.is_err(), "a client with another cookie was admitted");
        assert!(tcp.is_err(), "the private server listens on TCP");
    }

    // Value: protects=the cookie entry Xvfb's -auth reads (from its stdin) is a well-formed Xau entry for any display; fails_when=a length is written little-endian or a field is missing, so the server loads no cookie and admits nobody (or, unloaded, everyone); why_new=the entry is written by datum itself, without xauth; seam=none; no_claim=Xau files with several entries.
    #[test]
    fn the_cookie_file_is_one_wild_entry() {
        let e = private::xauthority_entry(&[7u8; 16]);
        let mut want = vec![0xFF, 0xFF, 0, 0, 0, 0, 0, 18];
        want.extend_from_slice(b"MIT-MAGIC-COOKIE-1");
        want.extend_from_slice(&[0, 16]);
        want.extend_from_slice(&[7u8; 16]);
        assert_eq!(e, want);
    }

    // Value: protects=no local user can open the running private Xvfb by planting a file at the `-auth` path its argv shows (the server re-stats that path at every connection and reloads it when it changes: an EMPTY file enables local access for everyone, one with another cookie admits its owner); fails_when=the cookie path can be re-created while the server runs (the cookie file deleted from the shared temp directory after the first connection, its path still in argv); why_new=the cookie test above never touched the path after datum let go of it; seam=none; no_claim=a local attacker running as the same user (who can read the cookie anyway).
    #[cfg(target_os = "linux")]
    #[test]
    fn the_auth_path_cannot_be_planted_while_the_server_runs() {
        let mut server = private::start("Xvfb".as_ref())
            .unwrap_or_else(|e| panic!("{e} (the render tests need Xvfb: sudo apt install xvfb)"));
        let number: u32 = server.display[1..].parse().expect("display number");
        // The `-auth` path as any local user sees it (`ps`).
        let argv = std::fs::read(format!("/proc/{}/cmdline", server._child.id()))
            .expect("the server's argv");
        let argv: Vec<String> = argv
            .split(|b| *b == 0)
            .map(|a| String::from_utf8_lossy(a).into_owned())
            .collect();
        let auth = argv
            .iter()
            .position(|a| a == "-auth")
            .and_then(|i| argv.get(i + 1))
            .cloned()
            .unwrap_or_else(|| panic!("no -auth: {argv:?}"));
        // A connection attempt now (the server re-stats its auth path), then an EMPTY file
        // created at that path where the filesystem lets anyone create one, then another
        // attempt a second later (the server compares whole-second mtimes; a changed path
        // would be reloaded and found without a cookie).
        let before = private::connect(number, None);
        let planted = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&auth)
            .is_ok();
        // gstack-timing-ok: the X server compares whole-second mtimes of the auth path, so the plant must age past one second before the next connection would reload it (a lower bound, not a wait for a state — nothing to poll).
        std::thread::sleep(std::time::Duration::from_millis(1100));
        let after = private::connect(number, None);
        let still_ours = private::connect(number, Some(&server.cookie));
        if planted {
            let _ = std::fs::remove_file(&auth);
        }
        let _ = server._child.kill();
        let _ = server._child.wait();
        assert!(before.is_err(), "a client without the cookie was admitted");
        assert!(
            after.is_err(),
            "an empty file planted at the -auth path {auth} (planted: {planted}) opened the \
             server to every local client"
        );
        assert!(still_ours.is_ok(), "{:?}", still_ours.err());
    }
}
