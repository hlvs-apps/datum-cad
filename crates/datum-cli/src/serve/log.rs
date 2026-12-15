//! The log file of a server process.

use std::fs::File;
use std::io;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::{Duration, SystemTime};

use super::workdir::open_file;

/// How long the log of a server that has ended is kept.
const KEPT: Duration = Duration::from_secs(7 * 24 * 60 * 60);

/// The servers that write one.
const NAMES: [&str; 2] = ["mcp", "configure"];

/// Log this process to `$XDG_STATE_HOME/datum/<name>-<pid>.log` (default
/// `~/.local/state/datum/`) and return the path. `name`: one of [`NAMES`]. For the whole
/// process, so the command calls it once, before [`super::start`]. `Err` only says that there is
/// no log.
pub fn log_to_file(name: &str) -> io::Result<PathBuf> {
    let set = |var: &str| std::env::var_os(var).filter(|v| !v.is_empty());
    let state = set("XDG_STATE_HOME")
        .map(PathBuf::from)
        .or_else(|| set("HOME").map(|home| PathBuf::from(home).join(".local/state")))
        .ok_or_else(|| io::Error::other("neither XDG_STATE_HOME nor HOME is set"))?;
    let folder = state.join("datum");
    std::fs::create_dir_all(&folder)?;
    remove_old(&folder, SystemTime::now());
    let path = folder.join(format!("{name}-{}.log", std::process::id()));
    tracing_subscriber::fmt()
        .with_writer(Mutex::new(create(&path)?))
        .with_ansi(false)
        .with_target(false)
        .try_init()
        .map_err(io::Error::other)?;
    Ok(path)
}

/// A new log that only this user can read: it holds the conversation. Locked as long as its
/// server runs.
pub(super) fn create(path: &Path) -> io::Result<File> {
    // Of a process that had the same number. A new file, since the old one keeps who may read it.
    match std::fs::remove_file(path) {
        Err(e) if e.kind() != io::ErrorKind::NotFound => return Err(e),
        _ => {}
    }
    let mut how = File::options();
    how.write(true).create_new(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut how, 0o600);
    let log = how.open(path)?;
    // Without a lock (some network drives) it is only not protected from the next start.
    let _ = log.try_lock();
    Ok(log)
}

/// Delete the logs nobody has written to for [`KEPT`] and whose server has ended.
pub(super) fn remove_old(folder: &Path, now: SystemTime) {
    for entry in std::fs::read_dir(folder).into_iter().flatten().flatten() {
        if !entry.file_name().to_str().is_some_and(is_log) {
            continue;
        }
        let path = entry.path();
        let old = || -> io::Result<bool> {
            let log = open_file(&path)?;
            let written = log.metadata()?.modified()?;
            let old = now.duration_since(written).is_ok_and(|age| age > KEPT);
            Ok(old && log.try_lock().is_ok())
        };
        if old().unwrap_or(false) {
            let _ = std::fs::remove_file(&path);
        }
    }
}

/// `mcp-4711.log`
fn is_log(name: &str) -> bool {
    let number = |name: &str| -> Option<String> {
        let (server, pid) = name.strip_suffix(".log")?.split_once('-')?;
        NAMES.contains(&server).then(|| pid.to_string())
    };
    number(name).is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
}
