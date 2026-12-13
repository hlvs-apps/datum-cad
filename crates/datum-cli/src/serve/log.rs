//! The log file of a server process.

use std::fs::File;
use std::io;
use std::path::PathBuf;
use std::sync::Mutex;

/// Log this process to `$XDG_STATE_HOME/datum/<name>-<pid>.log` (default
/// `~/.local/state/datum/`) and return the path. For the whole process, so the command calls
/// it once, before [`super::start`]. `Err` only says that there is no log.
pub fn log_to_file(name: &str) -> io::Result<PathBuf> {
    let set = |var: &str| std::env::var_os(var).filter(|v| !v.is_empty());
    let state = set("XDG_STATE_HOME")
        .map(PathBuf::from)
        .or_else(|| set("HOME").map(|home| PathBuf::from(home).join(".local/state")))
        .ok_or_else(|| io::Error::other("neither XDG_STATE_HOME nor HOME is set"))?;
    let folder = state.join("datum");
    std::fs::create_dir_all(&folder)?;
    let path = folder.join(format!("{name}-{}.log", std::process::id()));
    tracing_subscriber::fmt()
        .with_writer(Mutex::new(File::create(&path)?))
        .with_ansi(false)
        .with_target(false)
        .try_init()
        .map_err(io::Error::other)?;
    Ok(path)
}
