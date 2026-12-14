//! A folder that a build step fills, filled again only when what it is made from has changed.
//! Part of the build script (`build_viewer.rs`); `tests/build_once.rs` tests it.

use std::path::{Path, PathBuf};

/// Fill `folder` with `make`, unless it was filled from this `source` before and everything
/// made then is still there.
///
/// The stamp beside the folder says so. It is removed before anything else is touched and
/// written last, so a step that is interrupted anywhere (Ctrl+C, a full disk) leaves none and is
/// repeated, instead of a half-empty folder that counts as done.
pub fn make_once(
    folder: &Path,
    source: &str,
    make: impl FnOnce(&Path) -> Result<(), String>,
) -> Result<(), String> {
    let stamp = folder.with_extension("stamp");
    if std::fs::read_to_string(&stamp).is_ok_and(|s| still_good(&s, folder, source)) {
        return Ok(());
    }
    let failed = |what: &str, path: &Path, e: std::io::Error| {
        Err(format!("viewer: cannot {what} {}: {e}", path.display()))
    };
    for (what, old) in [("remove", stamp.as_path()), ("clear", folder)] {
        let removed = if old.is_dir() {
            std::fs::remove_dir_all(old)
        } else {
            std::fs::remove_file(old)
        };
        match removed {
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => return failed(what, old, e),
            _ => {}
        }
    }
    make(folder)?;
    let mut made = Vec::new();
    if let Err(e) = list(folder, Path::new(""), &mut made) {
        return failed("list", folder, e);
    }
    made.sort();
    let mut text = format!("{source}\n");
    for (name, size) in made {
        text += &format!("{size} {}\n", name.display());
    }
    match std::fs::write(&stamp, text) {
        Ok(()) => Ok(()),
        Err(e) => failed("write", &stamp, e),
    }
}

/// The stamp names the source, then every file that was made with its size.
fn still_good(stamp: &str, folder: &Path, source: &str) -> bool {
    let mut lines = stamp.lines();
    lines.next() == Some(source)
        && lines.all(|line| {
            let Some((size, name)) = line.split_once(' ') else {
                return false;
            };
            let there = std::fs::metadata(folder.join(name));
            there.is_ok_and(|m| m.is_file() && m.len().to_string() == size)
        })
}

fn list(folder: &Path, below: &Path, out: &mut Vec<(PathBuf, u64)>) -> std::io::Result<()> {
    for entry in std::fs::read_dir(folder.join(below))? {
        let entry = entry?;
        let name = below.join(entry.file_name());
        let found = entry.metadata()?;
        if found.is_dir() {
            list(folder, &name, out)?;
        } else {
            out.push((name, found.len()));
        }
    }
    Ok(())
}
