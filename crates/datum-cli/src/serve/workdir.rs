//! Where a session's children write: one private temporary folder, a folder per generation
//! in it.

use std::fs::{File, TryLockError};
use std::io;
use std::path::{Path, PathBuf};

use tempfile::TempDir;

const PREFIX: &str = "datum-viewer-";
const LOCK: &str = "lock";

/// The session's folder. Removed when dropped. A killed server cannot do that, so the next
/// session does: the folder of a living one is locked, and the lock dies with its process.
pub(super) struct Workdir {
    dir: TempDir,
    _lock: File,
}

impl Workdir {
    pub fn create() -> io::Result<Self> {
        Self::create_in(&std::env::temp_dir())
    }

    pub fn create_in(parent: &Path) -> io::Result<Self> {
        sweep(parent);
        let dir = tempfile::Builder::new().prefix(PREFIX).tempdir_in(parent)?;
        // Locked before it gets its name, so a sweep never finds it unlocked.
        let unnamed = dir.path().join("lock.new");
        let lock = File::create(&unnamed)?;
        lock.lock()?;
        std::fs::rename(&unnamed, dir.path().join(LOCK))?;
        Ok(Workdir { dir, _lock: lock })
    }

    pub fn path(&self) -> &Path {
        self.dir.path()
    }

    /// An empty folder for build `generation`, removed with the last user of its scene.
    pub fn generation(&self, generation: u64) -> io::Result<GenDir> {
        tempfile::Builder::new()
            .prefix(&format!("gen-{generation}-"))
            .tempdir_in(self.dir.path())
            .map(GenDir)
    }
}

fn sweep(parent: &Path) {
    let Ok(entries) = std::fs::read_dir(parent) else {
        return;
    };
    for entry in entries.flatten() {
        if !entry.file_name().to_string_lossy().starts_with(PREFIX) || !own_folder(&entry) {
            continue;
        }
        let Ok(lock) = open_file(&entry.path().join(LOCK)) else {
            continue;
        };
        match lock.try_lock() {
            Ok(()) => {
                let removed = std::fs::remove_dir_all(entry.path());
                tracing::info!(folder = %entry.path().display(), ok = removed.is_ok(),
                    "removed the files of a killed session");
            }
            Err(TryLockError::WouldBlock | TryLockError::Error(_)) => {}
        }
    }
}

/// A folder of this user, and no link to one: everybody can put things into the temporary folder.
fn own_folder(entry: &std::fs::DirEntry) -> bool {
    // Of the entry itself, so a link is none.
    let Ok(it) = entry.metadata() else {
        return false;
    };
    #[cfg(unix)]
    // SAFETY: a plain system call without arguments.
    let ours = std::os::unix::fs::MetadataExt::uid(&it) == unsafe { libc::geteuid() };
    #[cfg(not(unix))]
    let ours = true;
    it.is_dir() && ours
}

/// Open a regular file to read. Anything else in its place is an error at once: a pipe is not
/// waited for and a link not followed.
pub(super) fn open_file(path: &Path) -> io::Result<File> {
    let mut how = File::options();
    how.read(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::custom_flags(&mut how, libc::O_NONBLOCK | libc::O_NOFOLLOW);
    let file = how.open(path)?;
    match file.metadata()?.is_file() {
        true => Ok(file),
        false => Err(io::ErrorKind::InvalidInput.into()),
    }
}

/// One build's files: what the build child writes into `out`, and the children's stderr.
pub(super) struct GenDir(TempDir);

impl GenDir {
    pub fn out(&self) -> PathBuf {
        self.0.path().join("out")
    }

    pub fn build_log(&self) -> PathBuf {
        self.0.path().join("build.log")
    }

    /// A folder of its own for one picture, removed when dropped.
    pub fn picture(&self) -> io::Result<TempDir> {
        tempfile::Builder::new()
            .prefix("picture-")
            .tempdir_in(self.0.path())
    }

    pub fn query_log(&self) -> PathBuf {
        self.0.path().join("query.log")
    }

    pub fn volume_log(&self) -> PathBuf {
        self.0.path().join("volume.log")
    }

    pub fn mounting_log(&self) -> PathBuf {
        self.0.path().join("mounting.log")
    }
}
