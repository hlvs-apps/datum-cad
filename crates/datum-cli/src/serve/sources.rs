//! What a build was made from, and whether that is still what the disk holds.

use std::path::{Path, PathBuf};
use std::time::SystemTime;

/// The files of one build. Whoever started it (the agent, Reload, a parameter), an edit after
/// `started` is not in it.
#[derive(Clone, Debug, PartialEq)]
pub struct Sources {
    /// Before anything was read.
    pub started: SystemTime,
    /// Everything the build depends on, imports and STEP files included, as the build child
    /// listed it; only the design when the child did not get that far.
    pub files: Vec<PathBuf>,
}

impl Sources {
    /// The first file that was written or removed since the build started. Asks the disk.
    pub fn changed(&self) -> Option<&Path> {
        let changed = |file: &Path| match std::fs::metadata(file).and_then(|m| m.modified()) {
            Ok(written) => written > self.started,
            Err(e) => e.kind() == std::io::ErrorKind::NotFound,
        };
        self.files.iter().map(PathBuf::as_path).find(|f| changed(f))
    }
}
