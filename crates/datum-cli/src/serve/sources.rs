//! What a build was made from, and whether that is still what the disk holds.

use std::ffi::OsStr;
use std::io;
use std::path::{Path, PathBuf};
use std::time::UNIX_EPOCH;

use serde::{Deserialize, Serialize};

/// The files of one build, each as the build read it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Sources {
    /// Everything the build depends on, imports and STEP files included, as the build child
    /// listed it; only the design when the child did not get that far.
    pub files: Vec<Source>,
    /// The folders it read as modules, so every `.datum` file in them belongs to the design.
    pub folders: Vec<Folder>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Source {
    pub path: PathBuf,
    /// `None`: it was not there, or not any more what the build had read.
    pub stamp: Option<Stamp>,
}

/// Tells two versions of a file apart, also when the later one has the older time: a backup put
/// back, or a copy that keeps its time.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Stamp {
    pub size: u64,
    /// Nanoseconds since 1970.
    pub modified: i64,
    /// The file's number on its disk: two files written in the same moment have one time.
    pub number: u64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Folder {
    pub path: PathBuf,
    /// The names of the files that were read there, or that are not the design's.
    pub known: Vec<String>,
}

impl Sources {
    /// `design` alone, as it is now.
    pub fn of_design(design: &Path) -> Self {
        Sources {
            files: vec![Source::now(design)],
            folders: Vec::new(),
        }
    }

    /// The first file that is not what the build read: edited, replaced, removed, or new in a
    /// folder of the design. Asks the disk.
    pub fn changed(&self) -> Option<PathBuf> {
        let changed = |file: &&Source| match Stamp::of(&file.path) {
            Ok(now) => Some(now) != file.stamp,
            Err(e) => e.kind() == io::ErrorKind::NotFound,
        };
        let new = |folder: &Folder| {
            let is_new = |path: &PathBuf| !folder.known.contains(&name(path));
            datum_files(&folder.path).into_iter().find(is_new)
        };
        (self.files.iter().find(changed))
            .map(|f| f.path.clone())
            .or_else(|| self.folders.iter().find_map(new))
    }
}

impl Source {
    /// A file that nobody has read yet. An edit after this shows.
    pub fn now(path: &Path) -> Self {
        Source {
            path: path.to_path_buf(),
            stamp: Stamp::of(path).ok(),
        }
    }

    /// A file that was read before, as `text`. An edit between that and now shows too.
    #[cfg_attr(not(feature = "occt"), allow(dead_code))]
    pub fn read_as(path: &Path, text: &str) -> Self {
        // The stamp first: what is written after it has another one.
        let mut source = Source::now(path);
        if !std::fs::read(path).is_ok_and(|now| now == text.as_bytes()) {
            source.stamp = None;
        }
        source
    }
}

impl Stamp {
    fn of(path: &Path) -> io::Result<Self> {
        let file = std::fs::metadata(path)?;
        let modified = match file.modified()?.duration_since(UNIX_EPOCH) {
            Ok(after) => i64::try_from(after.as_nanos()).unwrap_or(i64::MAX),
            Err(e) => i64::try_from(e.duration().as_nanos()).map_or(i64::MIN, |before| -before),
        };
        #[cfg(unix)]
        let number = std::os::unix::fs::MetadataExt::ino(&file);
        #[cfg(not(unix))]
        let number = 0;
        Ok(Stamp {
            size: file.len(),
            modified,
            number,
        })
    }
}

/// The files the module loader takes from a folder, in its order.
pub(crate) fn datum_files(folder: &Path) -> Vec<PathBuf> {
    // The folder of a bare file name.
    let here = folder.as_os_str().is_empty();
    let folder = if here { Path::new(".") } else { folder };
    let Ok(entries) = std::fs::read_dir(folder) else {
        return Vec::new();
    };
    let source = |p: &PathBuf| p.extension() == Some(OsStr::new("datum")) && p.is_file();
    let mut files: Vec<PathBuf> = (entries.flatten())
        .map(|e| e.path())
        .filter(source)
        .collect();
    files.sort();
    files
}

/// The name of a file as a list of known ones has it.
pub(crate) fn name(path: &Path) -> String {
    (path.file_name().unwrap_or_default())
        .to_string_lossy()
        .into_owned()
}
