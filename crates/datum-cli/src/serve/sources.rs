//! What a build was made from, and whether that is still what the disk holds.

use std::ffi::OsStr;
use std::io;
use std::path::{Path, PathBuf};
use std::time::UNIX_EPOCH;

use datum_core::module::resolve_entry;
use serde::{Deserialize, Serialize};

use crate::gate_cache::sha_hex;

/// The files of one build, each as the build read it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Sources {
    /// Everything the build depends on, imports, STEP files and what those load included, as the
    /// build child listed it; only the design when the child did not get that far.
    pub files: Vec<Source>,
    /// The folders it read as modules, so every `.datum` file in them belongs to the design.
    pub folders: Vec<Folder>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Source {
    pub path: PathBuf,
    /// `None`: it was not there, or not any more what the build had read.
    pub stamp: Option<Stamp>,
    /// The SHA-256 of what the build has read, in hex; `None` when it read no file, empty when
    /// nobody knows what it was.
    pub content: Option<String>,
    /// The kernel reads it itself, later than it was listed here.
    #[serde(default)]
    pub by_kernel: bool,
}

/// Says without reading a file that it is still the same one, also after a backup with an older
/// time was put back, or a copy that keeps its time. One with another stamp can still have the same
/// content: it was saved again, or lies on a drive that numbers its files anew.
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
    /// The design, when it is a file that was read without the others here: then a new one belongs
    /// to it only if the loader would take it now.
    pub alone: Option<PathBuf>,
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
    /// folder of the design or where the build missed it. Asks the disk.
    pub fn changed(&self) -> Option<PathBuf> {
        let changed = |file: &&Source| match Stamp::of(&file.path) {
            Ok(now) if Some(now) == file.stamp => false,
            Ok(now) => {
                let other_size = file.stamp.is_some_and(|read| read.size != now.size);
                other_size || file.content.is_none() || content(&file.path) != file.content
            }
            Err(e) => e.kind() == io::ErrorKind::NotFound && !file.missing(),
        };
        let new = |folder: &Folder| {
            let is_new = |path: &PathBuf| !folder.known.contains(&name(path));
            let found = datum_files(&folder.path).into_iter().find(is_new)?;
            let joins = |design: &PathBuf| resolve_entry(design) != *design;
            folder.alone.as_ref().is_none_or(joins).then_some(found)
        };
        (self.files.iter().find(changed))
            .map(|f| f.path.clone())
            .or_else(|| self.folders.iter().find_map(new))
    }
}

#[cfg(feature = "occt")]
impl Sources {
    /// Ask when the kernel is done: was a file that it reads itself written since it was listed?
    /// What it has read of that one nobody knows, also when it is again as it was, so from here
    /// on it counts as changed.
    pub fn written_meanwhile(&mut self) -> bool {
        let mut any = false;
        for file in self.files.iter_mut().filter(|f| f.by_kernel) {
            if Stamp::of(&file.path).ok() != file.stamp {
                (file.stamp, file.content) = (None, Some(String::new()));
                any = true;
            }
        }
        any
    }
}

impl Source {
    /// A file that nobody has read yet. An edit after this shows.
    pub fn now(path: &Path) -> Self {
        Source {
            path: path.to_path_buf(),
            // The stamp first: what is written after it has another one.
            stamp: Stamp::of(path).ok(),
            content: content(path),
            by_kernel: false,
        }
    }

    /// These files, which the kernel will read, and all that it may read along with them.
    #[cfg(feature = "occt")]
    pub fn imported(files: Vec<PathBuf>) -> Vec<Self> {
        let mut listed: Vec<Source> = Vec::new();
        let mut open = files;
        while let Some(path) = open.pop() {
            if listed.iter().any(|s| s.path == path) {
                continue;
            }
            let stamp = Stamp::of(&path).ok();
            let bytes = read(&path);
            if let Some(bytes) = &bytes {
                open.extend(crate::imported_files::other_files(&path, bytes));
            }
            listed.push(Source {
                content: bytes.map(|b| sha_hex(&b)),
                path,
                stamp,
                by_kernel: true,
            });
        }
        listed
    }

    /// It was not there for the build, which did without it.
    fn missing(&self) -> bool {
        self.stamp.is_none() && self.content.is_none()
    }

    /// A file that was read before, as `text`. An edit between that and now shows too, until it is
    /// undone.
    #[cfg_attr(not(feature = "occt"), allow(dead_code))]
    pub fn read_as(path: &Path, text: &str) -> Self {
        let mut source = Source::now(path);
        let read = Some(sha_hex(text.as_bytes()));
        if source.content != read {
            source.stamp = None;
            source.content = read;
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

fn content(path: &Path) -> Option<String> {
    read(path).map(|bytes| sha_hex(&bytes))
}

fn read(path: &Path) -> Option<Vec<u8>> {
    // A pipe would wait for somebody to write into it.
    path.is_file().then(|| std::fs::read(path).ok())?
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
