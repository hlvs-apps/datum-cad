//! What a build was made from, and whether that is still what the disk holds.
//!
//! Whatever can change a shape or a verdict is one of these:
//!
//! | what | where it is listed |
//! |------|--------------------|
//! | the `.datum` files of the design and of its imports, its fonts, the project file and its name registry as the naming checks read them | [`Sources::files`] |
//! | a link on the way to a font, STEP or STL file that leads somewhere else now | [`Sources::links`] |
//! | a file that is new in a folder of the design | [`Sources::folders`] |
//! | STEP and STL files, and what a STEP file loads | [`Sources::files`], [`Source::by_kernel`]; when nobody can say what it loads: [`Source::unfollowed`] |
//! | the printer calibration, the default printer of the project, and that there is none of them, or no name registry, yet | [`Sources::looked_for`] |
//! | the default printer of the command line (`--printer`) | [`Sources::printer`] |
//! | datum itself, how it was built, the kernel, the environment variables that switch something | [`Sources::made_by`] |
//!
//! There is no calibration of a user or a machine: datum looks for it above the design only. The
//! part function and its values are the caller's (`BuildArgs`).
//!
//! The viewer asks [`Sources::changed`] whether its scene is old. Who proves something for a model
//! that is already there asks `display::mounting::unchanged` too. The keys of cached verdicts
//! ([`crate::gate_cache`], [`crate::verdict_cache`]) hold what the text files have become, the
//! exact IR, with the contents of the imported files and the same [`Program`].

use std::ffi::OsStr;
use std::io;
use std::path::{Path, PathBuf};
use std::time::UNIX_EPOCH;

use datum_core::module::{canonicalize_existing_prefix, resolve_entry};
use datum_core::naming::find_up;
use serde::{Deserialize, Serialize};

use crate::gate_cache::{sha_hex, DATUM_VERSION, SOURCE_HASH, SWITCHES};
use crate::imported_files::Contents;

/// What one build was made from, each file as the build read it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Sources {
    /// Everything the build depends on, imports, STEP files and what those load included, as the
    /// build child listed it; only the design when the child did not get that far.
    pub files: Vec<Source>,
    /// The paths of imports that are not the plain path of their file.
    #[serde(default)]
    pub links: Vec<Link>,
    /// The folders it read as modules, so every `.datum` file in them belongs to the design.
    pub folders: Vec<Folder>,
    #[serde(default)]
    pub looked_for: Vec<LookedFor>,
    #[serde(default)]
    pub printer: Option<String>,
    #[serde(default)]
    pub made_by: Program,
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
    /// Why nobody knows all that the kernel reads along with it, as the rest of a sentence about
    /// it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unfollowed: Option<String>,
}

/// Says without reading a file that it is still the same one, also after a backup with an older
/// time was put back, or a copy that keeps its time, also when that was written into the file
/// itself. One with another stamp can still have the same content: it was saved again, got another
/// name or other rights, or lies on a drive that numbers its files anew.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Stamp {
    pub size: u64,
    /// Nanoseconds since 1970.
    pub modified: i64,
    /// The file's number on its disk: two files written in the same moment have one time.
    pub number: u64,
    /// When the disk last noted a change of it, in seconds and nanoseconds. Nobody can set that
    /// back, as they can `modified`.
    pub noted: (i64, i64),
}

/// A path that led to a file.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Link {
    /// Absolute, as the design writes it.
    pub written: PathBuf,
    pub file: PathBuf,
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

/// A file that would count wherever it is found.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LookedFor {
    pub name: String,
    pub folder: PathBuf,
    /// Also in the folders above, the nearest one counts ([`find_up`]).
    pub upwards: bool,
    pub found: Option<Source>,
}

/// Two runs of the same program make the same of the same files.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Program {
    pub datum_version: String,
    /// Of every source that computes a shape or a verdict ([`SOURCE_HASH`]).
    pub source_hash: String,
    /// Its features included: a build without OpenCascade and one with the kernel switched off
    /// (`DATUM_JOINT_KERNEL=off`) both report the kernel `stub`.
    pub build: String,
    pub kernel_version: String,
    /// [`SWITCHES`] and whatever OpenCascade takes from the environment (`CSF_…`: `CSF_MeshAlgo`
    /// chooses the mesher).
    pub switches: Vec<(String, Option<String>)>,
}

impl Program {
    /// This one, as it runs now.
    pub fn current() -> Self {
        let value = |v: std::ffi::OsString| v.to_string_lossy().into_owned();
        let ours = SWITCHES.map(|v| (v.to_string(), std::env::var_os(v).map(value)));
        let mut kernel: Vec<_> = std::env::vars_os()
            .map(|(name, v)| (value(name), Some(value(v))))
            .filter(|(name, _)| name.starts_with("CSF_"))
            .collect();
        kernel.sort();
        Program {
            datum_version: DATUM_VERSION.trim().to_string(),
            source_hash: SOURCE_HASH.to_string(),
            build: format!(
                "{} {} {} occt={}",
                if cfg!(debug_assertions) {
                    "debug"
                } else {
                    "release"
                },
                std::env::consts::ARCH,
                std::env::consts::OS,
                cfg!(feature = "occt")
            ),
            kernel_version: crate::kernel_version(),
            switches: ours.into_iter().chain(kernel).collect(),
        }
    }
}

impl Sources {
    /// `design` alone, as it is now.
    pub fn of_design(design: &Path) -> Self {
        Sources {
            files: vec![Source::now(design)],
            ..Sources::default()
        }
    }

    /// The first file that is not what the build read: edited, replaced, removed, or new in a
    /// folder of the design or where the build missed it; or the first link to another file. Asks
    /// the disk.
    pub fn changed(&self) -> Option<PathBuf> {
        let new = |folder: &Folder| {
            let is_new = |path: &PathBuf| !folder.known.contains(&name(path));
            let found = datum_files(&folder.path).into_iter().find(is_new)?;
            let joins = |design: &PathBuf| resolve_entry(design) != *design;
            folder.alone.as_ref().is_none_or(joins).then_some(found)
        };
        let moved = |link: &&Link| canonicalize_existing_prefix(&link.written) != link.file;
        (self.files.iter().find(|f| f.changed()))
            .map(|f| f.path.clone())
            .or_else(|| self.links.iter().find(moved).map(|l| l.written.clone()))
            .or_else(|| self.looked_for.iter().find_map(LookedFor::changed))
            .or_else(|| self.folders.iter().find_map(new))
    }
}

impl LookedFor {
    /// The file that counts now, or no longer does, when that is not what the build read.
    fn changed(&self) -> Option<PathBuf> {
        let there = || Some(self.folder.join(&self.name)).filter(|file| file.is_file());
        let now = match self.upwards {
            true => find_up(&self.folder, &self.name),
            false => there(),
        };
        match (&self.found, now) {
            (Some(read), Some(now)) if read.path == now => read.changed().then_some(now),
            (Some(read), None) => Some(read.path.clone()),
            (_, now) => now,
        }
    }
}

#[cfg(feature = "occt")]
impl Sources {
    /// Whether `other` has read the same files, with the same in them.
    pub fn same_as(&self, other: &Sources) -> bool {
        let found = |a: &LookedFor, b: &LookedFor| match (&a.found, &b.found) {
            (Some(a), Some(b)) => a.same_as(b),
            (a, b) => a.is_none() && b.is_none(),
        };
        let (files, looked_for) = (&self.files, &self.looked_for);
        files.len() == other.files.len()
            && self.links == other.links
            && looked_for.len() == other.looked_for.len()
            && files.iter().zip(&other.files).all(|(a, b)| a.same_as(b))
            && (looked_for.iter().zip(&other.looked_for))
                .all(|(a, b)| a.name == b.name && found(a, b))
    }

    /// A file that the kernel read more with than anybody can say, and why; so nobody can say either
    /// whether that is still the same.
    pub fn unfollowed(&self) -> Option<(&Path, &str)> {
        let mut files = self.files.iter();
        files.find_map(|f| Some((f.path.as_path(), f.unfollowed.as_deref()?)))
    }

    /// Whether this run makes the same of the same files.
    pub fn same_program(&self) -> bool {
        self.made_by == Program::current() && self.printer.as_deref() == crate::printer_flag()
    }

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
    fn changed(&self) -> bool {
        match Stamp::of(&self.path) {
            Ok(now) if Some(now) == self.stamp => false,
            Ok(now) => {
                let other_size = self.stamp.is_some_and(|read| read.size != now.size);
                other_size || self.content.is_none() || content(&self.path) != self.content
            }
            Err(e) => e.kind() == io::ErrorKind::NotFound && !self.missing(),
        }
    }

    #[cfg(feature = "occt")]
    fn same_as(&self, other: &Source) -> bool {
        self.path == other.path && self.content == other.content
    }

    /// A file that nobody has read yet. An edit after this shows.
    pub fn now(path: &Path) -> Self {
        Source {
            path: path.to_path_buf(),
            // The stamp first: what is written after it has another one.
            stamp: Stamp::of(path).ok(),
            content: content(path),
            by_kernel: false,
            unfollowed: None,
        }
    }

    /// A file of any size that the build did not take. It is known by its stamp alone.
    #[cfg(feature = "occt")]
    pub fn unread(path: &Path) -> Self {
        Source {
            path: path.to_path_buf(),
            stamp: Stamp::of(path).ok(),
            content: None,
            by_kernel: false,
            unfollowed: None,
        }
    }

    /// A file that the kernel will read, alone.
    #[cfg(feature = "occt")]
    pub fn by_kernel(path: &Path) -> Self {
        Source {
            by_kernel: true,
            ..Source::now(path)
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
            let contents = Contents::of(&path).ok();
            let mut unfollowed = None;
            if contents.as_ref().is_some_and(|c| c.names_others) {
                let named = crate::imported_files::other_files(&path);
                open.extend(named.files);
                unfollowed = named.unsure;
            }
            listed.push(Source {
                content: contents.map(|c| c.sha),
                path,
                stamp,
                by_kernel: true,
                unfollowed,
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
        Source::hashed_as(path, sha_hex(text.as_bytes()))
    }

    /// [`Source::read_as`] of a file whose content had this SHA-256.
    #[cfg_attr(not(feature = "occt"), allow(dead_code))]
    pub fn hashed_as(path: &Path, sha256: String) -> Self {
        let mut source = Source::now(path);
        let read = Some(sha256);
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
        let (number, noted) = {
            use std::os::unix::fs::MetadataExt as _;
            (file.ino(), (file.ctime(), file.ctime_nsec()))
        };
        #[cfg(not(unix))]
        let (number, noted) = (0, (0, 0));
        Ok(Stamp {
            size: file.len(),
            modified,
            number,
            noted,
        })
    }
}

fn content(path: &Path) -> Option<String> {
    Contents::of(path).ok().map(|contents| contents.sha)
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

#[cfg(all(test, feature = "occt"))]
mod tests {
    use super::*;

    /// Two imports whose links are swapped read the same files, and make another design of them.
    #[test]
    fn swapped_links_are_not_the_same_sources() {
        let read = |one: &str, two: &str| Sources {
            links: [("a.step", one), ("b.step", two)]
                .map(|(written, file)| Link {
                    written: written.into(),
                    file: file.into(),
                })
                .to_vec(),
            ..Sources::default()
        };
        assert!(read("x.step", "y.step").same_as(&read("x.step", "y.step")));
        assert!(!read("x.step", "y.step").same_as(&read("y.step", "x.step")));
    }
}
