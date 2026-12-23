//! IMPORTED FILES BY CONTENT: what the persistent geometry cache's keys hold for the file an
//! `import_geometry` / `import_assembly` names.
//!
//! The evaluator records a path and never opens it. So a shape built on an import is a function
//! of its subtree AND of the bytes of that file, and its content digest
//! ([`memo`](super::memo)) needs them. A lowering that asks the cache reads every imported file
//! once, up front, through the import's own guard ([`guarded`]), and puts the SHA-256 of the
//! bytes into the digests. The path is no part of them: the same file elsewhere is the same
//! geometry, an edited file at the same place is another.
//!
//! ## The file changes in between
//!
//! The digests are made before the kernel reads the file, and the file can be replaced in that
//! time. An import returns the hash of the bytes it built from (the per-build guard, `E0457`),
//! and the lowering compares it with the hash of the bytes the digest was made from
//! ([`AssetContent::hash`]). When they differ, the import's shape and everything built on it is
//! kept nowhere: the build is the one the new file gives, and no entry is stored under the name
//! of the old one.
//!
//! ## Once per build
//!
//! A command lowers a design many times (the checks, one lowering per exported part). The hash
//! of a file is kept for the process by the file's path and [`FileStamp`], but only when the
//! file had been left alone for [`SETTLED`] before it was read: two writes within one tick of
//! the file system's clock leave the same stamp, and such a file is read again.

use std::collections::BTreeMap;
use std::io::Read as _;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::{Duration, SystemTime};

use super::Fnv1a;
use crate::ir::{AssetId, Design, ImportedAsset};

/// How long a file must have been left alone for its [`FileStamp`] to name its bytes.
const SETTLED: Duration = Duration::from_secs(2);

/// What a file looked like: its size, its modification time and (unix) its device, inode and
/// status-change time. A file replaced (renamed over) or rewritten since differs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FileStamp {
    len: u64,
    modified: Option<SystemTime>,
    #[cfg(unix)]
    node: (u64, u64, i64, i64),
}

impl FileStamp {
    fn of(meta: &std::fs::Metadata) -> FileStamp {
        #[cfg(unix)]
        use std::os::unix::fs::MetadataExt as _;
        FileStamp {
            len: meta.len(),
            modified: meta.modified().ok(),
            #[cfg(unix)]
            node: (meta.dev(), meta.ino(), meta.ctime(), meta.ctime_nsec()),
        }
    }

    /// The stamp of `path` now; `None` when it cannot be read.
    pub fn now(path: &Path) -> Option<FileStamp> {
        std::fs::metadata(path).ok().map(|m| FileStamp::of(&m))
    }

    /// Whether the file was last touched at least [`SETTLED`] before `at`.
    fn settled(&self, at: SystemTime) -> bool {
        let old = |t: SystemTime| at.duration_since(t).is_ok_and(|age| age >= SETTLED);
        #[cfg(unix)]
        let changed = u64::try_from(self.node.2)
            .is_ok_and(|s| old(SystemTime::UNIX_EPOCH + Duration::from_secs(s.saturating_add(1))));
        #[cfg(not(unix))]
        let changed = true;
        changed && self.modified.is_some_and(old)
    }
}

/// The stamp of an imported file that may be read: a regular file (a FIFO or a device is never
/// opened, the read could block), inside the project root the loader recorded (a symlink
/// swapped in since cannot point the read elsewhere). `Err` says why not.
pub fn guarded(asset: &ImportedAsset) -> Result<FileStamp, String> {
    let path = Path::new(&asset.path);
    let meta = std::fs::metadata(path).map_err(|e| format!("cannot be read: {e}"))?;
    if !meta.is_file() {
        return Err("is not a regular file".into());
    }
    if let Some(root) = &asset.root {
        let real = std::fs::canonicalize(path).map_err(|e| format!("cannot be resolved: {e}"))?;
        if crate::module::asset_escapes_root(Path::new(root), &real) {
            return Err("resolves outside the project root".into());
        }
    }
    Ok(FileStamp::of(&meta))
}

/// The bytes of an imported file, by their hashes.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct AssetContent {
    /// The SHA-256: what the content digests hold.
    pub(crate) sha256: [u8; 32],
    /// The hash an import returns of the bytes it built from ([`super::fnv1a_hex`]).
    pub(crate) hash: String,
}

/// The files this process hashed: the content by path, valid while the stamp is the file's.
static HASHED: Mutex<BTreeMap<PathBuf, (FileStamp, AssetContent)>> = Mutex::new(BTreeMap::new());

/// The content of the file at `path`, whose stamp is `stamp`; `None` when it cannot be read or
/// changed while it was read.
fn content(path: &Path, stamp: &FileStamp) -> Option<AssetContent> {
    use sha2::{Digest as _, Sha256};
    // Held while the file is read: the check lanes lower the same design at the same time, and
    // one of them hashes it for all.
    let mut hashed = HASHED
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    if let Some((of, content)) = hashed.get(path) {
        if of == stamp {
            return Some(content.clone());
        }
    }
    let started = SystemTime::now();
    let mut file = std::fs::File::open(path).ok()?;
    let mut sha = Sha256::new();
    let mut fnv = Fnv1a::new();
    let mut buf = vec![0u8; 1 << 20];
    loop {
        match file.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => {
                sha.update(&buf[..n]);
                fnv.update(&buf[..n]);
            }
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(_) => return None,
        }
    }
    if FileStamp::now(path).as_ref() != Some(stamp) {
        return None;
    }
    let content = AssetContent {
        sha256: sha.finalize().into(),
        hash: fnv.hex(),
    };
    if stamp.settled(started) {
        hashed.insert(path.to_path_buf(), (stamp.clone(), content.clone()));
    }
    Some(content)
}

/// The contents of a design's imported files as one lowering found them.
#[derive(Debug, Default)]
pub(crate) struct AssetContents(BTreeMap<AssetId, AssetContent>);

impl AssetContents {
    /// Reads every imported file of `design`. One that may not or cannot be read has no
    /// content: nothing built on it has a digest, and its import reports the error in its place.
    pub(crate) fn of(design: &Design) -> AssetContents {
        // Several products of one file are several assets.
        let mut read: BTreeMap<&str, Option<AssetContent>> = BTreeMap::new();
        let mut out = BTreeMap::new();
        for (i, asset) in design.imported_assets.iter().enumerate() {
            let Ok(stamp) = guarded(asset) else {
                continue;
            };
            let found = read
                .entry(&asset.path)
                .or_insert_with(|| content(Path::new(&asset.path), &stamp));
            if let Some(found) = found {
                out.insert(AssetId(i), found.clone());
            }
        }
        AssetContents(out)
    }

    pub(crate) fn get(&self, asset: AssetId) -> Option<&AssetContent> {
        self.0.get(&asset)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a file's stamp stands for its bytes only once the file was left alone for a while (two writes within one clock tick leave one stamp); fails_when=a file written a moment ago counts as settled, or one that never does; why_new=the per-process hash memo is new; seam=FileStamp::settled; no_claim=a file system whose clock runs ahead
    #[test]
    fn a_file_written_a_moment_ago_is_hashed_again() {
        let dir = std::env::temp_dir().join(format!("datum_asset_{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("dir");
        let path = dir.join("a.step");
        std::fs::write(&path, b"one").expect("write");
        let stamp = FileStamp::now(&path).expect("stamp");
        assert!(!stamp.settled(SystemTime::now()));
        assert!(stamp.settled(SystemTime::now() + 2 * SETTLED));
        let one = content(&path, &stamp).expect("content");
        assert_eq!(one.hash, super::super::fnv1a_hex(b"one"));
        assert!(
            !HASHED.lock().expect("lock").contains_key(&path),
            "not kept: the next write could leave the same stamp"
        );
        std::fs::remove_file(&path).expect("remove");
        std::fs::remove_dir(&dir).expect("remove");
    }
}
