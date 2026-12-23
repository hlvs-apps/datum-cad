//! P4 — the PERSISTENT geometry cache: built shapes kept on disk across processes.
//!
//! A printed M6 thread costs about 0.3 s of booleans per hole, and a design re-runs the
//! same constructions on every `check` → `verify` → `export` round: the same thread cutter
//! cut into the same cheek, the same yoke, the same head. The lowering
//! (`datum_core::geom`) computes a CONTENT DIGEST of every cacheable shape — its kind,
//! every parameter by bit pattern, its profiles / paths and its inputs' digests
//! (`datum_core::geom::memo::content_digests`) — asks this cache before building one, and
//! stores every shape that took at least `GEOM_CACHE_MIN_BUILD` to build. A hit skips the
//! shape's whole subtree; an unchanged part of a design is read back in milliseconds, and
//! the second identical cut in one run is read back too.
//!
//! ## Trust model (the FEM / gate caches')
//!
//! The file name is the SHA-256 of the digest together with a build-time hash of the
//! sources that decide what a construction builds ([`geom_source_hash`]: every
//! `datum-core/src` file and every file of this crate's `src/`), the OpenCascade version and
//! the datum version — any change to any of them is a miss. An entry is the shape as OCCT
//! binary BRep (exact doubles, no mesh) behind a header with its length and SHA-256: a
//! truncated, corrupt or foreign file is a miss (and is rebuilt over), never an error.
//! In front of the BRep stands the shape's origin table (which construction node made each
//! face, `datum_core::geom::origin`): every build records it, so a viewer that reads a part
//! back can still name the bore under the cursor. It names input positions, not shapes of one
//! design, because the entry serves every design with the same content. The faces read back in
//! the order they were written; should a table ever not have one entry per face, it is dropped
//! and the origins are approximate, while the shape is served as always.
//! Stores are written to a temporary file and renamed into place, so a concurrent reader
//! never sees half an entry. A shape is served only when it writes the bytes again that it was
//! read from. The first reader of an entry finds that out and marks the file: a changed value
//! stores dozens of shapes that nobody ever reads. The booleans never modify their operands
//! (`SetNonDestructive`), so a shape read back is the shape a fresh build makes: the outputs
//! are byte-identical, hit or miss.
//!
//! ## Auxiliary entries
//!
//! The same directory keeps small records ABOUT shapes under their own keys
//! ([`GeomCache::load_aux`] / [`GeomCache::store_aux`] / [`GeomCache::store_aux_many`], not
//! counted in the statistics, which stay the lowering's), each kind under its own key domain
//! so no two kinds can meet: the collision meshes' measured REFUSALS
//! (`crate::shared_meshes::refusal_key` — a mesh's content key, the SHA-256 of its shape's
//! exact bytes, together with what was meshed, the deflection and the acceptance bound), the
//! collision phase's exact pairs (`OcctBackend::exact_pairs_on` — the separation and common
//! volume of two placed shapes' contents) and the viewer's meshes (`display_meshes`). They share the entry format, the salt and
//! the eviction (least recently used, a hit refreshing an entry's time); work done once is
//! not done again for nothing, and the results are the same either way.
//!
//! ## Where, how big, how to switch it off
//!
//! `DATUM_GEOM_CACHE` is the directory (`off` / empty disables the cache); unset, it is
//! `$XDG_CACHE_HOME/datum/geom`, else `~/.cache/datum/geom` (none when neither variable is
//! set) — never the source tree. `DATUM_GEOM_CACHE_MAX_MB` caps it (default 1024 MiB): the
//! least recently used entries (a hit refreshes an entry's time) are deleted until it fits,
//! after a process's first store and then whenever it stored a 64th of the cap more.
//!
//! The entries live in the cache's OWN subdirectory, [`GEOM_CACHE_ENTRY_DIR`] inside that
//! directory, so pointing `DATUM_GEOM_CACHE` at a folder that already holds files (B-rep
//! models among them) never touches them: nothing outside the subdirectory is read or
//! deleted, and inside it eviction deletes only a regular file with an entry's name (64 hex
//! digits + `.brep`) that starts with the entry header.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use sha2::{Digest, Sha256};

/// The build-time SHA-256 of this crate's sources its build script reruns for anyway (the
/// shim, the bridge, `fem.rs`, `build.rs` — `DATUM_OCCT_SHIM_SOURCES`).
const SHIM_SOURCE_HASH: &str = env!("DATUM_OCCT_SHIM_SOURCE_HASH");

/// The rest of this crate's `src/`, embedded: hashing it in the build script would rerun
/// that script — a full C++ shim rebuild — for every edit of these files.
const OTHER_SOURCES: &[(&str, &[u8])] = &[
    ("src/brep.rs", include_bytes!("brep.rs")),
    ("src/display.rs", include_bytes!("display.rs")),
    ("src/display_meshes.rs", include_bytes!("display_meshes.rs")),
    ("src/geom_cache.rs", include_bytes!("geom_cache.rs")),
    ("src/measure_batch.rs", include_bytes!("measure_batch.rs")),
    ("src/pair_batch.rs", include_bytes!("pair_batch.rs")),
    ("src/shared_meshes.rs", include_bytes!("shared_meshes.rs")),
];

/// The hash of every source that decides what a construction builds (see the module docs):
/// `datum_core::SOURCE_HASH` (every `datum-core/src` file — the IR, the lowering, the
/// content digest), the shim's build-time hash and [`OTHER_SOURCES`]. Part of every entry's
/// name. Each part is computed WITHOUT this crate's build script rerunning for a
/// `datum-core` edit, so such an edit no longer recompiles the C++ shim.
pub fn geom_source_hash() -> &'static str {
    static HASH: std::sync::OnceLock<String> = std::sync::OnceLock::new();
    HASH.get_or_init(|| source_hash_of(datum_core::SOURCE_HASH, SHIM_SOURCE_HASH, OTHER_SOURCES))
}

/// SHA-256 (hex) over the two build-time hashes and the embedded files, each length-prefixed.
fn source_hash_of(core: &str, shim: &str, others: &[(&str, &[u8])]) -> String {
    let mut h = Sha256::new();
    for part in [core, shim] {
        h.update((part.len() as u64).to_le_bytes());
        h.update(part.as_bytes());
    }
    for (name, bytes) in others {
        h.update((name.len() as u64).to_le_bytes());
        h.update(name.as_bytes());
        h.update((bytes.len() as u64).to_le_bytes());
        h.update(bytes);
    }
    h.finalize().iter().map(|b| format!("{b:02x}")).collect()
}

/// The default size cap: 1 GiB.
const DEFAULT_MAX_BYTES: u64 = 1024 * 1024 * 1024;

/// The first bytes of every entry (format version 1).
const MAGIC: &[u8] = b"DATUM-GEOM-CACHE 1\n";

/// The same of an entry whose shape nobody has read back yet ([`GeomCache::store_unread`]), and
/// the one byte the two differ in.
const MAGIC_UNREAD: &[u8] = b"DATUM-GEOM-CACHE ?\n";
const MARK_AT: u64 = 17;

/// The part of the size cap that may be stored before the entries are counted again.
const COUNT_EVERY: u64 = 64;

/// The file extension of an entry.
const EXT: &str = "brep";

/// The subdirectory of the cache directory that holds the entries (and nothing else the
/// cache writes): its own namespace, so the cache never reads or deletes a file it did not
/// create. Versioned with the entry format.
pub const GEOM_CACHE_ENTRY_DIR: &str = "datum-geom-cache-v1";

/// Counters of one backend's geometry cache, for tests and timing reports.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GeomCacheStats {
    /// Shapes read back from the cache.
    pub hits: u64,
    /// Lookups that found no usable entry.
    pub misses: u64,
    /// Shapes written to the cache.
    pub stores: u64,
    /// Entry bytes read by the hits.
    pub bytes_read: u64,
    /// Entry bytes written by the stores.
    pub bytes_written: u64,
}

/// A shape's entry as [`GeomCache::load_shape`] read it.
pub(crate) struct ShapeEntry {
    pub(crate) payload: Vec<u8>,
    /// The entry's file while nobody has seen the shape read back exactly.
    unread: Option<std::fs::File>,
}

impl ShapeEntry {
    /// Whether the shape is known to read back exactly.
    pub(crate) fn exact(&self) -> bool {
        self.unread.is_none()
    }

    /// The shape was read back exactly: nobody has to look again. (Written through the file it
    /// was read from, so an entry that replaced it meanwhile is not marked for it.)
    pub(crate) fn found_exact(&mut self) {
        use std::io::{Seek as _, SeekFrom, Write as _};
        if let Some(mut file) = self.unread.take() {
            let mark = &MAGIC[MARK_AT as usize..=MARK_AT as usize];
            let _ = (file.seek(SeekFrom::Start(MARK_AT))).and_then(|_| file.write_all(mark));
        }
    }
}

/// One backend's view of the cache directory.
#[derive(Debug)]
pub(crate) struct GeomCache {
    dir: Option<PathBuf>,
    max_bytes: u64,
    /// The OpenCascade + datum versions and [`geom_source_hash`], mixed into every name.
    salt: String,
    stats: GeomCacheStats,
}

impl GeomCache {
    /// The cache the environment selects (see the module docs).
    pub(crate) fn from_env(occt_version: &str) -> GeomCache {
        let dir = match std::env::var_os("DATUM_GEOM_CACHE") {
            Some(v) if v.is_empty() || v == "off" => None,
            Some(v) => Some(PathBuf::from(v)),
            None => default_dir(),
        };
        let max_bytes = std::env::var("DATUM_GEOM_CACHE_MAX_MB")
            .ok()
            .and_then(|v| v.trim().parse::<u64>().ok())
            .map_or(DEFAULT_MAX_BYTES, |mb| mb.saturating_mul(1024 * 1024));
        GeomCache::new(dir, max_bytes, occt_version)
    }

    pub(crate) fn new(dir: Option<PathBuf>, max_bytes: u64, occt_version: &str) -> GeomCache {
        GeomCache {
            dir,
            max_bytes,
            salt: format!(
                "occt {occt_version}; datum {}; sources {}",
                env!("CARGO_PKG_VERSION"),
                geom_source_hash()
            ),
            stats: GeomCacheStats::default(),
        }
    }

    /// Whether the lowering should consult the cache.
    pub(crate) fn enabled(&self) -> bool {
        self.dir.is_some()
    }

    /// Point the cache at `dir` (`None` switches it off). The counters carry on.
    pub(crate) fn set_dir(&mut self, dir: Option<PathBuf>) {
        self.dir = dir;
    }

    pub(crate) fn stats(&self) -> GeomCacheStats {
        self.stats
    }

    /// The directory and size cap, for a cache configured like this one.
    pub(crate) fn settings(&self) -> (Option<PathBuf>, u64) {
        (self.dir.clone(), self.max_bytes)
    }

    /// Whether an entry is stored under `key` (validity is checked on [`GeomCache::load`];
    /// this neither counts nor refreshes anything).
    pub(crate) fn contains(&self, key: &[u8; 32]) -> bool {
        self.entry_path(key).is_some_and(|p| p.is_file())
    }

    /// [`GeomCache::load_shape`]'s payload.
    #[cfg(test)]
    pub(crate) fn load(&mut self, key: &[u8; 32]) -> Option<Vec<u8>> {
        self.load_shape(key).map(|entry| entry.payload)
    }

    /// The shape stored under `key`, if a valid entry exists. A hit refreshes the entry's time
    /// (least-recently-used eviction).
    pub(crate) fn load_shape(&mut self, key: &[u8; 32]) -> Option<ShapeEntry> {
        match self.open(key) {
            Some(entry) => {
                self.stats.hits += 1;
                self.stats.bytes_read += entry.payload.len() as u64;
                Some(entry)
            }
            None => {
                self.stats.misses += 1;
                None
            }
        }
    }

    /// [`GeomCache::load`] of an AUXILIARY entry — a small record about a shape rather than
    /// a shape (see *Auxiliary entries*) — without counting it: the counters report the
    /// shapes. A hit refreshes the entry's time.
    pub(crate) fn load_aux(&self, key: &[u8; 32]) -> Option<Vec<u8>> {
        self.open(key).map(|entry| entry.payload)
    }

    /// The entry under `key`, its time refreshed. (One that cannot be written to is read too.)
    fn open(&self, key: &[u8; 32]) -> Option<ShapeEntry> {
        use std::io::Read as _;
        let path = self.entry_path(key)?;
        let mut file = (std::fs::File::options().read(true).write(true).open(&path))
            .or_else(|_| std::fs::File::open(&path))
            .ok()?;
        let mut bytes = Vec::new();
        file.read_to_end(&mut bytes).ok()?;
        let payload = unseal(&bytes)?;
        let _ = file.set_modified(std::time::SystemTime::now());
        Some(ShapeEntry {
            payload,
            unread: bytes.starts_with(MAGIC_UNREAD).then_some(file),
        })
    }

    /// A load whose payload the kernel then refused: count it as a miss, not a hit.
    pub(crate) fn unread(&mut self, bytes: usize) {
        self.stats.hits = self.stats.hits.saturating_sub(1);
        self.stats.bytes_read = self.stats.bytes_read.saturating_sub(bytes as u64);
        self.stats.misses += 1;
    }

    /// Store `payload` under `key` (best effort), then evict down to the size cap.
    pub(crate) fn store(&mut self, key: &[u8; 32], payload: &[u8]) {
        self.store_shape(key, seal(payload));
    }

    /// [`GeomCache::store`] of a shape that may not read back exactly: whoever loads it first
    /// finds out ([`ShapeEntry::exact`]).
    pub(crate) fn store_unread(&mut self, key: &[u8; 32], payload: &[u8]) {
        let mut entry = seal(payload);
        entry[..MAGIC_UNREAD.len()].copy_from_slice(MAGIC_UNREAD);
        self.store_shape(key, entry);
    }

    fn store_shape(&mut self, key: &[u8; 32], entry: Vec<u8>) {
        if let Some(written) = self.write_entry(key, &entry) {
            self.stats.stores += 1;
            self.stats.bytes_written += written;
            self.evict_when_due(written);
        }
    }

    /// [`GeomCache::store`] of an auxiliary entry ([`GeomCache::load_aux`]) without counting
    /// it: the entry's size when it was written.
    pub(crate) fn store_aux(&self, key: &[u8; 32], payload: &[u8]) -> Option<u64> {
        let written = self.write_entry(key, &seal(payload))?;
        self.evict_when_due(written);
        Some(written)
    }

    /// Evict down to the size cap, unless this process did so and has stored next to nothing
    /// since: that takes a look at every entry, and a full cache holds ten thousand.
    fn evict_when_due(&self, written: u64) {
        static STORED: std::sync::Mutex<BTreeMap<PathBuf, u64>> =
            std::sync::Mutex::new(BTreeMap::new());
        let Some(dir) = self.entry_dir() else {
            return;
        };
        {
            let mut stored = STORED
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            let since = stored.entry(dir.clone()).or_insert(u64::MAX);
            *since = since.saturating_add(written);
            if *since <= self.max_bytes / COUNT_EVERY {
                return;
            }
            *since = 0;
        }
        evict(&dir, self.max_bytes);
    }

    /// [`GeomCache::store_aux`] of every `(key, payload)` of `entries`, evicting once after
    /// all of them: how many were written.
    pub(crate) fn store_aux_many(&self, entries: &[([u8; 32], Vec<u8>)]) -> u64 {
        let written: Vec<u64> = entries
            .iter()
            .filter_map(|(key, payload)| self.write_entry(key, &seal(payload)))
            .collect();
        if !written.is_empty() {
            self.evict_when_due(written.iter().sum());
        }
        written.len() as u64
    }

    /// Write `entry` under `key` (best effort, no eviction): its size when it was written.
    fn write_entry(&self, key: &[u8; 32], entry: &[u8]) -> Option<u64> {
        let (Some(dir), Some(path)) = (self.entry_dir(), self.entry_path(key)) else {
            return None;
        };
        if std::fs::create_dir_all(&dir).is_err() {
            return None;
        }
        let written = tempfile::NamedTempFile::new_in(&dir)
            .ok()
            .and_then(|mut tmp| {
                use std::io::Write as _;
                tmp.write_all(entry).ok()?;
                tmp.persist(&path).ok()
            });
        written?;
        Some(entry.len() as u64)
    }

    /// The cache's own subdirectory ([`GEOM_CACHE_ENTRY_DIR`]) of the configured directory.
    fn entry_dir(&self) -> Option<PathBuf> {
        self.dir.as_ref().map(|d| d.join(GEOM_CACHE_ENTRY_DIR))
    }

    fn entry_path(&self, key: &[u8; 32]) -> Option<PathBuf> {
        let dir = self.entry_dir()?;
        let mut h = Sha256::new();
        h.update(self.salt.as_bytes());
        h.update([0u8]);
        h.update(key);
        let name: String = h.finalize().iter().map(|b| format!("{b:02x}")).collect();
        Some(dir.join(format!("{name}.{EXT}")))
    }
}

/// `$XDG_CACHE_HOME/datum/geom`, else `~/.cache/datum/geom`, else none.
fn default_dir() -> Option<PathBuf> {
    if let Some(x) = std::env::var_os("XDG_CACHE_HOME").filter(|v| !v.is_empty()) {
        return Some(PathBuf::from(x).join("datum").join("geom"));
    }
    std::env::var_os("HOME")
        .filter(|v| !v.is_empty())
        .map(|h| PathBuf::from(h).join(".cache").join("datum").join("geom"))
}

/// A shape entry's payload: the length of the origins, the origins
/// (`datum_core::geom::origin::OriginTable::to_bytes`, empty when none are known), then the
/// BRep bytes.
pub(crate) fn pack_shape(brep: &[u8], origins: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(8 + origins.len() + brep.len());
    out.extend_from_slice(&(origins.len() as u64).to_le_bytes());
    out.extend_from_slice(origins);
    out.extend_from_slice(brep);
    out
}

/// The BRep bytes and the origins of a [`pack_shape`] payload.
pub(crate) fn unpack_shape(payload: &[u8]) -> Option<(&[u8], &[u8])> {
    let (len, rest) = payload.split_at_checked(8)?;
    let len = usize::try_from(u64::from_le_bytes(len.try_into().ok()?)).ok()?;
    let (origins, brep) = rest.split_at_checked(len)?;
    Some((brep, origins))
}

/// An entry's bytes: the magic, the payload's length and SHA-256, the payload.
pub(crate) fn seal(payload: &[u8]) -> Vec<u8> {
    let mut entry = Vec::with_capacity(MAGIC.len() + 40 + payload.len());
    entry.extend_from_slice(MAGIC);
    entry.extend_from_slice(&(payload.len() as u64).to_le_bytes());
    entry.extend_from_slice(&Sha256::digest(payload));
    entry.extend_from_slice(payload);
    entry
}

/// The payload of a well-formed entry: the magic, the length and the SHA-256 all check.
pub(crate) fn unseal(bytes: &[u8]) -> Option<Vec<u8>> {
    let rest = (bytes.strip_prefix(MAGIC)).or_else(|| bytes.strip_prefix(MAGIC_UNREAD))?;
    if rest.len() < 40 {
        return None;
    }
    let (len, rest) = rest.split_at(8);
    let len = u64::from_le_bytes(len.try_into().ok()?);
    let (sum, payload) = rest.split_at(32);
    if payload.len() as u64 != len || Sha256::digest(payload).as_slice() != sum {
        return None;
    }
    Some(payload.to_vec())
}

/// Whether `name` is an entry's file name: 64 lowercase hex digits (the SHA-256 of
/// [`GeomCache::entry_path`]) and the entry extension.
fn is_entry_name(name: &std::ffi::OsStr) -> bool {
    let Some(name) = name.to_str() else {
        return false;
    };
    name.strip_suffix(EXT)
        .and_then(|stem| stem.strip_suffix('.'))
        .is_some_and(|hex| {
            hex.len() == 64
                && hex
                    .bytes()
                    .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
        })
}

/// Whether the file at `path` starts with an entry header ([`MAGIC`], [`MAGIC_UNREAD`]).
fn has_entry_header(path: &Path) -> bool {
    use std::io::Read as _;
    let mut head = [0u8; MAGIC.len()];
    std::fs::File::open(path)
        .and_then(|mut f| f.read_exact(&mut head))
        .is_ok()
        && (head == MAGIC || head == MAGIC_UNREAD)
}

/// Delete the least recently used entries of `dir` (the cache's own subdirectory) until
/// the entries fit in `max_bytes` (ties broken by name, so eviction is deterministic for
/// equal times). Only a regular file (never a symlink or a directory) with an entry's name
/// counts, and one is deleted only after its header proved it an entry: any other file —
/// a store's temporary file, something a user put there — is never deleted.
fn evict(dir: &Path, max_bytes: u64) {
    let Ok(read) = std::fs::read_dir(dir) else {
        return;
    };
    let mut entries: Vec<(std::time::SystemTime, PathBuf, u64)> = read
        .filter_map(|e| e.ok())
        .filter(|e| is_entry_name(&e.file_name()))
        .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
        .filter_map(|e| {
            let meta = e.metadata().ok()?;
            Some((meta.modified().ok()?, e.path(), meta.len()))
        })
        .collect();
    let mut total: u64 = entries.iter().map(|(_, _, n)| n).sum();
    if total <= max_bytes {
        return;
    }
    entries.sort();
    for (_, path, n) in entries {
        if total <= max_bytes {
            break;
        }
        // Not an entry after all: not the cache's to count or to delete.
        if !has_entry_header(&path) {
            total = total.saturating_sub(n);
            continue;
        }
        if std::fs::remove_file(&path).is_ok() {
            total = total.saturating_sub(n);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_entry_round_trips_and_any_damage_is_a_miss() {
        let dir = tempfile::tempdir().expect("tempdir");
        let mut c = GeomCache::new(Some(dir.path().to_path_buf()), u64::MAX, "test");
        let key = [7u8; 32];
        assert_eq!(c.load(&key), None);
        c.store(&key, b"brep bytes");
        assert_eq!(c.load(&key).as_deref(), Some(&b"brep bytes"[..]));
        // Corrupt the payload: the checksum no longer matches.
        let path = c.entry_path(&key).expect("path");
        let mut bytes = std::fs::read(&path).expect("read");
        let last = bytes.len() - 1;
        bytes[last] ^= 1;
        std::fs::write(&path, &bytes).expect("write");
        assert_eq!(c.load(&key), None);
        // Truncated / foreign files are misses too.
        std::fs::write(&path, b"DATUM-GEOM-CACHE 1\n").expect("write");
        assert_eq!(c.load(&key), None);
        std::fs::write(&path, b"not an entry").expect("write");
        assert_eq!(c.load(&key), None);
        assert_eq!(c.stats().hits, 1);
        assert_eq!(c.stats().misses, 4);
    }

    #[test]
    fn another_salt_never_reads_an_entry() {
        let dir = tempfile::tempdir().expect("tempdir");
        let key = [1u8; 32];
        let mut a = GeomCache::new(Some(dir.path().to_path_buf()), u64::MAX, "7.9.2");
        a.store(&key, b"x");
        let mut b = GeomCache::new(Some(dir.path().to_path_buf()), u64::MAX, "7.9.3");
        assert_eq!(b.load(&key), None);
        assert!(a.load(&key).is_some());
    }

    #[test]
    fn the_cap_evicts_the_least_recently_used_entries() {
        let dir = tempfile::tempdir().expect("tempdir");
        let mut c = GeomCache::new(Some(dir.path().to_path_buf()), u64::MAX, "test");
        let payload = vec![0u8; 1000];
        for k in 0..4u8 {
            c.store(&[k; 32], &payload);
            let path = c.entry_path(&[k; 32]).expect("path");
            let t =
                std::time::SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(1000 + k as u64);
            std::fs::File::options()
                .write(true)
                .open(&path)
                .expect("open")
                .set_modified(t)
                .expect("mtime");
        }
        // Room for two entries: storing a fifth keeps it and the newest other one.
        c.max_bytes = 2 * (MAGIC.len() as u64 + 40 + 1000);
        c.store(&[9; 32], &payload);
        assert!(c.load(&[0; 32]).is_none());
        assert!(c.load(&[1; 32]).is_none());
        assert!(c.load(&[2; 32]).is_none());
        assert!(c.load(&[3; 32]).is_some());
        assert!(c.load(&[9; 32]).is_some());
    }

    // Value: protects=the entries are counted when a process first stores and then once in a while, not after every store, and the cache stays within a 64th of its cap all the same; fails_when=a store counts them every time (a full cache holds ten thousand files), or the count never comes; why_new=every store used to count; seam=GeomCache::evict_when_due; no_claim=several processes storing at once
    #[test]
    fn a_full_cache_is_not_counted_after_every_store() {
        let dir = tempfile::tempdir().expect("tempdir");
        let payload = vec![0u8; 1000];
        let one = MAGIC.len() as u64 + 40 + 1000;
        let cap = 128 * one;
        let mut c = GeomCache::new(Some(dir.path().to_path_buf()), cap, "test");
        let entries = || {
            std::fs::read_dir(dir.path().join(GEOM_CACHE_ENTRY_DIR))
                .expect("read")
                .count() as u64
        };
        let mut most = 0;
        for k in 0..200u8 {
            c.store(&[k; 32], &payload);
            most = most.max(entries());
        }
        assert!(most > 128, "{most}: counted every time");
        assert!(most <= 128 + 128 / COUNT_EVERY, "{most}: never counted");
    }

    // Value: protects=the cache salt changes with every source that decides a build (datum-core/src, the shim + bridge, the rest of datum-occt/src); fails_when=a part of the source hash is dropped from the salt, or a datum-occt/src file is added that neither the build script nor OTHER_SOURCES hashes; why_new=the hash used to be one build-script digest of both directories, which reran (and recompiled the shim) on every datum-core edit; seam=none; no_claim=files outside the two src/ directories (Cargo.lock, the OCCT headers).
    #[test]
    fn the_salt_changes_with_every_source_and_covers_every_src_file() {
        for part in [
            datum_core::SOURCE_HASH,
            SHIM_SOURCE_HASH,
            geom_source_hash(),
        ] {
            assert_eq!(part.len(), 64, "{part}");
            assert!(part.chars().all(|c| c.is_ascii_hexdigit()), "{part}");
        }
        let base = source_hash_of(datum_core::SOURCE_HASH, SHIM_SOURCE_HASH, OTHER_SOURCES);
        assert_eq!(geom_source_hash(), base);
        let c = GeomCache::new(None, u64::MAX, "test");
        assert!(c.salt.contains(&base), "{}", c.salt);
        let zero = "0".repeat(64);
        let edited: Vec<(&str, &[u8])> = OTHER_SOURCES
            .iter()
            .map(|&(n, b)| {
                (
                    n,
                    if n == "src/display.rs" {
                        &b"// edited"[..]
                    } else {
                        b
                    },
                )
            })
            .collect();
        for other in [
            source_hash_of(&zero, SHIM_SOURCE_HASH, OTHER_SOURCES),
            source_hash_of(datum_core::SOURCE_HASH, &zero, OTHER_SOURCES),
            source_hash_of(datum_core::SOURCE_HASH, SHIM_SOURCE_HASH, &edited),
        ] {
            assert_ne!(other, base);
        }
        // Every file of `src/` is hashed — by the build script or embedded here.
        fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
            for e in std::fs::read_dir(dir).expect("read src/") {
                let p = e.expect("entry").path();
                if p.is_dir() {
                    walk(&p, out);
                } else {
                    out.push(p);
                }
            }
        }
        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        let mut files = Vec::new();
        walk(&root.join("src"), &mut files);
        let shim: Vec<&str> = env!("DATUM_OCCT_SHIM_SOURCES").split(',').collect();
        for f in files {
            let rel = f
                .strip_prefix(root)
                .expect("under the crate")
                .components()
                .map(|c| c.as_os_str().to_string_lossy().into_owned())
                .collect::<Vec<_>>()
                .join("/");
            assert!(
                shim.contains(&rel.as_str()) || OTHER_SOURCES.iter().any(|(n, _)| *n == rel),
                "`{rel}` is in no part of the geometry cache's source hash: add it to \
                 OTHER_SOURCES (src/geom_cache.rs)"
            );
        }
    }

    // Value: protects=the cache never deletes (or reads) a file it did not create, wherever DATUM_GEOM_CACHE points; fails_when=eviction counts every `.brep` of the directory as an entry (the user's oldest B-rep model deleted once the cache exceeds its cap), or a file in the cache's own subdirectory is deleted without an entry's name AND header; why_new=the eviction test above only ever saw the cache's own entries; seam=none; no_claim=a foreign file forged with an entry's name and header inside the cache's own subdirectory.
    #[test]
    fn eviction_never_deletes_a_file_the_cache_did_not_create() {
        let dir = tempfile::tempdir().expect("tempdir");
        let root = dir.path().to_path_buf();
        let own = root.join(GEOM_CACHE_ENTRY_DIR);
        std::fs::create_dir_all(&own).expect("mkdir");
        let old = std::time::SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(1000);
        let hex_name = format!("{}.{EXT}", "ab".repeat(32));
        // The user's files: older and bigger than any entry, so first in line for eviction.
        let foreign = [
            root.join("model.brep"),
            root.join(&hex_name),
            own.join("model.brep"),
            own.join(&hex_name),
        ];
        for (i, path) in foreign.iter().enumerate() {
            std::fs::write(path, format!("user B-rep {i}\n").repeat(500)).expect("write");
            std::fs::File::options()
                .write(true)
                .open(path)
                .expect("open")
                .set_modified(old)
                .expect("mtime");
        }
        // Room for one entry only: every store evicts the older entries.
        let payload = vec![0u8; 1000];
        let one = MAGIC.len() as u64 + 40 + 1000;
        let mut c = GeomCache::new(Some(root.clone()), one, "test");
        for k in 0..4u8 {
            c.store(&[k; 32], &payload);
        }
        for (i, path) in foreign.iter().enumerate() {
            assert_eq!(
                std::fs::read_to_string(path).ok(),
                Some(format!("user B-rep {i}\n").repeat(500)),
                "{} was deleted or changed by the cache",
                path.display()
            );
        }
        // The cache's own entries were evicted down to the cap all the same.
        assert!(c.load(&[3; 32]).is_some());
        for k in 0..3u8 {
            assert!(c.load(&[k; 32]).is_none(), "entry {k} was not evicted");
        }
        // And a lookup never reads a file outside the cache's subdirectory.
        assert!(c.entry_path(&[0; 32]).expect("path").starts_with(&own));
    }

    #[test]
    fn entry_names_are_exactly_sixty_four_hex_digits_and_the_extension() {
        let ok = format!("{}.brep", "0123456789abcdef".repeat(4));
        assert!(is_entry_name(ok.as_ref()));
        for bad in [
            "model.brep".to_string(),
            format!("{}.brep", "0123456789ABCDEF".repeat(4)),
            format!("{}.brep", "a".repeat(63)),
            format!("{}.step", "a".repeat(64)),
            format!("{}brep", "a".repeat(64)),
            format!(".{}.brep", "a".repeat(64)),
        ] {
            assert!(!is_entry_name(bad.as_ref()), "{bad}");
        }
    }

    #[test]
    fn off_and_empty_switch_the_cache_off() {
        let c = GeomCache::new(None, u64::MAX, "test");
        assert!(!c.enabled());
    }
}
