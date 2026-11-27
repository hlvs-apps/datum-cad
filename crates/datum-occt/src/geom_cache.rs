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
//! sources that decide what a construction builds ([`GEOM_SOURCE_HASH`]: every
//! `datum-core/src` file and the shim), the OpenCascade version and the datum version — any
//! change to any of them is a miss. An entry is the shape as OCCT binary BRep (exact
//! doubles, no mesh) behind a header with its length and SHA-256: a truncated, corrupt or
//! foreign file is a miss (and is rebuilt over), never an error. Stores are written to a
//! temporary file and renamed into place, so a concurrent reader never sees half an entry.
//! The booleans never modify their operands (`SetNonDestructive`), so a shape read back is
//! the shape a fresh build makes: the outputs are byte-identical, hit or miss.
//!
//! ## Where, how big, how to switch it off
//!
//! `DATUM_GEOM_CACHE` is the directory (`off` / empty disables the cache); unset, it is
//! `$XDG_CACHE_HOME/datum/geom`, else `~/.cache/datum/geom` (none when neither variable is
//! set) — never the source tree. `DATUM_GEOM_CACHE_MAX_MB` caps it (default 1024 MiB): after
//! a store the least recently used entries (a hit refreshes an entry's time) are deleted
//! until it fits.

use std::path::{Path, PathBuf};

use sha2::{Digest, Sha256};

/// The build-time hash of the sources that decide what a construction builds (see the
/// module docs); part of every entry's name.
pub const GEOM_SOURCE_HASH: &str = env!("DATUM_OCCT_GEOM_SOURCE_HASH");

/// The default size cap: 1 GiB.
const DEFAULT_MAX_BYTES: u64 = 1024 * 1024 * 1024;

/// The first bytes of every entry (format version 1).
const MAGIC: &[u8] = b"DATUM-GEOM-CACHE 1\n";

/// The file extension of an entry.
const EXT: &str = "brep";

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

/// One backend's view of the cache directory.
#[derive(Debug)]
pub(crate) struct GeomCache {
    dir: Option<PathBuf>,
    max_bytes: u64,
    /// The OpenCascade + datum versions and [`GEOM_SOURCE_HASH`], mixed into every name.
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
                "occt {occt_version}; datum {}; sources {GEOM_SOURCE_HASH}",
                env!("CARGO_PKG_VERSION")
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

    /// The payload (BRep bytes) stored under `key`, if a valid entry exists. A hit
    /// refreshes the entry's time (least-recently-used eviction).
    pub(crate) fn load(&mut self, key: &[u8; 32]) -> Option<Vec<u8>> {
        let path = self.entry_path(key)?;
        let payload = std::fs::read(&path)
            .ok()
            .and_then(|bytes| parse_entry(&bytes));
        match payload {
            Some(p) => {
                if let Ok(f) = std::fs::File::options().write(true).open(&path) {
                    let _ = f.set_modified(std::time::SystemTime::now());
                }
                self.stats.hits += 1;
                self.stats.bytes_read += p.len() as u64;
                Some(p)
            }
            None => {
                self.stats.misses += 1;
                None
            }
        }
    }

    /// A load whose payload the kernel then refused: count it as a miss, not a hit.
    pub(crate) fn unread(&mut self, bytes: usize) {
        self.stats.hits = self.stats.hits.saturating_sub(1);
        self.stats.bytes_read = self.stats.bytes_read.saturating_sub(bytes as u64);
        self.stats.misses += 1;
    }

    /// Store `payload` under `key` (best effort), then evict down to the size cap.
    pub(crate) fn store(&mut self, key: &[u8; 32], payload: &[u8]) {
        let (Some(dir), Some(path)) = (self.dir.clone(), self.entry_path(key)) else {
            return;
        };
        if std::fs::create_dir_all(&dir).is_err() {
            return;
        }
        let mut entry = Vec::with_capacity(MAGIC.len() + 40 + payload.len());
        entry.extend_from_slice(MAGIC);
        entry.extend_from_slice(&(payload.len() as u64).to_le_bytes());
        entry.extend_from_slice(&Sha256::digest(payload));
        entry.extend_from_slice(payload);
        let written = tempfile::NamedTempFile::new_in(&dir)
            .ok()
            .and_then(|mut tmp| {
                use std::io::Write as _;
                tmp.write_all(&entry).ok()?;
                tmp.persist(&path).ok()
            });
        if written.is_some() {
            self.stats.stores += 1;
            self.stats.bytes_written += entry.len() as u64;
            evict(&dir, self.max_bytes);
        }
    }

    fn entry_path(&self, key: &[u8; 32]) -> Option<PathBuf> {
        let dir = self.dir.as_ref()?;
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

/// The payload of a well-formed entry: the magic, the length and the SHA-256 all check.
fn parse_entry(bytes: &[u8]) -> Option<Vec<u8>> {
    let rest = bytes.strip_prefix(MAGIC)?;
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

/// Delete the least recently used entries of `dir` until the entries fit in `max_bytes`
/// (ties broken by name, so eviction is deterministic for equal times).
fn evict(dir: &Path, max_bytes: u64) {
    let Ok(read) = std::fs::read_dir(dir) else {
        return;
    };
    let mut entries: Vec<(std::time::SystemTime, PathBuf, u64)> = read
        .filter_map(|e| e.ok())
        .filter(|e| e.path().extension().is_some_and(|x| x == EXT))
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

    #[test]
    fn off_and_empty_switch_the_cache_off() {
        let c = GeomCache::new(None, u64::MAX, "test");
        assert!(!c.enabled());
    }
}
