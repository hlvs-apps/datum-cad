//! Only a saved version's immutable part metadata. The folder's listing must show that this
//! exact version is still the latest one, closed, and that every document it uses is listed at
//! the version it uses ([`super::Listing::confirms`]); Fusion's own flag for that
//! (`hasOutofDateChildReferences`, 0.3 s per document) is asked at the end of a push.
//! An assembly is kept only as datum itself saved it (every reference current then); one
//! merely read by a scan is walked again. Unsaved changes, folder membership, names and file
//! versions are always read live.

use crate::fusion_sync::Found;
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::path::PathBuf;

pub(super) struct Cache(Option<PathBuf>);

impl Cache {
    pub fn new(url: &str) -> Self {
        let root = match std::env::var_os("DATUM_FUSION_SCAN_CACHE") {
            Some(d) if d.is_empty() || d == "off" => None,
            Some(d) => Some(PathBuf::from(d)),
            None if [super::DEFAULT_URL, super::desktop::DEFAULT_URL].contains(&url) => {
                std::env::var_os("XDG_CACHE_HOME")
                    .filter(|d| !d.is_empty())
                    .map(PathBuf::from)
                    .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".cache")))
                    .map(|p| p.join("datum/fusion"))
            }
            None => None,
        };
        Self(root.map(|p| p.join(format!("scan-v3-{:x}", Sha256::digest(url)))))
    }

    fn path(&self, f: &Found) -> Option<PathBuf> {
        Some(
            self.0
                .as_ref()?
                .join(format!("{:x}", Sha256::digest(&f.id))),
        )
    }

    pub fn load(&self, f: &Found) -> Option<Value> {
        let bytes = std::fs::read(self.path(f)?).ok()?;
        let (hash, data) = bytes.split_at_checked(32)?;
        if hash != Sha256::digest(data).as_slice() {
            return None;
        }
        let row: Value = serde_json::from_slice(data).ok()?;
        eligible(f, &row).then_some(row)
    }

    /// What document `d` holds, `row` being what datum read of it as it saved it: a scan need
    /// not open that version again. Nothing is kept when another version came in between.
    pub fn store_saved(&self, d: &super::desktop::Saved, mut row: Value) {
        // (what it uses is compared with the folder listing later: a row without it is none)
        if !d.exact || !row["refs"].is_array() {
            return;
        }
        let f = Found {
            id: d.id.clone(),
            name: d.name.clone(),
            version: d.version,
            ..Found::default()
        };
        row["id"] = d.id.as_str().into();
        row["name"] = d.name.as_str().into();
        row["version"] = d.version.into();
        row["revision"] = d.revision.as_str().into();
        row["stale"] = false.into();
        row["saved"] = true.into();
        if let Err(e) = self.store(&f, &row) {
            eprintln!("note: could not cache what `{}` holds: {e}", d.name);
        }
    }

    pub fn store(&self, f: &Found, row: &Value) -> std::io::Result<()> {
        use std::io::Write;
        let Some(dir) = &self.0 else { return Ok(()) };
        if !eligible(f, row) {
            return Ok(());
        }
        std::fs::create_dir_all(dir)?;
        let mut file = tempfile::NamedTempFile::new_in(dir)?;
        let data = serde_json::to_vec(row)?;
        file.write_all(&Sha256::digest(&data))?;
        file.write_all(&data)?;
        if let Some(path) = self.path(f) {
            file.persist(path)?;
        }
        Ok(())
    }
}

fn eligible(f: &Found, row: &Value) -> bool {
    f.version > 0
        && !f.id.is_empty()
        && row["id"] == f.id
        && row["version"] == f.version
        && row["name"] == f.name
        && row["revision"].as_str().is_some_and(|s| !s.is_empty())
        && row["key"].is_string()
        && (row["saved"] == true || row["key"] != "assembly")
        && row["sig"].as_str().is_some_and(|s| s.starts_with("2:"))
        && row["sig"] == row["sig_now"]
        && row["stale"] == false
        && row["outdated"] == false
        && row["lost"] == false
        && row["vis"] == 0
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn only_a_clean_matching_version_can_be_reused() {
        let d = tempfile::tempdir().unwrap();
        let cache = Cache(Some(d.path().to_owned()));
        let mut f = Found {
            name: "plate".into(),
            id: "id".into(),
            version: 3,
            ..Found::default()
        };
        let row = json!({"id":"id","name":"plate","key":"part:plate","version":3,"revision":"v3",
            "fp":"f","parts":"f",
            "sig":"2:abc","sig_now":"2:abc","vis":0,"stale":false,"outdated":false,"lost":false});
        cache.store(&f, &row).unwrap();
        assert_eq!(cache.load(&f), Some(row.clone()));
        for (k, v) in [
            ("revision", Value::Null),
            ("sig_now", json!("2:edited")),
            // (read by a scan)
            ("key", json!("assembly")),
            ("outdated", json!(true)),
            ("stale", json!(true)),
            ("lost", json!(true)),
            // (a record of a datum that did not look for it)
            ("lost", Value::Null),
            ("vis", json!(1)),
        ] {
            let mut r = row.clone();
            r[k] = v;
            assert!(!eligible(&f, &r), "{k}");
        }
        f.version += 1;
        assert!(cache.load(&f).is_none());
        f.version -= 1;
        std::fs::write(cache.path(&f).unwrap(), b"corrupt").unwrap();
        assert!(cache.load(&f).is_none());
    }

    #[test]
    fn a_saved_document_is_kept_only_as_the_version_datum_saved() {
        use crate::fusion_push::desktop::Saved;
        let d = tempfile::tempdir().unwrap();
        let cache = Cache(Some(d.path().to_owned()));
        let row = json!({"key":"part:plate","sig":"2:abc","sig_now":"2:abc","vis":0,"outdated":false,"lost":false,"refs":[]});
        let f = Found {
            name: "plate".into(),
            id: "id".into(),
            version: 3,
            ..Found::default()
        };
        let saved = |revision: &str, exact: bool| Saved {
            id: "id".into(),
            name: "plate".into(),
            version: 3,
            revision: revision.into(),
            exact,
        };
        cache.store_saved(&saved("v3", false), row.clone());
        assert!(cache.load(&f).is_none(), "someone else's version");
        cache.store_saved(&saved("", true), row.clone());
        assert!(cache.load(&f).is_none(), "not the latest version");
        cache.store_saved(&saved("v3", true), Value::Null);
        assert!(cache.load(&f).is_none(), "nothing read");
        cache.store_saved(&saved("v3", true), row);
        assert_eq!(cache.load(&f).unwrap()["revision"], "v3");

        // an assembly: as datum saved it, never as a scan read it or with an old reference
        let mut asm = json!({"key":"assembly","parts":"h","sig":"2:abc","sig_now":"2:abc","vis":0,
            "outdated":false,"stale":false,"lost":false,"refs":[],"id":"id","name":"plate","version":3,"revision":"v4"});
        cache.store(&f, &asm).unwrap();
        assert_eq!(cache.load(&f).unwrap()["revision"], "v3");
        cache.store_saved(&saved("v4", true), asm.clone());
        assert_eq!(cache.load(&f).unwrap()["revision"], "v4");
        asm["outdated"] = json!(true);
        cache.store_saved(&saved("v5", true), asm);
        assert_eq!(cache.load(&f).unwrap()["revision"], "v4");
    }
}
