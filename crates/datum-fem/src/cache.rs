//! Content-addressed result cache (plan Section 4, P4).
//!
//! Key = SHA-256 over a canonical binary encoding (postcard) of: the cache
//! format version, this crate's version, the geometry bytes' SHA-256, the
//! load case (names, selector boxes as exact float bits, predicate keys,
//! force vectors as exact bits), the material, the print model, the analysis
//! settings except the timeout, and the gmsh / ccx versions. Values are the
//! whole [`Analysis`] encoded with postcard (floats stored bit-exact, so a
//! cached rerun returns identical numbers).
//!
//! A missing, unreadable or foreign entry is a cache miss (recompute); a
//! failed write is [`FemError::Cache`]. Entries are written to a temporary
//! file and renamed into place, so readers never see a partial entry.

use std::path::{Path, PathBuf};

use sha2::{Digest, Sha256};

use crate::analysis::{Analysis, Settings};
use crate::error::FemError;
use crate::solve::Problem;
use crate::tools::Toolchain;

/// Bump when the stored format or the meaning of any result field changes.
pub const CACHE_FORMAT_VERSION: u32 = 1;

/// A directory of cached analyses.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResultCache {
    dir: PathBuf,
}

/// An opaque cache key (hex SHA-256 plus the encoded key material).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CacheKey {
    /// Lower-case hex SHA-256 of `material`; the entry's file stem.
    pub hex: String,
    material: Vec<u8>,
}

#[derive(serde::Serialize)]
struct KeyMaterial<'a> {
    format: u32,
    crate_version: &'static str,
    geometry_kind: u8,
    geometry_sha256: [u8; 32],
    case_name: &'a str,
    fixtures: Vec<(&'a str, crate::case::SelectorKey)>,
    forces: Vec<(&'a str, crate::case::SelectorKey, [u64; 3])>,
    material: &'a crate::material::Material,
    print: &'a crate::material::PrintModel,
    mesh_size: u64,
    element_cap: u64,
    convergence: &'a crate::analysis::ConvergencePolicy,
    exclusion: &'a crate::solve::FixtureExclusion,
    gmsh_version: &'a str,
    ccx_version: &'a str,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct Entry {
    format: u32,
    key: Vec<u8>,
    analysis: Analysis,
}

/// Compute the cache key of an analysis request.
pub fn cache_key(problem: &Problem<'_>, settings: &Settings, tools: &Toolchain) -> CacheKey {
    let geometry_sha256: [u8; 32] = Sha256::digest(problem.geometry.content_bytes()).into();
    let km = KeyMaterial {
        format: CACHE_FORMAT_VERSION,
        crate_version: env!("CARGO_PKG_VERSION"),
        geometry_kind: match problem.geometry {
            crate::mesh::Geometry::Step(_) => 0,
            crate::mesh::Geometry::GeoScript(_) => 1,
        },
        geometry_sha256,
        case_name: &problem.case.name,
        fixtures: problem
            .case
            .fixtures
            .iter()
            .map(|f| (f.name.as_str(), f.selector.key_material()))
            .collect(),
        forces: problem
            .case
            .forces
            .iter()
            .map(|f| {
                (
                    f.name.as_str(),
                    f.selector.key_material(),
                    f.force.map(f64::to_bits),
                )
            })
            .collect(),
        material: problem.material,
        print: problem.print,
        mesh_size: settings.mesh_size.to_bits(),
        element_cap: settings.limits.element_cap,
        convergence: &settings.convergence,
        exclusion: &settings.exclusion,
        gmsh_version: &tools.gmsh.version,
        ccx_version: &tools.ccx.version,
    };
    // Encoding plain data into a Vec cannot fail; fall back to an empty
    // material (a guaranteed-unique-miss key) rather than panicking.
    let material = postcard::to_stdvec(&km).unwrap_or_default();
    let digest = Sha256::digest(&material);
    let hex = digest.iter().map(|b| format!("{b:02x}")).collect();
    CacheKey { hex, material }
}

impl ResultCache {
    /// A cache rooted at `dir` (created on first store).
    pub fn new(dir: impl Into<PathBuf>) -> ResultCache {
        ResultCache { dir: dir.into() }
    }

    /// `$XDG_CACHE_HOME/datum/fem`, else `$HOME/.cache/datum/fem`; `None`
    /// when neither variable is set.
    pub fn default_dir() -> Option<PathBuf> {
        if let Some(x) = std::env::var_os("XDG_CACHE_HOME").filter(|v| !v.is_empty()) {
            return Some(PathBuf::from(x).join("datum").join("fem"));
        }
        std::env::var_os("HOME")
            .filter(|v| !v.is_empty())
            .map(|h| PathBuf::from(h).join(".cache").join("datum").join("fem"))
    }

    /// The cache directory.
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    fn path(&self, key: &CacheKey) -> PathBuf {
        self.dir.join(format!("{}.bin", key.hex))
    }

    /// Load the analysis stored under `key` (with `from_cache = true`), or
    /// `None` on a miss / unreadable / foreign entry.
    pub fn load(&self, key: &CacheKey) -> Option<Analysis> {
        let bytes = std::fs::read(self.path(key)).ok()?;
        let entry: Entry = postcard::from_bytes(&bytes).ok()?;
        if entry.format != CACHE_FORMAT_VERSION || entry.key != key.material {
            return None;
        }
        let mut analysis = entry.analysis;
        analysis.from_cache = true;
        Some(analysis)
    }

    /// Store `analysis` under `key` (atomic rename).
    pub fn store(&self, key: &CacheKey, analysis: &Analysis) -> Result<(), FemError> {
        let err = |what: String, e: &dyn std::fmt::Display| FemError::Cache {
            detail: format!("{what}: {e}"),
        };
        std::fs::create_dir_all(&self.dir)
            .map_err(|e| err(format!("create {}", self.dir.display()), &e))?;
        let mut stored = analysis.clone();
        stored.from_cache = false;
        let entry = Entry {
            format: CACHE_FORMAT_VERSION,
            key: key.material.clone(),
            analysis: stored,
        };
        let bytes = postcard::to_stdvec(&entry).map_err(|e| err("encode entry".into(), &e))?;
        let tmp = self
            .dir
            .join(format!("{}.bin.tmp-{}", key.hex, std::process::id()));
        std::fs::write(&tmp, &bytes).map_err(|e| err(format!("write {}", tmp.display()), &e))?;
        let dst = self.path(key);
        std::fs::rename(&tmp, &dst).map_err(|e| {
            let _ = std::fs::remove_file(&tmp);
            err(format!("rename into {}", dst.display()), &e)
        })
    }
}
