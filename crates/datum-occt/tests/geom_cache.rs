//! P4 — the persistent geometry cache (`src/geom_cache.rs`) against the real kernel. The
//! cache must be INVISIBLE in every result: the same lowering (volumes, boxes, centroids,
//! placements, warnings), the same obligation verdicts and byte-identical STEP / STL files
//! with the cache off, cold (every cacheable shape built and stored) and warm (read back) —
//! on EVERY example (`build_ways.rs`), and here on a threaded part (helical sweeps, moved and
//! turned cutters: the locations and analytic frames the exact round trip restores), and when
//! every entry on disk is damaged (a miss, never a wrong shape).

mod common;

use std::path::{Path, PathBuf};

use common::observe::{observe as observe_on, Observed};
use common::scratch;
use datum_core::ir::Design;
use datum_core::pipeline::compile;
use datum_occt::{GeomCacheStats, OcctBackend, GEOM_CACHE_ENTRY_DIR};

/// Build `design` on a fresh backend with the cache at `cache` (`None` = off), into `dir`.
fn observe(design: &Design, cache: Option<&Path>, dir: &Path) -> (Observed, GeomCacheStats) {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(cache.map(Path::to_path_buf));
    // Store EVERY cacheable shape, so the warm build reads every one back (whatever the
    // machine's speed): each read-back path is exercised, deterministically.
    b.set_geom_cache_min_build(std::time::Duration::ZERO);
    let seen = observe_on(design, &mut b, dir, true);
    (seen, b.geom_cache_stats())
}

/// A printed M6 thread: a helical ridge fused onto a core, cut into moved and turned cheeks
/// and composed in unions — locations, B-spline sweeps and analytic frames everywhere.
const THREADED: &str = r#"
fn ridge(rin: Length, rtip: Length, turns: Count) -> Solid {
    let p = 1mm;
    let w0 = (rtip - rin) * tan(30deg) + p / 16.0;
    let wt = p / 16.0;
    let prof = polygon_profile([(0mm, -w0), (rtip - rin, -wt), (rtip - rin, wt), (0mm, w0)]);
    return move(sweep(prof, helix_path(rin, p, turns)), rin, 0mm, 0mm);
}
fn nut() -> Solid {
    let core = move(cylinder(4.9mm, 6mm, datum_z()), 0mm, 0mm, 0mm);
    return rotate(fuse(core, ridge(2.3mm, 3.05mm, 6)), 1, 0, 0, -90deg);
}
fn cheek(x: Length, z: Length, n: Solid) -> Solid {
    let body = move(box(14mm, 5mm, 14mm), x - 7mm, 0mm, z - 7mm);
    return cut(body, move(n, x, -0.5mm, z));
}
fn main() {
    let n = nut();
    let a = cheek(0mm, 0mm, n);
    let b = cheek(20mm, 0mm, n);
    let c = rotate(cheek(0mm, 20mm, n), 0, 0, 1, 37deg);
    let pair = union(a, b);
    emit union(pair, move(c, 3mm, 4mm, 5mm));
}
"#;

#[test]
fn a_threaded_part_reads_back_exactly() {
    let design = compile(THREADED)
        .design
        .expect("the threaded fixture compiles");
    let base = scratch("threaded");
    let cache = base.join("cache");
    let (off, _) = observe(&design, None, &base.join("off"));
    let (cold, _) = observe(&design, Some(&cache), &base.join("cold"));
    let (warm, stats) = observe(&design, Some(&cache), &base.join("warm"));
    let _ = std::fs::remove_dir_all(&base);
    for (mode, seen) in [("cold", cold), ("warm", warm)] {
        let diffs = seen.differences_through_a_cache(&off, &design);
        assert!(diffs.is_empty(), "{mode}: {}", diffs.join("\n"));
    }
    assert!(
        stats.hits > 0,
        "the warm build read nothing back: {stats:?}"
    );
    assert_eq!(
        stats.stores, 0,
        "a warm build stores nothing new: {stats:?}"
    );
}

#[test]
fn damaged_entries_are_misses_never_wrong_shapes() {
    let design = compile(THREADED)
        .design
        .expect("the threaded fixture compiles");
    let base = scratch("damaged");
    let cache = base.join("cache");
    let (off, _) = observe(&design, None, &base.join("off"));
    let (_, cold) = observe(&design, Some(&cache), &base.join("cold"));
    assert!(cold.stores > 0, "the cold build stored nothing: {cold:?}");
    // Flip one byte in the middle of every entry, and truncate one entry entirely.
    let mut entries: Vec<PathBuf> = std::fs::read_dir(cache.join(GEOM_CACHE_ENTRY_DIR))
        .expect("cache dir")
        .map(|e| e.expect("entry").path())
        .collect();
    entries.sort();
    for (i, p) in entries.iter().enumerate() {
        let mut bytes = std::fs::read(p).expect("read entry");
        if i == 0 {
            bytes.truncate(bytes.len() / 3);
        } else {
            let mid = bytes.len() / 2;
            bytes[mid] ^= 0x5a;
        }
        std::fs::write(p, &bytes).expect("write entry");
    }
    let (damaged, stats) = observe(&design, Some(&cache), &base.join("damaged"));
    let _ = std::fs::remove_dir_all(&base);
    let diffs = damaged.differences_through_a_cache(&off, &design);
    assert!(
        diffs.is_empty(),
        "a damaged cache changed the result: {diffs:?}"
    );
    // Every damaged entry was looked up and missed (and rebuilt over: the run's second
    // lowering, for the obligations, may then read the fresh entries back).
    assert!(
        stats.misses >= entries.len() as u64,
        "a damaged entry was served: {stats:?} for {} entries",
        entries.len()
    );
}
