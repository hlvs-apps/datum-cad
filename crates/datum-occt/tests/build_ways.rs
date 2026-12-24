//! Every example, built in every way a backend can come by its geometry: the result is the SAME
//! — placements, volumes, boxes and centroids to the bit, warnings, obligation, collision and
//! channel verdicts, byte-identical STEP and STL files. The ways, each on a backend of its own:
//!
//! - the REFERENCE: every shape built, one after the other ([`building`]);
//! - copies from the geometry memo (`datum_core::geom::memo`) and shapes adopted from worker
//!   backends (`datum_core::geom::parallel`), in every lowering again ([`reusing`]);
//! - through the persistent geometry cache (`src/geom_cache.rs`), COLD: every cacheable shape is
//!   built and stored, by the workers too, and later lowerings are served whole by the lowering
//!   memo;
//! - WARM: read back from it.
//!
//! And the collision report with the bounding-box prefilter, as every way makes it, is the one of
//! a boolean for every pair (`common::prefilter`).
//!
//! The reference is built once per example. When the second way differs, each of its shortcuts
//! runs alone and the failure names the one that changes something ([`blame`]). What each way
//! does on designs made for it is tested in `geom_memo.rs`, `parallel_lowering.rs` and
//! `geom_cache.rs`.

#[macro_use]
#[path = "../../datum-cli/tests/in_parts/mod.rs"]
mod in_parts;
mod common;

use std::os::unix::fs::MetadataExt;
use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime};

use common::observe::{observe, Observed};
use common::prefilter::assert_exhaustive;
use common::NO_DESIGN;
use datum_core::assembly::build_graph;
use datum_core::geom::parallel::jobs_adopted;
use datum_core::ir::Design;
use datum_core::mechanism::check_view;
use datum_core::pipeline::compile_path;
use datum_occt::{OcctBackend, GEOM_CACHE_ENTRY_DIR};

/// A backend with these of its shortcuts, and without the persistent cache, which would serve
/// whole sub-trees.
fn backend(memo: bool, workers: bool, lowering_memo: bool) -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_memo(memo);
    b.set_parallel_lowering(workers);
    b.set_lowering_memo(lowering_memo);
    b.set_geom_cache_dir(None);
    b
}

/// Every shape built, one after the other. (What the checks lower again is served whole by the
/// lowering memo; [`reusing`] has none.)
fn building() -> OcctBackend {
    backend(false, false, true)
}

/// Copies of what was built and shapes adopted from workers. Without the lowering memo: it would
/// serve the lowerings of the checks whole, and nothing would be copied across lowerings.
fn reusing() -> OcctBackend {
    backend(true, true, false)
}

/// The default backend, with the persistent cache at `cache`; every cacheable shape is stored,
/// whatever the machine's speed.
fn cached(cache: &Path) -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_memo(true);
    b.set_parallel_lowering(true);
    b.set_lowering_memo(true);
    b.set_geom_cache_dir(Some(cache.to_path_buf()));
    b.set_geom_cache_min_build(Duration::ZERO);
    b
}

/// Assemblies with parts far enough apart for the prefilter to decide something.
const PREFILTERED: [&str; 5] = [
    "path_rail_drive.datum",
    "stand_in_chain.datum",
    "stand_in_locked_chain.datum",
    "sub_assembly.datum",
    "torsion_spring.datum",
];

// Value: protects=the geometry memo, the workers of the parallel lowering, the persistent
// geometry cache (cold and warm) and the lowering memo are invisible in everything a design's
// geometry is read for, on every example and on its assembly check view (screwed parts turned
// into their envelopes after the walk, printed threads as cylinders), and the prefilter skips
// only pairs that cannot collide; fails_when=a copy, an adopted shape or a shape read back is not
// the one a build makes (its geometry, its place, its placement's order, a lost warning), the
// planner thinks a job closed that is not, a kept shape is a stale handle, an export depends on
// any of it, or the prefilter takes a pair that touches for apart; why_new=one reference for what
// four tests compared, each with builds of its own; seam=none; no_claim=designs outside
// examples/; a fuse read back from the cache records no placements for its own inputs (nothing
// reads them).
check_in_parts!(every_example_builds_the_same_every_way, the_same_every_way);

fn the_same_every_way(part: usize, parts: usize) {
    let dir = common::scratch("build_ways");
    let cases = in_parts::examples();
    in_parts::check_part("build ways", &cases, part, parts, |n, path| {
        compare(path, &dir.join(n.to_string()))
    });
    let _ = std::fs::remove_dir_all(&dir);
}

fn compare(path: &Path, dir: &Path) -> Vec<String> {
    let name = in_parts::example_name(path);
    let Some(design) = compile_path(path).design else {
        let known = NO_DESIGN.contains(&name.as_str());
        return if known {
            vec![]
        } else {
            vec!["no design to build".into()]
        };
    };
    let mut out = Vec::new();
    let mut tell = |how: &str, differences: Vec<String>| {
        out.extend(differences.iter().map(|d| format!("{how}: {d}")));
    };
    if path.is_dir() && compile_path(&path.join("main.datum")).design.as_ref() != Some(&design) {
        tell(
            "main.datum",
            vec!["is another design than its directory".into()],
        );
    }
    // (Alive to the end: a collision mesh lives as long as a backend holds it, and the other ways
    // take a mesh of the very same shape from it.)
    let mut serial = building();
    let reference = observe(&design, &mut serial, &dir.join("reference"), true);

    // (The one empty solid among the examples has nothing to write.)
    let nothing = name == "bad_fit.datum";
    if [&reference.step, &reference.stl]
        .iter()
        .any(|file| file.is_none() != nothing)
    {
        tell(
            "reference",
            vec!["no STEP or no STL file to compare".into()],
        );
    }

    let (reused, jobs) = copies_and_workers(&design, &dir.join("reused"), true);
    let differences = reused.differences(&reference);
    if !differences.is_empty() {
        tell("copies and workers", differences);
        tell("alone", blame(&design, dir, true, &reference));
    }

    let cache = dir.join("cache");
    let mut b = cached(&cache);
    let cold = observe(&design, &mut b, &dir.join("cold"), true);
    tell(
        "cold cache",
        cold.differences_through_a_cache(&reference, &design),
    );
    let stored = entries(&cache);
    age(&stored);
    let warm = observe(&design, &mut cached(&cache), &dir.join("warm"), true);
    tell(
        "warm cache",
        warm.differences_through_a_cache(&reference, &design),
    );
    let (stored, read) = (stored.len(), entries_read(&cache, &stored));
    if stored > 0 && read == 0 {
        tell(
            "warm cache",
            vec![format!("read none of the {stored} stored shapes")],
        );
    }

    // An assembly's collisions once more, with a boolean for every pair.
    let mut skipped = 0;
    if build_graph(&design).parts.len() > 1 {
        skipped = assert_exhaustive(&name, &design, &cold.collisions, &mut b);
    }
    if PREFILTERED.contains(&name.as_str()) && skipped == 0 {
        tell("prefilter", vec!["it decided no pair".into()]);
    }

    let view = check_view(&design);
    if view != design {
        let dir = dir.join("view");
        let mut serial = building();
        let reference = observe(&view, &mut serial, &dir.join("reference"), false);
        let (reused, _) = copies_and_workers(&view, &dir.join("reused"), false);
        let differences = reused.differences(&reference);
        if !differences.is_empty() {
            tell("check view, copies and workers", differences);
            tell("check view, alone", blame(&view, &dir, false, &reference));
        }
    }
    eprintln!(
        "{name}: {jobs} jobs adopted; {stored} entries stored, {read} read; {skipped} pairs \
         decided by the prefilter"
    );
    out
}

/// The entries of the geometry cache at `cache`: each file, its inode (a store writes a new file
/// in its place) and its time (a hit renews it).
fn entries(cache: &Path) -> Vec<(PathBuf, u64, SystemTime)> {
    let found = std::fs::read_dir(cache.join(GEOM_CACHE_ENTRY_DIR));
    let entries = found.into_iter().flatten().map(|e| {
        let path = e.expect("an entry").path();
        let meta = std::fs::metadata(&path).expect("its metadata");
        (path, meta.ino(), meta.modified().expect("its time"))
    });
    entries.collect()
}

/// Makes `entries` old, so that [`entries_read`] sees which are read from now on.
fn age(entries: &[(PathBuf, u64, SystemTime)]) {
    for (path, ..) in entries {
        let file = std::fs::File::options().write(true).open(path);
        let aged = file.and_then(|f| f.set_modified(SystemTime::UNIX_EPOCH));
        aged.expect("age the entry");
    }
}

/// How many of the aged entries `before` were read since. (Not from the backend's statistics: the
/// workers' backends have their own.)
fn entries_read(cache: &Path, before: &[(PathBuf, u64, SystemTime)]) -> usize {
    let mut after = entries(cache);
    after.retain(|(path, inode, time)| {
        let kept = before.iter().any(|(p, i, _)| (p, i) == (path, inode));
        kept && *time > SystemTime::UNIX_EPOCH
    });
    after.len()
}

/// [`observe`] with the geometry memo and the workers, and the jobs the lowerings adopted.
fn copies_and_workers(design: &Design, dir: &Path, checks: bool) -> (Observed, u64) {
    let before = jobs_adopted();
    let seen = observe(design, &mut reusing(), dir, checks);
    (seen, jobs_adopted() - before)
}

/// What each shortcut that differs between [`building`] and [`reusing`] changes alone.
fn blame(design: &Design, dir: &Path, checks: bool, reference: &Observed) -> Vec<String> {
    let mut out = Vec::new();
    for (how, mut b) in [
        ("the geometry memo", backend(true, false, true)),
        ("the workers", backend(false, true, true)),
        ("no lowering memo", backend(false, false, false)),
    ] {
        let seen = observe(design, &mut b, &dir.join(how), checks);
        let differences = seen.differences(reference);
        out.extend(differences.iter().map(|d| format!("{how}: {d}")));
    }
    if out.is_empty() {
        out.push("none changes anything, only together".into());
    }
    out
}
