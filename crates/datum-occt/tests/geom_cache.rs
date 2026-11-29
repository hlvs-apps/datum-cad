//! P4 — the persistent geometry cache (`src/geom_cache.rs`) against the real kernel. The
//! cache must be INVISIBLE in every result: the same lowering (volumes, boxes, centroids,
//! placements, warnings), the same obligation verdicts and byte-identical STEP / STL files
//! with the cache off, cold (every cacheable shape built and stored) and warm (read back) —
//! on EVERY example, on a threaded part (helical sweeps, moved and turned cutters: the
//! locations and analytic frames the exact round trip restores), and when every entry on
//! disk is damaged (a miss, never a wrong shape).

use std::path::{Path, PathBuf};

use datum_core::assembly::build_graph;
use datum_core::assembly_collision::check_collisions;
use datum_core::discharge::discharge;
use datum_core::geom::{
    lower_with_placements_with_warnings, placement_of, GeometryBackend, Handle,
};
use datum_core::ir::{Design, ShapeId, ShapeKind};
use datum_core::pipeline::{compile, compile_path};
use datum_occt::{GeomCacheStats, OcctBackend, GEOM_CACHE_ENTRY_DIR};

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// A process-unique scratch directory.
fn scratch(tag: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static N: AtomicU64 = AtomicU64::new(0);
    let dir = std::env::temp_dir().join(format!(
        "datum_geom_cache_{tag}_{}_{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// Every example (each file, each sub-directory as a module), as the memo gate does.
fn example_paths() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
            .expect("read examples/")
            .map(|e| e.expect("dir entry").path())
            .collect();
        entries.sort();
        for p in entries {
            let probe = p
                .file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.starts_with("_p5p3_probe_"));
            if p.is_dir() {
                out.push(p.clone());
                walk(&p, out);
            } else if p.extension().and_then(|e| e.to_str()) == Some("datum") && !probe {
                out.push(p);
            }
        }
    }
    let mut out = Vec::new();
    walk(&workspace_root().join("examples"), &mut out);
    out
}

fn bits(v: &[f64]) -> Vec<u64> {
    v.iter().map(|x| x.to_bits()).collect()
}

fn measure(b: &mut OcctBackend, h: Handle) -> String {
    let v = b.volume(h).map(|v| bits(&[v]));
    let bb = b.measure_bbox(h).map(|bb| {
        bits(&[
            bb.min[0], bb.min[1], bb.min[2], bb.max[0], bb.max[1], bb.max[2],
        ])
    });
    let c = b.centroid(h).map(|c| bits(&c));
    format!("{v:?} {bb:?} {c:?}")
}

#[derive(Debug, PartialEq)]
struct Observed {
    lowering: String,
    step: Option<Vec<u8>>,
    stl: Option<Vec<u8>>,
    discharge: String,
    /// The assembly collision report: it reads the members' recorded placements (which a
    /// union read back from the cache must record too).
    collisions: String,
}

/// Build `design` on a fresh backend with the cache at `cache` (`None` = off), into `dir`.
fn observe(design: &Design, cache: Option<&Path>, dir: &Path) -> (Observed, GeomCacheStats) {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(cache.map(Path::to_path_buf));
    // Store EVERY cacheable shape, so the warm build reads every one back (whatever the
    // machine's speed): each read-back path is exercised, deterministically.
    b.set_geom_cache_min_build(std::time::Duration::ZERO);
    let (lowering, root) = match lower_with_placements_with_warnings(design, &mut b) {
        Ok(l) => {
            let mut s = format!("root {}\n", measure(&mut b, l.handle));
            // The placements a consumer READS (`placement_of`, first match): every union
            // member (the assembly analyses' parts) and every obligation operand. A `fuse`
            // read back from the cache records none for its own inputs — nothing reads those
            // (`leaf_members` stops at a fuse; a fuse whose members an obligation measures is
            // never cached).
            let mut read: std::collections::BTreeSet<ShapeId> = design
                .shapes
                .iter()
                .filter(|sh| matches!(sh.kind, ShapeKind::Union))
                .flat_map(|sh| sh.inputs.iter().copied())
                .collect();
            for p in design
                .obligations
                .iter()
                .filter_map(|o| o.predicate.as_ref())
            {
                read.insert(p.a);
                read.insert(p.b);
            }
            for id in read {
                if let Some(h) = placement_of(&l.placements, id) {
                    s += &format!("{id:?} {}\n", measure(&mut b, h));
                }
            }
            for w in &l.warnings {
                s += &format!("warning {:?} {:?} {}\n", w.code, w.span, w.message);
            }
            (s, Some(l.handle))
        }
        Err(diags) => (
            diags
                .iter()
                .map(|d| format!("error {:?} {:?} {}\n", d.code, d.span, d.message))
                .collect(),
            None,
        ),
    };
    let (step, stl) = match root {
        Some(h) => {
            std::fs::create_dir_all(dir).expect("mode dir");
            // The same file NAME in every mode: it is pinned into the STEP header.
            let step_path = dir.join("part.step");
            let stl_path = dir.join("part.stl");
            let step = b
                .write_step(h, &step_path)
                .ok()
                .and_then(|_| std::fs::read(&step_path).ok());
            let stl = b
                .write_stl(h, &stl_path, 0.1)
                .ok()
                .and_then(|_| std::fs::read(&stl_path).ok());
            (step, stl)
        }
        None => (None, None),
    };
    let discharged = format!("{:?}", discharge(design, &mut b));
    let collisions = format!(
        "{:?}",
        check_collisions(design, &build_graph(design), &mut b)
    );
    let stats = b.geom_cache_stats();
    (
        Observed {
            lowering,
            step,
            stl,
            discharge: discharged,
            collisions,
        },
        stats,
    )
}

/// Off, cold and warm builds of `design`: the differences (empty = invisible) and the warm
/// build's counters.
fn compare(design: &Design, name: &str, base: &Path) -> (Vec<String>, GeomCacheStats) {
    let cache = base.join(name).join("cache");
    let (off, _) = observe(design, None, &base.join(name).join("off"));
    let (cold, _) = observe(design, Some(&cache), &base.join(name).join("cold"));
    let (warm, stats) = observe(design, Some(&cache), &base.join(name).join("warm"));
    let mut diffs = Vec::new();
    for (mode, o) in [("cold", &cold), ("warm", &warm)] {
        if o.lowering != off.lowering {
            let first = off
                .lowering
                .lines()
                .zip(o.lowering.lines())
                .find(|(a, b)| a != b)
                .map(|(a, b)| format!("off `{a}` vs {mode} `{b}`"))
                .unwrap_or_else(|| {
                    format!(
                        "{} vs {} lines",
                        off.lowering.lines().count(),
                        o.lowering.lines().count()
                    )
                });
            diffs.push(format!("{name}: lowering differs ({mode}): {first}"));
        }
        if o.discharge != off.discharge {
            diffs.push(format!("{name}: discharge differs ({mode})"));
        }
        if o.collisions != off.collisions {
            diffs.push(format!("{name}: collisions differ ({mode})"));
        }
        if o.step != off.step {
            diffs.push(format!("{name}: STEP bytes differ ({mode})"));
        }
        if o.stl != off.stl {
            diffs.push(format!("{name}: STL bytes differ ({mode})"));
        }
    }
    (diffs, stats)
}

#[test]
fn the_cache_is_invisible_on_every_example() {
    let base = scratch("examples");
    let mut diffs = Vec::new();
    let mut hits = 0;
    for path in example_paths() {
        let Some(design) = compile_path(&path).design else {
            continue;
        };
        let name = path
            .strip_prefix(workspace_root().join("examples"))
            .unwrap_or(&path)
            .to_string_lossy()
            .replace('/', "__");
        let (d, stats) = compare(&design, &name, &base);
        diffs.extend(d);
        hits += stats.hits;
    }
    let _ = std::fs::remove_dir_all(&base);
    assert!(
        diffs.is_empty(),
        "the geometry cache changed results:\n{}",
        diffs.join("\n")
    );
    assert!(hits > 0, "the warm builds read nothing back from the cache");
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
    let (diffs, stats) = compare(&design, "threaded", &base);
    let _ = std::fs::remove_dir_all(&base);
    assert!(diffs.is_empty(), "{}", diffs.join("\n"));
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
    assert_eq!(damaged, off, "a damaged cache changed the result");
    // Every damaged entry was looked up and missed (and rebuilt over: the run's second
    // lowering, for the obligations, may then read the fresh entries back).
    assert!(
        stats.misses >= entries.len() as u64,
        "a damaged entry was served: {stats:?} for {} entries",
        entries.len()
    );
}
