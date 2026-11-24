//! Result-cache robustness (review W4b #2): storing is best effort (a write
//! failure never discards a finished result and leaves no temporary file),
//! entries are compact unless fields are requested, and the directory is
//! size-capped with deterministic LRU eviction.

mod common;

use std::time::{Duration, SystemTime};

use common::*;
use datum_fem::*;

fn case(fz: f64) -> LoadCase {
    LoadCase::new("cantilever").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(100.0),
        [0.0, 0.0, fz],
    )
}

fn analyze(eng: &Engine, c: &LoadCase) -> Analysis {
    let g = box_geo(100.0, 10.0, 10.0);
    let (m, p) = (pla(), PrintModel::solid());
    eng.analyze(
        &Problem {
            geometry: &g,
            case: c,
            material: &m,
            print: &p,
        },
        &Settings::with_mesh_size(5.0),
    )
    .unwrap()
}

fn key(fz: f64, tools: &Toolchain) -> CacheKey {
    let g = box_geo(100.0, 10.0, 10.0);
    let (c, m, p) = (case(fz), pla(), PrintModel::solid());
    cache_key(
        &Problem {
            geometry: &g,
            case: &c,
            material: &m,
            print: &p,
        },
        &Settings::with_mesh_size(5.0),
        tools,
    )
}

fn fresh_dir(name: &str) -> std::path::PathBuf {
    let dir = work_root().join(format!("{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

/// Files in `dir` that are not finished entries (`*.bin`).
fn leftovers(dir: &std::path::Path) -> Vec<String> {
    std::fs::read_dir(dir)
        .map(|rd| {
            rd.filter_map(Result::ok)
                .map(|d| d.file_name().to_string_lossy().into_owned())
                .filter(|n| !n.ends_with(".bin"))
                .collect()
        })
        .unwrap_or_default()
}

#[test]
fn an_unwritable_cache_never_costs_the_result() {
    // /proc refuses new directories: the store fails, the analysis stands.
    let eng = engine().with_cache(ResultCache::new("/proc/datum-fem-cache-probe"));
    let a = analyze(&eng, &case(-10.0));
    assert!(a.is_converged());
    let w = a.cache_warning.expect("the failed write is reported");
    assert!(w.contains("/proc/datum-fem-cache-probe"), "{w}");
}

#[test]
fn a_failed_rename_leaves_no_temporary_file() {
    let dir = fresh_dir("cache-rename");
    let tools = tools();
    let k = key(-10.0, &tools);
    // A DIRECTORY where the entry file should go: the persist (rename) fails.
    std::fs::create_dir_all(dir.join(format!("{}.bin", k.hex)).join("x")).unwrap();
    let eng = engine().with_cache(ResultCache::new(&dir));
    let a = analyze(&eng, &case(-10.0));
    assert!(a.is_converged());
    assert!(a.cache_warning.is_some());
    assert_eq!(leftovers(&dir), Vec::<String>::new());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn entries_are_compact_unless_fields_are_requested() {
    let dir = fresh_dir("cache-compact");
    let eng = engine().with_cache(ResultCache::new(&dir));
    let first = analyze(&eng, &case(-10.0));
    assert!(first.refined.has_field(), "a fresh solve has its fields");
    let cache = ResultCache::new(&dir);
    let compact = cache.total_bytes();
    // Numbers only: a few KB for a mesh whose fields are hundreds of KB.
    assert!(compact > 0 && compact < 64 * 1024, "{compact} bytes");
    let hit = analyze(&eng, &case(-10.0));
    assert!(hit.from_cache && !hit.refined.has_field());

    // A fields-requesting engine treats the compact entry as a miss, stores
    // the refined fields, and then hits with them.
    let eng_f = engine()
        .with_cache(ResultCache::new(&dir))
        .cache_fields(true);
    let a = analyze(&eng_f, &case(-10.0));
    assert!(!a.from_cache && a.refined.has_field());
    let b = analyze(&eng_f, &case(-10.0));
    assert!(b.from_cache && b.refined.has_field() && !b.coarse.has_field());
    assert_eq!(b.refined.field, a.refined.field);
    assert!(cache.total_bytes() > compact * 10);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_cache_is_size_capped_with_lru_eviction() {
    let dir = fresh_dir("cache-cap");
    let tools = tools();
    let a = analyze(&engine(), &case(-10.0));
    // The size of one compact entry.
    let probe = ResultCache::new(&dir);
    probe.store(&key(-1.0, &tools), &a, false).unwrap();
    let one = probe.total_bytes();
    std::fs::remove_dir_all(&dir).unwrap();

    // Room for two entries.
    let cache = ResultCache::new(&dir).with_max_bytes(2 * one + one / 2);
    let (k1, k2, k3) = (key(-1.0, &tools), key(-2.0, &tools), key(-3.0, &tools));
    cache.store(&k1, &a, false).unwrap();
    cache.store(&k2, &a, false).unwrap();
    // Pin a deterministic age order: k1 older than k2 …
    let t0 = SystemTime::now() - Duration::from_secs(100);
    for (k, t) in [(&k1, t0), (&k2, t0 + Duration::from_secs(10))] {
        let f = std::fs::File::options()
            .write(true)
            .open(dir.join(format!("{}.bin", k.hex)))
            .unwrap();
        f.set_modified(t).unwrap();
    }
    // … then a hit on k1 makes k2 the least recently used.
    assert!(cache.load(&k1).is_some());
    cache.store(&k3, &a, false).unwrap();
    assert!(cache.total_bytes() <= cache.max_bytes());
    assert!(cache.load(&k1).is_some(), "recently used: kept");
    assert!(cache.load(&k2).is_none(), "least recently used: evicted");
    assert!(cache.load(&k3).is_some(), "just stored: kept");

    // An entry larger than the cap is refused, never half-written.
    let tiny = ResultCache::new(&dir).with_max_bytes(16);
    let err = tiny.store(&key(-4.0, &tools), &a, false).unwrap_err();
    assert!(matches!(err, FemError::Cache { .. }), "{err:?}");
    assert!(tiny.load(&key(-4.0, &tools)).is_none());
    assert_eq!(leftovers(&dir), Vec::<String>::new());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn concurrent_writers_never_share_a_temporary_file() {
    let dir = fresh_dir("cache-threads");
    let tools = tools();
    let a = analyze(&engine(), &case(-10.0));
    let k = key(-10.0, &tools);
    std::thread::scope(|s| {
        for _ in 0..8 {
            s.spawn(|| ResultCache::new(&dir).store(&k, &a, false).unwrap());
        }
    });
    let hit = ResultCache::new(&dir).load(&k).expect("a whole entry");
    assert_eq!(hit.convergence, a.convergence);
    assert_eq!(leftovers(&dir), Vec::<String>::new());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn local_refinement_resolves_a_small_patch_the_base_mesh_misses() {
    // Review W4b #3: a 3 × 3 mm load patch on a 40 mm cube. At h = 6.67 the
    // patch holds no facet centroid; a local size box over it resolves it.
    let g = box_geo(40.0, 40.0, 40.0);
    let patch = FacetSelector::in_box([18.5, 18.5, 40.0 - 1e-6], [21.5, 21.5, 40.0 + 1e-6]);
    let c = LoadCase::new("patch")
        .fix(
            "bottom",
            FacetSelector::in_box([-1.0, -1.0, -1e-6], [41.0, 41.0, 1e-6]),
        )
        .force("patch", patch, [0.0, 0.0, -100.0]);
    let (m, p) = (pla(), PrintModel::solid());
    let problem = Problem {
        geometry: &g,
        case: &c,
        material: &m,
        print: &p,
    };
    let base = Settings::with_mesh_size(6.67);
    // The base mesh cannot resolve the patch: no facet, or a coarse-level area
    // far from the 9 mm² (one stray facet).
    match engine().analyze(&problem, &base) {
        Err(FemError::EmptySelection {
            kind: RegionKind::Force,
            ..
        }) => {}
        Ok(a) => {
            let area = a.coarse.forces[0].area;
            eprintln!("base h = 6.67: coarse patch area {area} mm²");
            assert!((area - 9.0).abs() > 4.5, "{area}");
        }
        Err(e) => panic!("unexpected {e:?}"),
    }
    let local = Settings {
        local_sizes: vec![LocalSize {
            min: [17.5, 17.5, 39.0],
            max: [22.5, 22.5, 41.0],
            size: 1.0,
        }],
        ..base.clone()
    };
    let a = engine().analyze(&problem, &local).unwrap();
    for s in [&a.coarse, &a.refined] {
        let area = s.forces[0].area;
        assert!(
            (area - 9.0).abs() < 4.5,
            "selected {area} mm² at h {}",
            s.mesh_size
        );
    }
    // Local refinement only: far fewer elements than refining the whole cube.
    assert!(a.coarse.elements < 20_000, "{} tets", a.coarse.elements);
    // The local boxes are part of the cache key.
    let tools = tools();
    assert_ne!(
        cache_key(&problem, &base, &tools).hex,
        cache_key(&problem, &local, &tools).hex
    );
}
