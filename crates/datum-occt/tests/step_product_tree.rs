//! A STEP file's product tree is read within bounds: no STEP reader (`datum inspect`'s
//! `import_step_bodies`, `import_geometry "f.step#name"`'s `import_step_product`,
//! `import_step`, `import_assembly`) expands an instance tree without limit — a product
//! nested 30 deep, each level instancing the one below twice, is 2^30 instances, and OCCT's
//! own transfer would expand them all — and a tree deeper than the walks follow is an
//! error, never a silently incomplete body list (`shim.cpp`, `check_step_instance_tree`,
//! `XcafWalkBounds`).

mod common;

use datum_core::geom::GeometryBackend;
use datum_occt::OcctBackend;

use common::{nested_step, scratch};

// Value: protects=the generated product trees are real STEP assemblies the walks expand (so the bound tests below measure the walks, not an unreadable file); fails_when=the walk stops expanding shared instances (a body list short of copies^depth), or the generator writes a file OCCT does not read as an assembly; why_new=no fixture had nested shared products; seam=none; no_claim=STEP files from other CAD systems.
#[test]
fn a_small_shared_tree_reads_every_instance() {
    let dir = scratch("small");
    let path = nested_step(&dir, 3, 2, true);
    let mut b = OcctBackend::new();
    let bodies = b.import_step_bodies(&path).expect("inspect the small tree");
    // 2^3 instances through the levels plus the shallow one.
    assert_eq!(
        bodies.len(),
        9,
        "{:?}",
        bodies.iter().map(|b| &b.1).collect::<Vec<_>>()
    );
    let (_, hash) = b
        .import_step_product(&path, "L2")
        .expect("a sub-assembly by name");
    assert!(!hash.is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=every STEP reader refuses a crafted file (30 levels, each instancing the next twice: 2^30 instances) at once, with an error naming the bound — `datum inspect`, `import_geometry "f.step"` / `"f.step#name"` and an imported assembly, instead of expanding every instance (OCCT's own transfer doubles per level: minutes past 25, then 2^30 bodies to measure); the import is not fuel-limited otherwise; fails_when=a reader transfers the file without first counting the instances its product links expand to, or a walk expands instances without a budget; why_new=the walks had a depth guard only; seam=none; no_claim=shapes nested through MAPPED_ITEMs inside one product (the walks' own budget backs those up).
#[test]
fn an_exponential_instance_tree_is_refused_by_every_reader() {
    let dir = scratch("exp");
    let path = nested_step(&dir, 30, 2, false);
    let mut b = OcctBackend::new();
    let started = std::time::Instant::now();
    let refused = [
        ("inspect", b.import_step_bodies(&path).map(|_| ())),
        ("#product", b.import_step_product(&path, "L3").map(|_| ())),
        ("import", b.import_step(&path).map(|_| ())),
        ("assembly", b.import_assembly(&path).map(|_| ())),
    ];
    for (reader, r) in refused {
        let err = r.expect_err("2^30 instances must not be expanded");
        assert!(
            err.message.contains("more than 100000 instances"),
            "{reader}: the error does not name the instance budget: {}",
            err.message
        );
    }
    assert!(
        started.elapsed() < std::time::Duration::from_secs(60),
        "the refusals took {:?}",
        started.elapsed()
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a large shared tree inside the budget (15 levels, 2^15 leaf instances) is still read in full and searched by name — the `#product` search walks each shared product once (a product searched in vain is not searched again at its next instance), so a missing name is `no product named` (E0498) and a present one is found; fails_when=the budget refuses a tree it should read, or the memo skips a sub-tree that holds the name; why_new=the search had no memo; seam=none; no_claim=none.
#[test]
fn a_large_tree_within_the_budget_is_read_and_searched() {
    let dir = scratch("large");
    let path = nested_step(&dir, 15, 2, true);
    let mut b = OcctBackend::new();
    let bodies = b.import_step_bodies(&path).expect("inspect the large tree");
    assert_eq!(bodies.len(), (1 << 15) + 1);
    let err = b
        .import_step_product(&path, "no such product")
        .expect_err("an absent product");
    assert!(err.message.contains("no product named"), "{}", err.message);
    b.import_step_product(&path, "L1")
        .expect("the bottom sub-assembly is found");
    b.import_step_product(&path, "leaf")
        .expect("the leaf product is found");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a product tree deeper than the walks follow is an ERROR naming the depth — `datum inspect` never lists only the shallow bodies, and a `#name` search never reports a product absent that lies below the cut-off; fails_when=the walk returns silently at its depth limit (the deep body missing from the list, or `no product named` for a product that is there); why_new=the depth guard returned silently; seam=none; no_claim=none.
#[test]
fn a_tree_deeper_than_the_walk_follows_is_an_error() {
    let dir = scratch("deep");
    let path = nested_step(&dir, 70, 1, true);
    let mut b = OcctBackend::new();
    let err = match b.import_step_bodies(&path) {
        Ok(bodies) => panic!(
            "a 70-level tree read as {} bodies (the deep one silently dropped?)",
            bodies.len()
        ),
        Err(e) => e,
    };
    assert!(err.message.contains("deeper than"), "{}", err.message);
    let err = b
        .import_step_product(&path, "no such product")
        .expect_err("an unsearchable tree");
    assert!(
        err.message.contains("deeper than") && !err.message.contains("no product named"),
        "{}",
        err.message
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// A warm entry must preserve the selected product and become a miss when a
// supplier replaces its STEP at the same path.
#[test]
fn product_cache_tracks_file_bytes_and_selector() {
    let dir = tempfile::tempdir().unwrap();
    let path = nested_step(dir.path(), 3, 2, true);
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(Some(dir.path().join("cache")));
    let (a, hash) = b.import_step_product(&path, "L2").unwrap();
    let volume = b.volume(a).unwrap();
    let (other, _) = b.import_step_product(&path, "L1").unwrap();
    assert!(b.volume(other).unwrap() < volume);
    let hits = b.geom_cache_stats().hits;
    let (again, hash_again) = b.import_step_product(&path, "L2").unwrap();
    assert_eq!(b.geom_cache_stats().hits, hits + 1);
    assert_eq!(volume, b.volume(again).unwrap());
    assert_eq!(hash, hash_again);
    let updated = std::fs::read_to_string(&path)
        .unwrap()
        .replace("'L2'", "'revised'");
    std::fs::write(&path, updated).unwrap();
    assert!(b
        .import_step_product(&path, "L2")
        .unwrap_err()
        .message
        .contains("no product named"));
    let (_, new_hash) = b.import_step_product(&path, "revised").unwrap();
    assert_ne!(hash, new_hash);
}
