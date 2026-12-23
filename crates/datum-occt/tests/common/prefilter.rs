//! The collision bounding-box prefilter against the exhaustive check, for the tests that hold a
//! prefiltered report against it.
#![allow(dead_code)]

use datum_core::assembly::build_graph;
use datum_core::assembly_collision::{check_collisions_with, CollisionReport, PairFilter};
use datum_core::discharge::Status;
use datum_core::ir::Design;
use datum_occt::OcctBackend;

/// Asserts that `filtered`, the prefiltered report of `design`, is the exhaustive one: a boolean
/// for every pair, measured on `b` now (no pair is answered from its persistent cache). Returns
/// how many rows the prefilter decided.
pub fn assert_exhaustive(
    name: &str,
    design: &Design,
    filtered: &CollisionReport,
    b: &mut OcctBackend,
) -> usize {
    b.set_geom_cache_dir(None);
    let graph = build_graph(design);
    let exhaustive = check_collisions_with(design, &graph, b, PairFilter::Exhaustive);
    let upgraded = assert_same_verdicts(name, &exhaustive, filtered);
    // No example has a boolean that fails to measure, so here the reports are identical.
    assert_eq!(
        upgraded, 0,
        "{name}: an exact boolean errored on a provably-apart pair"
    );
    let skipped = prefiltered(&exhaustive);
    assert_eq!(skipped, 0, "{name}: the exhaustive run skips nothing");
    prefiltered(filtered)
}

/// How many pairs / nut rows the prefilter decided without a boolean.
fn prefiltered(report: &CollisionReport) -> usize {
    report
        .pairs
        .iter()
        .map(|p| &p.detail)
        .chain(report.nuts.iter().map(|n| &n.detail))
        .filter(|d| d.starts_with("bounding boxes "))
        .count()
}

/// The one allowed difference: the exhaustive boolean errored (INDETERMINATE, unmeasured)
/// where the prefilter PROVED the pair apart (PASS, proven 0).
fn proven_where_unmeasured(e: (Status, Option<f64>), f: (Status, &str)) -> bool {
    e == (Status::Indeterminate, None) && f.0 == Status::Pass && f.1.starts_with("bounding boxes ")
}

/// Assert two reports carry the same verdicts and (within kernel round-off) the same
/// measured volumes, row by row — except the allowed [`proven_where_unmeasured`] rows,
/// which are counted (and must reconcile the tallies). Returns that count.
fn assert_same_verdicts(
    name: &str,
    exhaustive: &CollisionReport,
    filtered: &CollisionReport,
) -> usize {
    let same_measure = |a: Option<f64>, b: Option<f64>| match (a, b) {
        (Some(x), Some(y)) => (x - y).abs() <= 1e-6,
        (None, None) => true,
        _ => false,
    };
    let mut upgraded = 0;
    assert_eq!(
        exhaustive.pairs.len(),
        filtered.pairs.len(),
        "{name}: pair count"
    );
    for (e, f) in exhaustive.pairs.iter().zip(&filtered.pairs) {
        assert_eq!((e.a, e.b), (f.a, f.b), "{name}: pair order");
        if proven_where_unmeasured((e.status, e.measured), (f.status, &f.detail)) {
            upgraded += 1;
            continue;
        }
        assert_eq!(
            e.status, f.status,
            "{name}: pair #{}/#{} verdict differs — exhaustive `{}` vs prefiltered `{}`",
            e.a, e.b, e.detail, f.detail
        );
        assert!(
            same_measure(e.measured, f.measured),
            "{name}: pair #{}/#{} measured {:?} vs {:?}",
            e.a,
            e.b,
            e.measured,
            f.measured
        );
    }
    assert_eq!(
        exhaustive.nuts.len(),
        filtered.nuts.len(),
        "{name}: nut rows"
    );
    for (e, f) in exhaustive.nuts.iter().zip(&filtered.nuts) {
        assert_eq!(
            (e.connector, e.member),
            (f.connector, f.member),
            "{name}: nut order"
        );
        if proven_where_unmeasured((e.status, e.measured), (f.status, &f.detail)) {
            upgraded += 1;
            continue;
        }
        assert_eq!(
            e.status, f.status,
            "{name}: nut verdict `{}` vs `{}`",
            e.detail, f.detail
        );
        assert!(same_measure(e.measured, f.measured), "{name}: nut measured");
    }
    assert_eq!(
        exhaustive.has_collision(),
        filtered.has_collision(),
        "{name}"
    );
    assert_eq!(
        exhaustive.indeterminate(),
        filtered.indeterminate() + upgraded,
        "{name}"
    );
    assert_eq!(exhaustive.passed() + upgraded, filtered.passed(), "{name}");
    upgraded
}
