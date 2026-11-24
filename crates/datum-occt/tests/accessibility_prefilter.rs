//! The fastener-ACCESSIBILITY bounding-box prefilter against real OCCT geometry.
//!
//! The prefilter skips a tool/member boolean only when the member's conservative box is
//! provably apart from the tool volume's box. Its verdict equals the exhaustive
//! (boolean-every-pair) reference wherever that boolean measures; the one allowed
//! difference is a provably-apart member whose boolean errors (exhaustive: INDETERMINATE,
//! prefilter: clear). No example has such a boolean, so on every example the two reports
//! must be identical, fastener by fastener.

use datum_core::accessibility::check_accessibility_with;
use datum_core::assembly::{build_graph, solve};
use datum_core::assembly_collision::PairFilter;
use datum_core::pipeline::compile_path;
use datum_occt::OcctBackend;
use std::path::PathBuf;
use std::time::Instant;

/// Every example program: top-level `.datum` files plus module directories (the
/// `vendor/` asset folder is not a program), in sorted order.
fn example_programs() -> Vec<PathBuf> {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let mut out: Vec<PathBuf> = std::fs::read_dir(&dir)
        .expect("examples dir")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            if p.is_dir() {
                p.file_name().is_some_and(|n| n != "vendor")
            } else {
                p.extension().is_some_and(|x| x == "datum")
            }
        })
        .collect();
    out.sort();
    out
}

#[test]
fn prefiltered_fastener_reports_equal_the_exhaustive_scan_on_every_example() {
    let mut fasteners = 0;
    for path in example_programs() {
        let result = compile_path(&path);
        if !result.accepted() {
            continue; // the bad_* examples are rejected on purpose
        }
        let Some(design) = result.design else {
            continue;
        };
        let graph = build_graph(&design);
        if graph.is_empty() {
            continue;
        }
        let solved = solve(&design, &graph);
        let t = Instant::now();
        let filtered = check_accessibility_with(
            &design,
            &graph,
            &solved,
            &mut OcctBackend::new(),
            PairFilter::BoundingBox,
        );
        let t_filtered = t.elapsed();
        let t = Instant::now();
        let exhaustive = check_accessibility_with(
            &design,
            &graph,
            &solved,
            &mut OcctBackend::new(),
            PairFilter::Exhaustive,
        );
        let t_exhaustive = t.elapsed();
        assert_eq!(
            filtered,
            exhaustive,
            "{}: the prefiltered accessibility report diverged",
            path.display()
        );
        if !filtered.fasteners.is_empty() {
            eprintln!(
                "accessibility {}: {} fastener(s), exhaustive {t_exhaustive:?}, prefiltered \
                 {t_filtered:?}",
                path.display(),
                filtered.fasteners.len()
            );
        }
        fasteners += filtered.fasteners.len();
    }
    assert!(
        fasteners >= 4,
        "the examples must exercise some fasteners ({fasteners})"
    );
}
