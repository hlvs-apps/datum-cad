//! The collision BOUNDING-BOX PREFILTER (perf P1) against real OCCT geometry.
//!
//! The prefilter may only skip a pair that provably cannot collide. Its verdict equals the
//! exhaustive (boolean-every-pair) reference wherever that boolean MEASURES; the one
//! allowed difference is a provably-apart pair whose boolean errors (exhaustive:
//! INDETERMINATE, prefilter: proven PASS — see `assembly_collision`'s module docs). On
//! every assembly example below no boolean errors, so the reports must match row by row:
//! same pairs, same verdicts, same measured volumes (a skipped pair's proven `0` against
//! the kernel's measured `~0`) — and [`assert_same_verdicts`] checks exactly that allowed
//! difference shape if one ever appears. The test also times both runs and prints
//! them (`--nocapture`), which is how the P1 speed-up is measured — never asserted
//! (D12: performance is measured and reported, not gated).

use datum_core::assembly::build_graph;
use datum_core::assembly_collision::{check_collisions_with, CollisionReport, PairFilter};
use datum_core::discharge::Status;
use datum_core::pipeline::{compile, compile_path};
use datum_occt::OcctBackend;
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// Every example program: top-level `.datum` files plus module directories (the
/// `vendor/` asset folder is not a program), in sorted (deterministic) order.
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

/// Run both filters on `design` (prefiltered FIRST, so any kernel warm-up favours the
/// exhaustive run and the measured speed-up is a lower bound). Returns the timings.
fn run_both(
    name: &str,
    design: &datum_core::ir::Design,
) -> (usize, usize, usize, Duration, Duration) {
    let graph = build_graph(design);
    // The lowering alone (both runs lower once), so the BOOLEAN phase can be read off.
    let t = Instant::now();
    let _ = datum_core::geom::lower_with_placements(design, &mut OcctBackend::new());
    let t_lower = t.elapsed();
    let t = Instant::now();
    let filtered = check_collisions_with(
        design,
        &graph,
        &mut OcctBackend::new(),
        PairFilter::BoundingBox,
    );
    let t_filtered = t.elapsed();
    let t = Instant::now();
    let exhaustive = check_collisions_with(
        design,
        &graph,
        &mut OcctBackend::new(),
        PairFilter::Exhaustive,
    );
    let t_exhaustive = t.elapsed();
    let upgraded = assert_same_verdicts(name, &exhaustive, &filtered);
    // No example has a boolean that fails to measure, so here the reports are identical.
    assert_eq!(
        upgraded, 0,
        "{name}: an exact boolean errored on a provably-apart pair"
    );
    let skipped = prefiltered(&filtered);
    assert_eq!(
        prefiltered(&exhaustive),
        0,
        "{name}: the exhaustive run skips nothing"
    );
    eprintln!(
        "prefilter {name}: {} members, {} pairs + {} nut rows, {skipped} decided by bbox — \
         exhaustive {t_exhaustive:?}, prefiltered {t_filtered:?} (of which lowering \
         ~{t_lower:?}; pair phase {:?} -> {:?})",
        graph.parts.len(),
        filtered.pairs.len(),
        filtered.nuts.len(),
        t_exhaustive.saturating_sub(t_lower),
        t_filtered.saturating_sub(t_lower),
    );
    (
        graph.parts.len(),
        filtered.pairs.len() + filtered.nuts.len(),
        skipped,
        t_exhaustive,
        t_filtered,
    )
}

#[test]
fn prefiltered_verdicts_equal_the_exhaustive_check_on_every_assembly_example() {
    let mut assemblies = 0;
    let mut skipped = 0;
    for path in example_programs() {
        let result = compile_path(&path);
        if !result.accepted() {
            continue; // the bad_* examples are rejected on purpose
        }
        let Some(design) = result.design else {
            continue;
        };
        if build_graph(&design).parts.len() < 2 {
            continue; // a single solid has no pair to check
        }
        let name = path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        let (_, _, s, _, _) = run_both(&name, &design);
        assemblies += 1;
        skipped += s;
    }
    assert!(
        assemblies >= 5,
        "expected the assembly examples, found {assemblies}"
    );
    assert!(
        skipped > 0,
        "the prefilter never engaged on any example, so the equivalence above is vacuous"
    );
}

/// A row of `n` plates bolted into a +Z stack: consecutive plates touch (their boxes
/// overlap — exact path), every other pair is provably apart (prefiltered).
fn plate_stack(n: usize) -> String {
    let mut body = String::new();
    let names: Vec<String> = (0..n).map(|i| format!("p{i}")).collect();
    for name in &names {
        body.push_str(&format!("    let {name} = plate();\n"));
    }
    for w in names.windows(2) {
        body.push_str(&format!(
            "    bolt({}.top, {}.bottom, cap_screw(M8, 40));\n    bolt({}.top2, {}.bottom2, cap_screw(M8, 40));\n",
            w[0], w[1], w[0], w[1]
        ));
    }
    format!(
        r#"
struct Bore {{ d: Length, fit: FitClass }}
fn plate() -> Solid {{
    let axis: Axis = datum_z();
    let body = bore_hole(cylinder(40.0mm, 6.0mm, axis), 8.0mm, axis);
    provide(body.top, Bore {{ d: 8.0mm, fit: H12 }});
    provide(body.bottom, Bore {{ d: 8.0mm, fit: H12 }});
    provide(body.top2, Bore {{ d: 8.0mm, fit: H12 }});
    provide(body.bottom2, Bore {{ d: 8.0mm, fit: H12 }});
    return body;
}}
fn stack() -> Part {{
{body}    return assembly({});
}}
fn main() {{ process cnc_mill; emit stack(); }}
"#,
        names.join(", ")
    )
}

#[test]
fn prefilter_matches_exhaustive_on_a_larger_synthetic_stack() {
    // The examples are small (a handful of members); the P1 target is ~150. A 12-plate
    // stack (66 pairs, 11 touching) shows the scaling — and must still match exactly.
    let src = plate_stack(12);
    let result = compile(&src);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let design = result.design.expect("ir");
    let (members, rows, skipped, _, _) = run_both("synthetic 12-plate stack", &design);
    assert_eq!(members, 12);
    assert_eq!(rows, 66);
    assert_eq!(
        skipped,
        66 - 11,
        "every non-adjacent pair is provably apart"
    );
    // And the verdict is the honest one: flush plates do not collide.
    let report = check_collisions_with(
        &design,
        &build_graph(&design),
        &mut OcctBackend::new(),
        PairFilter::BoundingBox,
    );
    assert!(
        report.pairs.iter().all(|p| p.status == Status::Pass),
        "{:?}",
        report.pairs
    );
}

/// A pin wholly INSIDE a block's material (touching nothing): the two boundaries are 4 mm
/// apart, so the kernel's boundary DISTANCE is positive — yet the parts share the pin's
/// whole volume. The prefiltered run's "proven apart" shortcut takes the SEPARATION (0 for
/// nested solids), never the distance: the pair collides in both runs. The block is a
/// boolean result (a compound), where OCCT's own inner-solution test does not apply.
#[test]
fn a_pin_wholly_inside_a_block_collides_though_the_boundaries_are_apart() {
    let src = "fn main() {
        process fdm;
        let block = cut(box(40mm, 40mm, 20mm), move(cylinder(6mm, 30mm, datum_z()), 30mm, 30mm, -5mm));
        block.material = pla;
        let pin = move(cylinder(4mm, 8mm, datum_z()), 10mm, 10mm, 6mm);
        pin.material = pla;
        emit assembly(block, pin);
    }";
    let result = compile(src);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let design = result.design.expect("ir");
    let graph = build_graph(&design);
    assert_eq!(graph.parts.len(), 2);
    // The boundaries really are apart: the boundary distance alone would read "clear".
    let mut b = OcctBackend::new();
    let (_, placements) =
        datum_core::geom::lower_with_placements(&design, &mut b).expect("lowered");
    let h = |i: usize| {
        datum_core::geom::placement_of(&placements, graph.parts[i].shape).expect("placed")
    };
    let (block, pin) = (h(0), h(1));
    use datum_core::geom::GeometryBackend;
    let d = b.distance(block, pin).expect("distance");
    assert!(d > 1.0, "the boundaries are apart: {d}");
    assert_eq!(b.separation(block, pin).expect("separation"), 0.0);
    let want = std::f64::consts::PI * 4.0 * 8.0;
    for filter in [PairFilter::BoundingBox, PairFilter::Exhaustive] {
        let report = check_collisions_with(&design, &graph, &mut OcctBackend::new(), filter);
        assert_eq!(report.pairs.len(), 1);
        let p = &report.pairs[0];
        assert_eq!(p.status, Status::Fail, "{filter:?}: {p:?}");
        let v = p.measured.expect("a measured common volume");
        assert!(
            (v - want).abs() < 1e-3 * want,
            "{filter:?}: the pin's volume, got {v}"
        );
    }
}
