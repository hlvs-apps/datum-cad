//! The collision BOUNDING-BOX PREFILTER (perf P1) against real OCCT geometry.
//!
//! The prefilter may only skip a pair that provably cannot collide. Its verdict equals the
//! exhaustive (boolean-every-pair) reference wherever that boolean MEASURES; the one
//! allowed difference is a provably-apart pair whose boolean errors (exhaustive:
//! INDETERMINATE, prefilter: proven PASS — see `assembly_collision`'s module docs). On
//! every assembly example (`build_ways.rs`) no boolean errors, so the reports must match row by
//! row: same pairs, same verdicts, same measured volumes (a skipped pair's proven `0` against
//! the kernel's measured `~0`) — and `common::prefilter` checks exactly that allowed
//! difference shape if one ever appears. The stack of plates here also times both runs and
//! prints them (`--nocapture`), which is how the P1 speed-up is measured — never asserted
//! (D12: performance is measured and reported, not gated).

mod common;

use common::prefilter::assert_exhaustive;
use datum_core::assembly::build_graph;
use datum_core::assembly_collision::{check_collisions_with, PairFilter};
use datum_core::discharge::Status;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;
use std::time::Instant;

/// Run both filters on `design`, on the shapes of one lowering (prefiltered FIRST, so any kernel
/// warm-up favours the exhaustive run and the printed speed-up is a lower bound). Returns the
/// members, the rows and how many of them the prefilter decided.
fn run_both(name: &str, design: &datum_core::ir::Design) -> (usize, usize, usize) {
    let graph = build_graph(design);
    let mut b = OcctBackend::new();
    // Every run lowers the design: the lowering memo hands out the same shapes again.
    b.set_lowering_memo(true);
    let t = Instant::now();
    let _ = datum_core::geom::lower_with_placements(design, &mut b);
    let t_lower = t.elapsed();
    let t = Instant::now();
    let filtered = check_collisions_with(design, &graph, &mut b, PairFilter::BoundingBox);
    let t_filtered = t.elapsed();
    let t = Instant::now();
    let skipped = assert_exhaustive(name, design, &filtered, &mut b);
    let t_exhaustive = t.elapsed();
    let (members, rows) = (
        graph.parts.len(),
        filtered.pairs.len() + filtered.nuts.len(),
    );
    eprintln!(
        "prefilter {name}: {members} members, {rows} pairs and nut rows, {skipped} decided by \
         bbox — exhaustive {t_exhaustive:?}, prefiltered {t_filtered:?} (lowered before that in \
         {t_lower:?})"
    );
    (members, rows, skipped)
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
    let (members, rows, skipped) = run_both("synthetic 12-plate stack", &design);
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
