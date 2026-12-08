//! The printed pair `screw(hole, thread)` joins: its engagement re-check is defensive only.

use datum_core::printed_thread::{validate, validate_pair, Kind};

// Value: protects=the claim that justifies `screw()`'s pair check being a defensive re-check (every printed screw the builder accepts already engages its printed hole); fails_when=`validate(Kind::Screw, …)` stops judging the printed crest's engagement, so the pair check becomes the only guard while its comment says it cannot fire; why_new=no test tied the two checks together; seam=none; no_claim=does not cover the hole builder's bought-screw check
#[test]
fn every_printed_screw_the_builder_accepts_engages_its_printed_hole() {
    let mut accepted = 0;
    for d10 in 50..=300 {
        let d = f64::from(d10) / 10.0;
        for p100 in 25..=400 {
            let p = f64::from(p100) / 100.0;
            if validate(Kind::Screw, d, p, 20.0).is_ok() {
                accepted += 1;
                assert!(
                    validate_pair(d, p).is_ok(),
                    "M{d} x {p}: the builder accepts it, the pair check refuses it"
                );
            }
        }
    }
    assert!(
        accepted > 100,
        "the grid must cover accepted screws: {accepted}"
    );
}

fn compile_thread(expr: &str) -> datum_core::pipeline::CompileResult {
    datum_core::pipeline::compile(&format!(
        "fn main() {{ process fdm; emit t(); }}\nfn t() -> Solid {{ return {expr}; }}\n"
    ))
}

/// The design's shapes without their source spans (a longer call moves every span).
fn shapes_of(r: &datum_core::pipeline::CompileResult) -> Vec<String> {
    let design = r.design.as_ref().expect("a design");
    design
        .shapes
        .iter()
        .map(|s| format!("{:?} {:?}", s.kind, s.inputs))
        .collect()
}

// Value: protects=the optional 4th argument: absent and `0mm` record the same IR as before
// (every existing design byte-identical, the thread record's Debug without a clearance) and a
// clearance is recorded on the feature; fails_when=a zero clearance changes a number of the
// construction or the IR dump, or the clearance is dropped from the feature (mechanism / FEM
// would use the tested radii); why_new=the clearance argument is new; seam=eval → printed_thread
// (validate_with / build / ThreadFeature); no_claim=the kernel build (datum-occt tests).
#[test]
fn a_zero_clearance_records_the_tested_thread() {
    for (a, b) in [
        (
            "printed_thread(6mm, 1mm, 10mm)",
            "printed_thread(6mm, 1mm, 10mm, 0mm)",
        ),
        (
            "printed_thread_hole(12mm, 1.75mm, 9mm)",
            "printed_thread_hole(12mm, 1.75mm, 9mm, 0mm)",
        ),
    ] {
        let (ra, rb) = (compile_thread(a), compile_thread(b));
        assert!(ra.accepted() && rb.accepted(), "{:?}", rb.diagnostics);
        assert_eq!(shapes_of(&ra), shapes_of(&rb), "{b}");
        let t = &rb.design.as_ref().unwrap().threads[0];
        assert_eq!(t.clearance.to_bits(), 0.0f64.to_bits());
        assert!(!format!("{t:?}").contains("clearance"), "{t:?}");
    }
    let r = compile_thread("printed_thread(6mm, 1mm, 10mm, -0.05mm)");
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let t = &r.design.as_ref().unwrap().threads[0];
    assert!((t.clearance + 0.05).abs() < 1e-12);
    assert!(format!("{t:?}").contains("clearance: -0.05"), "{t:?}");
    assert_ne!(
        shapes_of(&r),
        shapes_of(&compile_thread("printed_thread(6mm, 1mm, 10mm)"))
    );
}

// Value: protects=the 4th argument is a Length, optional, and the last one; a clearance past
// the bound or one that does not engage is E0499 at check; fails_when=the signature takes a
// bare number or a 5th argument, or the evaluator ignores the bound; why_new=the clearance
// argument is new; seam=typeck builtin table → eval; no_claim=the message texts (unit tests).
#[test]
fn the_clearance_argument_is_checked() {
    for (expr, code) in [
        ("printed_thread(6mm, 1mm, 10mm, 0.05)", None),
        ("printed_thread(6mm, 1mm, 10mm, 0mm, 0mm)", None),
        ("printed_thread_hole(6mm, 1mm, 6mm, 0.3mm)", Some("E0499")),
        ("printed_thread(6mm, 1mm, 10mm, 0.05mm)", Some("E0499")),
    ] {
        let r = compile_thread(expr);
        assert!(!r.accepted(), "{expr} must be refused");
        if let Some(code) = code {
            assert!(
                r.diagnostics
                    .iter()
                    .any(|d| d.code.as_deref() == Some(code)),
                "{expr}: {:?}",
                r.diagnostics
            );
        }
    }
    for expr in [
        "printed_thread_hole(6mm, 1mm, 6mm, 0.1mm)",
        "printed_thread_hole(6mm, 1mm, 6mm, -0.1mm)",
        "printed_thread(6mm, 1mm, 10mm, -0.1mm)",
        "printed_thread(12mm, 1.75mm, 10mm, 0.1mm)",
    ] {
        let r = compile_thread(expr);
        assert!(r.accepted(), "{expr}: {:?}", r.diagnostics);
    }
}

// Value: protects=`screw(hole, thread)` judges the printed pair with BOTH clearances: each
// feature passed alone against the tested partner, but a looser hole leaves the tested
// printed M6 screw without engagement; fails_when=the pair check still calls the tested
// `validate_pair` (the comment above it called it unreachable); why_new=clearances made it
// reachable; seam=eval's screw connector → printed_thread::validate_pair_with;
// no_claim=the mechanism proofs of an accepted pair.
#[test]
fn a_screw_in_a_looser_hole_is_judged_as_a_pair() {
    let src = |hole_c: &str| {
        format!(
            "fn main() {{\n    process fdm;\n    let hole = move(rotate(printed_thread_hole(6mm, \
             1mm, 8mm{hole_c}), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);\n    let block = \
             cut(box(20mm, 20mm, 12mm), hole);\n    let thread = printed_thread(6mm, 1mm, \
             5mm);\n    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, \
             -4.2mm);\n    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, \
             datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);\n    screw(hole, thread);\n    \
             let demo = assembly(block, bolt);\n    emit demo;\n}}\n"
        )
    };
    let ok = datum_core::pipeline::compile(&src(""));
    assert!(
        !ok.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0499")),
        "{:?}",
        ok.diagnostics
    );
    let bad = datum_core::pipeline::compile(&src(", 0.05mm"));
    let d = bad
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some("E0499"))
        .unwrap_or_else(|| panic!("{:?}", bad.diagnostics));
    assert!(
        d.message.starts_with("`screw`:")
            && d.message.contains("clearance 0.05 mm")
            && d.labels.len() == 2,
        "{d:?}"
    );
}
