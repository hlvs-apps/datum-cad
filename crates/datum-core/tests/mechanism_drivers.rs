//! Conflicting mechanism drivers (kernel-free): a loop-closing joint whose pose `at` its
//! loop does not let it reach is a localized `E0776`, never a silent build at a pose that
//! violates one driver.

use datum_core::pipeline::compile;

/// An arm on a base turning on TWO coaxial pivots at different heights of one axle (a lower
/// and an upper bearing), both ranged 0°..90°; `AT_LO` / `AT_HI` are their poses.
const TWO_PIVOTS: &str = r#"
struct Pin { d: Length }
fn main() {
    process fdm;
    let axle = cylinder(6mm, 12mm, datum_z());
    let base = fuse(move(box(30mm, 30mm, 3mm), -15mm, -15mm, -3mm), axle);
    let pin_lo = cylinder(6mm, 4mm, datum_z());
    let pin_hi = move(cylinder(6mm, 4mm, datum_z()), 0mm, 0mm, 6mm);
    let arm = cut(move(box(30mm, 10mm, 10mm), -5mm, -5mm, 0mm), move(cylinder(6.4mm, 12mm, datum_z()), 0mm, 0mm, -1mm));
    let bore_lo = cylinder(6.4mm, 4mm, datum_z());
    let bore_hi = move(cylinder(6.4mm, 4mm, datum_z()), 0mm, 0mm, 6mm);
    pivot(provide(base.pin_lo, Pin { d: 6mm }, pin_lo), provide(arm.bore_lo, Pin { d: 6.4mm }, bore_lo), 0deg, 90deg, AT_LO);
    pivot(provide(base.pin_hi, Pin { d: 6mm }, pin_hi), provide(arm.bore_hi, Pin { d: 6.4mm }, bore_hi), 0deg, 90deg, AT_HI);
    let demo = assembly(base, arm);
    emit demo;
}
"#;

fn two_pivots(lo: &str, hi: &str) -> String {
    TWO_PIVOTS.replace("AT_LO", lo).replace("AT_HI", hi)
}

fn errors(src: &str) -> Vec<datum_core::diag::Diagnostic> {
    compile(src)
        .diagnostics
        .into_iter()
        .filter(|d| d.severity == datum_core::diag::Severity::Error)
        .collect()
}

// Value: protects=two drivers of one loop that disagree are an error naming both joints; fails_when=a loop-closing pivot's `at` is not compared with the pose its loop gives it (the closure residual measures only offset and tilt, the solver's convergence is discarded), so the check passes and the build turns the arm to 0° against the 45° driver; why_new=every loop test closed or opened in position, none conflicted only in a driven coordinate; seam=none; no_claim=does not cover a driver conflict across a loop of several bodies (the message's naming there)
#[test]
fn two_coaxial_pivots_with_conflicting_poses_are_e0776() {
    // Agreeing poses: one axis, one turn — accepted.
    let agree = errors(&two_pivots("30deg", "30deg"));
    assert!(agree.is_empty(), "{agree:?}");
    let conflict = errors(&two_pivots("0deg", "45deg"));
    let e = conflict
        .iter()
        .find(|d| d.code.as_deref() == Some("E0776"))
        .unwrap_or_else(|| panic!("the conflicting drivers must be E0776: {conflict:?}"));
    // The second pivot (the loop-closing one) is the error; the first, which placed the
    // arm, is named and labelled.
    assert!(
        e.message.contains("`pin_hi` / `bore_hi`")
            && e.message.contains("`pin_lo` / `bore_lo` (`at` 0.000°)"),
        "both pivots are named: {}",
        e.message
    );
    assert!(
        e.message.contains("`at` 45.000°") && e.message.contains("only with it at 0.000°"),
        "{}",
        e.message
    );
    let src = two_pivots("0deg", "45deg");
    let hi = src
        .find("pivot(provide(base.pin_hi")
        .expect("the second pivot");
    let lo = src
        .find("pivot(provide(base.pin_lo")
        .expect("the first pivot");
    assert!(
        e.span.start >= hi,
        "the error sits on the second pivot: {:?}",
        e.span
    );
    assert_eq!(e.labels.len(), 1, "{:?}", e.labels);
    assert!(
        e.labels[0].span.start >= lo && e.labels[0].span.start < hi,
        "{:?}",
        e.labels
    );
}
