//! W3a — the modeling vocabulary through the LANGUAGE (front-end + stub lowering):
//! `sphere(d)`, the general `revolve(profile, angle[, axis_offset])`,
//! `point_path` / `closed_point_path` + `sweep`, the math builtins
//! `asin`/`acos`/`hypot`/`min`/`max`, and list comprehensions.
//!
//! Every negative case asserts the E-code AND that its span covers the offending call,
//! so `datum check` points the author at the right place. The kernel-only failures
//! (E0493 / E0495 / E0496) are exercised against real OCCT in
//! `crates/datum-occt/tests/w3a_language.rs`.

use datum_core::diag::Diagnostic;
use datum_core::geom::{lower, StubBackend};
use datum_core::ir::{Path, PointPathUp, ShapeKind};
use datum_core::{compile, CompileResult};

/// `fn main` emitting `part()`, with `body` as `part`'s body.
fn program(body: &str) -> String {
    format!("fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}")
}

fn accepted(body: &str) -> CompileResult {
    let src = program(body);
    let r = compile(&src);
    assert!(r.accepted(), "{body}\n{:#?}", r.diagnostics);
    r
}

/// The first error with `code`, after asserting the program is rejected with it and
/// that its span covers `needle` (a substring of the source).
fn rejected(body: &str, code: &str, needle: &str) -> Diagnostic {
    let src = program(body);
    let r = compile(&src);
    let d = r
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some(code))
        .cloned()
        .unwrap_or_else(|| panic!("{body}: expected {code}, got {:#?}", r.diagnostics));
    let at = src
        .find(needle)
        .unwrap_or_else(|| panic!("needle {needle:?} not in source"));
    assert!(
        d.span.start <= at && at + needle.len() <= d.span.end,
        "{code} span {:?} must cover {needle:?} at {at}..{} in\n{src}",
        d.span,
        at + needle.len()
    );
    d
}

fn lowered_ok(body: &str) {
    let r = accepted(body);
    let mut b = StubBackend::new();
    lower(r.design.as_ref().expect("design"), &mut b)
        .unwrap_or_else(|e| panic!("{body}: stub lowering failed: {e:#?}"));
}

// ---------------------------------------------------------------------------------------
// sphere
// ---------------------------------------------------------------------------------------

#[test]
fn sphere_records_its_diameter_and_lowers() {
    let r = accepted("return sphere(12.0mm);");
    let d = r.design.as_ref().unwrap();
    assert!(d
        .shapes
        .iter()
        .any(|s| matches!(&s.kind, ShapeKind::Sphere { diameter } if diameter.value == 12.0)));
    lowered_ok("return move(sphere(12.0mm), 0mm, 0mm, 6.0mm);");
}

#[test]
fn a_non_positive_sphere_diameter_is_e0492_at_the_call() {
    for d in ["0.0mm", "-3.0mm"] {
        rejected(
            &format!("return sphere({d});"),
            "E0492",
            &format!("sphere({d})"),
        );
    }
}

#[test]
fn sphere_needs_a_length() {
    rejected("return sphere(12deg);", "E0100", "12deg");
}

// ---------------------------------------------------------------------------------------
// revolve(profile, angle[, axis_offset])
// ---------------------------------------------------------------------------------------

#[test]
fn the_profile_revolve_records_profile_angle_and_offset() {
    let r = accepted(
        "let p: Profile = polygon_profile([(5.0mm, 0.0mm), (10.0mm, 0.0mm), (10.0mm, 4.0mm), (5.0mm, 4.0mm)]);\n\
         let a = revolve(p, 360deg);\n\
         let b = revolve(circle_profile(4.0mm), 180deg, 20.0mm);\n\
         return union(a, b);",
    );
    let kinds: Vec<_> = r
        .design
        .as_ref()
        .unwrap()
        .shapes
        .iter()
        .filter_map(|s| match &s.kind {
            ShapeKind::RevolveProfile {
                angle, axis_offset, ..
            } => Some((angle.value, axis_offset.value)),
            _ => None,
        })
        .collect();
    assert_eq!(
        kinds,
        vec![(std::f64::consts::TAU, 0.0), (std::f64::consts::PI, 20.0)]
    );
    lowered_ok("return revolve(circle_profile(4.0mm), 90deg, 20.0mm);");
}

#[test]
fn the_rectangular_revolve_is_unchanged() {
    let r = accepted("return revolve(20.0mm, 6.0mm, 360deg, datum_z());");
    assert!(r
        .design
        .as_ref()
        .unwrap()
        .shapes
        .iter()
        .any(|s| matches!(s.kind, ShapeKind::Revolve { .. })));
    // Its own arity message still names the 4-argument form.
    let d = rejected(
        "return revolve(20.0mm, 6.0mm, 360deg);",
        "E0100",
        "revolve(",
    );
    assert!(d.message.contains("takes 4 argument(s)"), "{}", d.message);
}

#[test]
fn a_profile_revolve_angle_out_of_range_is_e0428_at_the_call() {
    for a in ["0deg", "-10deg", "400deg"] {
        let d = rejected(
            &format!("return revolve(circle_profile(4.0mm), {a}, 10.0mm);"),
            "E0428",
            "revolve(",
        );
        assert!(d.message.contains("2π"), "{}", d.message);
    }
}

#[test]
fn profile_revolve_arguments_are_type_checked() {
    // An angle where a Length goes, and an arity outside 2..=3.
    rejected(
        "return revolve(circle_profile(4.0mm), 10.0mm);",
        "E0100",
        "10.0mm",
    );
    rejected(
        "return revolve(circle_profile(4.0mm), 90deg, 5deg);",
        "E0100",
        "5deg",
    );
    let d = rejected(
        "return revolve(circle_profile(4.0mm), 90deg, 1.0mm, 2.0mm);",
        "E0100",
        "revolve(",
    );
    assert!(
        d.message.contains("takes 2 or 3 argument(s)"),
        "{}",
        d.message
    );
}

// ---------------------------------------------------------------------------------------
// point_path / closed_point_path + sweep
// ---------------------------------------------------------------------------------------

const SQUARE: &str = "[(0.0mm, 0.0mm, 0.0mm), (40.0mm, 0.0mm, 0.0mm), (40.0mm, 40.0mm, 0.0mm), (0.0mm, 40.0mm, 0.0mm)]";

#[test]
fn a_closed_point_path_records_its_points_and_fixed_up() {
    let r = accepted(&format!(
        "return sweep(circle_profile(3.0mm), closed_point_path({SQUARE}, (0, 0, 1)));"
    ));
    let d = r.design.as_ref().unwrap();
    match &d.paths[..] {
        [Path::Points { points, closed, up }] => {
            assert_eq!(points.len(), 4);
            assert!(*closed);
            assert!(matches!(up, PointPathUp::Fixed((_, _, z)) if z.value == 1.0));
        }
        other => panic!("{other:?}"),
    }
    lowered_ok(&format!(
        "return sweep(circle_profile(3.0mm), closed_point_path({SQUARE}, (0, 0, 1)));"
    ));
}

#[test]
fn a_per_point_up_is_recorded_per_point() {
    let r = accepted(
        "let pts = [(0.0mm, 0.0mm, 0.0mm), (10.0mm, 0.0mm, 0.0mm), (20.0mm, 0.0mm, 5.0mm)];\n\
         let ups = [(0, 0, 1), (0, 0, 1), (-0.2, 0, 1)];\n\
         return sweep(rect_profile(4.0mm, 2.0mm), point_path(pts, ups));",
    );
    match &r.design.as_ref().unwrap().paths[..] {
        [Path::Points { closed, up, .. }] => {
            assert!(!*closed);
            assert!(matches!(up, PointPathUp::PerPoint(v) if v.len() == 3));
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn degenerate_point_paths_are_e0494_at_the_call() {
    let cases = [
        // one point
        ("point_path([(0.0mm, 0.0mm, 0.0mm)], (0, 0, 1))", "needs at least 2"),
        // a closed loop needs 3
        (
            "closed_point_path([(0.0mm, 0.0mm, 0.0mm), (1.0mm, 0.0mm, 0.0mm)], (0, 0, 1))",
            "needs at least 3",
        ),
        // a repeated point
        (
            "point_path([(0.0mm, 0.0mm, 0.0mm), (0.0mm, 0.0mm, 0.0mm), (1.0mm, 0.0mm, 0.0mm)], (0, 0, 1))",
            "coincide",
        ),
        // a closed loop repeating its first point at the end
        (
            "closed_point_path([(0.0mm, 0.0mm, 0.0mm), (9.0mm, 0.0mm, 0.0mm), (9.0mm, 9.0mm, 0.0mm), (0.0mm, 0.0mm, 0.0mm)], (0, 0, 1))",
            "coincide",
        ),
        // a collinear loop
        (
            "closed_point_path([(0.0mm, 0.0mm, 0.0mm), (1.0mm, 0.0mm, 0.0mm), (2.0mm, 0.0mm, 0.0mm)], (0, 0, 1))",
            "collinear",
        ),
        // a zero up
        (
            "point_path([(0.0mm, 0.0mm, 0.0mm), (1.0mm, 0.0mm, 0.0mm)], (0, 0, 0))",
            "non-zero direction",
        ),
        // one up per point, but the count is wrong
        (
            "point_path([(0.0mm, 0.0mm, 0.0mm), (1.0mm, 0.0mm, 0.0mm)], [(0, 0, 1)])",
            "one direction per point",
        ),
        // consecutive ups more than 90 degrees apart
        (
            "point_path([(0.0mm, 0.0mm, 0.0mm), (1.0mm, 0.0mm, 0.0mm)], [(0, 0, 1), (0, 0, -1)])",
            "more than 90",
        ),
    ];
    for (call, want) in cases {
        let body = format!("return sweep(circle_profile(1.0mm), {call});");
        let d = rejected(&body, "E0494", call);
        assert!(d.message.contains(want), "{call}: {}", d.message);
    }
}

#[test]
fn point_path_arguments_are_type_checked() {
    // 2D points, a dimensioned up, and an Angle-valued point.
    rejected(
        "return sweep(circle_profile(1.0mm), point_path([(0.0mm, 0.0mm), (1.0mm, 0.0mm)], (0, 0, 1)));",
        "E0100",
        "[(0.0mm, 0.0mm), (1.0mm, 0.0mm)]",
    );
    rejected(
        "return sweep(circle_profile(1.0mm), point_path([(0.0mm, 0.0mm, 0.0mm), (1.0mm, 0.0mm, 0.0mm)], (0mm, 0mm, 1mm)));",
        "E0100",
        "(0mm, 0mm, 1mm)",
    );
}

// ---------------------------------------------------------------------------------------
// math: asin / acos / hypot / min / max
// ---------------------------------------------------------------------------------------

/// The `box` x-extent of `return box(<expr>, 1mm, 1mm);` — a value routed into the IR.
fn box_x(expr: &str) -> f64 {
    let r = accepted(&format!("return box({expr}, 1.0mm, 1.0mm);"));
    match r
        .design
        .as_ref()
        .unwrap()
        .shapes
        .iter()
        .find_map(|s| match &s.kind {
            ShapeKind::Box { dx, .. } => Some(dx.value),
            _ => None,
        }) {
        Some(x) => x,
        None => panic!("no box"),
    }
}

#[test]
fn new_math_builtins_compute_with_units() {
    assert!((box_x("hypot(3.0mm, 4.0mm)") - 5.0).abs() < 1e-12);
    assert_eq!(box_x("min(3.0mm, 4.0mm)"), 3.0);
    assert_eq!(box_x("max(3.0mm, 4.0mm)"), 4.0);
    // asin/acos return an Angle: `10mm * sin(asin(0.5))` is 5mm.
    assert!((box_x("10.0mm * sin(asin(0.5))") - 5.0).abs() < 1e-12);
    assert!((box_x("10.0mm * cos(acos(3.0mm / 5.0mm))") - 6.0).abs() < 1e-12);
    // A Count and a ratio share the unit-less group.
    assert!((box_x("max(2, 1.0mm / 4.0mm) * 1.0mm") - 2.0).abs() < 1e-12);
}

#[test]
fn math_dimension_errors_are_e0100() {
    rejected(
        "return box(hypot(3.0mm, 4deg), 1.0mm, 1.0mm);",
        "E0100",
        "4deg",
    );
    rejected("return box(max(3.0mm, 7), 1.0mm, 1.0mm);", "E0100", "7");
    rejected(
        "return box(1.0mm * asin(2.5mm), 1.0mm, 1.0mm);",
        "E0100",
        "2.5mm",
    );
    // asin returns an Angle, which is not a Length.
    rejected("return box(asin(0.5), 1.0mm, 1.0mm);", "E0100", "asin(0.5)");
    let d = rejected(
        "return box(min(box(1.0mm, 1.0mm, 1.0mm), 2.0mm), 1.0mm, 1.0mm);",
        "E0100",
        "box(1.0mm, 1.0mm, 1.0mm)",
    );
    assert!(d.message.contains("expects a number"), "{}", d.message);
    let d = rejected(
        "return box(min(1.0mm), 1.0mm, 1.0mm);",
        "E0100",
        "min(1.0mm)",
    );
    assert!(d.message.contains("takes 2 argument(s)"), "{}", d.message);
}

#[test]
fn asin_acos_outside_the_unit_interval_is_e0485() {
    rejected(
        "let a = asin(1.5);\nreturn box(1.0mm, 1.0mm, 1.0mm);",
        "E0485",
        "asin(1.5)",
    );
    rejected(
        "let a = acos(-2);\nreturn box(1.0mm, 1.0mm, 1.0mm);",
        "E0485",
        "acos(-2)",
    );
}

#[test]
fn a_user_fn_may_not_shadow_the_new_builtins() {
    for name in [
        "sphere",
        "point_path",
        "closed_point_path",
        "hypot",
        "min",
        "max",
        "asin",
        "acos",
    ] {
        let src = format!(
            "fn {name}(x: Length) -> Length {{ return x; }}\nfn main() {{ process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }}"
        );
        let r = compile(&src);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("shadows the builtin")),
            "{name}: {:#?}",
            r.diagnostics
        );
    }
}
