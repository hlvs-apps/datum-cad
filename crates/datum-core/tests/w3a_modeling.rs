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
    format!(
        "fn main() {{ process fdm; emit part(); }}\n\
         fn sum4(xs: [Length]) -> Length {{ return xs[0] + xs[1] + xs[2] + xs[3]; }}\n\
         fn part() -> Solid {{\n{body}\n}}"
    )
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
    // The span must cover SOME occurrence of `needle` (it may occur more than once).
    let hits: Vec<usize> = src.match_indices(needle).map(|(i, _)| i).collect();
    assert!(!hits.is_empty(), "needle {needle:?} not in source");
    assert!(
        hits.iter()
            .any(|&at| d.span.start <= at && at + needle.len() <= d.span.end),
        "{code} span {:?} must cover {needle:?} (at {hits:?}) in\n{src}",
        d.span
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

// ---------------------------------------------------------------------------------------
// list comprehensions
// ---------------------------------------------------------------------------------------

#[test]
fn a_range_comprehension_builds_its_list_in_order() {
    // Sum the comprehension's elements into the box x extent: 0 + 2 + 4 + 6 = 12mm.
    let x = box_x("sum4([i * 2.0mm for i in 0..4])");
    assert_eq!(x, 12.0);
}

#[test]
fn a_list_comprehension_maps_a_list_and_nests() {
    assert_eq!(
        box_x("sum4([d + 1.0mm for d in [1.0mm, 2.0mm, 3.0mm, 4.0mm]])"),
        14.0
    );
    // Nested: a list of lists, indexed.
    assert_eq!(
        box_x("[[i * 1.0mm + j * 10.0mm for i in 0..3] for j in 0..2][1][2]"),
        12.0
    );
    // The variable does not leak out of the comprehension.
    rejected(
        "let xs = [i for i in 0..3];\nreturn box(i * 1.0mm, 1.0mm, 1.0mm);",
        "E0100",
        "i",
    );
    // An empty range gives an empty list (typed by its element expression).
    let r = accepted(
        "let xs = [i * 1.0mm for i in 3..3];\nreturn box((len(xs) + 1) * 1.0mm, 1.0mm, 1.0mm);",
    );
    assert!(r.accepted());
}

#[test]
fn comprehension_iterables_and_elements_are_type_checked() {
    rejected(
        "let xs = [i for i in 0..2.5mm];\nreturn box(1.0mm, 1.0mm, 1.0mm);",
        "E0111",
        "2.5mm",
    );
    rejected(
        "let xs = [i for i in 3.0mm];\nreturn box(1.0mm, 1.0mm, 1.0mm);",
        "E0112",
        "3.0mm",
    );
    rejected(
        "let b = box(1.0mm, 1.0mm, 1.0mm);\nlet xs = [require(i >= 0) for i in 0..2];\nreturn b;",
        "E0114",
        "require(i >= 0)",
    );
}

#[test]
fn a_comprehension_past_the_length_cap_is_e0497_before_building_anything() {
    let d = rejected(
        "let xs = [i for i in 0..1000000000000];\nreturn box(1.0mm, 1.0mm, 1.0mm);",
        "E0497",
        "[i for i in 0..1000000000000]",
    );
    assert!(d.message.contains("at most 100000"), "{}", d.message);
    // A negative / fractional bound is the `for` loop's E0394.
    rejected(
        "let xs = [i for i in 0..(0 - 3)];\nreturn box(1.0mm, 1.0mm, 1.0mm);",
        "E0394",
        "0 - 3",
    );
}

#[test]
fn nested_comprehensions_that_outrun_the_fuel_are_e0300_not_a_hang() {
    let src = program(
        "let xs = [[j for j in 0..100000] for i in 0..100000];\nreturn box(1.0mm, 1.0mm, 1.0mm);",
    );
    let r = compile(&src);
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0300")),
        "{:#?}",
        r.diagnostics
    );
}

#[test]
fn more_points_than_the_cap_is_e0494() {
    let d = rejected(
        "return sweep(circle_profile(1.0mm), point_path([(i * 1.0mm, 0.0mm, 0.0mm) for i in 0..10001], (0, 0, 1)));",
        "E0494",
        "point_path(",
    );
    assert!(d.message.contains("at most 10000"), "{}", d.message);
}

#[test]
fn a_comprehension_builds_a_closed_point_path() {
    let r = accepted(
        "let n = 24;\n\
         let pts = [(30.0mm * cos(i * 360deg / n), 30.0mm * sin(i * 360deg / n), 0.0mm) for i in 0..n];\n\
         return sweep(circle_profile(4.0mm), closed_point_path(pts, (0, 0, 1)));",
    );
    match &r.design.as_ref().unwrap().paths[..] {
        [Path::Points { points, closed, .. }] => {
            assert_eq!(points.len(), 24);
            assert!(*closed);
            assert!((points[6].1.value - 30.0).abs() < 1e-9);
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn list_literals_still_parse_as_before() {
    // Trailing comma, single element, nested — unchanged by the comprehension grammar.
    assert_eq!(box_x("sum4([1.0mm, 2.0mm, 3.0mm, 4.0mm,])"), 10.0);
    assert_eq!(box_x("[[1.0mm], [2.0mm, 3.0mm]][1][1]"), 3.0);
    rejected(
        "let xs = [];\nreturn box(1.0mm, 1.0mm, 1.0mm);",
        "E0114",
        "[]",
    );
}

#[test]
fn outline_profile_rejects_bad_segments_and_sectors_at_check_time() {
    for profile in [
        "outline_profile([line_to((0mm,0mm))])",
        "outline_profile([line_to((0mm,0mm)),arc_through((1mm,0mm),(2mm,0mm))])",
        "outline_profile([line_to((0mm,0mm)),line_to((1mm,0mm)),line_to((0mm,1mm)),line_to((0mm,0mm))])",
        "outline_profile([[(0mm,0mm),(1mm,0mm),(0mm,1mm)]])",
        "outline_profile([line_to((0mm,0mm)),line_to((4mm,3mm)),line_to((0mm,4mm)),line_to((3mm,0mm))])",
        "sector_profile(4mm,3mm,10deg,30deg)",
        "sector_profile(2mm,3mm,30deg,10deg)",
        "sector_profile(2mm,3mm,0deg,360deg)",
    ] {
        rejected(&format!("return extrude({profile}, 5mm, datum_z());"), "E0486", profile);
    }
    rejected(
        "return extrude(outline_profile([line_to((0deg,0mm))]), 2mm, datum_z());",
        "E0100",
        "0deg",
    );
}

#[test]
fn polygon_circle_warning_is_advisory_and_follows_the_closing_edge() {
    for (points, expected) in [
        (
            "[(10mm*cos(i*15deg),10mm*sin(i*15deg)) for i in 0..24]",
            ["24 consecutive", "360.000deg", "circle_profile"],
        ),
        // Four consecutive points on the r=5 arc in clockwise order, split
        // across the seam. The origin closes the sector.
        (
            "[(4mm,3mm),(5mm,0mm),(0mm,0mm),(0mm,5mm),(3mm,4mm)]",
            ["4 consecutive", "90.000deg", "arc_through"],
        ),
    ] {
        let body =
            format!("return loft([polygon_profile({points}) for j in 0..3], 10mm, datum_z());");
        let result = accepted(&body);
        let warnings: Vec<_> = result
            .diagnostics
            .iter()
            .filter(|d| d.code.as_deref() == Some("W0486"))
            .collect();
        assert_eq!(warnings.len(), 1, "{:?}", result.diagnostics);
        let warning = warnings[0];
        assert_eq!(
            &program(&body)[warning.span.start..warning.span.end],
            format!("polygon_profile({points})")
        );
        for text in expected {
            assert!(warning.message.contains(text), "{}", warning.message);
        }
    }
}

#[test]
fn polygon_circle_warning_spares_ordinary_polygons_and_real_curves() {
    for profile in [
        "polygon_profile([(0mm,0mm),(20mm,0mm),(20mm,10mm),(0mm,10mm)])",
        "polygon_profile([(10mm*cos(i*60deg),10mm*sin(i*60deg)) for i in 0..6])",
        "polygon_profile([(4mm,3mm),(5mm,0mm),(0mm,0mm),(0mm,5mm),(3mm,4.01mm)])",
        "spline_profile([(10mm*cos(i*15deg),10mm*sin(i*15deg)) for i in 0..24])",
        "outline_profile([arc_through((0mm,5mm),(-5mm,0mm)),arc_through((0mm,-5mm),(5mm,0mm))])",
    ] {
        let result = accepted(&format!("return extrude({profile}, 5mm, datum_z());"));
        assert!(
            !result
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("W0486")),
            "{profile}"
        );
    }
}

#[test]
fn existing_profile_helpers_keep_their_meaning() {
    for name in [
        "line_to",
        "arc_through",
        "outline_profile",
        "sector_profile",
    ] {
        let r = compile(&format!(
            "fn {name}(d: Length) -> Profile {{ return circle_profile(d); }}
             fn main() {{ emit extrude({name}(10mm), 2mm, datum_z()); }}"
        ));
        assert!(r.accepted(), "{name}: {:?}", r.diagnostics);
        assert!(matches!(
            r.design.unwrap().profiles.as_slice(),
            [datum_core::ir::Profile::Circle { .. }]
        ));
    }
}
