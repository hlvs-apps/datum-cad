//! W3a — the modeling vocabulary THROUGH THE LANGUAGE against the real OCCT kernel:
//! datum source with `sphere`, the general `revolve(profile, angle[, axis_offset])` and
//! `sweep(profile, point_path / closed_point_path(...))` (points built by list
//! comprehensions), compiled by `datum_core::pipeline::compile` and lowered on a fresh
//! `OcctBackend`. Every geometric assertion is a MEASURED volume / extent checked against
//! a closed form (sphere volume, Pappus) — and every kernel-only degenerate input
//! (E0493 / E0495 / E0496) is a localized E-code whose span covers the offending call.

use datum_core::diag::Diagnostic;
use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;
use std::f64::consts::{PI, TAU};

/// Compile `fn part() -> Solid { <body> }` (plus a `main` that emits it) and lower it
/// on a fresh OCCT backend. Panics if the source does not pass `datum check`.
fn build(body: &str) -> (String, Result<(OcctBackend, Handle), Vec<Diagnostic>>) {
    let src =
        format!("fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}");
    let result = compile(&src);
    assert!(result.accepted(), "{body}\n{:#?}", result.diagnostics);
    let mut b = OcctBackend::new();
    let h = lower(result.design.as_ref().expect("design"), &mut b).map(|h| (b, h));
    (src, h)
}

fn built(body: &str) -> (OcctBackend, Handle) {
    let (_, r) = build(body);
    r.unwrap_or_else(|e| panic!("{body}\n{e:#?}"))
}

fn volume_of(body: &str) -> f64 {
    let (mut b, h) = built(body);
    b.volume(h).expect("volume")
}

/// The lowering error with `code`, asserting its span covers `needle` in the source.
fn lower_err(body: &str, code: &str, needle: &str) -> Diagnostic {
    let (src, r) = build(body);
    let errs = match r {
        Ok(_) => panic!("{body}: expected {code}, but it lowered"),
        Err(e) => e,
    };
    let d = errs
        .iter()
        .find(|d| d.code.as_deref() == Some(code))
        .cloned()
        .unwrap_or_else(|| panic!("{body}: expected {code}, got {errs:#?}"));
    let at = src.find(needle).expect("needle in source");
    assert!(
        d.span.start <= at && at + needle.len() <= d.span.end,
        "{code} span {:?} must cover {needle:?} at {at}",
        d.span
    );
    d
}

fn close(got: f64, want: f64, rel: f64, what: &str) {
    assert!(
        (got - want).abs() <= rel * want.abs(),
        "{what}: got {got}, want {want} (±{rel:.1e})"
    );
}

/// The area of `circle_profile(d)` as datum discretizes it (a regular polygon of
/// `datum_core::geom::PROFILE_ARC_SEGMENTS` sides inscribed in the circle).
fn circle_profile_area(d: f64) -> f64 {
    let n = datum_core::geom::PROFILE_ARC_SEGMENTS as f64;
    let r = d / 2.0;
    0.5 * n * r * r * (TAU / n).sin()
}

// ---------------------------------------------------------------------------------------
// sphere
// ---------------------------------------------------------------------------------------

#[test]
fn a_sphere_has_the_analytic_volume_and_sits_on_its_centre() {
    let (mut b, h) = built("return sphere(12.0mm);");
    close(
        b.volume(h).unwrap(),
        PI * 12f64.powi(3) / 6.0,
        1e-6,
        "sphere volume",
    );
    let bb = b.measure_bbox_tight(h).unwrap();
    for k in 0..3 {
        close(bb.min[k], -6.0, 1e-6, "sphere min");
        close(bb.max[k], 6.0, 1e-6, "sphere max");
    }
    // A moved ball cut out of a block removes exactly the ball (a ball socket).
    let v = volume_of(
        "return cut(box(20.0mm, 20.0mm, 20.0mm), move(sphere(10.0mm), 10.0mm, 10.0mm, 10.0mm));",
    );
    close(v, 8000.0 - PI * 1000.0 / 6.0, 1e-6, "block minus ball");
}

// ---------------------------------------------------------------------------------------
// revolve(profile, angle[, axis_offset])
// ---------------------------------------------------------------------------------------

#[test]
fn a_profile_revolve_obeys_pappus_and_matches_the_rectangular_revolve() {
    // A 5..10 mm x 0..4 mm ring section: full turn = π (R² − r²) h.
    let ring =
        "polygon_profile([(5.0mm, 0.0mm), (10.0mm, 0.0mm), (10.0mm, 4.0mm), (5.0mm, 4.0mm)])";
    close(
        volume_of(&format!("return revolve({ring}, 360deg);")),
        PI * (100.0 - 25.0) * 4.0,
        1e-6,
        "annulus",
    );
    // A quarter turn is a quarter of it.
    close(
        volume_of(&format!("return revolve({ring}, 90deg);")),
        PI * (100.0 - 25.0) * 4.0 / 4.0,
        1e-6,
        "quarter annulus",
    );
    // The rectangle on the axis equals the legacy `revolve(w, h, a, axis)`.
    let legacy = volume_of("return revolve(20.0mm, 6.0mm, 360deg, datum_z());");
    let general = volume_of(
        "return revolve(polygon_profile([(0.0mm, 0.0mm), (20.0mm, 0.0mm), (20.0mm, 6.0mm), (0.0mm, 6.0mm)]), 360deg);",
    );
    close(general, legacy, 1e-9, "general vs legacy revolve");
    close(legacy, PI * 400.0 * 6.0, 1e-6, "legacy disc");
}

#[test]
fn an_offset_circle_revolves_into_a_torus_with_its_axis_on_z() {
    // circle_profile(8mm) at axis_offset 20mm: V = 2π R A (A = the discretized circle).
    let (mut b, h) = built("return revolve(circle_profile(8.0mm), 360deg, 20.0mm);");
    close(
        b.volume(h).unwrap(),
        TAU * 20.0 * circle_profile_area(8.0),
        1e-6,
        "torus (Pappus)",
    );
    // Re-seated with the revolve axis on +Z: the torus lies around the origin in z∈[-4, 4].
    let bb = b.measure_bbox_tight(h).unwrap();
    close(bb.max[2], 4.0, 1e-3, "torus top");
    close(bb.min[2], -4.0, 1e-3, "torus bottom");
    close(bb.max[0], 24.0, 1e-3, "torus outer radius");
}

#[test]
fn a_profile_crossing_its_axis_is_e0493_at_the_revolve() {
    // rect_profile is centred on its origin, so it straddles the default axis.
    let d = lower_err(
        "return revolve(rect_profile(10.0mm, 4.0mm), 360deg);",
        "E0493",
        "revolve(rect_profile(10.0mm, 4.0mm), 360deg)",
    );
    assert!(
        d.message.contains("crosses the revolve axis"),
        "{}",
        d.message
    );
    assert!(
        d.message.contains("axis_offset"),
        "a fix hint: {}",
        d.message
    );
    // An axis_offset smaller than the half-width still crosses.
    lower_err(
        "return revolve(circle_profile(8.0mm), 360deg, 3.0mm);",
        "E0493",
        "revolve(circle_profile(8.0mm), 360deg, 3.0mm)",
    );
    // Touching the axis is fine (offset = half-width): a solid disc-like body.
    let v = volume_of("return revolve(rect_profile(10.0mm, 4.0mm), 360deg, 5.0mm);");
    close(v, PI * 100.0 * 4.0, 1e-6, "rect touching the axis");
}

// ---------------------------------------------------------------------------------------
// sweep(profile, point_path / closed_point_path)
// ---------------------------------------------------------------------------------------

#[test]
fn a_tube_along_a_closed_point_path_has_pappus_volume() {
    // A 48-point circle of radius 30 built by a comprehension; a Ø4 section on the spine.
    let (mut b, h) = built(
        "let n = 48;\n\
         let pts = [(30.0mm * cos(i * 360deg / n), 30.0mm * sin(i * 360deg / n), 0.0mm) for i in 0..n];\n\
         return sweep(circle_profile(4.0mm), closed_point_path(pts, (0, 0, 1)));",
    );
    close(
        b.volume(h).unwrap(),
        circle_profile_area(4.0) * TAU * 30.0,
        1e-3,
        "closed tube",
    );
    let bb = b.measure_bbox_tight(h).unwrap();
    close(bb.max[2], 2.0, 1e-3, "tube top");
    close(bb.min[2], -2.0, 1e-3, "tube bottom");
}

#[test]
fn a_straight_open_point_path_is_a_prism_and_keeps_the_profile_upright() {
    // A 4x3 rect swept 50 mm along +X with up +Z: the rect's local +Y is +Z.
    let (mut b, h) = built(
        "return sweep(rect_profile(4.0mm, 3.0mm), point_path([(0.0mm, 0.0mm, 0.0mm), (25.0mm, 0.0mm, 0.0mm), (50.0mm, 0.0mm, 0.0mm)], (0, 0, 1)));",
    );
    close(b.volume(h).unwrap(), 12.0 * 50.0, 1e-6, "prism");
    let bb = b.measure_bbox_tight(h).unwrap();
    close(bb.max[2] - bb.min[2], 3.0, 1e-6, "height along up");
    close(bb.max[1] - bb.min[1], 4.0, 1e-6, "width across");
}

/// The tower climb of the conveyor: flat along +X, a quarter bend up, then vertical —
/// points AND per-point `up` built by comprehensions.
const TOWER: &str = "\
    let flat = [(i * 5.0mm, 0.0mm, 0.0mm) for i in 0..8];\n\
    let bend = [(40.0mm + 30.0mm * sin(k * 90deg / 24), 0.0mm, 30.0mm - 30.0mm * cos(k * 90deg / 24)) for k in 0..25];\n\
    let up_run = [(70.0mm, 0.0mm, 30.0mm + j * 5.0mm) for j in 1..9];\n\
    let ups_flat = [(0, 0, 1) for i in 0..8];\n\
    let ups_bend = [(0 - sin(k * 90deg / 24), 0, cos(k * 90deg / 24)) for k in 0..25];\n\
    let ups_run = [(-1, 0, 0) for j in 1..9];\n";

fn tower_join(a: &str, b: &str, c: &str) -> String {
    // No list concatenation in the language: index the three parts into one list.
    format!(
        "[{a}[0], {a}[1], {a}[2], {a}[3], {a}[4], {a}[5], {a}[6], {a}[7], \
         {}, \
         {c}[0], {c}[1], {c}[2], {c}[3], {c}[4], {c}[5], {c}[6], {c}[7]]",
        (0..25)
            .map(|k| format!("{b}[{k}]"))
            .collect::<Vec<_>>()
            .join(", ")
    )
}

#[test]
fn a_per_point_up_carries_the_profile_up_a_vertical_tower() {
    let pts = tower_join("flat", "bend", "up_run");
    let ups = tower_join("ups_flat", "ups_bend", "ups_run");
    // Fixed +Z cannot frame the vertical run: E0495 at the sweep.
    let d = lower_err(
        &format!(
            "{TOWER}return sweep(polygon_profile([(-2.0mm, 0.0mm), (2.0mm, 0.0mm), (2.0mm, 3.0mm), (-2.0mm, 3.0mm)]), point_path({pts}, (0, 0, 1)));"
        ),
        "E0495",
        "sweep(",
    );
    assert!(d.message.contains("runs parallel to `up`"), "{}", d.message);
    assert!(d.message.contains("PER POINT"), "a fix hint: {}", d.message);
    // One `up` per point turning with the climb sweeps it (Pappus: section centroid
    // 1.5 mm toward `up`, i.e. inside the bend).
    let (mut b, h) = built(&format!(
        "{TOWER}return sweep(polygon_profile([(-2.0mm, 0.0mm), (2.0mm, 0.0mm), (2.0mm, 3.0mm), (-2.0mm, 3.0mm)]), point_path({pts}, {ups}));"
    ));
    let want = 12.0 * 80.0 + 12.0 * (30.0 - 1.5) * PI / 2.0;
    close(b.volume(h).unwrap(), want, 2e-3, "tower volume (Pappus)");
}

#[test]
fn a_bend_tighter_than_the_profile_is_e0496() {
    let d = lower_err(
        "let pts = [(5.0mm * cos(i * 7.5deg), 5.0mm * sin(i * 7.5deg), 0.0mm) for i in 0..48];\n\
         return sweep(circle_profile(12.0mm), closed_point_path(pts, (0, 0, 1)));",
        "E0496",
        "sweep(",
    );
    assert!(d.message.contains("folds on itself"), "{}", d.message);
}

#[test]
fn a_path_crossing_itself_is_e0496() {
    // A figure-eight (lemniscate of Gerono) crosses itself at the origin.
    let d = lower_err(
        "let pts = [(20.0mm * cos(i * 3.75deg), 10.0mm * sin(i * 7.5deg), 0.0mm) for i in 0..96];\n\
         return sweep(circle_profile(3.0mm), closed_point_path(pts, (0, 0, 1)));",
        "E0496",
        "sweep(",
    );
    assert!(d.message.contains("intersects itself"), "{}", d.message);
}

#[test]
fn point_path_sweeps_are_deterministic_through_the_language() {
    let body = "let pts = [(30.0mm * cos(i * 15deg), 20.0mm * sin(i * 15deg), 2.0mm * sin(i * 30deg)) for i in 0..24];\n\
                return sweep(rounded_rect_profile(6.0mm, 3.0mm, 1.0mm), closed_point_path(pts, (0, 0, 1)));";
    let v1 = volume_of(body);
    let v2 = volume_of(body);
    assert_eq!(v1.to_bits(), v2.to_bits(), "same source, same volume bits");
}
