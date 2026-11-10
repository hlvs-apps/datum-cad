//! `polygon_profile` / `offset_profile` / `fillet_profile` (and, below, `mirror` /
//! `intersect` / `cut_opt`) against the REAL OCCT kernel.
//!
//! Every assertion is a MEASURED quantity checked against a closed form (shoelace area,
//! the offset/fillet area formulas, the prismatoid volume) — never bytes, since OCCT
//! geometry is not bit-reproducible across platforms.

use datum_core::diag::Diagnostic;
use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;
use std::f64::consts::PI;

/// Compile `fn part() -> Solid { <body> }` (plus a `main` that emits it) and lower it
/// on a fresh OCCT backend. Panics if the source does not pass `datum check`.
fn build(body: &str) -> Result<(OcctBackend, Handle), Vec<Diagnostic>> {
    let src = format!(
        "fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}"
    );
    let result = compile(&src);
    assert!(result.accepted(), "{body}\n{:?}", result.diagnostics);
    let mut b = OcctBackend::new();
    let h = lower(result.design.as_ref().expect("design"), &mut b)?;
    Ok((b, h))
}

fn volume_of(body: &str) -> f64 {
    let (mut b, h) = build(body).unwrap_or_else(|e| panic!("{body}\n{e:?}"));
    b.volume(h).expect("volume")
}

fn lower_err(body: &str, code: &str) -> Diagnostic {
    let errs = match build(body) {
        Ok(_) => panic!("{body}: expected {code}, but it lowered"),
        Err(e) => e,
    };
    errs.iter()
        .find(|d| d.code.as_deref() == Some(code))
        .cloned()
        .unwrap_or_else(|| panic!("{body}: expected {code}, got {errs:?}"))
}

fn close(got: f64, want: f64, rel: f64, what: &str) {
    assert!(
        (got - want).abs() <= rel * want.abs(),
        "{what}: got {got}, want {want} (±{:.1e})",
        rel
    );
}

const L_SHAPE: &str =
    "[(0.0mm, 0.0mm), (20.0mm, 0.0mm), (20.0mm, 5.0mm), (5.0mm, 5.0mm), (5.0mm, 20.0mm), (0.0mm, 20.0mm)]";

#[test]
fn a_polygon_extrudes_to_its_shoelace_area_times_height_in_either_winding() {
    // L-shape: 20×5 + 5×15 = 175 mm², × 4 mm.
    let ccw = volume_of(&format!(
        "return extrude(polygon_profile({L_SHAPE}), 4.0mm, datum_z());"
    ));
    close(ccw, 700.0, 1e-9, "CCW L-shape prism");
    // The SAME outline authored clockwise is normalized: same positive volume.
    let cw = volume_of(
        "return extrude(polygon_profile([(0.0mm, 0.0mm), (0.0mm, 20.0mm), (5.0mm, 20.0mm), \
         (5.0mm, 5.0mm), (20.0mm, 5.0mm), (20.0mm, 0.0mm)]), 4.0mm, datum_z());",
    );
    close(cw, 700.0, 1e-9, "CW L-shape prism");
}

#[test]
fn offset_profile_grows_with_round_corners_and_shrinks_with_sharp_ones() {
    // A 10 mm square grown by d: 100 + 4·10·d + π·d² (round convex corners).
    let grown = volume_of(
        "return extrude(offset_profile(rect_profile(10.0mm, 10.0mm), 2.0mm), 1.0mm, datum_z());",
    );
    close(grown, 100.0 + 80.0 + PI * 4.0, 1e-6, "outward offset area");
    // Shrunk by 2: a 6 mm square (an inward offset keeps the corners sharp).
    let shrunk = volume_of(
        "return extrude(offset_profile(rect_profile(10.0mm, 10.0mm), -2.0mm), 1.0mm, datum_z());",
    );
    close(shrunk, 36.0, 1e-6, "inward offset area");
}

#[test]
fn an_inward_offset_that_collapses_the_outline_is_e0487() {
    let d = lower_err(
        "return extrude(offset_profile(rect_profile(10.0mm, 10.0mm), -6.0mm), 1.0mm, datum_z());",
        "E0487",
    );
    assert!(d.message.contains("offset_profile by -6mm"), "{}", d.message);
}

#[test]
fn fillet_profile_rounds_every_corner_or_the_listed_ones_exactly() {
    // Uniform r on a 10 mm square: 100 − (4 − π)·r².
    let r2 = volume_of(
        "return extrude(fillet_profile(rect_profile(10.0mm, 10.0mm), 2.0mm), 1.0mm, datum_z());",
    );
    close(r2, 100.0 - (4.0 - PI) * 4.0, 1e-6, "uniformly filleted square");
    // Per-corner on a 20×10 rect (CCW from the lower-left): r 2 and 3 on corners 0, 2.
    let per = volume_of(
        "return extrude(fillet_profile(rect_profile(20.0mm, 10.0mm), [2.0mm, 0.0mm, 3.0mm, 0.0mm]), \
         1.0mm, datum_z());",
    );
    close(per, 200.0 - (1.0 - PI / 4.0) * (4.0 + 9.0), 1e-6, "per-corner filleted rect");
    // A polygon's corners in AUTHORED order: round only the L's concave corner (3).
    let concave = volume_of(&format!(
        "return extrude(fillet_profile(polygon_profile({L_SHAPE}), \
         [0.0mm, 0.0mm, 0.0mm, 2.0mm, 0.0mm, 0.0mm]), 1.0mm, datum_z());"
    ));
    // A concave 90° round ADDS (1 − π/4)·r² of material.
    close(concave, 175.0 + (1.0 - PI / 4.0) * 4.0, 1e-6, "concave-corner fillet");
}

#[test]
fn a_fillet_radius_at_the_exact_fit_limit_builds_a_stadium() {
    // 20×10 with r = 5: the short edges are fully consumed — a stadium of area
    // 10·10 + π·5².
    let v = volume_of(
        "return extrude(fillet_profile(rect_profile(20.0mm, 10.0mm), 5.0mm), 1.0mm, datum_z());",
    );
    close(v, 100.0 + PI * 25.0, 1e-6, "stadium");
}

#[test]
fn a_kernel_decided_fillet_on_an_offset_rounds_only_sharp_vertices() {
    // The L grown by 1 mm: its 5 convex corners became tangent arcs, only the concave
    // corner stays sharp — a uniform fillet rounds exactly that one.
    let grown = volume_of(&format!(
        "return extrude(offset_profile(polygon_profile({L_SHAPE}), 1.0mm), 1.0mm, datum_z());"
    ));
    let rounded = volume_of(&format!(
        "return extrude(fillet_profile(offset_profile(polygon_profile({L_SHAPE}), 1.0mm), 1.0mm), \
         1.0mm, datum_z());"
    ));
    close(rounded - grown, (1.0 - PI / 4.0) * 1.0, 1e-6, "material added at the one concave corner");
    // A grown CONVEX outline has no sharp vertex left at all.
    let d = lower_err(
        "return extrude(fillet_profile(offset_profile(rect_profile(10.0mm, 10.0mm), 2.0mm), 1.0mm), \
         1.0mm, datum_z());",
        "E0488",
    );
    assert!(d.message.contains("no sharp corner"), "{}", d.message);
    // A kernel-decided radius that does not fit the shrunk 8 mm square is E0488 too.
    lower_err(
        "return extrude(fillet_profile(offset_profile(rect_profile(10.0mm, 10.0mm), -1.0mm), 5.0mm), \
         1.0mm, datum_z());",
        "E0488",
    );
}

#[test]
fn a_loft_between_two_same_count_polygons_is_the_frustum_volume() {
    // Square 20 → square 10 over 9 mm: h/3·(A1 + A2 + √(A1·A2)) = 3·(400 + 100 + 200).
    let v = volume_of(
        "let big = polygon_profile([(-10.0mm, -10.0mm), (10.0mm, -10.0mm), (10.0mm, 10.0mm), (-10.0mm, 10.0mm)]);\n\
         let small = polygon_profile([(-5.0mm, -5.0mm), (5.0mm, -5.0mm), (5.0mm, 5.0mm), (-5.0mm, 5.0mm)]);\n\
         return loft([big, small], 9.0mm, datum_z());",
    );
    close(v, 2100.0, 1e-6, "square frustum loft");
}

#[test]
fn a_filleted_polygon_sweeps_and_rebuilds_identically() {
    let body = "let s = fillet_profile(polygon_profile([(-3.0mm, -2.0mm), (3.0mm, -2.0mm), (0.0mm, 3.0mm)]), 0.5mm);\n\
                return sweep(s, arc_path(30.0mm, 90deg));";
    let a = volume_of(body);
    let b = volume_of(body);
    assert!(a > 0.0, "a swept rounded triangle has volume");
    assert_eq!(a.to_bits(), b.to_bits(), "the same source rebuilds the same solid");
}
