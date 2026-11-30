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

// ---- mirror ------------------------------------------------------------------------

#[test]
fn mirror_reflects_the_bounding_box_and_keeps_a_valid_positive_volume() {
    let (mut b, h) = build(
        "return mirror(move(box(10.0mm, 4.0mm, 2.0mm), 5.0mm, 1.0mm, 0.0mm), 1.0, 0.0, 0.0);",
    )
    .expect("mirror lowers");
    close(b.volume(h).expect("volume"), 80.0, 1e-9, "mirrored volume");
    let bb = b.measure_bbox(h).expect("bbox");
    for (got, want) in [(bb.min[0], -15.0), (bb.max[0], -5.0), (bb.min[1], 1.0), (bb.max[1], 5.0)] {
        assert!((got - want).abs() < 1e-6, "mirrored bbox {bb:?}");
    }
}

#[test]
fn a_mirrored_part_is_a_proper_boolean_operand() {
    // An inside-out reflection would ADD material when used as a cut tool; a proper
    // one removes exactly its own (asymmetric L-shaped) volume.
    let v = volume_of(&format!(
        "let l = move(extrude(polygon_profile({L_SHAPE}), 4.0mm, datum_z()), 2.0mm, 2.0mm, 0.0mm);\n\
         let block = move(box(30.0mm, 30.0mm, 4.0mm), -30.0mm, 0.0mm, 0.0mm);\n\
         return cut(block, mirror(l, 1.0, 0.0, 0.0));"
    ));
    close(v, 30.0 * 30.0 * 4.0 - 700.0, 1e-9, "block minus the mirrored L");
}

// ---- intersect ---------------------------------------------------------------------

#[test]
fn intersect_keeps_only_the_common_volume() {
    let v = volume_of(
        "return intersect(box(10.0mm, 10.0mm, 10.0mm), \
         move(box(10.0mm, 10.0mm, 10.0mm), 5.0mm, 5.0mm, 5.0mm));",
    );
    close(v, 125.0, 1e-9, "overlap cube");
    // A cylinder clipped by a slab: π·5²·4.
    let v = volume_of(
        "return intersect(cylinder(10.0mm, 20.0mm, datum_z()), \
         move(box(20.0mm, 20.0mm, 4.0mm), -10.0mm, -10.0mm, 3.0mm));",
    );
    close(v, PI * 25.0 * 4.0, 1e-6, "clipped cylinder");
}

#[test]
fn intersect_of_disjoint_or_touching_solids_is_e0490() {
    for tool in [
        "move(box(5.0mm, 5.0mm, 5.0mm), 20.0mm, 0.0mm, 0.0mm)",
        "move(box(5.0mm, 5.0mm, 5.0mm), 10.0mm, 0.0mm, 0.0mm)",
    ] {
        let d = lower_err(
            &format!("return intersect(box(10.0mm, 10.0mm, 10.0mm), {tool});"),
            "E0490",
        );
        assert!(d.message.contains("do not overlap"), "{}", d.message);
    }
}

#[test]
fn intersect_with_a_multi_body_union_keeps_each_bodys_overlap() {
    // A union is a separable COMPOUND of two disjoint boxes; intersecting it with a slab
    // must keep BOTH overlaps (never silently one, never none).
    let v = volume_of(
        "let pair = union(box(10.0mm, 10.0mm, 10.0mm), \
         move(box(10.0mm, 10.0mm, 10.0mm), 20.0mm, 0.0mm, 0.0mm));\n\
         return intersect(pair, move(box(40.0mm, 10.0mm, 2.0mm), -5.0mm, 0.0mm, 4.0mm));",
    );
    close(v, 2.0 * 10.0 * 10.0 * 2.0, 1e-9, "both bodies' slab overlaps");
}

// ---- cut_opt -----------------------------------------------------------------------

/// Lower the EMITTED deliverable with warnings (what `build -o` does).
fn build_with_warnings(body: &str) -> (f64, Vec<Diagnostic>, String) {
    let src = format!(
        "fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}"
    );
    let result = compile(&src);
    assert!(result.accepted(), "{body}\n{:?}", result.diagnostics);
    let root = result.emits[0].shape.expect("a made solid");
    let mut b = OcctBackend::new();
    let lowered = datum_core::geom::lower_shape_to_with_warnings(
        result.design.as_ref().expect("design"),
        &mut b,
        root,
    )
    .unwrap_or_else(|e| panic!("{body}\n{e:?}"));
    let v = b.volume(lowered.handle).expect("volume");
    (v, lowered.warnings, src)
}

#[test]
fn cut_opt_whose_tool_misses_returns_the_base_with_a_w0491_warning() {
    let (v, warnings, src) = build_with_warnings(
        "let base = box(10.0mm, 10.0mm, 10.0mm);\n\
         return cut_opt(base, move(box(5.0mm, 5.0mm, 5.0mm), 100.0mm, 0.0mm, 0.0mm));",
    );
    close(v, 1000.0, 1e-12, "the untouched base");
    assert_eq!(warnings.len(), 1, "{warnings:?}");
    let w = &warnings[0];
    assert_eq!(w.code.as_deref(), Some("W0491"));
    assert_eq!(w.severity, datum_core::Severity::Warning);
    // The caret points at the `cut_opt(...)` call.
    assert!(src[w.span.start..w.span.end].starts_with("cut_opt("), "span {:?}", w.span);
    // A tool that merely TOUCHES the base face-to-face also removes nothing: W0491.
    let (v, warnings, _) = build_with_warnings(
        "return cut_opt(box(10.0mm, 10.0mm, 10.0mm), move(box(5.0mm, 5.0mm, 5.0mm), 10.0mm, 0.0mm, 0.0mm));",
    );
    close(v, 1000.0, 1e-12, "a touching tool removes nothing");
    assert_eq!(warnings.len(), 1);
}

#[test]
fn cut_opt_that_reaches_the_base_is_exactly_cut() {
    let body = |op: &str| {
        format!(
            "return {op}(box(10.0mm, 10.0mm, 10.0mm), move(box(4.0mm, 4.0mm, 20.0mm), 3.0mm, 3.0mm, -5.0mm));"
        )
    };
    let (v_opt, warnings, _) = build_with_warnings(&body("cut_opt"));
    let v_cut = volume_of(&body("cut"));
    close(v_opt, 1000.0 - 160.0, 1e-9, "cut_opt through-hole");
    assert_eq!(v_opt.to_bits(), v_cut.to_bits(), "cut_opt == cut when the tool reaches");
    assert!(warnings.is_empty(), "{warnings:?}");
    // A union base: each body is cut where the tool reaches it.
    let (v, warnings, _) = build_with_warnings(
        "let pair = union(box(10.0mm, 10.0mm, 10.0mm), move(box(10.0mm, 10.0mm, 10.0mm), 20.0mm, 0.0mm, 0.0mm));\n\
         return cut_opt(pair, move(box(4.0mm, 4.0mm, 20.0mm), 3.0mm, 3.0mm, -5.0mm));",
    );
    close(v, 2000.0 - 160.0, 1e-9, "a union base is cut where the tool reaches");
    assert!(warnings.is_empty(), "{warnings:?}");
}

#[test]
fn cut_opt_keeps_a_small_cut_in_a_large_block() {
    // 0.5 mm³ removed from a 10⁶ mm³ block: below the body-relative no-op floor
    // (1e-6·V = 1 mm³), but a real cut — never the uncut base plus a false W0491.
    let (v, warnings, _) = build_with_warnings(
        "return cut_opt(box(100.0mm, 100.0mm, 100.0mm), \
         move(box(1.0mm, 1.0mm, 1.0mm), 10.0mm, 10.0mm, 99.5mm));",
    );
    close(v, 1.0e6 - 0.5, 1e-12, "the block minus the 0.5 mm³ notch");
    assert!(v < 1.0e6, "the notch was removed: {v}");
    assert!(warnings.is_empty(), "{warnings:?}");
}

#[test]
fn cut_opt_that_swallows_the_base_is_still_e0467() {
    let d = lower_err(
        "return cut_opt(box(5.0mm, 5.0mm, 5.0mm), move(box(20.0mm, 20.0mm, 20.0mm), -5.0mm, -5.0mm, -5.0mm));",
        "E0467",
    );
    assert!(d.message.contains("cut_opt removed all material"), "{}", d.message);
}

/// A builder OUTLINE (how the joint builders draw their fillets and rounds) is EXACT: each
/// arc is one true circle edge, so a revolved circle is a TORUS of Pappus volume 2π²Rr², a
/// half circle revolved about its diameter a SPHERE, an extruded rounded slot true
/// CYLINDERS — never a polygon (a revolved polygon is a band of cones). `circle_profile`
/// builds this very two-arc circle (below).
#[test]
fn a_builder_outline_revolves_and_extrudes_into_exact_tori_spheres_and_cylinders() {
    use datum_core::geom::{OutlinePoint, ProfileAxis};
    use datum_occt::SurfaceType;
    let pt = |x: f64, y: f64, t: Option<(f64, f64)>| OutlinePoint {
        at: (x, y),
        arc_through: t,
    };
    let mut b = OcctBackend::new();
    // A circle (two arcs) of r 1.5 centred 6 from the axis.
    let (big, r) = (6.0, 1.5);
    let face = b
        .profile_outline(&[
            pt(big + r, 0.0, Some((big, r))),
            pt(big - r, 0.0, Some((big, -r))),
        ])
        .expect("circle face");
    let torus = b
        .revolve_profile(face, ProfileAxis::Y, std::f64::consts::TAU)
        .expect("torus");
    close(b.volume(torus).unwrap(), 2.0 * PI * PI * big * r * r, 1e-9, "torus");
    let kinds = b.face_surface_types(torus).unwrap();
    assert!(
        !kinds.is_empty() && kinds.iter().all(|&k| k == SurfaceType::Torus),
        "{kinds:?}"
    );
    // A half disc on the axis: a sphere.
    let face = b
        .profile_outline(&[pt(0.0, -4.0, Some((4.0, 0.0))), pt(0.0, 4.0, None)])
        .expect("half disc");
    let ball = b
        .revolve_profile(face, ProfileAxis::Y, std::f64::consts::TAU)
        .expect("sphere");
    close(b.volume(ball).unwrap(), 4.0 / 3.0 * PI * 64.0, 1e-9, "sphere");
    assert_eq!(b.face_surface_types(ball).unwrap(), vec![SurfaceType::Sphere]);
    // A rounded slot 2a + 2r long, 2r wide, extruded 3: area 4ar + πr², two cylinders.
    let (a, r) = (5.0, 2.0);
    let face = b
        .profile_outline(&[
            pt(-a, -r, None),
            pt(a, -r, Some((a + r, 0.0))),
            pt(a, r, None),
            pt(-a, r, Some((-a - r, 0.0))),
        ])
        .expect("slot");
    let slot = b.extrude(face, 3.0).expect("prism");
    close(b.volume(slot).unwrap(), 3.0 * (4.0 * a * r + PI * r * r), 1e-9, "slot");
    let kinds = b.face_surface_types(slot).unwrap();
    let count = |k: SurfaceType| kinds.iter().filter(|&&x| x == k).count();
    assert_eq!(
        (count(SurfaceType::Cylinder), count(SurfaceType::Plane), kinds.len()),
        (2, 4, 6),
        "{kinds:?}"
    );
    // A degenerate arc (its three points collinear) is a clean Err, never a crash.
    assert!(b
        .profile_outline(&[pt(0.0, 0.0, Some((1.0, 0.0))), pt(2.0, 0.0, None), pt(1.0, 3.0, None)])
        .is_err());
}

/// `circle_profile(d)` is the EXACT circle in every consumer (two true half-circle edges,
/// `geom::circle_outline`), never an inscribed polygon: an extrude is π r² h with
/// cylindrical walls, a revolve a Pappus torus, an arc sweep a Pappus elbow, a loft between
/// two circles the exact frustum, an offset the concentric circle. The inscribed 64-gon a
/// circle used to be is 1.6e-3 smaller in area — far outside every bound here.
#[test]
fn a_circle_profile_is_an_exact_circle_in_every_consumer() {
    use datum_occt::SurfaceType;
    let disc = |r: f64| PI * r * r;
    // Extrude: π r² h; two half cylinders and the two caps.
    let (mut b, h) = build("return extrude(circle_profile(10.0mm), 7.0mm, datum_z());")
        .unwrap_or_else(|e| panic!("{e:?}"));
    close(
        b.volume(h).unwrap(),
        disc(5.0) * 7.0,
        1e-9,
        "extruded circle",
    );
    let kinds = b.face_surface_types(h).unwrap();
    assert!(
        kinds
            .iter()
            .all(|&k| matches!(k, SurfaceType::Cylinder | SurfaceType::Plane))
            && kinds.iter().filter(|&&k| k == SurfaceType::Plane).count() == 2,
        "{kinds:?}"
    );
    let bb = b.measure_bbox_tight(h).unwrap();
    close(bb.max[0], 5.0, 1e-9, "the circle reaches its radius on x");
    close(bb.max[1], 5.0, 1e-9, "the circle reaches its radius on y");
    // Revolve about an axis 20 mm off: a true torus of Pappus volume 2π R π r².
    let (mut b, h) = build("return revolve(circle_profile(8.0mm), 360deg, 20.0mm);")
        .unwrap_or_else(|e| panic!("{e:?}"));
    close(
        b.volume(h).unwrap(),
        2.0 * PI * 20.0 * disc(4.0),
        1e-9,
        "torus",
    );
    let kinds = b.face_surface_types(h).unwrap();
    assert!(
        !kinds.is_empty() && kinds.iter().all(|&k| k == SurfaceType::Torus),
        "{kinds:?}"
    );
    // An arc sweep (a 90° elbow of bend radius 30): π r² · 30 · π/2.
    close(
        volume_of("return sweep(circle_profile(6.0mm), arc_path(30.0mm, 90deg));"),
        disc(3.0) * 30.0 * PI / 2.0,
        1e-7,
        "elbow",
    );
    // A loft between two circles: the exact frustum (and a cylinder for equal ones).
    close(
        volume_of(
            "return loft([circle_profile(20.0mm), circle_profile(10.0mm)], 12.0mm, datum_z());",
        ),
        PI * 12.0 / 3.0 * (100.0 + 50.0 + 25.0),
        1e-7,
        "frustum",
    );
    close(
        volume_of(
            "return loft([circle_profile(10.0mm), circle_profile(10.0mm)], 4.0mm, datum_z());",
        ),
        disc(5.0) * 4.0,
        1e-7,
        "lofted cylinder",
    );
    // A helix sweep: the section stays in the plane through the coil axis, so Pappus
    // per turn — the section area times its centre's circumference, three times (the
    // B-spline spine bounds it to 1e-5; the 64-gon would be 1.6e-3 short).
    close(
        volume_of("return sweep(circle_profile(2.0mm), helix_path(20.0mm, 8.0mm, 3));"),
        disc(1.0) * 3.0 * 2.0 * PI * 20.0,
        1e-5,
        "coil",
    );
    // An offset circle is the concentric circle.
    close(
        volume_of(
            "return extrude(offset_profile(circle_profile(10.0mm), 1.0mm), 2.0mm, datum_z());",
        ),
        disc(6.0) * 2.0,
        1e-9,
        "offset circle",
    );
    // (A fillet of a circle stays the evaluator's E0488 "already round".)
}

/// A `rounded_rect_profile(w, h, r)` is EXACT in every consumer (four lines, four true
/// quarter arcs): its area is the closed form `w·h − (4−π)·r²`, so an extrude is that
/// times its height, a revolve / arc sweep Pappus, an offset the grown / shrunk rounded
/// rectangle. The 68-gon it used to be is 5.6e-4 short at `40×20 r9` — far outside every
/// bound here.
#[test]
fn a_rounded_rect_profile_is_exact_in_every_consumer() {
    use datum_occt::SurfaceType;
    let area = |w: f64, h: f64, r: f64| w * h - (4.0 - PI) * r * r;
    // Extrude: (w·h − (4−π) r²)·height; four quarter cylinders, four flat sides, two caps.
    let (mut b, h) = build("return extrude(rounded_rect_profile(40mm, 20mm, 9mm), 10mm, datum_z());")
        .unwrap_or_else(|e| panic!("{e:?}"));
    close(b.volume(h).unwrap(), area(40.0, 20.0, 9.0) * 10.0, 1e-9, "extruded rounded rect");
    let kinds = b.face_surface_types(h).unwrap();
    assert_eq!(
        kinds.iter().filter(|&&k| k == SurfaceType::Cylinder).count(),
        4,
        "{kinds:?}"
    );
    assert_eq!(kinds.iter().filter(|&&k| k == SurfaceType::Plane).count(), 6, "{kinds:?}");
    let bb = b.measure_bbox_tight(h).unwrap();
    close(bb.max[0], 20.0, 1e-9, "the outline reaches w/2 on x");
    close(bb.max[1], 10.0, 1e-9, "the outline reaches h/2 on y");
    // The limits: a stadium (2r = h) drops the sides its arcs meet across, and
    // 2r = w = h is the exact circle.
    for (w, hh, r) in [(40.0, 20.0, 10.0), (20.0, 40.0, 10.0), (20.0, 20.0, 10.0)] {
        close(
            volume_of(&format!(
                "return extrude(rounded_rect_profile({w}mm, {hh}mm, {r}mm), 3mm, datum_z());"
            )),
            area(w, hh, r) * 3.0,
            1e-9,
            "stadium / circle",
        );
    }
    // A side shorter than the kernel's confusion distance (w − 2r = 5e-8 mm) is dropped
    // like the stadium's (kept, OCCT refuses the two vertices that close: E0443).
    close(
        volume_of(
            "return extrude(rounded_rect_profile(20.00000005mm, 40mm, 10mm), 3mm, datum_z());",
        ),
        area(20.0, 40.0, 10.0) * 3.0,
        1e-8,
        "near-stadium",
    );
    // Revolve about an axis 20 mm off: Pappus 2π·20·A.
    close(
        volume_of("return revolve(rounded_rect_profile(10mm, 6mm, 2mm), 360deg, 20mm);"),
        2.0 * PI * 20.0 * area(10.0, 6.0, 2.0),
        1e-9,
        "revolved rounded rect",
    );
    // A 90° arc sweep of bend radius 30: A · 30 · π/2.
    close(
        volume_of("return sweep(rounded_rect_profile(6mm, 3mm, 1mm), arc_path(30mm, 90deg));"),
        area(6.0, 3.0, 1.0) * 30.0 * PI / 2.0,
        1e-7,
        "rounded elbow",
    );
    // A loft between two equal rounded rects is the prism.
    close(
        volume_of(
            "return loft([rounded_rect_profile(30mm, 12mm, 4mm), \
             rounded_rect_profile(30mm, 12mm, 4mm)], 5mm, datum_z());",
        ),
        area(30.0, 12.0, 4.0) * 5.0,
        1e-7,
        "lofted rounded rect",
    );
    // Offsets: outward grows the radius by d, inward shrinks it; past the radius the
    // corners turn sharp — and that sharp rectangle is what a fillet rounds.
    let offset = |d: &str| {
        volume_of(&format!(
            "return extrude(offset_profile(rounded_rect_profile(40mm, 20mm, 3mm), {d}), 1mm, \
             datum_z());"
        ))
    };
    close(offset("1mm"), area(42.0, 22.0, 4.0), 1e-9, "outward offset");
    close(offset("-2mm"), area(36.0, 16.0, 1.0), 1e-9, "inward offset");
    close(offset("-4mm"), 32.0 * 12.0, 1e-9, "inward offset past the radius");
    close(
        volume_of(
            "return extrude(fillet_profile(offset_profile(rounded_rect_profile(40mm, 20mm, 3mm), \
             -4mm), 1mm), 1mm, datum_z());",
        ),
        area(32.0, 12.0, 1.0),
        1e-9,
        "the sharp rectangle filleted",
    );
}

/// A `fillet_profile` over an offset of an already-round base is the evaluator's E0488
/// "already round" at `datum check` (REGRESSION: once the circle was exact, the offset
/// circle reached the kernel fillet and failed with a vague "no sharp corner").
#[test]
fn a_fillet_of_an_offset_round_profile_is_already_round_at_check() {
    for (base, what) in [
        ("offset_profile(circle_profile(10mm), -1mm)", "circle"),
        (
            "offset_profile(rounded_rect_profile(40mm, 20mm, 3mm), 1mm)",
            "rounded_rect_profile",
        ),
    ] {
        let src = format!(
            "fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n\
             return extrude(fillet_profile({base}, 0.5mm), 2mm, datum_z());\n}}"
        );
        let result = compile(&src);
        assert!(!result.accepted(), "{base}: a fillet of a round base must be rejected");
        let d = result
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0488"))
            .unwrap_or_else(|| panic!("{base}: {:?}", result.diagnostics));
        assert!(
            d.message.contains("already round") && d.message.contains(what),
            "{}",
            d.message
        );
    }
}
