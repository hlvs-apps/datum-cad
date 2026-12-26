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
    let src =
        format!("fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}");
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
    assert!(
        d.message.contains("offset_profile by -6mm"),
        "{}",
        d.message
    );
}

#[test]
fn fillet_profile_rounds_every_corner_or_the_listed_ones_exactly() {
    // Uniform r on a 10 mm square: 100 − (4 − π)·r².
    let r2 = volume_of(
        "return extrude(fillet_profile(rect_profile(10.0mm, 10.0mm), 2.0mm), 1.0mm, datum_z());",
    );
    close(
        r2,
        100.0 - (4.0 - PI) * 4.0,
        1e-6,
        "uniformly filleted square",
    );
    // Per-corner on a 20×10 rect (CCW from the lower-left): r 2 and 3 on corners 0, 2.
    let per = volume_of(
        "return extrude(fillet_profile(rect_profile(20.0mm, 10.0mm), [2.0mm, 0.0mm, 3.0mm, 0.0mm]), \
         1.0mm, datum_z());",
    );
    close(
        per,
        200.0 - (1.0 - PI / 4.0) * (4.0 + 9.0),
        1e-6,
        "per-corner filleted rect",
    );
    // A polygon's corners in AUTHORED order: round only the L's concave corner (3).
    let concave = volume_of(&format!(
        "return extrude(fillet_profile(polygon_profile({L_SHAPE}), \
         [0.0mm, 0.0mm, 0.0mm, 2.0mm, 0.0mm, 0.0mm]), 1.0mm, datum_z());"
    ));
    // A concave 90° round ADDS (1 − π/4)·r² of material.
    close(
        concave,
        175.0 + (1.0 - PI / 4.0) * 4.0,
        1e-6,
        "concave-corner fillet",
    );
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
    close(
        rounded - grown,
        (1.0 - PI / 4.0) * 1.0,
        1e-6,
        "material added at the one concave corner",
    );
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
    assert_eq!(
        a.to_bits(),
        b.to_bits(),
        "the same source rebuilds the same solid"
    );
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
    for (got, want) in [
        (bb.min[0], -15.0),
        (bb.max[0], -5.0),
        (bb.min[1], 1.0),
        (bb.max[1], 5.0),
    ] {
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
    close(
        v,
        30.0 * 30.0 * 4.0 - 700.0,
        1e-9,
        "block minus the mirrored L",
    );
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
    close(
        v,
        2.0 * 10.0 * 10.0 * 2.0,
        1e-9,
        "both bodies' slab overlaps",
    );
}

// ---- cut_opt -----------------------------------------------------------------------

/// Lower the EMITTED deliverable with warnings (what `build -o` does).
fn build_with_warnings(body: &str) -> (f64, Vec<Diagnostic>, String) {
    let src =
        format!("fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}");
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
    assert!(
        src[w.span.start..w.span.end].starts_with("cut_opt("),
        "span {:?}",
        w.span
    );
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
    assert_eq!(
        v_opt.to_bits(),
        v_cut.to_bits(),
        "cut_opt == cut when the tool reaches"
    );
    assert!(warnings.is_empty(), "{warnings:?}");
    // A union base: each body is cut where the tool reaches it.
    let (v, warnings, _) = build_with_warnings(
        "let pair = union(box(10.0mm, 10.0mm, 10.0mm), move(box(10.0mm, 10.0mm, 10.0mm), 20.0mm, 0.0mm, 0.0mm));\n\
         return cut_opt(pair, move(box(4.0mm, 4.0mm, 20.0mm), 3.0mm, 3.0mm, -5.0mm));",
    );
    close(
        v,
        2000.0 - 160.0,
        1e-9,
        "a union base is cut where the tool reaches",
    );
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

// Value: protects=`cut` drills a Ø10 mm hole 10 mm deep into a 1 m block, exactly, and still
// refuses a tool that misses it or only touches it; fails_when=what a cut removes is compared
// with the size of its base (785 mm³ are less than a millionth of 1 m³: E0468);
// why_new=only `cut_opt` was held to it; seam=none; no_claim=a base too large for its volume to
// show the hole (the next test)
#[test]
fn cut_keeps_a_small_hole_in_a_large_block_and_still_refuses_a_miss() {
    let cut = |z: &str| {
        format!(
            "return cut(box(1000mm, 1000mm, 1000mm), \
             move(cylinder(10mm, 10mm, datum_z()), 500mm, 500mm, {z}));"
        )
    };
    let removed = 1.0e9 - volume_of(&cut("990mm"));
    close(removed, 250.0 * PI, 1e-6, "the hole");
    for z in ["1000mm", "1990mm"] {
        let d = lower_err(&cut(z), "E0468");
        assert!(
            d.message.contains("does not reach the base"),
            "{}",
            d.message
        );
    }
}

// Value: protects=the real kernel's measurements tell a cut from a kernel that hands the base
// back, on a base of 1 m and on one so large (1 km) that the volumes cannot show the hole;
// fails_when=the difference of two volumes is read where it is round-off, or the tool's overlap
// with a cut it made is not measured as nothing; why_new=a decision of its own for a base of any
// size; seam=the base itself given as the result; no_claim=-
#[test]
fn a_kernel_that_hands_a_large_base_back_is_told_from_a_cut() {
    use datum_core::geom::{cut_effect, CutEffect};
    for size in [1.0e3, 1.0e6] {
        let mut b = OcctBackend::new();
        let base = b.box3(size, size, size).expect("base");
        let tool = b.cylinder(10.0, 10.0).expect("tool");
        let mut at = |z: f64| b.translate(tool, size / 2.0, size / 2.0, z).expect("move");
        let (hits, misses) = (at(size - 10.0), at(size + 10.0));
        let cut = b.cut(base, hits).expect("cut");
        let missed = b.cut(base, misses).expect("cut");
        for (tool, result, want) in [
            (hits, cut, CutEffect::Removed),
            (hits, base, CutEffect::Ignored),
            (misses, missed, CutEffect::Missed),
        ] {
            assert_eq!(cut_effect(&mut b, base, tool, result), want, "{size} mm");
        }
    }
}

#[test]
fn cut_opt_that_swallows_the_base_is_still_e0467() {
    let d = lower_err(
        "return cut_opt(box(5.0mm, 5.0mm, 5.0mm), move(box(20.0mm, 20.0mm, 20.0mm), -5.0mm, -5.0mm, -5.0mm));",
        "E0467",
    );
    assert!(
        d.message.contains("cut_opt removed all material"),
        "{}",
        d.message
    );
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
    close(
        b.volume(torus).unwrap(),
        2.0 * PI * PI * big * r * r,
        1e-9,
        "torus",
    );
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
    close(
        b.volume(ball).unwrap(),
        4.0 / 3.0 * PI * 64.0,
        1e-9,
        "sphere",
    );
    assert_eq!(
        b.face_surface_types(ball).unwrap(),
        vec![SurfaceType::Sphere]
    );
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
    close(
        b.volume(slot).unwrap(),
        3.0 * (4.0 * a * r + PI * r * r),
        1e-9,
        "slot",
    );
    let kinds = b.face_surface_types(slot).unwrap();
    let count = |k: SurfaceType| kinds.iter().filter(|&&x| x == k).count();
    assert_eq!(
        (
            count(SurfaceType::Cylinder),
            count(SurfaceType::Plane),
            kinds.len()
        ),
        (2, 4, 6),
        "{kinds:?}"
    );
    // A degenerate arc (its three points collinear) is a clean Err, never a crash.
    assert!(b
        .profile_outline(&[
            pt(0.0, 0.0, Some((1.0, 0.0))),
            pt(2.0, 0.0, None),
            pt(1.0, 3.0, None)
        ])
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
    let (mut b, h) =
        build("return extrude(rounded_rect_profile(40mm, 20mm, 9mm), 10mm, datum_z());")
            .unwrap_or_else(|e| panic!("{e:?}"));
    close(
        b.volume(h).unwrap(),
        area(40.0, 20.0, 9.0) * 10.0,
        1e-9,
        "extruded rounded rect",
    );
    let kinds = b.face_surface_types(h).unwrap();
    assert_eq!(
        kinds
            .iter()
            .filter(|&&k| k == SurfaceType::Cylinder)
            .count(),
        4,
        "{kinds:?}"
    );
    assert_eq!(
        kinds.iter().filter(|&&k| k == SurfaceType::Plane).count(),
        6,
        "{kinds:?}"
    );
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
    close(
        offset("-4mm"),
        32.0 * 12.0,
        1e-9,
        "inward offset past the radius",
    );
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
        assert!(
            !result.accepted(),
            "{base}: a fillet of a round base must be rejected"
        );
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

#[test]
fn ellipse_profile_preserves_diameters_and_exact_area_in_either_orientation() {
    for (width, height) in [(12, 6), (6, 12), (10, 10)] {
        let body =
            format!("return extrude(ellipse_profile({width}mm, {height}mm), 5mm, datum_z());");
        let (mut backend, prism) = build(&body).unwrap();
        close(
            backend.volume(prism).unwrap(),
            PI * f64::from(width * height) * 1.25,
            1e-8,
            "elliptical prism",
        );
        let bounds = backend.measure_bbox_tight(prism).unwrap();
        close(
            bounds.max[0] - bounds.min[0],
            width.into(),
            1e-6,
            "X diameter",
        );
        close(
            bounds.max[1] - bounds.min[1],
            height.into(),
            1e-6,
            "Y diameter",
        );
    }
}

#[test]
fn spline_profile_interpolates_the_landmarks_in_both_windings() {
    let points = "[(8mm,0mm),(3mm,6mm),(-6mm,4mm),(-7mm,-2mm),(0mm,-5mm)]";
    let (mut backend, prism) = build(&format!(
        "return extrude(spline_profile({points}), 3mm, datum_z());"
    ))
    .unwrap();
    // The smoothly joined spans pass through every authored point.
    let sample = [
        [8., 0., 1.],
        [3., 6., 1.],
        [-6., 4., 1.],
        [-7., -2., 1.],
        [0., -5., 1.],
    ];
    let classes = backend.classify_points(prism, &sample, 1e-6).unwrap();
    assert!(
        classes
            .iter()
            .all(|c| *c == datum_core::geom::PointClass::OnBoundary),
        "{classes:?}"
    );
    let cw = volume_of("return extrude(spline_profile([(8mm,0mm),(0mm,-5mm),(-7mm,-2mm),(-6mm,4mm),(3mm,6mm)]), 3mm, datum_z());");
    close(cw, backend.volume(prism).unwrap(), 1e-8, "clockwise spline");
}

#[test]
fn invalid_smooth_profile_inputs_are_local_check_errors() {
    for (profile, code) in [
        ("ellipse_profile(0mm, 12mm)", "E0439"),
        (
            "spline_profile([(0mm,0mm),(5mm,0mm),(3mm,6mm),(0mm,0mm)])",
            "E0486",
        ),
        ("spline_profile([(0mm,0mm),(1mm,0mm),(3mm,0mm)])", "E0486"),
        ("spline_profile([(0mm,0mm),(5deg,0mm),(3mm,6mm)])", "E0114"),
    ] {
        let result = compile(&format!(
            "fn main() {{ process fdm; emit extrude({profile}, 3mm, datum_z()); }}"
        ));
        assert!(!result.accepted());
        assert!(
            result
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some(code)),
            "{profile}: {:?}",
            result.diagnostics
        );
    }
}

#[test]
fn placed_loft_passes_through_the_offset_middle_section_at_its_authored_height() {
    // At z=3 the 12 mm diameter section is centered at x=2, so the exact crossings
    // of the ray at y=1 are x=2 ± sqrt(35), regardless of kernel interpolation.
    let (mut b, h) = build(
        "let flat = (0deg, 0deg, 0deg);
         return loft_sections([(circle_profile(10mm), (0mm, 0mm, 0mm), flat),
                               (circle_profile(12mm), (2mm, 0mm, 3mm), flat),
                               (circle_profile(9mm), (6mm, 0mm, 14mm), flat)]);",
    )
    .expect("three placed sections loft");
    let hits = b.ray_hits(h, &[[-20., 1., 3., 1., 0., 0.]]).expect("ray");
    assert_eq!(hits[0].len(), 2, "{hits:?}");
    close(hits[0][0], 22. - 35.0_f64.sqrt(), 1e-6, "middle left");
    close(hits[0][1], 22. + 35.0_f64.sqrt(), 1e-6, "middle right");
}

#[test]
fn placed_loft_rotates_about_fixed_axes_before_moving_the_section() {
    // X +90 then Z +90 turns local X to world Y, Y to Z and Z to X.
    // The result is a 6 x 4 x 2 prism along X. Check its location as well as volume.
    let (mut b, h) = build(
        "let p = rect_profile(4mm, 2mm);
         let r = (90deg, 0deg, 90deg);
         return loft_sections([(p, (10mm, 5mm, 3mm), r), (p, (16mm, 5mm, 3mm), r)]);",
    )
    .expect("oriented loft");
    let bb = b.measure_bbox(h).expect("bounds");
    for (got, want) in bb
        .min
        .into_iter()
        .chain(bb.max)
        .zip([10., 3., 2., 16., 7., 4.])
    {
        assert!((got - want).abs() < 1e-6, "{bb:?}");
    }
    close(b.volume(h).expect("volume"), 48., 1e-7, "turned loft");
}

#[test]
fn placed_loft_rejects_flat_geometry_and_bad_section_lists() {
    lower_err(
        "let p = rect_profile(5mm, 5mm);
               let r = (0deg, 0deg, 0deg);
               return loft_sections([(p, (0mm, 0mm, 0mm), r), (p, (12mm, 0mm, 0mm), r)]);",
        "E0443",
    );
    lower_err(
        "let p = rect_profile(12mm, 12mm);
               return loft_sections([(p, (0mm, 0mm, 0mm), (0deg, 0deg, 0deg)),
                                     (p, (0mm, 0mm, 2mm), (80deg, 0deg, 0deg))]);",
        "E0443",
    );
    for (sections, code) in [
        ("[(p, (0mm, 0mm, 0mm), (0deg, 0deg, 0deg))]", "E0442"),
        (
            "[(p, (0mm, 0mm, 0mm), (0deg, 0deg, 0deg)) for i in 0..257]",
            "E0442",
        ),
        ("[(p, (0mm, 0mm, 0mm), (0mm, 0mm, 0mm))]", "E0100"),
    ] {
        let result = compile(&format!(
            "fn main() {{ let p = circle_profile(4mm); emit loft_sections({sections}); }}"
        ));
        assert!(
            result
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some(code)),
            "{:?}",
            result.diagnostics
        );
    }
}

#[test]
fn smooth_profiles_feed_sweep_revolve_and_loft() {
    // Sweeping the exact ellipse through a 90° elbow: centroid distance times area.
    close(
        volume_of("return sweep(ellipse_profile(4mm, 6mm), arc_path(30mm,90deg));"),
        PI * 6.0 * 30.0 * PI / 2.0,
        1e-6,
        "elliptical elbow",
    );
    let profile = "spline_profile([(6mm,0mm),(2mm,4mm),(-5mm,2mm),(-4mm,-2mm),(0mm,-3mm)])";
    let (mut reference, prism) =
        build(&format!("return extrude({profile}, 8mm, datum_z());")).unwrap();
    let (mut backend, loft) = build(&format!(
        "let p = {profile}; return loft([p,p], 8mm, datum_z());"
    ))
    .unwrap();
    close(
        backend.volume(loft).unwrap(),
        reference.volume(prism).unwrap(),
        1e-6,
        "parallel spline loft",
    );
    // Compare the actual interpolated boundary between stations. These rays miss
    // both section seams and the spline landmarks.
    let rays = [[-20., 1., 4., 1., 0., 0.], [1., -20., 4., 0., 1., 0.]];
    let expected = reference.ray_hits(prism, &rays).unwrap();
    let actual = backend.ray_hits(loft, &rays).unwrap();
    for (a, b) in actual.iter().zip(expected) {
        assert_eq!(a.len(), 2);
        assert_eq!(b.len(), 2);
        for (&hit, want) in a.iter().zip(b) {
            assert!((hit - want).abs() < 1e-5, "boundary {hit} vs {want}");
        }
    }
    let ring = volume_of(&format!("return revolve({profile}, 360deg, 20mm);"));
    assert!(ring > 100.0 * reference.volume(prism).unwrap() / 8.0);
}

/// The kernel gives both as valid solids. Part of their volume counts as negative.
#[test]
fn an_arc_sweep_across_its_axis_and_a_loft_with_a_negative_volume_are_refused() {
    let elbow =
        |diameter: f64| format!("sweep(circle_profile({diameter}mm), arc_path(10mm, 80deg))");
    // A disc that touches the axis is swept: centroid distance times area.
    close(
        volume_of(&format!("return {};", elbow(20.0))),
        PI * 100.0 * 10.0 * 80f64.to_radians(),
        1e-6,
        "an elbow that touches its axis",
    );
    lower_err(&format!("return {};", elbow(20.1)), "E0443");
    lower_err(&format!("return {};", elbow(35.0)), "E0443");

    // The smooth wall swings out between the squares, and through the flat ends.
    let square = |r: f64| {
        format!("polygon_profile([({r}mm, 0mm), (0mm, {r}mm), (-{r}mm, 0mm), (0mm, -{r}mm)])")
    };
    let sections = [20.0, 8.0, 12.0, 5.0].map(square).join(", ");
    lower_err(
        &format!("return loft([{sections}], 6mm, datum_z());"),
        "E0443",
    );
    assert!(volume_of(&format!("return loft([{sections}], 60mm, datum_z());")) > 0.0);
}

#[test]
fn spline_that_crosses_between_simple_landmarks_is_rejected_by_the_kernel() {
    // The thin tongue between the two tall arms folds across its neighboring arm
    // under interpolation, though all edges of the landmark polygon are disjoint.
    lower_err("return extrude(spline_profile([(0mm,0mm),(20mm,0mm),(20mm,20mm),(11mm,20mm),(11mm,1mm),(10mm,1mm),(10mm,20mm),(0mm,20mm)]), 3mm, datum_z());", "E0443");
}

#[test]
fn varying_sweep_follows_the_curved_spine_and_meets_each_section() {
    // All three point-path stations lie in XY. Local Y is world +Z. The
    // middle station rises 12 mm from the chord and is 10 mm tall.
    let (mut b, h) = build(
        "let path = point_path([(0mm, 0mm, 0mm), (20mm, 12mm, 0mm), (40mm, 0mm, 0mm)], (0,0,1));
         return sweep_sections([rect_profile(4mm, 2mm), rect_profile(6mm, 10mm),
                                rect_profile(2mm, 4mm)], path);",
    )
    .unwrap();
    let mut hits = b
        .ray_hits(
            h,
            &[[20., 12., -20., 0., 0., 1.], [20., 0., -20., 0., 0., 1.]],
        )
        .unwrap();
    // A ray on a shared edge sees one hit on each adjacent face.
    for ray in &mut hits {
        ray.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    }
    assert_eq!(hits[0].len(), 2, "{hits:?}");
    close(hits[0][0], 15., 1e-5, "middle bottom");
    close(hits[0][1], 25., 1e-5, "middle top");
    assert!(
        hits[1].is_empty(),
        "the sweep must leave the straight chord clear"
    );
}

#[test]
fn varying_sweep_between_two_circles_is_a_frustum_on_a_straight_path() {
    let v = volume_of(
        "return sweep_sections([circle_profile(4mm), circle_profile(8mm)],
                point_path([(0mm, 0mm, 0mm), (30mm, 0mm, 0mm)], (0,0,1)));",
    );
    close(
        v,
        PI * 30. * (4. + 8. + 16.) / 3.,
        1e-5,
        "tapered round sweep",
    );
}

#[test]
fn closed_varying_sweep_has_a_bore_and_meets_its_seam_section() {
    let (mut b, h) = build(
        "let ring = closed_point_path([(30mm,0mm,0mm), (0mm,30mm,0mm),
                                       (-30mm,0mm,0mm), (0mm,-30mm,0mm)], (0,0,1));
         return sweep_sections([circle_profile(4mm), circle_profile(6mm),
                                circle_profile(8mm), circle_profile(6mm)], ring);",
    )
    .unwrap();
    let rays = [
        [30., 0., -20., 0., 0., 1.],
        [-30., 0., -20., 0., 0., 1.],
        [0., 0., -20., 0., 0., 1.],
    ];
    let mut hits = b.ray_hits(h, &rays).unwrap();
    // A ray on a shared edge sees one hit on each adjacent face.
    for ray in &mut hits {
        ray.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    }
    assert_eq!(hits[0].len(), 2, "{hits:?}");
    assert_eq!(hits[1].len(), 2, "{hits:?}");
    close(hits[0][1] - hits[0][0], 4., 1e-5, "seam section");
    close(hits[1][1] - hits[1][0], 8., 1e-5, "opposite section");
    assert!(hits[2].is_empty());
}

#[test]
fn varying_sweep_requires_one_section_per_point() {
    let r = compile(
        "fn main() { let p = circle_profile(4mm);
        let path = point_path([(0mm,0mm,0mm), (10mm,0mm,0mm), (20mm,0mm,0mm)], (0,0,1));
        emit sweep_sections([p,p], path); }",
    );
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0442")),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn varying_analytic_sweeps_recover_exact_arc_and_helix_volumes_for_equal_sections() {
    for (spine, length) in [
        ("arc_path(20mm,90deg)", PI * 10.),
        ("arc_path(20mm,360deg)", PI * 40.),
        ("helix_path(20mm,10mm,2)", PI * 80.),
    ] {
        let v = volume_of(&format!(
            "let p = rect_profile(2mm,4mm); return sweep_sections([p,p,p],{spine});"
        ));
        close(v, length * 8., 2e-4, spine);
    }
}

#[test]
// Value: protects=the measured bounds contain the outer rim of a full-turn sweep;
// fails_when=the surface extremum at a quarter turn is missed;
// why_new=the equal-section volume cannot detect incorrect bounds; seam=none;
// no_claim=other profiles and spines.
fn closed_analytic_sweep_bounds_include_the_outer_rim_between_sections() {
    let (mut backend, ring) = build(
        "let p = ellipse_profile(4mm, 4mm); return sweep_sections([p, p], arc_path(20mm, 360deg));",
    )
    .unwrap();
    let crossings = backend
        .ray_hits(ring, &[[20., 0., 0., 0., 0., 1.]])
        .unwrap();
    let rim = crossings[0].iter().copied().max_by(f64::total_cmp).unwrap();
    close(rim, 22., 1e-6, "outer radius on the positive Z ray");
    let bounds = backend.measure_bbox_tight(ring).unwrap();
    close(bounds.max[2], rim, 1e-6, "tight upper Z bound");
}

#[test]
fn varying_analytic_arc_meets_its_middle_profile() {
    let (mut b, h) = build(
        "return sweep_sections([circle_profile(4mm), circle_profile(10mm),
        circle_profile(6mm)], arc_path(20mm,180deg));",
    )
    .unwrap();
    let mut hits = b.ray_hits(h, &[[20., -20., 20., 0., 1., 0.]]).unwrap();
    hits[0].dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    assert_eq!(hits[0].len(), 2);
    close(
        hits[0][1] - hits[0][0],
        10.,
        1e-5,
        "middle diameter on analytic arc",
    );
}

#[test]
fn varying_helix_pins_the_middle_meridian_section() {
    // At half a turn the station lies at x=-40, y=0, z=10. A horizontal
    // ray cuts its full radial width in the helix's meridian plane.
    let (mut b, h) = build(
        "return sweep_sections([rect_profile(2mm,2mm), rect_profile(8mm,4mm),
        rect_profile(4mm,2mm)], helix_path(20mm,20mm,1));",
    )
    .unwrap();
    let mut hits = b.ray_hits(h, &[[-60., 0., 10., 1., 0., 0.]]).unwrap();
    hits[0].dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    assert_eq!(hits[0].len(), 2, "{hits:?}");
    close(hits[0][0], 16., 1e-5, "middle outside flank");
    close(hits[0][1], 24., 1e-5, "middle inside flank");
    lower_err(
        "return sweep_sections([circle_profile(4mm), circle_profile(12mm)],
               helix_path(20mm,10mm,1));",
        "E0443",
    );
}

#[test]
fn outline_profile_keyhole_has_one_round_face_through_the_bend() {
    use datum_occt::SurfaceType;
    // The neck meets the r=5 circle at (+/-3, 4). Remove its small
    // circular cap, then add the 6 x 4 neck.
    let p = "outline_profile([line_to((-3mm,8mm)), line_to((-3mm,4mm)),
        arc_through((0mm,-5mm),(3mm,4mm)), line_to((3mm,8mm))])";
    let area = 25.0 * (PI - 0.8_f64.acos()) + 12.0 + 24.0;
    for (op, length, round) in [
        ("extrude(p, 10mm, datum_z())", 10., SurfaceType::Cylinder),
        (
            "sweep(p, arc_path(30mm,90deg))",
            15. * PI,
            SurfaceType::Torus,
        ),
    ] {
        let (mut b, h) = build(&format!("let p = {p}; return {op};")).unwrap();
        let faces = b.face_surface_types(h).unwrap();
        assert_eq!(faces.len(), 6, "{op}: {faces:?}");
        assert_eq!(
            faces.iter().filter(|&&f| f == round).count(),
            1,
            "{op}: {faces:?}"
        );
        close(b.volume(h).unwrap(), area * length, 1e-9, op);
    }
}

#[test]
fn outline_profile_closing_arc_and_annular_sector_are_exact() {
    // The first segment closes the loop with a clockwise semicircle.
    let p = "outline_profile([arc_through((4mm,0mm),(0mm,-4mm)), line_to((0mm,4mm))])";
    close(
        volume_of(&format!("return revolve({p},360deg);")),
        4. * PI * 64. / 3.,
        1e-9,
        "sphere",
    );
    for (op, length) in [
        ("loft([p,p],10mm,datum_z())", 10.),
        ("sweep_sections([p,p],arc_path(30mm,90deg))", 15. * PI),
    ] {
        // Symmetric about x=0, so the centroid travels on the spine.
        let body = format!("let p = outline_profile([arc_through((0mm,4mm),(4mm,0mm)),line_to((-4mm,0mm))]); return {op};");
        close(volume_of(&body), 8. * PI * length, 1e-5, op);
    }
    let body = "return extrude(sector_profile(5mm,10mm,15deg,285deg),3mm,datum_z());";
    close(
        volume_of(body),
        0.75 * PI * 75. * 3.,
        1e-9,
        "270 degree annular sector",
    );
}

#[test]
fn thin_sector_arcs_use_matching_samples_at_whole_chord_counts() {
    // The independently recovered sweeps are on opposite sides of eight
    // chords by roundoff. Unequal counts make the validation polygons cross.
    let p = "sector_profile(199.8mm, 200mm, 120deg, 165deg)";
    close(
        volume_of(&format!("return extrude({p}, 2mm, datum_z());")),
        PI / 4. * (200_f64.powi(2) - 199.8_f64.powi(2)),
        1e-9,
        "thin sector",
    );
}

#[test]
fn sector_profile_can_fillet_its_sharp_corners() {
    let v = volume_of(
        "return extrude(fillet_profile(sector_profile(5mm,10mm,0deg,90deg),0.5mm),1mm,datum_z());",
    );
    let sharp = 75. * PI / 4.;
    assert!(v < sharp && v > sharp - 1., "filleted volume {v}");
}

/// Ellipses turned to and fro: the smooth wall through all four swings out between the last two, and goes through itself
/// within one of its faces. It is closed and valid, and its volume counts the loops with signs.
#[test]
#[cfg(feature = "rust-kernel")] // (The C++ side only looks for faces that cross each other, and takes it.)
fn a_loft_that_goes_through_itself_is_refused() {
    let sections = [
        (0.0, 8.5081, 1.2248, 0.939),
        (1.6441, -4.2869, 1.6338, 1.1352),
        (6.4377, 12.7986, 1.2315, 0.6232),
        (14.4896, -15.2145, 1.3458, 0.8976),
    ];
    let loft = |count: usize| {
        let mut b = OcctBackend::new();
        let sections: Vec<_> = sections[..count]
            .iter()
            .map(|&(z, turn, long, short): &(f64, f64, f64, f64)| {
                let face = b.profile_ellipse(long, short).expect("ellipse");
                let face = b.rotate_z(face, turn.to_radians()).expect("turned");
                b.translate(face, 0.0, 0.0, z).expect("moved")
            })
            .collect();
        b.loft(&sections)
    };
    loft(3).expect("the first three make a sound body");
    let error = loft(4).expect_err("it goes through itself");
    assert!(
        format!("{error:?}").contains("intersects itself"),
        "{error:?}"
    );
}
