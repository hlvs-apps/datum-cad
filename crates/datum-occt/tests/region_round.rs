//! Region-selected edge rounding — `fillet_in(solid, r, region)` / `chamfer_in(solid, d,
//! region)` — against the REAL OCCT kernel.
//!
//! The selection is geometric (an edge lying ENTIRELY inside-or-on one region solid, sharp,
//! manifold), so it must work on a POST-BOOLEAN solid — the gap `fillet_edges` (box tags
//! only, E0434 after any boolean) cannot cover. These tests pin the containment rule, the
//! E0483 region guard (empty selection / tangent-chain escape), the E0430/E0433 failure
//! mapping, and determinism. They assert measured geometry (edge counts, volumes), never
//! bytes (OCCT geometry is not bit-reproducible across platforms).

use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// A 40×30×20 block with a 20×6×15 slot cut into its top (open at z = 20): the slot spans
/// x 10..30, y 12..18, z 5..20. Returns `(backend, slotted_block)`.
fn slotted_block(b: &mut OcctBackend) -> Handle {
    let block = b.box3(40.0, 30.0, 20.0).expect("block");
    let slot = b.box3(20.0, 6.0, 16.0).expect("slot tool");
    let slot = b.translate(slot, 10.0, 12.0, 5.0).expect("place slot tool");
    b.cut(block, slot).expect("cut the slot")
}

/// A thin region box around the slot MOUTH (the four edges at z = 20 around the opening):
/// x 8..32, y 10..20, z 18..22. It fully encloses the 4 mouth edges and nothing else whole
/// (the block's outer top edges run x 0..40 / y 0..30; the slot's vertical edges reach
/// down to z = 5).
fn mouth_region(b: &mut OcctBackend) -> Handle {
    let r = b.box3(24.0, 10.0, 4.0).expect("region");
    b.translate(r, 8.0, 10.0, 18.0).expect("place region")
}

/// A region enclosing the WHOLE part.
fn everything_region(b: &mut OcctBackend) -> Handle {
    let r = b.box3(60.0, 50.0, 40.0).expect("region");
    b.translate(r, -10.0, -10.0, -10.0).expect("place region")
}

#[test]
fn mouth_region_selects_exactly_the_four_slot_mouth_edges() {
    let mut b = OcctBackend::new();
    let part = slotted_block(&mut b);
    let region = mouth_region(&mut b);
    assert_eq!(
        b.edges_in_region(part, region).expect("classify"),
        4,
        "the mouth region must select exactly the 4 slot-mouth edges"
    );
    // A region around the whole part selects every sharp edge: the block's 12 plus the
    // slot's 4 mouth + 4 vertical + 4 floor edges.
    let all = everything_region(&mut b);
    assert_eq!(b.edges_in_region(part, all).expect("classify"), 24);
}

#[test]
fn fillet_in_rounds_only_the_mouth_edges_of_a_cut_part() {
    let mut b = OcctBackend::new();
    let part = slotted_block(&mut b);
    let region = mouth_region(&mut b);
    let raw = b.volume(part).expect("raw volume");
    let r = 1.0;
    let rounded = b.fillet_in(part, region, r).expect("fillet_in on a post-boolean solid");
    let vol = b.volume(rounded).expect("rounded volume");
    // A convex 90° edge of length L rounded at r removes (1 − π/4)·r²·L; the mouth
    // perimeter is 2·(20 + 6) = 52 mm. Corner blends shift it slightly, so allow ±50 %.
    let expected = (1.0 - std::f64::consts::FRAC_PI_4) * r * r * 52.0;
    let removed = raw - vol;
    assert!(
        removed > 0.5 * expected && removed < 1.5 * expected,
        "fillet_in must remove ~{expected:.2} mm³ (the mouth edges only), removed {removed:.3}"
    );
    // Rounding EVERY edge removes strictly more material: the region really limited it.
    let all = everything_region(&mut b);
    let everything = b.fillet_in(part, all, r).expect("fillet every edge");
    let vol_all = b.volume(everything).expect("all-rounded volume");
    assert!(
        (raw - vol_all) > removed + 1.0,
        "the all-edges round ({}) must remove more than the region round ({removed})",
        raw - vol_all
    );
}

#[test]
fn chamfer_in_bevels_only_the_mouth_edges() {
    let mut b = OcctBackend::new();
    let part = slotted_block(&mut b);
    let region = mouth_region(&mut b);
    let raw = b.volume(part).expect("raw volume");
    let d = 1.0;
    let bevelled = b.chamfer_in(part, region, d).expect("chamfer_in on a post-boolean solid");
    let removed = raw - b.volume(bevelled).expect("bevelled volume");
    // A symmetric 45° chamfer of setback d on a convex 90° edge removes d²/2 per mm.
    let expected = 0.5 * d * d * 52.0;
    assert!(
        removed > 0.5 * expected && removed < 1.5 * expected,
        "chamfer_in must remove ~{expected:.2} mm³, removed {removed:.3}"
    );
}

#[test]
fn a_region_that_misses_every_edge_is_coded_e0483() {
    let mut b = OcctBackend::new();
    let part = slotted_block(&mut b);
    let far = b.box3(5.0, 5.0, 5.0).expect("region");
    let far = b.translate(far, 100.0, 100.0, 100.0).expect("place region");
    assert_eq!(b.edges_in_region(part, far).expect("classify"), 0);
    let err = b.fillet_in(part, far, 1.0).expect_err("an empty selection must fail");
    assert_eq!(err.code.as_deref(), Some("E0483"), "got: {err:?}");
    let err = b.chamfer_in(part, far, 1.0).expect_err("an empty selection must fail");
    assert_eq!(err.code.as_deref(), Some("E0483"), "got: {err:?}");
}

#[test]
fn an_edge_only_partly_inside_the_region_is_not_selected() {
    // A region covering HALF of the mouth's long edges (x 8..20) contains only the short
    // mouth edge at x = 10 entirely.
    let mut b = OcctBackend::new();
    let part = slotted_block(&mut b);
    let half = b.box3(12.0, 10.0, 4.0).expect("region");
    let half = b.translate(half, 8.0, 10.0, 18.0).expect("place region");
    assert_eq!(b.edges_in_region(part, half).expect("classify"), 1);
}

#[test]
fn a_union_region_selects_per_solid_and_a_gap_breaks_containment() {
    let mut b = OcctBackend::new();
    let part = slotted_block(&mut b);
    // Mouth region + a thin box along the outer top edge y = 0, z = 20 (x 0..40).
    let mouth = mouth_region(&mut b);
    let rim = b.box3(42.0, 2.0, 2.0).expect("rim region");
    let rim = b.translate(rim, -1.0, -1.0, 19.0).expect("place rim region");
    let both = b.compound(&[mouth, rim]).expect("compound region");
    assert_eq!(b.edges_in_region(part, both).expect("classify"), 5);
    // Two rim boxes with a GAP at x 19..21: the 40 mm edge lies in neither solid whole,
    // so it is NOT selected even though every 5 mm sample might land in one of them.
    let left = b.box3(20.0, 2.0, 2.0).expect("left");
    let left = b.translate(left, -1.0, -1.0, 19.0).expect("place left");
    let right = b.box3(20.0, 2.0, 2.0).expect("right");
    let right = b.translate(right, 21.0, -1.0, 19.0).expect("place right");
    let gapped = b.compound(&[left, right]).expect("gapped region");
    assert_eq!(b.edges_in_region(part, gapped).expect("classify"), 0);
}

#[test]
fn already_smooth_edges_are_skipped_so_a_fully_filleted_box_selects_nothing() {
    // After an all-edges fillet every edge is a TANGENT (G1) boundary — nothing sharp is
    // left to round, so a region over the whole part selects zero edges (E0483), instead
    // of handing BRepFilletAPI an edge it cannot round.
    let mut b = OcctBackend::new();
    let cube = b.box3(20.0, 20.0, 20.0).expect("cube");
    let smooth = b.fillet(cube, 3.0).expect("all-edges fillet");
    let all = everything_region(&mut b);
    assert_eq!(b.edges_in_region(smooth, all).expect("classify"), 0);
    let err = b.fillet_in(smooth, all, 1.0).expect_err("nothing sharp to round");
    assert_eq!(err.code.as_deref(), Some("E0483"));
}

#[test]
fn a_drilled_hole_mouth_curved_edge_is_selected_and_rounded() {
    // The circular mouth of a blind hole is a CURVED sharp edge (top face × cylinder);
    // the cylinder's seam is a single-face edge and is skipped.
    let mut b = OcctBackend::new();
    let block = b.box3(30.0, 30.0, 10.0).expect("block");
    let drill = b.cylinder(8.0, 8.0).expect("drill");
    let drill = b.translate(drill, 15.0, 15.0, 4.0).expect("place drill");
    let part = b.cut(block, drill).expect("drill the hole");
    let region = b.box3(12.0, 12.0, 2.0).expect("region");
    let region = b.translate(region, 9.0, 9.0, 9.0).expect("place region");
    let n = b.edges_in_region(part, region).expect("classify");
    assert!(n >= 1, "the hole mouth must be selected, got {n} edges");
    let raw = b.volume(part).expect("raw");
    let rounded = b.fillet_in(part, region, 1.0).expect("round the hole mouth");
    assert!(b.volume(rounded).expect("rounded") < raw);
}

#[test]
fn a_selection_that_would_propagate_along_a_tangent_chain_is_e0483() {
    // A stadium (rounded-end) slot: its mouth is a TANGENT-continuous chain of 2 lines +
    // 2 arcs. A region covering only one straight mouth edge would make the kernel round
    // the whole chain — edges outside the region — so it must be refused, not done
    // silently.
    let src = r#"
        fn main() { process fdm; emit part(); }
        fn part() -> Solid {
            let block = box(40.0mm, 30.0mm, 10.0mm);
            // A stadium tool from TRUE arcs (cylinders) tangent to a box: x 10..30, y 11..19.
            let slot = fuse(move(box(12.0mm, 8.0mm, 8.0mm), 14.0mm, 11.0mm, 4.0mm),
                            move(cylinder(8.0mm, 8.0mm, datum_z()), 14.0mm, 15.0mm, 4.0mm),
                            move(cylinder(8.0mm, 8.0mm, datum_z()), 26.0mm, 15.0mm, 4.0mm));
            // Encloses ONLY the straight mouth edge y = 19, x 14..26, z = 10.
            let region = move(box(13.0mm, 2.0mm, 2.0mm), 13.5mm, 18.0mm, 9.0mm);
            return fillet_in(cut(block, slot), 0.5mm, region);
        }
    "#;
    let result = compile(src);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let mut backend = OcctBackend::new();
    let err = lower(result.design.as_ref().unwrap(), &mut backend)
        .expect_err("a tangent-chain escape must not round silently");
    assert!(
        err.iter()
            .any(|d| d.code.as_deref() == Some("E0483") && d.message.contains("tangent chain")),
        "expected the E0483 tangent-chain refusal (not an empty selection), got {:?}",
        err.iter().map(|d| (&d.code, &d.message)).collect::<Vec<_>>()
    );
}

#[test]
fn fillet_in_end_to_end_on_a_cut_part_and_e0430_for_an_oversized_radius() {
    let ok = r#"
        fn main() { process fdm; emit tub(); }
        fn tub() -> Solid {
            let slotted = cut(box(40.0mm, 30.0mm, 20.0mm),
                              move(box(20.0mm, 6.0mm, 16.0mm), 10.0mm, 12.0mm, 5.0mm));
            let mouth = move(box(24.0mm, 10.0mm, 4.0mm), 8.0mm, 10.0mm, 18.0mm);
            return fillet_in(slotted, 1.0mm, mouth);
        }
    "#;
    let result = compile(ok);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let mut backend = OcctBackend::new();
    let h = lower(result.design.as_ref().unwrap(), &mut backend).expect("fillet_in lowers");
    assert!(backend.volume(h).expect("volume") < 40.0 * 30.0 * 20.0 - 20.0 * 6.0 * 15.0);

    // A 20 mm radius is deeper than the 15 mm slot and wider than the 10 mm wall: a
    // kernel failure, E0430, naming the radius and the selected edge count.
    let too_big = ok.replace("1.0mm, mouth", "20.0mm, mouth");
    let result = compile(&too_big);
    assert!(result.accepted());
    let mut backend = OcctBackend::new();
    let err = lower(result.design.as_ref().unwrap(), &mut backend).expect_err("oversized radius");
    let d = err
        .iter()
        .find(|d| d.code.as_deref() == Some("E0430"))
        .unwrap_or_else(|| panic!("expected E0430, got {err:?}"));
    assert!(d.message.contains("radius 20mm"), "message names the radius: {}", d.message);
    assert!(d.message.contains("4 selected edge"), "message names the count: {}", d.message);
}

#[test]
fn moved_base_and_region_select_the_same_edges() {
    // The selection is geometric: moving the part AND its region together selects the
    // same edges and removes the same material.
    let mut b = OcctBackend::new();
    let part = slotted_block(&mut b);
    let region = mouth_region(&mut b);
    let moved_part = b.translate(part, 7.0, -3.0, 11.0).expect("move part");
    let moved_region = b.translate(region, 7.0, -3.0, 11.0).expect("move region");
    assert_eq!(b.edges_in_region(moved_part, moved_region).expect("classify"), 4);
    let a = b.fillet_in(part, region, 1.0).expect("round");
    let m = b.fillet_in(moved_part, moved_region, 1.0).expect("round moved");
    let (va, vm) = (b.volume(a).unwrap(), b.volume(m).unwrap());
    assert!((va - vm).abs() < 1e-6, "same geometry after a rigid move: {va} vs {vm}");
}

#[test]
fn fillet_in_is_deterministic_across_independent_backends() {
    let run = || {
        let mut b = OcctBackend::new();
        let part = slotted_block(&mut b);
        let region = mouth_region(&mut b);
        let h = b.fillet_in(part, region, 1.2).expect("round");
        (b.edges_in_region(part, region).unwrap(), b.volume(h).unwrap())
    };
    let (n1, v1) = run();
    let (n2, v2) = run();
    assert_eq!(n1, n2);
    assert_eq!(v1.to_bits(), v2.to_bits(), "same source => same geometry: {v1} vs {v2}");
}

#[test]
fn an_edge_leaving_a_notched_region_between_samples_is_not_selected() {
    // The block's outer top edge y = 0, z = 20 runs x 0..40 and is sampled every 5 mm. A
    // NON-convex region (a bar along it with a 1 mm notch at x 2..3, between the x = 0 and
    // x = 5 samples) does not contain the edge whole: its crossings with the region
    // boundary are computed, so the excursion is seen.
    let mut b = OcctBackend::new();
    let part = slotted_block(&mut b);
    let bar = b.box3(42.0, 2.0, 2.0).expect("bar");
    let bar = b.translate(bar, -1.0, -1.0, 19.0).expect("place bar");
    assert_eq!(b.edges_in_region(part, bar).expect("classify"), 1, "the whole bar holds it");
    let notch = b.box3(1.0, 4.0, 4.0).expect("notch");
    let notch = b.translate(notch, 2.0, -2.0, 18.0).expect("place notch");
    let notched = b.cut(bar, notch).expect("notched bar");
    assert_eq!(
        b.edges_in_region(part, notched).expect("classify"),
        0,
        "an edge that leaves the region (even between samples) is not entirely inside it"
    );
}

#[test]
fn a_shallow_ridge_the_kernel_would_decline_is_treated_as_smooth() {
    // A prism whose roof bends by only 4° at a ridge (two 2° slopes): BRepFilletAPI treats
    // such an edge as tangent and would silently decline it, so the selection skips it as
    // smooth (≈ 0.1 rad threshold) instead of "rounding" it to no effect.
    let mut b = OcctBackend::new();
    let rise = 20.0 * 2.0_f64.to_radians().tan();
    let face = b
        .profile(&[(0.0, 0.0), (40.0, 0.0), (40.0, 10.0), (20.0, 10.0 + rise), (0.0, 10.0)])
        .expect("house profile");
    let prism = b.extrude(face, 10.0).expect("prism");
    let ridge = b.box3(2.0, 2.0, 12.0).expect("ridge region");
    let ridge = b.translate(ridge, 19.0, 9.7, -1.0).expect("place ridge region");
    assert_eq!(b.edges_in_region(prism, ridge).expect("classify"), 0, "the ridge is smooth");
    // The sharp vertical corner at (40, 0) is still selected next to it.
    let corner = b.box3(2.0, 2.0, 12.0).expect("corner region");
    let corner = b.translate(corner, 39.0, -1.0, -1.0).expect("place corner region");
    let both = b.compound(&[ridge, corner]).expect("both regions");
    assert_eq!(b.edges_in_region(prism, both).expect("classify"), 1);
    let rounded = b.fillet_in(prism, both, 1.0).expect("round the sharp corner only");
    assert!(b.volume(rounded).unwrap() < b.volume(prism).unwrap());
}
