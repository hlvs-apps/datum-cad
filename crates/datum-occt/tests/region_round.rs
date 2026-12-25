//! Region-selected edge rounding — `fillet_in(solid, r, region)` / `chamfer_in(solid, d,
//! region)` — against the REAL OCCT kernel.
//!
//! The selection is geometric (an edge lying ENTIRELY inside-or-on one region solid, sharp,
//! manifold), so it must work on a POST-BOOLEAN solid — the gap `fillet_edges` (box tags
//! only, E0434 after any boolean) cannot cover. These tests pin the containment rule, the
//! E0483 region guard (empty selection / tangent-chain escape), the E0430/E0433 failure
//! mapping, and determinism. They assert measured geometry (edge counts, volumes), never
//! bytes (OCCT geometry is not bit-reproducible across platforms).

mod common;

use common::splines::{plate, Spline};
use common::tessellated::read;
use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_core::text::{Area, Edge, Loop, LoopVertex};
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
    let rounded = b
        .fillet_in(part, region, r)
        .expect("fillet_in on a post-boolean solid");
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
    let bevelled = b
        .chamfer_in(part, region, d)
        .expect("chamfer_in on a post-boolean solid");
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
    let err = b
        .fillet_in(part, far, 1.0)
        .expect_err("an empty selection must fail");
    assert_eq!(err.code.as_deref(), Some("E0483"), "got: {err:?}");
    // The message is complete (the rule) and says nothing is even close.
    assert!(
        err.message.contains("region selects no edges"),
        "{}",
        err.message
    );
    assert!(
        err.message
            .contains("no sharp edge of the solid even touches the region"),
        "{}",
        err.message
    );
    let err = b
        .chamfer_in(part, far, 1.0)
        .expect_err("an empty selection must fail");
    assert_eq!(err.code.as_deref(), Some("E0483"), "got: {err:?}");
}

#[test]
fn an_empty_selection_names_the_edges_poking_out_of_the_region() {
    // A region x 12..28 is SHORTER than the mouth's long edges (x 10..30): nothing is
    // selected, and the message names the two long mouth edges that cross its boundary
    // (midpoint + length, geometric order) — the edges the author meant to cover.
    let mut b = OcctBackend::new();
    let part = slotted_block(&mut b);
    let short = b.box3(16.0, 10.0, 4.0).expect("region");
    let short = b.translate(short, 12.0, 10.0, 18.0).expect("place region");
    assert_eq!(b.edges_in_region(part, short).expect("classify"), 0);
    let err = b
        .fillet_in(part, short, 1.0)
        .expect_err("nothing lies wholly inside");
    assert_eq!(err.code.as_deref(), Some("E0483"), "got: {err:?}");
    assert!(
        err.message.contains(
            "2 sharp edge(s) cross the region's boundary (partly inside): \
             [(20, 12, 20) L=20mm; (20, 18, 20) L=20mm]"
        ),
        "{}",
        err.message
    );
}

// Value: protects=every edge of a part that lies in a region is found, also where the region is a pin rounded
// by more than half its radius that stands askew; fails_when=what lies outside the kernel's box of the
// region counts as outside of it: 4 of 12 edges were rounded, without a word; why_new=no other region
// has a surface whose box the kernel makes too small; seam=add_box, load_region_solids; no_claim=none
#[test]
fn a_rounded_pin_that_stands_askew_holds_what_lies_in_it() {
    let mut b = OcctBackend::new();
    let part = b.box3(1.0, 1.0, 1.0).expect("part");
    let part = b.translate(part, 16.5, -0.5, 23.6).expect("placed");
    let pin = b.cylinder(20.0, 30.0).expect("pin");
    let pin = b.fillet(pin, 6.0).expect("rounded");
    let region = b
        .locate(pin, [0.0, 1.0, 0.0], 45f64.to_radians(), [0.0; 3])
        .expect("askew");
    assert_eq!(b.edges_in_region(part, region).expect("told"), 12);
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
    let rim = b
        .translate(rim, -1.0, -1.0, 19.0)
        .expect("place rim region");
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
    let err = b
        .fillet_in(smooth, all, 1.0)
        .expect_err("nothing sharp to round");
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
    let rounded = b
        .fillet_in(part, region, 1.0)
        .expect("round the hole mouth");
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
        err.iter()
            .map(|d| (&d.code, &d.message))
            .collect::<Vec<_>>()
    );
    // The refusal says WHERE the chain leaves the region and names the selected edge
    // (midpoint + length), with the op prefix added once by the lowering.
    let d = err
        .iter()
        .find(|d| d.code.as_deref() == Some("E0483"))
        .expect("E0483");
    assert!(
        d.message
            .starts_with("fillet_in: the round would propagate"),
        "{}",
        d.message
    );
    assert!(
        d.message
            .contains("the chain leaves the region at the edge ("),
        "{}",
        d.message
    );
    assert!(
        d.message.contains("selected: [(20, 19, 10) L=12mm]"),
        "{}",
        d.message
    );
    assert!(d.message.contains("cannot stop part-way"), "{}", d.message);
    // Deterministic: an independent backend produces the identical message.
    let mut again = OcctBackend::new();
    let err2 = lower(result.design.as_ref().unwrap(), &mut again).expect_err("same refusal");
    let d2 = err2
        .iter()
        .find(|d| d.code.as_deref() == Some("E0483"))
        .expect("E0483");
    assert_eq!(d.message, d2.message);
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
    assert!(
        d.message.contains("radius 20mm"),
        "message names the radius: {}",
        d.message
    );
    assert!(
        d.message.contains("4 selected edge"),
        "message names the count: {}",
        d.message
    );
    // ... and the edges themselves, by midpoint + length in geometric order ...
    assert!(
        d.message.contains(
            "4 selected edge(s) [(10, 15, 20) L=6mm; (20, 12, 20) L=20mm; (20, 18, 20) L=20mm; \
             (30, 15, 20) L=6mm]"
        ),
        "message lists the selected edges: {}",
        d.message
    );
    // ... and a diagnosis: the kernel's failing tangent chain / corner, or (four separate
    // chains here) which chain fails on its own.
    assert!(
        d.message.contains("tangent chain") || d.message.contains("problem corner"),
        "message diagnoses the failure: {}",
        d.message
    );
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
    assert_eq!(
        b.edges_in_region(moved_part, moved_region)
            .expect("classify"),
        4
    );
    let a = b.fillet_in(part, region, 1.0).expect("round");
    let m = b
        .fillet_in(moved_part, moved_region, 1.0)
        .expect("round moved");
    let (va, vm) = (b.volume(a).unwrap(), b.volume(m).unwrap());
    assert!(
        (va - vm).abs() < 1e-6,
        "same geometry after a rigid move: {va} vs {vm}"
    );
}

#[test]
fn fillet_in_is_deterministic_across_independent_backends() {
    let run = || {
        let mut b = OcctBackend::new();
        let part = slotted_block(&mut b);
        let region = mouth_region(&mut b);
        let h = b.fillet_in(part, region, 1.2).expect("round");
        (
            b.edges_in_region(part, region).unwrap(),
            b.volume(h).unwrap(),
        )
    };
    let (n1, v1) = run();
    let (n2, v2) = run();
    assert_eq!(n1, n2);
    assert_eq!(
        v1.to_bits(),
        v2.to_bits(),
        "same source => same geometry: {v1} vs {v2}"
    );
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
    assert_eq!(
        b.edges_in_region(part, bar).expect("classify"),
        1,
        "the whole bar holds it"
    );
    let notch = b.box3(1.0, 4.0, 4.0).expect("notch");
    let notch = b.translate(notch, 2.0, -2.0, 18.0).expect("place notch");
    let notched = b.cut(bar, notch).expect("notched bar");
    assert_eq!(
        b.edges_in_region(part, notched).expect("classify"),
        0,
        "an edge that leaves the region (even between samples) is not entirely inside it"
    );
}

/// The cubic curve from (0, 0) to (100, 0) with these two poles between.
type Bend = [(f64, f64); 2];

fn at(bend: Bend, t: f64) -> (f64, f64) {
    let s = 1.0 - t;
    let of = |p: f64, q: f64, end: f64| 3.0 * s * s * t * p + 3.0 * s * t * t * q + t * t * t * end;
    let [first, second] = bend;
    (of(first.0, second.0, 100.0), of(first.1, second.1, 0.0))
}

/// The plate over y = 0..40 with that curve for its edge at y = 0, 10 mm thick.
fn plate_with_a_bent_edge(b: &mut OcctBackend, [first, second]: Bend) -> Handle {
    let vertex = |at, edge| LoopVertex { at, edge };
    let outer = Loop {
        vertices: vec![
            vertex((0.0, 0.0), Edge::Cubic { first, second }),
            vertex((100.0, 0.0), Edge::Line),
            vertex((100.0, 40.0), Edge::Line),
            vertex((0.0, 40.0), Edge::Line),
        ],
    };
    let holes = Vec::new();
    let face = b.profile_area(&Area { outer, holes }).expect("face");
    b.extrude(face, 10.0).expect("plate")
}

/// A bar round the bent top edge of that plate, without the notch over `x` and `y`. It has a small hole
/// with a spline wall far from the edge.
fn notched_bar(b: &mut OcctBackend, x: [f64; 2], y: [f64; 2]) -> Handle {
    let bar = b.box3(110.0, 65.0, 2.0).expect("bar");
    let bar = b.translate(bar, -5.0, -30.0, 9.0).expect("placed");
    let notch = b.box3(x[1] - x[0], y[1] - y[0], 4.0).expect("notch");
    let notch = b.translate(notch, x[0], y[0], 8.0).expect("placed");
    let round = [(51.0, 32.0), (50.0, 33.0), (48.5, 32.0), (50.0, 31.0)];
    let hole = b.profile_spline(&round).expect("outline");
    let hole = b.extrude(hole, 20.0).expect("hole");
    let tools = b.compound(&[notch, hole]).expect("tools");
    b.cut(bar, tools).expect("region")
}

// Value: protects=an edge that bends out of a region with a free-form face is not taken for one inside, nor
// one inside for one that leaves; fails_when=the edge is replaced by chords that lie beside it: an S whose
// middle is on its chord is one chord to the kernel, and the edge was rounded across a slot 2.9 mm away
// from that; why_new=the notch above is met by a straight edge; seam=edge_stays_inside, Chords::ends;
// no_claim=none
#[test]
fn a_bent_edge_that_leaves_a_free_form_region_is_not_selected() {
    let random = |k: u32, from: f64, to: f64| {
        from + (to - from) * f64::from(k.wrapping_mul(2_654_435_761) >> 8) / f64::from(1u32 << 24)
    };
    // The S with a notch on its first bend and one beside it, a curve that is nearly straight and runs much
    // faster at one end, and some others with a small notch about one of their places.
    let s = [(33.0, 10.0), (67.0, -10.0)];
    let mut bends = vec![
        (s, [20.0, 21.5], [1.0, 9.0]),
        (s, [20.0, 21.5], [-9.0, 1.0]),
        ([(3.0, 0.004), (10.0, 0.01)], [40.0, 40.5], [-1.0, 1.0]),
    ];
    for k in 0..40 {
        let part = |i: u32, from, to| random(8 * k + i + 1, from, to);
        let bend = [
            (part(0, 5.0, 60.0), part(1, -25.0, 25.0)),
            (part(2, 40.0, 95.0), part(3, -25.0, 25.0)),
        ];
        let wide = part(4, 0.3, 2.0);
        let (x, y) = at(bend, part(5, 0.05, 0.95));
        let (x, y) = (x + part(6, -wide, wide), y + 1.5 * part(7, -wide, wide));
        bends.push((bend, [x, x + wide], [y, y + wide]));
    }
    let (mut inside, mut outside) = (0, 0);
    for (bend, x, y) in bends {
        // How deep the curve runs into the notch, by its formula.
        let deepest = (0..=20_000)
            .map(|i| {
                let (u, v) = at(bend, f64::from(i) / 20_000.0);
                (u - x[0]).min(x[1] - u).min(v - y[0]).min(y[1] - v)
            })
            .fold(f64::NEG_INFINITY, f64::max);
        if deepest.abs() < 0.01 {
            continue; // too close to say
        }
        let mut b = OcctBackend::new();
        let plate = plate_with_a_bent_edge(&mut b, bend);
        let region = notched_bar(&mut b, x, y);
        let selected = b.edges_in_region(plate, region).expect("told");
        assert_eq!(
            selected,
            usize::from(deepest < 0.0),
            "poles {bend:?}, a notch over {x:?} {y:?}, {deepest} mm deep in it"
        );
        *(if deepest < 0.0 {
            &mut inside
        } else {
            &mut outside
        }) += 1;
    }
    assert!(inside >= 10 && outside >= 10, "{inside} and {outside}");
}

// Value: protects=an edge of high degree that winds between the places where it meets its chord is seen to
// leave the region there; fails_when=the chord is taken for the edge where the ends, the middle and the
// quarters of a piece lie on it: the edge was rounded across a notch 0.05 mm away from the chord; why_new=a
// cubic edge has no such piece; seam=edge_stays_inside, Chords::off; no_claim=none
#[test]
fn an_edge_that_winds_about_its_chord_is_seen_to_leave_the_region() {
    // y = 0.04 (1 - t)^12 (32t)(32t - 1)..(32t - 4) over x = 100t: on the chord at every 32nd up to an
    // eighth, and nearly 0.1 mm beside it at t = 1/64. As a Bezier curve: products of its factors' poles.
    let mut y = vec![0.04];
    let times = |y: &[f64], [a, b]: [f64; 2]| -> Vec<f64> {
        let n = y.len();
        (0..=n)
            .map(|k| {
                let share = k as f64 / n as f64;
                let old = if k < n { (1.0 - share) * a * y[k] } else { 0.0 };
                old + if k > 0 { share * b * y[k - 1] } else { 0.0 }
            })
            .collect()
    };
    for k in 0..5 {
        y = times(&y, [f64::from(-k), f64::from(32 - k)]);
    }
    for _ in 0..12 {
        y = times(&y, [1.0, 0.0]);
    }
    let n = (y.len() - 1) as f64;
    let poles = (y.iter().enumerate())
        .map(|(i, y)| [100.0 * i as f64 / n, *y, 1.0])
        .collect();
    let edge = Spline {
        poles,
        inner: Vec::new(),
    };
    assert!((0..=4).all(|k| edge.at(f64::from(k) / 32.0)[1].abs() < 1e-9));
    assert!(edge.at(1.0 / 64.0)[1] > 0.08);

    let mut b = OcctBackend::new();
    let body = read(&mut b, &plate(&edge, 40.0, 10.0));
    // (Between the next two of those places it lies on the other side.)
    for (x, leaves) in [([1.4, 1.7], true), ([4.5, 4.8], false)] {
        let region = notched_bar(&mut b, x, [0.04, 3.0]);
        let selected = b.edges_in_region(body, region).expect("told");
        assert_eq!(selected, usize::from(!leaves), "a notch over {x:?}");
    }
}

#[test]
fn a_shallow_ridge_the_kernel_would_decline_is_treated_as_smooth() {
    // A prism whose roof bends by only 4° at a ridge (two 2° slopes): BRepFilletAPI treats
    // such an edge as tangent and would silently decline it, so the selection skips it as
    // smooth (≈ 0.1 rad threshold) instead of "rounding" it to no effect.
    let mut b = OcctBackend::new();
    let rise = 20.0 * 2.0_f64.to_radians().tan();
    let face = b
        .profile(&[
            (0.0, 0.0),
            (40.0, 0.0),
            (40.0, 10.0),
            (20.0, 10.0 + rise),
            (0.0, 10.0),
        ])
        .expect("house profile");
    let prism = b.extrude(face, 10.0).expect("prism");
    let ridge = b.box3(2.0, 2.0, 12.0).expect("ridge region");
    let ridge = b
        .translate(ridge, 19.0, 9.7, -1.0)
        .expect("place ridge region");
    assert_eq!(
        b.edges_in_region(prism, ridge).expect("classify"),
        0,
        "the ridge is smooth"
    );
    // The sharp vertical corner at (40, 0) is still selected next to it.
    let corner = b.box3(2.0, 2.0, 12.0).expect("corner region");
    let corner = b
        .translate(corner, 39.0, -1.0, -1.0)
        .expect("place corner region");
    let both = b.compound(&[ridge, corner]).expect("both regions");
    assert_eq!(b.edges_in_region(prism, both).expect("classify"), 1);
    let rounded = b
        .fillet_in(prism, both, 1.0)
        .expect("round the sharp corner only");
    assert!(b.volume(rounded).unwrap() < b.volume(prism).unwrap());
}

// Value: protects=a round that the kernel cannot make is an error of ours, also where it has dropped the
// chain that fails; fails_when=its status is asked for by the number 0: the program crashed while it wrote
// the message; why_new=in the other failures the chain has a number; seam=kernel_fault_detail; no_claim=why
// the kernel cannot round the bracket
#[test]
fn a_failed_round_whose_chain_the_kernel_dropped_is_an_error() {
    let src = r#"
        fn main() { process fdm; emit bracket(); }
        fn bracket() -> Solid {
            let u = cut(box(50mm, 30mm, 40mm), move(box(40mm, 32mm, 40mm), 5mm, -1mm, 5mm));
            return fillet_in(u, 3mm, move(box(41mm, 31mm, 1mm), 4.5mm, -0.5mm, 4.5mm));
        }
    "#;
    let result = compile(src);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let mut backend = OcctBackend::new();
    let err = lower(result.design.as_ref().unwrap(), &mut backend).expect_err("no round");
    assert!(
        err.iter().any(|d| d.code.as_deref() == Some("E0430")),
        "{err:?}"
    );
}

/// A 60×30×20 block with a roomy slot (x 5..25, y 10..20, 10 deep) and a NARROW 2×1 slot
/// (x 35..55, y 14..16, z 19..20), plus one region covering both mouths.
fn two_slot_block(b: &mut OcctBackend) -> (Handle, Handle) {
    let block = b.box3(60.0, 30.0, 20.0).expect("block");
    let roomy = b.box3(20.0, 10.0, 11.0).expect("roomy tool");
    let roomy = b.translate(roomy, 5.0, 10.0, 10.0).expect("place roomy");
    let narrow = b.box3(20.0, 2.0, 2.0).expect("narrow tool");
    let narrow = b.translate(narrow, 35.0, 14.0, 19.0).expect("place narrow");
    let part = b.cut(block, roomy).expect("cut roomy");
    let part = b.cut(part, narrow).expect("cut narrow");
    let region = b.box3(56.0, 16.0, 2.0).expect("region");
    let region = b.translate(region, 2.0, 7.0, 19.0).expect("place region");
    (part, region)
}

/// The part of a kernel-failure message AFTER the failure itself — the diagnosis.
fn diagnosis_of(message: &str) -> &str {
    message
        .split_once("did not converge")
        .unwrap_or_else(|| panic!("names the kernel failure: {message}"))
        .1
}

#[test]
fn a_failing_round_names_the_tangent_chains_that_fail() {
    // A 1.5 mm round fits the roomy slot but not the narrow one, so the whole call fails —
    // and the message must point at the NARROW slot's chains, never the roomy one's.
    let mut b = OcctBackend::new();
    let (part, region) = two_slot_block(&mut b);

    // Fillet: the kernel's own fault report (faulty chains + their status).
    let err = b
        .fillet_in(part, region, 1.5)
        .expect_err("too big for the narrow slot");
    assert_eq!(
        err.code, None,
        "a kernel failure (E0430 upstream), not a region error"
    );
    assert!(
        err.message.contains("selected edge(s) [("),
        "lists the selection: {}",
        err.message
    );
    let diagnosis = diagnosis_of(&err.message);
    assert!(
        diagnosis.contains("fails ("),
        "the kernel's chain status: {diagnosis}"
    );
    assert!(
        diagnosis.contains("(45, 14, 20) L=20mm"),
        "a narrow-slot edge: {diagnosis}"
    );
    assert!(
        !diagnosis.contains("(15, 10, 20)"),
        "never blames the roomy slot: {diagnosis}"
    );

    // Chamfer: no kernel fault report, so each chain is tried alone on the original solid.
    let err = b
        .chamfer_in(part, region, 1.5)
        .expect_err("too big for the narrow slot");
    let diagnosis = diagnosis_of(&err.message);
    assert!(
        diagnosis.contains("fails on its own"),
        "solo-trial verdict: {diagnosis}"
    );
    assert!(
        diagnosis.contains("(45, 14, 20) L=20mm"),
        "a narrow-slot edge: {diagnosis}"
    );
    assert!(
        !diagnosis.contains("(15, 10, 20)"),
        "never blames the roomy slot: {diagnosis}"
    );

    // Deterministic: an independent backend writes the identical message.
    let mut again = OcctBackend::new();
    let (p2, r2) = two_slot_block(&mut again);
    let err2 = again.chamfer_in(p2, r2, 1.5).expect_err("same failure");
    assert_eq!(err.message, err2.message);
}
