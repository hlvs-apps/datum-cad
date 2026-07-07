//! End-to-end M1 ASSEMBLY-MOTION tests against the REAL OCCT kernel.
//!
//! The mating-axis + contact classification math is pure and unit-tested in
//! `datum-core::motion_infer` with synthetic inputs. These tests close the loop with the
//! actual b-rep kernel: they BUILD coaxial / offset / interpenetrating solid pairs, MEASURE
//! each part's dominant-cylinder axis (the widened `measure_mate`), centroid, gap, and
//! interference off real geometry, and feed those measurements to the inference — so the
//! recovered axis, its geometry-pinned sign, the coaxial gate, and the impossible-start guard
//! are exercised against b-reps OCCT actually built.
//!
//! Per the determinism caveat every measured-value assertion uses a TOLERANCE BAND, never
//! bit-exact equality.

use datum_core::geom::{GeometryBackend, Handle, MateMeasurement};
use datum_core::motion_infer::{
    canonicalize_axis_sign, infer_mating_axis, safe_sample_step, straight_separation, ContactClass,
    MateInference, MateTol, MatingAxis, SeparationOutcome, E_INTERPENETRATING_START,
    E_NO_MATING_AXIS,
};
use datum_occt::OcctBackend;

/// The world-space centroid PROXY (bbox center) of a solid — the deterministic centroid the
/// M1 sign canonicalization uses. Symmetric for the cylinders these tests build.
fn bbox_center(b: &mut OcctBackend, h: Handle) -> [f64; 3] {
    let bb = b.measure_bbox(h).expect("measure bbox");
    [
        0.5 * (bb.min[0] + bb.max[0]),
        0.5 * (bb.min[1] + bb.max[1]),
        0.5 * (bb.min[2] + bb.max[2]),
    ]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[test]
fn measure_mate_returns_the_dominant_cylinder_axis() {
    // A Ø12 x 18 cylinder built at the origin along +Z: its dominant OUTER cylinder axis is
    // the +Z line through the origin. `measure_mate` now RECOVERS that axis (it used to
    // discard it) — direction ≈ ±Z, and a point on the axis with x ≈ y ≈ 0.
    let mut b = OcctBackend::new();
    let cyl = b.cylinder(12.0, 18.0).expect("cylinder");
    let m = b.measure_mate(cyl, 0).expect("measure mate_outer");

    // Direction is the cylinder axis: parallel to Z (unoriented, so |z| ≈ 1), x ≈ y ≈ 0.
    assert!(
        m.axis_dir[2].abs() > 0.999,
        "axis direction is parallel to Z, got {:?}",
        m.axis_dir
    );
    assert!(m.axis_dir[0].abs() < 1e-6 && m.axis_dir[1].abs() < 1e-6);
    // The axis LINE passes through the Z axis: x ≈ y ≈ 0 (z is any point on the line).
    assert!(
        m.axis_loc[0].abs() < 1e-6 && m.axis_loc[1].abs() < 1e-6,
        "axis location is on the Z axis, got {:?}",
        m.axis_loc
    );
    // The diameter/depth the widening must NOT have perturbed.
    assert!((m.diameter - 12.0).abs() < 1e-3, "Ø ≈ 12, got {}", m.diameter);

    // DETERMINISM: a second measurement of the same solid recovers the same axis.
    let m2 = b.measure_mate(cyl, 0).expect("measure again");
    assert_eq!(m.axis_dir, m2.axis_dir, "same solid ⇒ same axis direction");
    assert_eq!(m.axis_loc, m2.axis_loc, "same solid ⇒ same axis location");
}

#[test]
fn axis_sign_is_pinned_from_geometry_not_the_kernel_convention() {
    // Two coaxial cylinders stacked along +Z: static below (z∈[0,10]), moving above
    // (z∈[10,20]). Whatever RAW (unoriented) axis the kernel reports for the static part, the
    // canonicalized sign must point from the static centroid toward the moving one — a fact of
    // the geometry, never the kernel's arbitrary convention.
    let mut b = OcctBackend::new();
    let stat = b.cylinder(12.0, 10.0).expect("static");
    let moving = b.cylinder(12.0, 10.0).expect("moving");
    let moving = b.translate(moving, 0.0, 0.0, 10.0).expect("stack moving above");

    let m_stat = b.measure_mate(stat, 0).expect("measure static");
    let c_stat = bbox_center(&mut b, stat);
    let c_moving = bbox_center(&mut b, moving);

    let dir = canonicalize_axis_sign(m_stat.axis_dir, c_stat, c_moving, 1e-3)
        .expect("a real axial offset makes the sign decidable");
    // Points static→moving, i.e. up (+Z), regardless of the raw kernel axis sign.
    assert!(
        dir[2] > 0.999,
        "canonicalized axis points static→moving (+Z), got {dir:?}"
    );
    let sep = [c_moving[0] - c_stat[0], c_moving[1] - c_stat[1], c_moving[2] - c_stat[2]];
    assert!(dot(dir, sep) > 0.0, "axis agrees with the static→moving offset");
}

#[test]
fn infer_mates_a_coaxial_contacting_pair() {
    // Static (z∈[0,10]) + moving (z∈[10,20]) coaxial cylinders that TOUCH at z=10: a real
    // coaxial-in-contact mate. The inference recovers a +Z mating axis (moving above static)
    // and classifies the pair as in contact — all from measured geometry.
    let mut b = OcctBackend::new();
    let stat = b.cylinder(12.0, 10.0).expect("static");
    let moving = b.cylinder(12.0, 10.0).expect("moving");
    let moving = b.translate(moving, 0.0, 0.0, 10.0).expect("stack above, touching");

    let m_stat = b.measure_mate(stat, 0).expect("measure static");
    let m_moving = b.measure_mate(moving, 0).expect("measure moving");
    let c_stat = bbox_center(&mut b, stat);
    let c_moving = bbox_center(&mut b, moving);
    let dist = b.distance(stat, moving).expect("distance");
    let cv = b.common_volume(stat, moving).expect("common volume");

    match infer_mating_axis(
        &m_stat, c_stat, &m_moving, c_moving, dist, cv, &MateTol::default(),
    ) {
        MateInference::Mated { axis, contact } => {
            assert_eq!(contact, ContactClass::Contact, "touching pair is in contact");
            assert!(axis.dir[2] > 0.999, "mating axis is +Z, got {:?}", axis.dir);
        }
        other => panic!("expected a Mated coaxial pair, got {other:?}"),
    }
}

#[test]
fn infer_rejects_an_interpenetrating_mounted_pose_as_impossible() {
    // Two coaxial Ø12 x 10 cylinders overlapping 8 mm (static z∈[0,10], moving z∈[2,12]): the
    // "mounted" pose already interpenetrates massively (~900 mm³ common volume), so it is not a
    // possible assembled state — the guard hard-rejects it (E0472), never inventing a motion.
    let mut b = OcctBackend::new();
    let stat = b.cylinder(12.0, 10.0).expect("static");
    let moving = b.cylinder(12.0, 10.0).expect("moving");
    let moving = b.translate(moving, 0.0, 0.0, 2.0).expect("overlap 8 mm");

    let m_stat = b.measure_mate(stat, 0).expect("measure static");
    let m_moving = b.measure_mate(moving, 0).expect("measure moving");
    let c_stat = bbox_center(&mut b, stat);
    let c_moving = bbox_center(&mut b, moving);
    let dist = b.distance(stat, moving).expect("distance");
    let cv = b.common_volume(stat, moving).expect("common volume");
    assert!(cv > 100.0, "the overlap has a large common volume, got {cv}");

    let out = infer_mating_axis(
        &m_stat, c_stat, &m_moving, c_moving, dist, cv, &MateTol::default(),
    );
    assert!(
        matches!(out, MateInference::Impossible { code, .. } if code == E_INTERPENETRATING_START),
        "an interpenetrating start is Impossible(E0472), got {out:?}"
    );
}

#[test]
fn infer_is_indeterminate_for_an_offset_parallel_pair() {
    // Static +Z cylinder at the origin; the moving cylinder is shifted 20 mm in X — its axis is
    // parallel to +Z but on a DIFFERENT line (offset-parallel), and the two are far apart. The
    // dominant cylinder does not explain a shared mating axis ⇒ Indeterminate (E0467), never a
    // confident wrong axis.
    let mut b = OcctBackend::new();
    let stat = b.cylinder(12.0, 10.0).expect("static");
    let moving = b.cylinder(12.0, 10.0).expect("moving");
    let moving = b.translate(moving, 20.0, 0.0, 5.0).expect("offset in X");

    let m_stat = b.measure_mate(stat, 0).expect("measure static");
    let m_moving = b.measure_mate(moving, 0).expect("measure moving");
    let c_stat = bbox_center(&mut b, stat);
    let c_moving = bbox_center(&mut b, moving);
    let dist = b.distance(stat, moving).expect("distance");
    let cv = b.common_volume(stat, moving).expect("common volume");

    let out = infer_mating_axis(
        &m_stat, c_stat, &m_moving, c_moving, dist, cv, &MateTol::default(),
    );
    assert!(
        matches!(out, MateInference::Indeterminate { code, .. } if code == E_NO_MATING_AXIS),
        "an offset-parallel pair is Indeterminate(E0467), got {out:?}"
    );
}

// ---- M2: straight-separation over REAL geometry -------------------------------------------

/// A +Z mating axis through the origin — the extraction sense used by the M2 tests (the
/// moving part is pulled up +Z out of the static plate).
fn plus_z_axis() -> MatingAxis {
    MatingAxis { dir: [0.0, 0.0, 1.0], loc: [0.0, 0.0, 0.0] }
}

#[test]
fn straight_separation_of_a_coaxial_slip_pair_clears_to_a_single_insert() {
    // A classic SLIP pair: a Ø30 x 4 plate with a coaxial Ø8 through-hole (the static), and a
    // Ø6 x 30 peg passing through it (the moving part). The peg is 2 mm smaller than the hole,
    // so pulling it straight up +Z never fouls the plate — a clean straight separation whose
    // assembly motion is a single [Insert] down the axis.
    let mut b = OcctBackend::new();
    // Static plate Ø30 x 4 (z∈[0,4]) with a coaxial Ø8 through-hole.
    let plate_blank = b.cylinder(30.0, 4.0).expect("plate blank");
    let hole = b.cylinder(8.0, 6.0).expect("hole tool");
    let hole = b.translate(hole, 0.0, 0.0, -1.0).expect("pierce fully through");
    let plate = b.cut(plate_blank, hole).expect("bore the through-hole");
    // Moving peg Ø6 x 30 (z∈[0,30]) coaxial through the hole (2 mm radial clearance).
    let peg = b.cylinder(6.0, 30.0).expect("peg");

    // Sanity: the mounted pose does NOT interpenetrate (a valid slip fit — the peg passes
    // freely through the hole).
    let cv = b.common_volume(plate, peg).expect("common volume");
    assert!(cv < 1.0, "a slip peg-through-hole barely overlaps, got {cv} mm³");

    // A conservative sampling step derived from the MEASURED mate feature (never coarser than
    // the flat ceiling) — the codex "step bounded by measured geometry".
    let m_peg = b.measure_mate(peg, 0).expect("measure peg");
    let safe_step = safe_sample_step(&[m_peg.depth]).expect("a real feature gives a safe step");

    // Retraction well beyond the peg's own extent so the retracted start is fully clear.
    let out = straight_separation(&mut b, peg, &[plate], plus_z_axis(), 45.0, safe_step);
    match out {
        SeparationOutcome::Slip { axis, insert_distance_mm } => {
            assert!(axis.dir[2] > 0.999, "extraction axis is +Z, got {:?}", axis.dir);
            assert!(insert_distance_mm > 0.0, "the single insert covers the seating travel");
        }
        other => panic!("a coaxial slip pair must clear to a Slip ([Insert]), got {other:?}"),
    }
}

#[test]
fn straight_separation_catches_a_thin_flange_trap_a_coarse_step_would_tunnel() {
    // A THIN-FEATURE trap: the moving part is a Ø6 shaft with a thin Ø12 flange (0.4 mm) part
    // way up; the static is a thin Ø30 plate (0.4 mm) with a Ø8 hole, sitting just ABOVE the
    // flange. The shaft slips through the hole, but the flange (wider than the hole) is trapped
    // UNDER the plate — a straight +Z pull collides. The collision window is only ~0.8 mm of
    // travel, so a flat coarse sweep could STEP OVER it (a false clear); the measured-step M2
    // sweep must catch it (Trapped, the hand-off to the M3 twist search) — never a false Slip.
    let mut b = OcctBackend::new();

    // Static plate Ø30 x 0.4 at z∈[10,10.4] with a Ø8 through-hole.
    let plate_blank = b.cylinder(30.0, 0.4).expect("plate blank");
    let plate_blank = b.translate(plate_blank, 0.0, 0.0, 10.0).expect("raise the plate");
    let hole = b.cylinder(8.0, 3.0).expect("hole tool");
    let hole = b.translate(hole, 0.0, 0.0, 9.0).expect("pierce through the plate");
    let plate = b.cut(plate_blank, hole).expect("bore the plate");

    // Moving part: a Ø6 x 30 shaft (z∈[0,30]) fused with a thin Ø12 x 0.4 flange at z∈[8,8.4]
    // (just below the plate). The flange is wider than the Ø8 hole ⇒ it cannot pass straight.
    let shaft = b.cylinder(6.0, 30.0).expect("shaft");
    let flange = b.cylinder(12.0, 0.4).expect("flange disc");
    let flange = b.translate(flange, 0.0, 0.0, 8.0).expect("seat the flange below the plate");
    let moving = b.fuse(shaft, flange).expect("weld the flange to the shaft");

    // Sanity: the mounted pose is a valid (non-interpenetrating) start — the flange sits in the
    // ~1.6 mm gap below the plate.
    let cv0 = b.common_volume(plate, moving).expect("common volume");
    assert!(cv0 < 1.0, "the mounted pose must not interpenetrate, got {cv0} mm³");

    // A conservative measured-scale step (0.25 mm) finer than the ~0.8 mm trap window: it must
    // land a sample inside the window and catch the collision.
    let out = straight_separation(&mut b, moving, &[plate], plus_z_axis(), 45.0, 0.25);
    assert!(
        matches!(out, SeparationOutcome::Trapped { .. }),
        "the thin-flange trap must be caught (Trapped → M3), never a false Slip, got {out:?}"
    );
}

/// A compile-time reminder that the widened `MateMeasurement` carries the new axis fields —
/// if the struct shape changes this stops compiling.
#[allow(dead_code)]
fn _axis_fields_present(m: &MateMeasurement) -> ([f64; 3], [f64; 3]) {
    (m.axis_dir, m.axis_loc)
}
