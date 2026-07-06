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
    canonicalize_axis_sign, infer_mating_axis, ContactClass, MateInference, MateTol,
    E_INTERPENETRATING_START, E_NO_MATING_AXIS,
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

/// A compile-time reminder that the widened `MateMeasurement` carries the new axis fields —
/// if the struct shape changes this stops compiling.
#[allow(dead_code)]
fn _axis_fields_present(m: &MateMeasurement) -> ([f64; 3], [f64; 3]) {
    (m.axis_dir, m.axis_loc)
}
