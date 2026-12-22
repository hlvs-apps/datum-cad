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

use datum_core::geom::{rounded_rect_outline, GeometryBackend, Handle, MateMeasurement};
use datum_core::insertion::rotate_about_axis;
use datum_core::motion_infer::{
    canonicalize_axis_sign, infer_mating_axis, infer_pair_motion, safe_sample_step,
    straight_separation, twist_to_unlock, ContactClass, MateInference, MateTol, MatingAxis,
    PairMotion, SeparationOutcome, TwistUnlock, E_AMBIGUOUS_UNLOCK, E_INTERPENETRATING_START,
    E_NO_MATING_AXIS, E_NO_UNLOCKING_TWIST,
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
    assert!(
        (m.diameter - 12.0).abs() < 1e-3,
        "Ø ≈ 12, got {}",
        m.diameter
    );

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
    let moving = b
        .translate(moving, 0.0, 0.0, 10.0)
        .expect("stack moving above");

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
    let sep = [
        c_moving[0] - c_stat[0],
        c_moving[1] - c_stat[1],
        c_moving[2] - c_stat[2],
    ];
    assert!(
        dot(dir, sep) > 0.0,
        "axis agrees with the static→moving offset"
    );
}

#[test]
fn infer_mates_a_coaxial_contacting_pair() {
    // Static (z∈[0,10]) + moving (z∈[10,20]) coaxial cylinders that TOUCH at z=10: a real
    // coaxial-in-contact mate. The inference recovers a +Z mating axis (moving above static)
    // and classifies the pair as in contact — all from measured geometry.
    let mut b = OcctBackend::new();
    let stat = b.cylinder(12.0, 10.0).expect("static");
    let moving = b.cylinder(12.0, 10.0).expect("moving");
    let moving = b
        .translate(moving, 0.0, 0.0, 10.0)
        .expect("stack above, touching");

    let m_stat = b.measure_mate(stat, 0).expect("measure static");
    let m_moving = b.measure_mate(moving, 0).expect("measure moving");
    let c_stat = bbox_center(&mut b, stat);
    let c_moving = bbox_center(&mut b, moving);
    let dist = b.distance(stat, moving).expect("distance");
    let cv = b.common_volume(stat, moving).expect("common volume");

    match infer_mating_axis(
        &m_stat,
        c_stat,
        &m_moving,
        c_moving,
        dist,
        cv,
        &MateTol::default(),
    ) {
        MateInference::Mated { axis, contact } => {
            assert_eq!(
                contact,
                ContactClass::Contact,
                "touching pair is in contact"
            );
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
    assert!(
        cv > 100.0,
        "the overlap has a large common volume, got {cv}"
    );

    let out = infer_mating_axis(
        &m_stat,
        c_stat,
        &m_moving,
        c_moving,
        dist,
        cv,
        &MateTol::default(),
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
    // dominant cylinder does not explain a shared mating axis ⇒ Indeterminate (E0481), never a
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
        &m_stat,
        c_stat,
        &m_moving,
        c_moving,
        dist,
        cv,
        &MateTol::default(),
    );
    assert!(
        matches!(out, MateInference::Indeterminate { code, .. } if code == E_NO_MATING_AXIS),
        "an offset-parallel pair is Indeterminate(E0481), got {out:?}"
    );
}

/// `part`, turned by `degrees` about the z axis, as it comes back from a STEP file.
fn turned_import(b: &mut OcctBackend, part: Handle, degrees: f64) -> Handle {
    let part = b
        .rotate(part, 0.0, 0.0, 1.0, degrees.to_radians())
        .expect("turn");
    let dir = tempfile::tempdir().expect("temp dir");
    let path = dir.path().join("part.step");
    b.write_step(part, &path).expect("export");
    b.import_step(&path).expect("import").0
}

// Value: protects=two parts of one outline, a tub and its lid, name the same corner as their mate at every angle, so that they have a mating axis; fails_when=corners that stand level are told apart by the last digits of their centroids, which differ from part to part (the tub and the lid turned by 45 deg named two corners: `robot-plan --infer` was E0481); why_new=every pair above has one outer cylinder each; seam=none; no_claim=parts of two outlines.
#[test]
fn a_tub_and_its_lid_name_the_same_corner_at_every_angle() {
    let mut b = OcctBackend::new();
    for size in [(50.0, 30.0, 5.0), (47.3, 31.1, 4.7), (33.3, 33.3, 3.3)] {
        let outline = rounded_rect_outline(size.0, size.1, size.2);
        let outline = b.profile_outline(&outline).expect("outline");
        let tub = b.extrude(outline, 20.0).expect("block");
        let bore = b.cylinder(8.0, 100.0).expect("bore");
        let bore = b.translate(bore, 0.0, 0.0, 2.0).expect("place");
        let tub = b.cut(tub, bore).expect("tub");
        let lid = b.extrude(outline, 3.0).expect("lid");
        let lid = b.translate(lid, 0.0, 0.0, 20.01).expect("place");
        // Two corners stand level in y, too, where a side or a diagonal lies along x.
        let (x, y): (f64, f64) = (size.0 / 2.0 - size.2, size.1 / 2.0 - size.2);
        let diagonal = y.atan2(x).to_degrees();
        // (Turned by -1e-4 deg, two corners differ by 5e-5 to 7e-5 mm in y: they stand level still.)
        let odd = [
            10.0,
            22.5,
            37.0,
            diagonal,
            -diagonal,
            90.0 - diagonal,
            -1e-4,
        ];
        for degrees in (0..24).map(|i| 15.0 * f64::from(i)).chain(odd) {
            let [tub, lid] = [tub, lid].map(|part| turned_import(&mut b, part, degrees));
            // The lowest y, then the lowest x, of the four corners.
            let (sin, cos) = degrees.to_radians().sin_cos();
            let want = [(x, y), (-x, y), (-x, -y), (x, -y)]
                .map(|(x, y)| [cos * x - sin * y, sin * x + cos * y])
                .into_iter()
                .reduce(|a, c| {
                    let level = (a[1] - c[1]).abs() < 1e-4;
                    let first = if level { c[0] < a[0] } else { c[1] < a[1] };
                    if first {
                        c
                    } else {
                        a
                    }
                })
                .expect("a corner");
            for part in [tub, lid] {
                let mate = b.measure_mate(part, 0).expect("a corner");
                for i in 0..2 {
                    assert!(
                        (mate.axis_loc[i] - want[i]).abs() < 1e-6,
                        "{size:?} turned by {degrees}: {:?} for {want:?}",
                        mate.axis_loc
                    );
                }
            }
            if degrees == 45.0 {
                let motion = infer_pair_motion(&mut b, tub, lid, &MateTol::default());
                assert!(matches!(motion, PairMotion::Slip { .. }), "{motion:?}");
            }
        }
    }
}

// ---- M2: straight-separation over REAL geometry -------------------------------------------

/// A +Z mating axis through the origin — the extraction sense used by the M2 tests (the
/// moving part is pulled up +Z out of the static plate).
fn plus_z_axis() -> MatingAxis {
    MatingAxis {
        dir: [0.0, 0.0, 1.0],
        loc: [0.0, 0.0, 0.0],
    }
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
    let hole = b
        .translate(hole, 0.0, 0.0, -1.0)
        .expect("pierce fully through");
    let plate = b.cut(plate_blank, hole).expect("bore the through-hole");
    // Moving peg Ø6 x 30 (z∈[0,30]) coaxial through the hole (2 mm radial clearance).
    let peg = b.cylinder(6.0, 30.0).expect("peg");

    // Sanity: the mounted pose does NOT interpenetrate (a valid slip fit — the peg passes
    // freely through the hole).
    let cv = b.common_volume(plate, peg).expect("common volume");
    assert!(
        cv < 1.0,
        "a slip peg-through-hole barely overlaps, got {cv} mm³"
    );

    // A conservative sampling step derived from the MEASURED mate feature (never coarser than
    // the flat ceiling) — the codex "step bounded by measured geometry".
    let m_peg = b.measure_mate(peg, 0).expect("measure peg");
    let safe_step = safe_sample_step(&[m_peg.depth]).expect("a real feature gives a safe step");

    // Retraction well beyond the peg's own extent so the retracted start is fully clear.
    let out = straight_separation(&mut b, peg, &[plate], plus_z_axis(), 45.0, safe_step);
    match out {
        SeparationOutcome::Slip {
            axis,
            insert_distance_mm,
        } => {
            assert!(
                axis.dir[2] > 0.999,
                "extraction axis is +Z, got {:?}",
                axis.dir
            );
            assert!(
                insert_distance_mm > 0.0,
                "the single insert covers the seating travel"
            );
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
    let plate_blank = b
        .translate(plate_blank, 0.0, 0.0, 10.0)
        .expect("raise the plate");
    let hole = b.cylinder(8.0, 3.0).expect("hole tool");
    let hole = b
        .translate(hole, 0.0, 0.0, 9.0)
        .expect("pierce through the plate");
    let plate = b.cut(plate_blank, hole).expect("bore the plate");

    // Moving part: a Ø6 x 30 shaft (z∈[0,30]) fused with a thin Ø12 x 0.4 flange at z∈[8,8.4]
    // (just below the plate). The flange is wider than the Ø8 hole ⇒ it cannot pass straight.
    let shaft = b.cylinder(6.0, 30.0).expect("shaft");
    let flange = b.cylinder(12.0, 0.4).expect("flange disc");
    let flange = b
        .translate(flange, 0.0, 0.0, 8.0)
        .expect("seat the flange below the plate");
    let moving = b.fuse(shaft, flange).expect("weld the flange to the shaft");

    // Sanity: the mounted pose is a valid (non-interpenetrating) start — the flange sits in the
    // ~1.6 mm gap below the plate.
    let cv0 = b.common_volume(plate, moving).expect("common volume");
    assert!(
        cv0 < 1.0,
        "the mounted pose must not interpenetrate, got {cv0} mm³"
    );

    // A conservative measured-scale step (0.25 mm) finer than the ~0.8 mm trap window: it must
    // land a sample inside the window and catch the collision.
    let out = straight_separation(&mut b, moving, &[plate], plus_z_axis(), 45.0, 0.25);
    assert!(
        matches!(out, SeparationOutcome::Trapped { .. }),
        "the thin-flange trap must be caught (Trapped → M3), never a false Slip, got {out:?}"
    );
}

// ---- M4: infer_pair_motion — the composed M1→M2→M3 orchestrator over REAL geometry --------

#[test]
fn infer_pair_motion_recovers_a_single_insert_for_a_coaxial_slip_pair() {
    // Two coaxial Ø12 cylinders stacked so they TOUCH at z=10 (static z∈[0,10], moving above
    // z∈[10,20]). The whole M1→M2 pipeline off real measurements: coaxial + in contact + a clean
    // straight pull ⇒ a slip mate whose motion is a single [Insert] up the +Z axis.
    let mut b = OcctBackend::new();
    let stat = b.cylinder(12.0, 10.0).expect("static");
    let moving = b.cylinder(12.0, 10.0).expect("moving");
    let moving = b
        .translate(moving, 0.0, 0.0, 10.0)
        .expect("stack above, touching");

    match infer_pair_motion(&mut b, stat, moving, &MateTol::default()) {
        PairMotion::Slip {
            axis,
            insert_distance_mm,
        } => {
            assert!(
                axis.dir[2] > 0.999,
                "extraction axis is +Z, got {:?}",
                axis.dir
            );
            assert!(
                insert_distance_mm > 0.0,
                "the single insert covers the seating travel"
            );
        }
        other => panic!("a coaxial slip pair must infer a single Insert, got {other:?}"),
    }
}

#[test]
fn infer_pair_motion_rejects_an_interpenetrating_mounted_pose() {
    // Two coaxial Ø12 cylinders overlapping 8 mm: the mounted pose already interpenetrates, so the
    // composed inference hard-rejects it as Impossible (E0472) — never a fabricated motion from an
    // impossible assembled state.
    let mut b = OcctBackend::new();
    let stat = b.cylinder(12.0, 10.0).expect("static");
    let moving = b.cylinder(12.0, 10.0).expect("moving");
    let moving = b.translate(moving, 0.0, 0.0, 2.0).expect("overlap 8 mm");

    let out = infer_pair_motion(&mut b, stat, moving, &MateTol::default());
    assert!(
        matches!(out, PairMotion::Impossible { code, .. } if code == E_INTERPENETRATING_START),
        "an interpenetrating mounted pose is Impossible(E0472), got {out:?}"
    );
}

#[test]
fn infer_pair_motion_is_deterministic() {
    // The composed inference is a deterministic function of the geometry: bit-identical outcome
    // across two runs over freshly-rebuilt, identical solids.
    let build = |b: &mut OcctBackend| -> (datum_core::geom::Handle, datum_core::geom::Handle) {
        let s = b.cylinder(12.0, 10.0).expect("static");
        let m = b.cylinder(12.0, 10.0).expect("moving");
        let m = b.translate(m, 0.0, 0.0, 10.0).expect("stack");
        (s, m)
    };
    let mut b = OcctBackend::new();
    let (s1, m1) = build(&mut b);
    let o1 = infer_pair_motion(&mut b, s1, m1, &MateTol::default());
    let (s2, m2) = build(&mut b);
    let o2 = infer_pair_motion(&mut b, s2, m2, &MateTol::default());
    assert_eq!(o1, o2, "same geometry ⇒ identical inferred motion");
}

/// A compile-time reminder that the widened `MateMeasurement` carries the new axis fields —
/// if the struct shape changes this stops compiling.
#[allow(dead_code)]
fn _axis_fields_present(m: &MateMeasurement) -> ([f64; 3], [f64; 3]) {
    (m.axis_dir, m.axis_loc)
}

// ---- M3: bounded twist search over a REAL synthetic bayonet -------------------------------
//
// A minimal but genuine bayonet, built from OCCT primitives (no revolve/groove needed):
//
//   ROOF PLATE (static)  an annular disc R13..20 at z∈[15,21] (Ø40 bored Ø26) — it BLOCKS a
//                        lug (which reaches R20) from being pulled straight up, EXCEPT through
//                        a radial ENTRY NOTCH cut through it at one angle.
//   PLUG (moving)        a Ø24 shaft (z∈[0,30], slips freely through the Ø26 bore) carrying one
//                        radial lug on +X (R10..20, z∈[9,14], BELOW the roof).
//
// MOUNTED pose: the lug sits at +X under the intact roof ⇒ a straight +Z pull is TRAPPED. Twisting
// the plug about the +Z bore axis until the lug aligns with the entry notch lets it pull straight
// out — exactly the [Insert, Twist] the search must recover from geometry alone.

/// Build the socket "roof" plate: an annular disc R13..20 at z∈[15,21], optionally with a radial
/// ENTRY NOTCH cut through it at `notch_deg`. With `None` the roof is fully closed (the lug is
/// trapped at EVERY angle — no twist can unlock it).
fn build_roof_plate(b: &mut OcctBackend, notch_deg: Option<f64>) -> Handle {
    let blank = b.cylinder(40.0, 6.0).expect("plate blank");
    let blank = b
        .translate(blank, 0.0, 0.0, 15.0)
        .expect("raise plate to z15");
    let hole = b.cylinder(26.0, 8.0).expect("bore tool");
    let hole = b.translate(hole, 0.0, 0.0, 14.0).expect("pierce the plate");
    let plate = b.cut(blank, hole).expect("bore the roof");
    match notch_deg {
        None => plate,
        Some(deg) => {
            // A radial channel through the wall on +X (R11..23, y∈[-7,7], z∈[13,23]), swung to
            // `deg`. It starts INSIDE the bore (R11) so the lug's inner corner clears the plate's
            // inner edge as the lug passes up — otherwise the rotated box lug grazes the annulus.
            let notch = b.box3(12.0, 14.0, 10.0).expect("notch cutter");
            let notch = b
                .translate(notch, 11.0, -7.0, 13.0)
                .expect("place notch on +X");
            let notch = b
                .rotate(notch, 0.0, 0.0, 1.0, deg.to_radians())
                .expect("swing the notch");
            b.cut(plate, notch).expect("cut the entry notch")
        }
    }
}

/// Build the plug: a Ø24 shaft (z∈[0,30]) with one radial lug on +X (R10..20, z∈[9,14]), fused
/// into one body — the moving part in its MOUNTED pose (lug at +X, under the intact roof).
fn build_plug(b: &mut OcctBackend) -> Handle {
    let shaft = b.cylinder(24.0, 30.0).expect("shaft");
    let lug = b.box3(10.0, 6.0, 5.0).expect("lug");
    let lug = b.translate(lug, 10.0, -3.0, 9.0).expect("place lug on +X");
    b.fuse(shaft, lug).expect("weld the lug to the shaft")
}

/// A rotation-blocking POST at the lug's z-level (R13..19, z∈[9,14]) at `deg`: a static the lug
/// sweeps INTO while twisting (a detent / stop), but which the mounted and unlock-angle SEATED
/// poses clear. Used only by the mid-twist-jam case.
fn build_post(b: &mut OcctBackend, deg: f64) -> Handle {
    let post = b.box3(6.0, 2.0, 5.0).expect("post");
    let post = b
        .translate(post, 13.0, -1.0, 9.0)
        .expect("place post on +X");
    b.rotate(post, 0.0, 0.0, 1.0, deg.to_radians())
        .expect("swing the post")
}

/// The moving part's outermost radius from the +Z axis (mm), from its AABB — the conservative
/// angular-step bound the M3 search needs.
fn moving_radius(b: &mut OcctBackend, h: Handle) -> f64 {
    let bb = b.measure_bbox(h).expect("bbox");
    let mut r: f64 = 0.0;
    for &x in &[bb.min[0], bb.max[0]] {
        for &y in &[bb.min[1], bb.max[1]] {
            r = r.max((x * x + y * y).sqrt());
        }
    }
    r
}

/// The M3 straight-pull parameters shared by the twist tests: a retraction that fully clears the
/// roof, and a conservative step finer than the 6 mm-thick roof trap.
const RETRACT: f64 = 28.0;
const SAFE_STEP: f64 = 2.0;

#[test]
fn twist_search_recovers_the_unlock_rotation_of_a_bayonet_pair() {
    let mut b = OcctBackend::new();
    let plate = build_roof_plate(&mut b, Some(30.0)); // entry notch at +30°
    let plug = build_plug(&mut b); // mounted lug at +X

    // Sanity: the mounted pose is a valid (non-interpenetrating) start...
    let cv = b.common_volume(plate, plug).expect("common volume");
    assert!(
        cv < 1.0,
        "the mounted pose must not interpenetrate, got {cv} mm³"
    );
    // ...and a STRAIGHT pull is TRAPPED (the lug is caught under the intact roof) — the M2
    // hand-off that gates the M3 search.
    let r = moving_radius(&mut b, plug);
    let straight = straight_separation(&mut b, plug, &[plate], plus_z_axis(), RETRACT, SAFE_STEP);
    assert!(
        matches!(straight, SeparationOutcome::Trapped { .. }),
        "the mounted straight pull must be Trapped (hand-off to M3), got {straight:?}"
    );

    // M3: search for the twist that unlocks a straight extraction.
    let out = twist_to_unlock(&mut b, plug, &[plate], plus_z_axis(), RETRACT, SAFE_STEP, r);
    match out {
        TwistUnlock::Unlocked {
            axis,
            twist_rad,
            insert_distance_mm,
        } => {
            assert!(
                axis.dir[2] > 0.999,
                "the twist axis is +Z, got {:?}",
                axis.dir
            );
            assert!(
                insert_distance_mm > 0.0,
                "the insert covers the seating travel"
            );
            // SOFT semantic check: the recovered unlock twist lands in the clear window CONTAINING
            // the authored 30° lock (NOT exact equality — the window is [~20°, ~40°]).
            let deg = twist_rad.to_degrees();
            assert!(
                (18.0..=42.0).contains(&deg),
                "the unlock twist lands in the clear window around the 30° lock, got {deg}°"
            );
            // Independently CONFIRM the semantics the search proved internally: rotating the
            // mounted plug by the recovered twist makes a straight pull SLIP (a clean extraction).
            let rotated =
                rotate_about_axis(&mut b, plug, [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], twist_rad)
                    .expect("rotate to the recovered unlock twist");
            let after =
                straight_separation(&mut b, rotated, &[plate], plus_z_axis(), RETRACT, SAFE_STEP);
            assert!(
                matches!(after, SeparationOutcome::Slip { .. }),
                "after the recovered twist a straight pull must SLIP (clean extract), got {after:?}"
            );
        }
        other => panic!("a bayonet pair must yield an [Insert, Twist(θ)], got {other:?}"),
    }
}

#[test]
fn twist_search_is_deterministic() {
    let mut b = OcctBackend::new();
    let plate1 = build_roof_plate(&mut b, Some(30.0));
    let plug1 = build_plug(&mut b);
    let r1 = moving_radius(&mut b, plug1);
    let o1 = twist_to_unlock(
        &mut b,
        plug1,
        &[plate1],
        plus_z_axis(),
        RETRACT,
        SAFE_STEP,
        r1,
    );
    // Rebuild bit-identical geometry and search again.
    let plate2 = build_roof_plate(&mut b, Some(30.0));
    let plug2 = build_plug(&mut b);
    let r2 = moving_radius(&mut b, plug2);
    let o2 = twist_to_unlock(
        &mut b,
        plug2,
        &[plate2],
        plus_z_axis(),
        RETRACT,
        SAFE_STEP,
        r2,
    );
    match (o1, o2) {
        (
            TwistUnlock::Unlocked { twist_rad: t1, .. },
            TwistUnlock::Unlocked { twist_rad: t2, .. },
        ) => assert_eq!(t1, t2, "same geometry ⇒ bit-identical recovered twist"),
        (a, c) => panic!("both searches must Unlock identically, got {a:?} vs {c:?}"),
    }
}

#[test]
fn twist_search_flags_a_symmetric_two_slot_bayonet_as_ambiguous() {
    let mut b = OcctBackend::new();
    // Two entry slots 180° apart (at 30° and 210°): the single lug can exit through EITHER, so
    // there are TWO distinct valid unlock twists. A symmetric joint — the tool must FLAG the
    // ambiguity (E0605), never silently pick the first-clear window.
    let plate = build_roof_plate(&mut b, Some(30.0));
    let second = b.box3(12.0, 14.0, 10.0).expect("second notch cutter");
    let second = b
        .translate(second, 11.0, -7.0, 13.0)
        .expect("place second notch on +X");
    let second = b
        .rotate(second, 0.0, 0.0, 1.0, 210f64.to_radians())
        .expect("swing the second notch 180° opposite");
    let plate = b.cut(plate, second).expect("cut the opposite entry slot");
    let plug = build_plug(&mut b);
    let r = moving_radius(&mut b, plug);

    let out = twist_to_unlock(&mut b, plug, &[plate], plus_z_axis(), RETRACT, SAFE_STEP, r);
    assert!(
        matches!(out, TwistUnlock::Indeterminate { code, .. } if code == E_AMBIGUOUS_UNLOCK),
        "a symmetric two-slot bayonet has two valid unlock twists ⇒ ambiguous (E0605), got {out:?}"
    );
}

#[test]
fn twist_search_is_indeterminate_when_no_twist_unlocks() {
    let mut b = OcctBackend::new();
    let plate = build_roof_plate(&mut b, None); // a fully-closed roof — no entry notch anywhere
    let plug = build_plug(&mut b);
    let r = moving_radius(&mut b, plug);

    // The straight pull is trapped, and NO twist aligns the lug with an entry (there is none) ⇒
    // the search confidently finds nothing: E0604, never a fabricated twist.
    let out = twist_to_unlock(&mut b, plug, &[plate], plus_z_axis(), RETRACT, SAFE_STEP, r);
    assert!(
        matches!(out, TwistUnlock::Indeterminate { code, .. } if code == E_NO_UNLOCKING_TWIST),
        "a closed roof has no unlocking twist ⇒ Indeterminate(E0604), got {out:?}"
    );
}

#[test]
fn twist_search_rejects_a_mid_twist_jam_as_indeterminate() {
    let mut b = OcctBackend::new();
    // A notch at 45° means a twist DOES align the lug with an entry — but a detent post at 20°
    // sits in the rotation path: the lug clears at the unlock angle yet JAMS turning into it.
    let plate = build_roof_plate(&mut b, Some(45.0));
    let post = build_post(&mut b, 20.0);
    let plug = build_plug(&mut b);
    let r = moving_radius(&mut b, plug);

    // Sanity: the mounted pose clears BOTH statics (a valid start; the post is off the mounted lug).
    assert!(b.common_volume(plate, plug).expect("cv plate") < 1.0);
    assert!(
        b.common_volume(post, plug).expect("cv post") < 1.0,
        "the detent must clear the mounted lug (a valid start)"
    );

    // The lug clears at the unlock angle but jams mid-twist on the detent ⇒ Indeterminate, NEVER a
    // confident [Insert, Twist] (the codex "jams mid-twist must be caught").
    let out = twist_to_unlock(
        &mut b,
        plug,
        &[plate, post],
        plus_z_axis(),
        RETRACT,
        SAFE_STEP,
        r,
    );
    assert!(
        matches!(out, TwistUnlock::Indeterminate { .. }),
        "a lug that clears at θ but jams mid-twist must be Indeterminate, got {out:?}"
    );

    // CONTROL: the SAME notch WITHOUT the detent unlocks — proving the Indeterminate above is
    // caused by the mid-twist jam, not a broken fixture.
    let plate2 = build_roof_plate(&mut b, Some(45.0));
    let plug2 = build_plug(&mut b);
    let r2 = moving_radius(&mut b, plug2);
    let control = twist_to_unlock(
        &mut b,
        plug2,
        &[plate2],
        plus_z_axis(),
        RETRACT,
        SAFE_STEP,
        r2,
    );
    assert!(
        matches!(control, TwistUnlock::Unlocked { .. }),
        "the same notch WITHOUT the detent must unlock — the jam is the only difference, got {control:?}"
    );
}

#[test]
fn twist_search_takes_the_short_reverse_arc_not_the_long_way_through_the_lock() {
    // Regression (a user's self-modeled bayonet, 2026-07-07): the unlock notch sits at a LARGE
    // canonical angle (+280° ≡ the short −80° reverse turn). A naive search that swept the POSITIVE
    // (0, 2π] representative would drive the lug the long way round through the locked side; a post
    // on that long (+) way then JAMS it → a false E0604 on a part that physically unlocks by a
    // short −80° reverse turn. The M3 search must sweep the SHORTEST SIGNED arc, so the long-way
    // post is never in the path.
    let mut b = OcctBackend::new();
    let plate = build_roof_plate(&mut b, Some(280.0)); // entry notch at +280° (≡ −80°)
    let plug = build_plug(&mut b); // mounted lug at +X (0°)
    let post = build_post(&mut b, 150.0); // blocks ONLY the long +way (clear of the short −80° arc)
    let r = moving_radius(&mut b, plug);

    // A valid mounted start: the lug clears the roof and the long-way post.
    assert!(
        b.common_volume(plate, plug).expect("cv plate") < 1.0,
        "the mounted pose must not interpenetrate the roof"
    );
    assert!(
        b.common_volume(post, plug).expect("cv post") < 1.0,
        "the long-way post must be clear of the mounted lug (a valid start)"
    );
    // The mounted straight pull is TRAPPED under the intact roof (the M2 hand-off to M3).
    let straight = straight_separation(
        &mut b,
        plug,
        &[plate, post],
        plus_z_axis(),
        RETRACT,
        SAFE_STEP,
    );
    assert!(
        matches!(straight, SeparationOutcome::Trapped { .. }),
        "the mounted straight pull must be Trapped, got {straight:?}"
    );

    let out = twist_to_unlock(
        &mut b,
        plug,
        &[plate, post],
        plus_z_axis(),
        RETRACT,
        SAFE_STEP,
        r,
    );
    match out {
        TwistUnlock::Unlocked { twist_rad, .. } => {
            let deg = twist_rad.to_degrees();
            // The recovered unlock is the SHORT NEGATIVE arc (~−80°), NOT the +280° long way the
            // post jams. A positive result would mean the search swept through the blocking post.
            assert!(
                (-92.0..=-68.0).contains(&deg),
                "the unlock must be the short reverse arc ≈ −80° (not the +280° long way through \
                 the post), got {deg}°"
            );
            // Independently confirm: after the recovered short twist a straight pull SLIPS.
            let rotated =
                rotate_about_axis(&mut b, plug, [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], twist_rad)
                    .expect("rotate to the recovered unlock twist");
            let after = straight_separation(
                &mut b,
                rotated,
                &[plate, post],
                plus_z_axis(),
                RETRACT,
                SAFE_STEP,
            );
            assert!(
                matches!(after, SeparationOutcome::Slip { .. }),
                "after the short-arc twist a straight pull must SLIP (clean extract), got {after:?}"
            );
        }
        other => panic!(
            "the short-arc (−80°) unlock must be recovered; a long-way sweep would jam on the post \
             and (wrongly) report no unlock — got {other:?}"
        ),
    }
}
