//! `conical_spans` reads a guide's LEAD-INS: the coaxial, FULL-RING cone faces of a solid,
//! each with its axial limits and the radius at both of them (`spring_mount/carry.rs` NO
//! CATCH). A cone face that covers less than a complete ring is not reported at all, so the
//! carry claims nothing for a trimmed taper.

use datum_core::geom::GeometryBackend;
use datum_occt::OcctBackend;

// Value: protects=the lead-in measurement itself: a coaxial cone frustum is reported once,
// with its axial range and the radius at each end (the radius paired with the right end), and
// a cone whose ring is cut open is not reported at all; fails_when=the walk pairs the radii
// with the wrong ends, reports a trimmed cone as a full ring (the carry would then credit a
// lead-in with a flat or a key in it), reports nothing for a true frustum, or the spans come
// out in a run-dependent order; why_new=`conical_spans` is the new measurement behind the
// carry's credited lead-in (issue #28); seam=the OCCT shim's cone walk (the `UVBounds` ring
// test and the exact `pi (r0 + r1) * slant` area check); no_claim=what the carry makes of the
// spans (that is `carry_coil_rule`), bore cones, non-coaxial cones.
#[test]
fn a_full_ring_cone_is_one_span_and_a_half_cone_is_none() {
    let mut backend = OcctBackend::new();
    // A frustum Ø20 at z = 0 tapering to Ø10 at z = 5, lifted 3 mm up the axis.
    let cone = backend.cone(20.0, 10.0, 5.0).unwrap();
    let cone = backend.translate(cone, 0.0, 0.0, 3.0).unwrap();
    let spans = backend.conical_spans(cone, 10.0, false).unwrap();
    let [span] = spans.as_slice() else {
        panic!("{spans:?}")
    };
    for (got, want) in [
        (span.axial[0], 3.0),
        (span.axial[1], 8.0),
        (span.radius[0], 10.0),
        (span.radius[1], 5.0),
        (span.origin[0], 0.0),
        (span.origin[1], 0.0),
        (span.axis[0], 0.0),
        (span.axis[1], 0.0),
        (span.axis[2], 1.0),
    ] {
        assert!((got - want).abs() < 1e-9, "{span:?}");
    }
    // The same frustum with half of it cut away: its cone face no longer covers a ring.
    let knife = backend.box3(40.0, 20.0, 20.0).unwrap();
    let knife = backend.translate(knife, -20.0, 0.0, 0.0).unwrap();
    let half = backend.cut(cone, knife).unwrap();
    assert!(backend.volume(half).unwrap() > 0.0);
    assert_eq!(backend.conical_spans(half, 10.0, false).unwrap(), vec![]);
    // A plain cylinder has no cone face at all; a bore cone is not an outward one.
    let rod = backend.cylinder(20.0, 5.0).unwrap();
    assert_eq!(backend.conical_spans(rod, 10.0, false).unwrap(), vec![]);
    assert_eq!(backend.conical_spans(cone, 10.0, true).unwrap(), vec![]);
}

// Value: protects=the walk keeps the cone faces whose material lies OUTSIDE them when asked
// for a bore, and reads a frustum bored into a block with the radius at each end (the
// orientation test `cylindrical_spans` uses, on cones); fails_when=the `Direct()` /
// `REVERSED` test is dropped or inverted, so a countersink is read as a rod's lead-in (or a
// rod's as a bore's); why_new=the same measurement serves both and only the rod side has a
// caller today; seam=the shim's `inward != bore` filter; no_claim=trimmed bore cones.
#[test]
fn a_bored_cone_is_reported_for_a_bore_only() {
    let mut backend = OcctBackend::new();
    let block = backend.cylinder(40.0, 10.0).unwrap();
    let sink = backend.cone(30.0, 20.0, 4.0).unwrap();
    let sink = backend.translate(sink, 0.0, 0.0, 6.0).unwrap();
    let bored = backend.cut(block, sink).unwrap();
    assert_eq!(backend.conical_spans(bored, 15.0, false).unwrap(), vec![]);
    let spans = backend.conical_spans(bored, 15.0, true).unwrap();
    let [span] = spans.as_slice() else {
        panic!("{spans:?}")
    };
    for (got, want) in [
        (span.axial[0], 6.0),
        (span.axial[1], 10.0),
        (span.radius[0], 15.0),
        (span.radius[1], 10.0),
    ] {
        assert!((got - want).abs() < 1e-9, "{span:?}");
    }
}
