//! The shim's gap engine against OCCT's `BRepExtrema_DistShapeShape`: the same boundary gaps
//! and distances, bit for bit.
//!
//! `distance` and `separation` (its boundary gap) run BRepExtrema_DistShapeShape's algorithm
//! in the shim's gap engine, which builds each face's UV bounds and 2D classifier once per
//! query instead of once per sub-shape pair. Here every query is measured twice — through
//! the engine and through `BRepExtrema_DistShapeShape` itself
//! (`datum_occt::measure_gaps_by_reference`) — over planar faces with many wires, cylinders,
//! cones, spheres, tori, fillet and chamfer blends, extruded and revolved B-splines, boolean
//! results and compounds; overlapping, touching (face, edge and vertex contact), apart by
//! gaps around BRepExtrema's 1e-7 tolerance and the probes' 1e-6, and far apart; in both
//! operand orders, placed by a location (as the assembly places parts).

use datum_core::geom::{GeometryBackend, GeometryResult, Handle, OutlinePoint, ProfileAxis};
use datum_occt::OcctBackend;

/// A measurement's exact outcome: the value's bits, or the error message.
fn bits(r: GeometryResult<f64>) -> Result<u64, String> {
    r.map(f64::to_bits).map_err(|e| e.to_string())
}

/// Whether the linked OCCT runs the gap engine (7.9.2 and 7.9.3; on any other version every
/// gap is `BRepExtrema_DistShapeShape`'s and the comparison holds trivially).
fn engine_enabled() -> bool {
    matches!(datum_occt::occt_version().as_str(), "7.9.2" | "7.9.3")
}

/// `distance` / `separation` of `x` and `y` through the engine (which must have measured it),
/// then through `BRepExtrema_DistShapeShape`.
fn both(
    b: &mut OcctBackend,
    sep: bool,
    x: Handle,
    y: Handle,
) -> (Result<u64, String>, Result<u64, String>) {
    let measure = |b: &mut OcctBackend| {
        if sep {
            bits(b.separation(x, y))
        } else {
            bits(b.distance(x, y))
        }
    };
    datum_occt::measure_gaps_by_reference(false);
    let before = datum_occt::gap_engine_queries();
    let engine = measure(b);
    let measured = datum_occt::gap_engine_queries() - before;
    datum_occt::measure_gaps_by_reference(true);
    let reference = measure(b);
    datum_occt::measure_gaps_by_reference(false);
    assert!(
        measured >= 1 || !engine_enabled(),
        "the engine did not measure it (it fell back to OCCT)"
    );
    (engine, reference)
}

/// The shapes measured against each other, each within ~40 mm of the origin: `(name, solid)`.
fn shapes(b: &mut OcctBackend) -> Vec<(&'static str, Handle)> {
    let mut out = Vec::new();
    // A plate with two holes and a window: planar faces of several wires, cylindrical holes.
    let mut plate = b.box3(40.0, 30.0, 4.0).expect("plate");
    for x in [8.0, 32.0] {
        let hole = b.cylinder(5.0, 8.0).expect("hole");
        let hole = b.translate(hole, x, 8.0, -2.0).expect("placed hole");
        plate = b.cut(plate, hole).expect("drilled");
    }
    let window = b.box3(12.0, 8.0, 8.0).expect("window");
    let window = b
        .translate(window, 14.0, 16.0, -2.0)
        .expect("placed window");
    plate = b.cut(plate, window).expect("cut out");
    out.push(("plate", plate));
    let x = b.box3(12.0, 10.0, 8.0).expect("box");
    out.push(("filleted box", b.fillet(x, 2.0).expect("filleted")));
    let x = b.box3(12.0, 10.0, 8.0).expect("box");
    out.push(("chamfered box", b.chamfer(x, 1.5).expect("chamfered")));
    out.push(("sphere", b.sphere(14.0).expect("sphere")));
    out.push(("cone", b.cone(16.0, 6.0, 12.0).expect("cone")));
    // An extruded closed spline: a surface of extrusion of a periodic B-spline.
    let landmarks = [
        (12.0, 0.0),
        (8.0, 6.0),
        (0.0, 8.0),
        (-8.0, 6.0),
        (-12.0, 0.0),
        (-8.0, -6.0),
        (0.0, -8.0),
        (8.0, -6.0),
    ];
    let face = b.profile_spline(&landmarks).expect("spline");
    out.push(("extruded spline", b.extrude(face, 10.0).expect("extruded")));
    // A revolved spline section: a surface of revolution of a B-spline.
    let section = [
        (14.0, 5.0),
        (12.0, 8.0),
        (10.0, 9.0),
        (8.0, 8.0),
        (6.0, 5.0),
        (8.0, 2.0),
        (10.0, 1.0),
        (12.0, 2.0),
    ];
    let face = b.profile_spline(&section).expect("section");
    out.push((
        "revolved spline",
        b.revolve_profile(face, ProfileAxis::Y, std::f64::consts::TAU)
            .expect("revolved"),
    ));
    // A partial torus: a circle section revolved 210 degrees.
    let circle: Vec<OutlinePoint> = datum_core::geom::circle_outline((12.0, 6.0), 3.0).to_vec();
    let face = b.profile_outline(&circle).expect("circle");
    out.push((
        "partial torus",
        b.revolve_profile(face, ProfileAxis::Y, 210f64.to_radians())
            .expect("revolved"),
    ));
    // A boolean union: a box with a cylinder through it.
    let x = b.box3(10.0, 10.0, 10.0).expect("box");
    let c = b.cylinder(6.0, 20.0).expect("cylinder");
    let c = b.translate(c, 5.0, 5.0, -5.0).expect("placed");
    out.push(("box and pin", b.fuse(x, c).expect("fused")));
    out
}

// Value: protects=`distance` and `separation` measured by the shim's gap engine are
// BRepExtrema_DistShapeShape's values bit for bit, over every kind of face the kernel builds;
// fails_when=the engine drifts from OCCT's algorithm (a stage, a pair list, a tolerance rule,
// a task split or reduction, a per-face memo that is not the per-pair result) or silently
// falls back to OCCT; why_new=the engine replaces BRepExtrema_DistShapeShape in every boundary
// gap and distance; seam=extrema_distance (shim); no_claim=its speed, OCCT versions it is not
// enabled on.
/// Every pair of shapes, one moved by a location to several distances (overlapping to far
/// apart), in both operand orders: the engine gives OCCT's bits for `separation` (the
/// boundary gap of the solids, wrapped in compounds) and for `distance` of compounds.
#[test]
fn the_gap_engine_gives_brepextrema_s_bits() {
    let mut b = OcctBackend::new();
    let shapes = shapes(&mut b);
    let (mut touching, mut apart) = (0usize, 0usize);
    for (i, &(na, a)) in shapes.iter().enumerate() {
        for &(nb, s) in &shapes[i..] {
            for t in [0.0, 9.0, 30.0] {
                let n = (0.2f64 * 0.2 + 0.3 * 0.3 + 1.0).sqrt();
                let moved = b
                    .locate(
                        s,
                        [0.2 / n, 0.3 / n, 1.0 / n],
                        0.4,
                        [t * 0.9, t * 0.4, t * 0.17],
                    )
                    .expect("located");
                let (ca, cm) = (
                    b.compound(&[a]).expect("compound"),
                    b.compound(&[moved]).expect("compound"),
                );
                for (sep, x, y) in [(true, a, moved), (false, cm, ca)] {
                    let (engine, reference) = both(&mut b, sep, x, y);
                    assert_eq!(
                        engine,
                        reference,
                        "{} of {na} and {nb} at {t}: engine {engine:?}, OCCT {reference:?}",
                        if sep { "separation" } else { "distance" }
                    );
                    match engine {
                        Ok(v) if f64::from_bits(v) > 1e-6 => apart += 1,
                        Ok(_) => touching += 1,
                        Err(_) => {}
                    }
                }
            }
        }
    }
    assert!(
        touching > 20 && apart > 20,
        "{touching} touching or overlapping, {apart} apart"
    );
}

// Value: protects=the engine's tolerance rules at contact — BRepExtrema's 1e-7 comparisons,
// the reference distance creeping within it, the solutions kept or dropped at the end — give
// OCCT's bits where gaps sit at and around 0, 1e-7 and 1e-6 (the probes' threshold);
// fails_when=an `<` / `<=`, an eps band or the final trimming pass differs from OCCT's;
// why_new=contact is where a probe's verdict turns; seam=extrema_distance (shim);
// no_claim=its speed.
/// Contact and near-contact: faces flush, an edge or a vertex on a face, an edge across an
/// edge, a sphere on a face, a pin in a hole, and gaps of 1e-8 to 1e-5 mm either side of
/// BRepExtrema's 1e-7 tolerance and the probes' 1e-6 — the engine gives OCCT's bits.
#[test]
fn the_gap_engine_gives_brepextrema_s_bits_at_contact() {
    let mut b = OcctBackend::new();
    let base = b.box3(10.0, 10.0, 10.0).expect("box");
    let mut cases: Vec<(String, Handle)> = Vec::new();
    for gap in [0.0, 1e-8, 5e-8, 1e-7, 2e-7, 5e-7, 1e-6, 2e-6, 1e-5] {
        let x = b.box3(10.0, 10.0, 10.0).expect("box");
        cases.push((
            format!("face on face +{gap}"),
            b.translate(x, 10.0 + gap, 0.0, 0.0).expect("moved"),
        ));
        let x = b.box3(4.0, 4.0, 4.0).expect("block");
        cases.push((
            format!("block on face +{gap}"),
            b.translate(x, 3.0, 3.0, 10.0 + gap).expect("moved"),
        ));
        let x = b.box3(10.0, 10.0, 10.0).expect("box");
        cases.push((
            format!("vertex on vertex +{gap}"),
            b.translate(x, 10.0 + gap, 10.0 + gap, 10.0 + gap)
                .expect("moved"),
        ));
        // A box turned 45 degrees about X resting its edge on the top face.
        let x = b.box3(4.0, 4.0, 4.0).expect("block");
        let x = b
            .locate(
                x,
                [1.0, 0.0, 0.0],
                std::f64::consts::FRAC_PI_4,
                [3.0, 5.0, 10.0 + gap],
            )
            .expect("turned");
        cases.push((format!("edge on face +{gap}"), x));
        // Turned 45 degrees about X and Z: a vertex down onto the face's edge region.
        let x = b.box3(4.0, 4.0, 4.0).expect("block");
        let x = b
            .locate(x, [1.0, 1.0, 0.0], 0.6, [10.0 + gap, 2.0, 4.0])
            .expect("turned");
        cases.push((format!("turned block at side +{gap}"), x));
        let x = b.sphere(6.0).expect("sphere");
        cases.push((
            format!("sphere on face +{gap}"),
            b.translate(x, 5.0, 5.0, 13.0 + gap).expect("moved"),
        ));
        let x = b.cylinder(4.0, 6.0).expect("cylinder");
        cases.push((
            format!("cylinder side on face +{gap}"),
            b.locate(
                x,
                [1.0, 0.0, 0.0],
                std::f64::consts::FRAC_PI_2,
                [5.0, 2.0, 12.0 + gap],
            )
            .expect("laid"),
        ));
    }
    // A pin through a drilled block, with play and filling the hole.
    let mut drilled = b.box3(10.0, 10.0, 10.0).expect("block");
    let hole = b.cylinder(6.0, 14.0).expect("hole");
    let hole = b.translate(hole, 5.0, 5.0, -2.0).expect("placed");
    drilled = b.cut(drilled, hole).expect("drilled");
    for d in [4.0, 6.0, 6.0 - 2e-6, 5.9999999] {
        let pin = b.cylinder(d, 16.0).expect("pin");
        cases.push((
            format!("pin {d} in hole"),
            b.translate(pin, 5.0, 5.0, -3.0).expect("placed"),
        ));
    }
    let mut zero = 0usize;
    for (name, x) in &cases {
        let solid = if name.starts_with("pin") {
            drilled
        } else {
            base
        };
        let (cs, cx) = (
            b.compound(&[solid]).expect("compound"),
            b.compound(&[*x]).expect("compound"),
        );
        for (sep, p, q) in [
            (true, solid, *x),
            (true, *x, solid),
            (false, cs, cx),
            (false, cx, cs),
        ] {
            let (engine, reference) = both(&mut b, sep, p, q);
            assert_eq!(
                engine,
                reference,
                "{} {name}: engine {engine:?}, OCCT {reference:?}",
                if sep { "separation" } else { "distance" }
            );
            if matches!(engine, Ok(v) if f64::from_bits(v) <= 1e-7) {
                zero += 1;
            }
        }
    }
    assert!(zero > 20, "{zero} contacts");
}
