//! The collision phase's exact speedups against real OCCT geometry: each must give exactly
//! the result of the measurement it stands in for.
//!
//! - `separation_exceeds(a, b, eps)` decides `separation(a, b) > eps` from the sub-shape pairs
//!   whose boxes come within `eps` (a planar face cleared by one classification, a probe
//!   outside every closed solid by a free ray) — here against a plate with many holes: apart,
//!   touching, through a hole, overlapping, nested, and gaps just either side of `eps`.
//! - `exact_pairs` measures many pairs at once on several threads: the same results (and
//!   failure messages) as the calls one by one, with one thread or many.
//! - `collision_meshes` builds the meshes of many parts at once: the same meshes as
//!   `collision_mesh` one by one.
//! - Against CURVED walls (an extruded ellipse or spline, a revolved spline, a partial torus),
//!   whose BRepBndLib boxes are samples that can fall short of the wall, `separation_exceeds`
//!   never proves a body apart that really overlaps (its boxes are proven bounds).

use datum_core::geom::{ExactPair, GeometryBackend, Handle, OutlinePoint, ProfileAxis};
use datum_occt::OcctBackend;

/// A 100 x 60 x 5 mm plate with two rows of six 6 mm holes and a 30 x 16 mm window (its top
/// face has 14 wires), and parts around it; `(name, part)`.
fn plate_and_parts(b: &mut OcctBackend) -> (Handle, Vec<(&'static str, Handle)>) {
    let mut plate = b.box3(100.0, 60.0, 5.0).expect("plate");
    for i in 0..6 {
        for y in [12.0, 48.0] {
            let hole = b.cylinder(6.0, 9.0).expect("hole");
            let hole = b
                .translate(hole, 10.0 + 16.0 * f64::from(i), y, -2.0)
                .expect("placed hole");
            plate = b.cut(plate, hole).expect("drilled");
        }
    }
    let window = b.box3(30.0, 16.0, 9.0).expect("window");
    let window = b
        .translate(window, 35.0, 22.0, -2.0)
        .expect("placed window");
    plate = b.cut(plate, window).expect("cut out");
    let mut parts = Vec::new();
    let mut add = |name, h| parts.push((name, h));
    // A block hovering 0.5 mm over the plate, and one resting on it.
    let x = b.box3(4.0, 4.0, 4.0).expect("block");
    add("hovering", b.translate(x, 30.0, 20.0, 5.5).expect("moved"));
    let x = b.box3(4.0, 4.0, 4.0).expect("block");
    add("resting", b.translate(x, 30.0, 20.0, 5.0).expect("moved"));
    // A 4 mm pin through the first hole (1 mm radial play), and a 6 mm one filling it.
    let x = b.cylinder(4.0, 12.0).expect("pin");
    add(
        "pin with play",
        b.translate(x, 10.0, 12.0, -3.0).expect("moved"),
    );
    let x = b.cylinder(6.0, 12.0).expect("pin");
    add(
        "pin filling",
        b.translate(x, 26.0, 12.0, -3.0).expect("moved"),
    );
    // A block over the plate's edge (overlapping), and one inside its material (nested).
    let x = b.box3(10.0, 10.0, 10.0).expect("block");
    add(
        "overlapping",
        b.translate(x, 95.0, 25.0, -2.0).expect("moved"),
    );
    let x = b.box3(2.0, 2.0, 2.0).expect("block");
    add("nested", b.translate(x, 2.0, 2.0, 1.5).expect("moved"));
    // Beside the plate: 2e-6 mm away (above the 1e-6 of the collision pass), 5e-7 mm away
    // (below it), and 0.3 mm away.
    let x = b.box3(3.0, 3.0, 3.0).expect("block");
    add(
        "2e-6 beside",
        b.translate(x, 100.0 + 2e-6, 5.0, 1.0).expect("moved"),
    );
    // 1.05e-6 mm away: within BRepExtrema's 1e-7 of the 1e-6 decision, still apart.
    let x = b.box3(3.0, 3.0, 3.0).expect("block");
    add(
        "1.05e-6 beside",
        b.translate(x, 100.0 + 1.05e-6, 5.0, 1.0).expect("moved"),
    );
    let x = b.box3(3.0, 3.0, 3.0).expect("block");
    add(
        "5e-7 beside",
        b.translate(x, 100.0 + 5e-7, 5.0, 1.0).expect("moved"),
    );
    let x = b.box3(3.0, 3.0, 3.0).expect("block");
    add("0.3 beside", b.translate(x, -3.3, 5.0, 1.0).expect("moved"));
    // A block over a hole, 0.2 mm above the plate (its underside sees the hole's region).
    let x = b.box3(3.0, 3.0, 2.0).expect("block");
    add(
        "over a hole",
        b.translate(x, 40.5, 10.5, 5.2).expect("moved"),
    );
    // A block in the window, across the plane of the top face, 6 mm from the window's edges:
    // the top face is cleared by one classification of the window's inside.
    let x = b.box3(4.0, 4.0, 2.0).expect("block");
    add(
        "in the window",
        b.translate(x, 48.0, 28.0, 4.0).expect("moved"),
    );
    (plate, parts)
}

#[test]
fn separation_exceeds_is_exactly_the_separation_decision() {
    let mut b = OcctBackend::new();
    let (plate, parts) = plate_and_parts(&mut b);
    let mut apart = Vec::new();
    for &(name, part) in &parts {
        let sep = b.separation(plate, part).expect("separation");
        for eps in [1e-6, 0.25, 0.4] {
            let want = sep.is_finite() && sep > eps;
            let got = b.separation_exceeds(plate, part, eps).expect("decided");
            assert_eq!(got, want, "{name} at eps {eps}: separation {sep}");
            // Symmetric in the two shapes.
            assert_eq!(
                b.separation_exceeds(part, plate, eps).expect("decided"),
                want,
                "{name}"
            );
        }
        if b.separation_exceeds(plate, part, 1e-6).expect("decided") {
            apart.push(name);
        }
    }
    // The cases really are what they claim (else the decision above proves little).
    assert_eq!(
        apart,
        [
            "hovering",
            "pin with play",
            "2e-6 beside",
            "1.05e-6 beside",
            "0.3 beside",
            "over a hole",
            "in the window"
        ]
    );
}

/// The per-call results `exact_pairs` must reproduce.
fn one_by_one(b: &mut OcctBackend, pairs: &[(Handle, Handle, bool)], eps: f64) -> Vec<ExactPair> {
    pairs
        .iter()
        .map(|&(x, y, apart_first)| {
            let apart = apart_first.then(|| b.separation_exceeds(x, y, eps));
            let common = (!matches!(apart, Some(Ok(true)))).then(|| b.common_volume(x, y));
            ExactPair { apart, common }
        })
        .collect()
}

#[test]
fn exact_pairs_are_the_calls_one_by_one_on_any_number_of_threads() {
    let mut b = OcctBackend::new();
    let (plate, parts) = plate_and_parts(&mut b);
    // A stale handle: its pair fails with the message the single call fails with.
    let mark = b.arena_mark();
    let gone = b.box3(1.0, 1.0, 1.0).expect("box");
    b.arena_truncate(mark).expect("released");
    let mut pairs: Vec<(Handle, Handle, bool)> = Vec::new();
    for &(_, part) in &parts {
        pairs.push((plate, part, true));
        pairs.push((part, plate, false));
    }
    pairs.push((plate, gone, true));
    pairs.push((gone, plate, false));
    let want = one_by_one(&mut b, &pairs, 1e-6);
    assert!(want.iter().any(|p| matches!(p.common, Some(Err(_)))));
    assert!(
        want.iter().any(|p| p.common.is_none()),
        "some pair proven apart"
    );
    assert_eq!(b.exact_pairs(&pairs, 1e-6), want);
    for threads in [1, 3, 16] {
        assert_eq!(
            b.exact_pairs_on(&pairs, 1e-6, threads),
            want,
            "{threads} threads"
        );
    }
}

#[test]
fn collision_meshes_are_the_meshes_one_by_one() {
    let shapes = |b: &mut OcctBackend| {
        let (plate, parts) = plate_and_parts(b);
        let mut hs = vec![plate];
        hs.extend(parts.iter().map(|p| p.1));
        hs.push(plate); // asked twice: meshed once
        hs
    };
    let mut one = OcctBackend::new();
    let hs = shapes(&mut one);
    let want: Vec<_> = hs.iter().map(|&h| one.collision_mesh(h)).collect();
    let mut batch = OcctBackend::new();
    let hs2 = shapes(&mut batch);
    assert_eq!(hs, hs2);
    let got = batch.collision_meshes(&hs2);
    assert_eq!(got.len(), want.len());
    for (k, (g, w)) in got.iter().zip(&want).enumerate() {
        match (g, w) {
            (Some(g), Some(w)) => {
                assert_eq!(g.mesh.triangle_count(), w.mesh.triangle_count(), "mesh {k}");
                assert_eq!(
                    g.mesh.deviation.to_bits(),
                    w.mesh.deviation.to_bits(),
                    "mesh {k}"
                );
                assert_eq!(format!("{:?}", g.mesh), format!("{:?}", w.mesh), "mesh {k}");
                assert_eq!(format!("{:?}", g.pose), format!("{:?}", w.pose), "mesh {k}");
            }
            (None, None) => {}
            _ => panic!("mesh {k}: built {} vs {}", g.is_some(), w.is_some()),
        }
    }
    // The memo answers a later single call with the batch's mesh.
    let again = batch.collision_mesh(hs2[0]).expect("meshed");
    assert_eq!(
        format!("{:?}", again.mesh),
        format!("{:?}", got[0].as_ref().expect("meshed").mesh)
    );
}

/// An extruded ellipse (semi-axes 100 x 50 mm, 50 mm tall) turned `theta` about +Z — its
/// geometry turned (`rotate`), or shared under a location (`locate`, as the assembly places
/// parts) — and the point `(x, y)` of its wall furthest along +X.
fn turned_ellipse(b: &mut OcctBackend, theta: f64, located: bool) -> (Handle, f64, f64) {
    let face = b.profile_ellipse(100.0, 50.0).expect("ellipse");
    let solid = b.extrude(face, 50.0).expect("extruded");
    let solid = if located {
        b.locate(solid, [0.0, 0.0, 1.0], theta, [0.0; 3])
            .expect("located")
    } else {
        b.rotate(solid, 0.0, 0.0, 1.0, theta).expect("turned")
    };
    // x(t) = 100 cos t cos θ - 50 sin t sin θ is largest at tan t = -(50 / 100) tan θ.
    let t = (-0.5 * theta.tan()).atan();
    let (x, y) = (100.0 * t.cos(), 50.0 * t.sin());
    (
        solid,
        x * theta.cos() - y * theta.sin(),
        x * theta.sin() + y * theta.cos(),
    )
}

/// A 2 x 10 x 10 mm block (z 20..30) whose -X face lies `depth` mm inside `x` (negative: that
/// far outside), centred on `y`: against a convex wall whose extreme is `(x, y)` it cuts only
/// the bulge (all its vertices outside the wall) or stands `-depth` clear of it.
fn block_at(b: &mut OcctBackend, x: f64, y: f64, depth: f64) -> Handle {
    let blk = b.box3(2.0, 10.0, 10.0).expect("block");
    b.translate(blk, x - depth, y - 5.0, 20.0).expect("placed")
}

#[test]
fn an_extruded_ellipse_is_never_proven_apart_from_a_block_in_its_bulge() {
    // BRepBndLib boxes the ellipse's wall (a surface of extrusion) by a 33 x 33 grid of
    // samples: turned 11.14 deg, the wall's x-extreme lies midway between two samples and the
    // box ends ~0.47 mm short of it — a block 0.25 mm inside was once "proven" apart.
    let mut b = OcctBackend::new();
    for (deg, located) in [
        (11.14_f64, false),
        (11.14, true),
        (5.6, false),
        (33.0, true),
        (47.0, false),
        (0.0, false),
    ] {
        let (wall, x, y) = turned_ellipse(&mut b, deg.to_radians(), located);
        for depth in [0.25, 0.1, 0.02] {
            let blk = block_at(&mut b, x, y, depth);
            let common = b.common_volume(wall, blk).expect("common");
            assert!(
                common > 0.0,
                "{deg} deg, {depth} mm deep: really overlapping"
            );
            for (p, q) in [(wall, blk), (blk, wall)] {
                assert!(
                    !b.separation_exceeds(p, q, 1e-6).expect("decided"),
                    "{deg} deg, {depth} mm deep: proven apart, yet {common} mm³ shared"
                );
            }
            let got = b.exact_pairs(&[(wall, blk, true)], 1e-6);
            assert_eq!(got[0].apart, Some(Ok(false)), "{deg} deg, {depth} mm deep");
            assert!(
                matches!(got[0].common, Some(Ok(v)) if v > 0.0),
                "{deg} deg, {depth} mm deep: {:?}",
                got[0].common
            );
        }
        for gap in [0.3, 2e-6] {
            let blk = block_at(&mut b, x, y, -gap);
            let sep = b.separation(wall, blk).expect("separation");
            assert!(sep > 1e-6, "{deg} deg, {gap} mm clear: {sep}");
            assert!(
                b.separation_exceeds(wall, blk, 1e-6).expect("decided"),
                "{deg} deg, {gap} mm clear"
            );
        }
    }
}

/// The largest x of `solid` near y = 0, z = 20..30: 100 mm less the gap to a wide wall at
/// x = 100 (measured with no box in the way: the wall is far from everything).
fn x_extreme(b: &mut OcctBackend, solid: Handle) -> f64 {
    let far = b.box3(2.0, 10.0, 10.0).expect("far block");
    let far = b.translate(far, 100.0, -5.0, 20.0).expect("placed");
    100.0 - b.separation(solid, far).expect("separation")
}

/// `separation_exceeds(1e-6)` of `wall` and a block at `x`, `y` (`depth` steps across the
/// wall's extreme), both ways: never `true` for a block that shares volume with the wall, and
/// `true` for one clearly apart (0.1 mm or more outside the extreme, and so measured). Returns (overlapping, apart) counts — so a caller can check
/// its sweep really met both.
fn sweep_blocks(b: &mut OcctBackend, wall: Handle, x: f64, y: f64, what: &str) -> (usize, usize) {
    let (mut overlapping, mut apart) = (0, 0);
    for k in -8..=8 {
        let depth = 0.05 * f64::from(k);
        let blk = block_at(b, x, y, depth);
        let common = b.common_volume(wall, blk).expect("common");
        let sep = b.separation(wall, blk).expect("separation");
        for (p, q) in [(wall, blk), (blk, wall)] {
            let got = b.separation_exceeds(p, q, 1e-6).expect("decided");
            if common > 1e-9 {
                assert!(
                    !got,
                    "{what}, {depth} mm deep: proven apart, yet {common} mm³ shared"
                );
            } else if depth <= -0.1 && sep > 0.01 {
                assert!(got, "{what}, {depth} mm deep: {sep} mm apart, not proven");
            }
        }
        if common > 1e-9 {
            overlapping += 1;
        } else if depth <= -0.1 && sep > 0.01 {
            apart += 1;
        }
    }
    (overlapping, apart)
}

#[test]
fn curved_walls_are_never_proven_apart_from_a_block_in_their_bulge() {
    let mut b = OcctBackend::new();
    // An extruded closed spline (a surface of extrusion of a periodic B-spline), symmetric
    // about the X axis so its x-extreme lies at y = 0; started at different landmarks, so the
    // extreme falls at different parameters (and between the samples of a sampled box).
    let landmarks = [
        (60.0, 0.0),
        (40.0, 30.0),
        (0.0, 40.0),
        (-40.0, 30.0),
        (-60.0, 0.0),
        (-40.0, -30.0),
        (0.0, -40.0),
        (40.0, -30.0),
    ];
    for start in [0, 1, 3] {
        let mut pts = landmarks.to_vec();
        pts.rotate_left(start);
        let face = b.profile_spline(&pts).expect("spline");
        let solid = b.extrude(face, 50.0).expect("extruded");
        let x = x_extreme(&mut b, solid);
        let (o, a) = sweep_blocks(&mut b, solid, x, 0.0, "spline");
        assert!(
            o > 0 && a > 0,
            "spline from {start}: {o} overlapping, {a} apart"
        );
    }
    // A revolved spline section (a surface of revolution about +Z), x = radius, y = height;
    // its outer equator near radius 38 at height 0, turned so samples miss it.
    let section = [
        (38.0, 25.0),
        (35.0, 31.0),
        (30.0, 33.0),
        (25.0, 31.0),
        (22.0, 25.0),
        (25.0, 19.0),
        (30.0, 17.0),
        (35.0, 19.0),
    ];
    for deg in [5.625_f64, 0.0, 17.0] {
        let face = b.profile_spline(&section).expect("section");
        let solid = b
            .revolve_profile(face, ProfileAxis::Y, std::f64::consts::TAU)
            .expect("revolved");
        let solid = b
            .rotate(solid, 0.0, 0.0, 1.0, deg.to_radians())
            .expect("turned");
        let x = x_extreme(&mut b, solid);
        let (o, a) = sweep_blocks(&mut b, solid, x, 0.0, "revolved spline");
        assert!(
            o > 0 && a > 0,
            "revolved {deg} deg: {o} overlapping, {a} apart"
        );
    }
    // A partial torus (major radius 30, minor 5: a circle section revolved 210 deg), turned so
    // its outer equator crosses +X.
    for deg in [-24.375_f64, -30.0, -100.0] {
        let section: Vec<OutlinePoint> =
            datum_core::geom::circle_outline((30.0, 25.0), 5.0).to_vec();
        let face = b.profile_outline(&section).expect("circle");
        let solid = b
            .revolve_profile(face, ProfileAxis::Y, 210f64.to_radians())
            .expect("revolved");
        let solid = b
            .rotate(solid, 0.0, 0.0, 1.0, deg.to_radians())
            .expect("turned");
        let (o, a) = sweep_blocks(&mut b, solid, 35.0, 0.0, "torus");
        assert!(
            o > 0 && a > 0,
            "torus {deg} deg: {o} overlapping, {a} apart"
        );
    }
}
