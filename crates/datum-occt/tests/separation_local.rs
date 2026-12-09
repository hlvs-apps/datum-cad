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

use datum_core::geom::{ExactPair, GeometryBackend, Handle};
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
