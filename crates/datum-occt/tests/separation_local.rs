//! The collision phase's exact speedups against real OCCT geometry: each must give exactly
//! the result of the measurement it stands in for.
//!
//! - `separation_exceeds(a, b, eps)` decides `separation(a, b) > eps` from the sub-shape pairs
//!   whose boxes come within `eps` (a planar face cleared by one classification, a probe
//!   outside every closed solid by a free ray) — here against a plate with many holes: apart,
//!   touching, through a hole, overlapping, nested, and gaps just either side of `eps`.
//! - `exact_pairs` measures many pairs at once on several threads: the same results (and
//!   failure messages) as the calls one by one, with one thread or many — also when every
//!   operand recurs in many pairs and shares one boundary index between them.
//! - `collision_meshes` builds the meshes of many parts at once: the same meshes as
//!   `collision_mesh` one by one.
//! - The persistent mesh-refusal memo: a later run that skips the meshings refused before
//!   gives the meshes of a run without the memo.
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
    // The kernel batch itself, not the exact-pair memo: no persistent cache answers a pair.
    b.set_geom_cache_dir(None);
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
    // Each backend builds every mesh itself: neither the process-wide share (the other
    // backend's meshes) nor a remembered refusal settles one.
    let isolated = || {
        let mut b = OcctBackend::new();
        b.set_geom_cache_dir(None);
        b.set_shared_meshes(false);
        b
    };
    let mut one = isolated();
    let hs = shapes(&mut one);
    let want: Vec<_> = hs.iter().map(|&h| one.collision_mesh(h)).collect();
    let mut batch = isolated();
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

// Value: protects=a batch whose operands recur in many separation-first pairs gives the calls'
// results one by one bit for bit, on any number of threads; fails_when=a shared boundary index
// is read before it is built, dropped while a pair still reads it, built from another operand,
// or a failing pair leaves its other operand's index unbuilt or unreleased; why_new=the batch
// built every operand's index again for each of its pairs before; seam=OcctCtx::exact_pairs
// (SharedIndex); no_claim=how often an index is built, or the batch's memory.
#[test]
fn exact_pairs_share_each_operands_boundary_index_exactly() {
    // Every operand recurs in many pairs, on either side, all decided separation-first: the
    // batch builds each operand's boundary index once and shares it between its pairs (and
    // drops it after its last pair) — the results are still the calls one by one, on any
    // number of threads. The kernel batch itself, not the exact-pair memo: no persistent
    // cache answers a pair.
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let (plate, parts) = plate_and_parts(&mut b);
    let mark = b.arena_mark();
    let gone = b.box3(1.0, 1.0, 1.0).expect("box");
    b.arena_truncate(mark).expect("released");
    let mut pairs: Vec<(Handle, Handle, bool)> = Vec::new();
    for (k, &(_, x)) in parts.iter().enumerate() {
        pairs.push((plate, x, true));
        pairs.push((x, plate, true));
        for &(_, y) in &parts[k + 1..] {
            pairs.push((x, y, true));
        }
        // A pair with a stale operand fails without disturbing its other operand's index.
        pairs.push((x, gone, true));
    }
    pairs.push((plate, plate, true));
    let want = one_by_one(&mut b, &pairs, 1e-6);
    assert!(want.iter().any(|p| matches!(p.apart, Some(Ok(true)))));
    assert!(want.iter().any(|p| matches!(p.apart, Some(Ok(false)))));
    assert!(want.iter().any(|p| matches!(p.apart, Some(Err(_)))));
    for threads in [1, 2, 3, 16] {
        assert_eq!(
            b.exact_pairs_on(&pairs, 1e-6, threads),
            want,
            "{threads} threads"
        );
    }
}

/// The parts of the refusal-memo test: a cone and a countersunk plate (tapered walls the
/// mesher leaves coarser than asked at the collision deflection), a box and a cylinder.
fn memo_parts(b: &mut OcctBackend) -> Vec<Handle> {
    let mut hs = Vec::new();
    hs.push(b.cone(28.0, 16.0, 6.0).expect("cone"));
    let plate = b.box3(60.0, 40.0, 8.0).expect("plate");
    let sink = b.cone(4.0, 20.0, 8.0).expect("countersink");
    let sink = b.translate(sink, 20.0, 20.0, 0.5).expect("placed");
    hs.push(b.cut(plate, sink).expect("countersunk"));
    hs.push(b.box3(5.0, 6.0, 7.0).expect("box"));
    hs.push(b.cylinder(12.0, 30.0).expect("cylinder"));
    // The cone again, moved.
    let again = b.cone(28.0, 16.0, 6.0).expect("cone");
    hs.push(b.translate(again, 100.0, 0.0, 0.0).expect("moved"));
    // No kernel proves a bound for its wall, so its coarse mesh is refused. (The Rust kernel's one of a cone is not.)
    let ellipse = b.profile_ellipse(30.9, 189.2).expect("ellipse");
    hs.push(b.extrude(ellipse, 15.0).expect("elliptic plate"));
    hs
}

fn same_meshes(
    got: &[Option<datum_core::collide::MeshInstance>],
    want: &[Option<datum_core::collide::MeshInstance>],
    what: &str,
) {
    assert_eq!(got.len(), want.len(), "{what}");
    for (k, (g, w)) in got.iter().zip(want).enumerate() {
        assert_eq!(
            g.as_ref()
                .map(|m| (format!("{:?}", m.mesh), format!("{:?}", m.pose))),
            w.as_ref()
                .map(|m| (format!("{:?}", m.mesh), format!("{:?}", m.pose))),
            "{what}: mesh {k}"
        );
    }
}

// Value: protects=a run that skips the meshings the persistent cache remembers as refused
// gives the meshes (and the refusals) of a run without the cache, in a batch and one by one;
// fails_when=a remembered refusal stands for a mesh that would have passed, a part refused at
// the coarse deflection is not meshed at the fine one, or the memo answers another shape;
// why_new=refused meshings were paid again on every run; seam=OcctBackend::
// obtain_meshes (mesh_keys, refusal_remembered, record_refusals); no_claim=the process-wide
// share (each backend here is kept out of it, so what it skips comes from the records alone),
// or the memo's speed.
#[test]
fn the_mesh_refusal_memo_gives_the_same_meshes() {
    // Without the persistent cache: the reference meshes.
    let mut plain = OcctBackend::new();
    plain.set_geom_cache_dir(None);
    plain.set_shared_meshes(false);
    let hs = memo_parts(&mut plain);
    let want = plain.collision_meshes(&hs);
    assert_eq!(
        plain.mesh_memo_stats(),
        datum_occt::CollisionMemoStats::default()
    );
    let dir = tempfile::tempdir().expect("temp dir");
    // The first run with the cache records the coarse refusals of the tapered parts.
    let mut first = OcctBackend::new();
    first.set_geom_cache_dir(Some(dir.path().to_path_buf()));
    first.set_shared_meshes(false);
    let hs1 = memo_parts(&mut first);
    same_meshes(&first.collision_meshes(&hs1), &want, "first run");
    let recorded = first.mesh_memo_stats().recorded;
    assert!(
        recorded >= 1,
        "a tapered part is refused at the coarse deflection"
    );
    // A later run meshes those parts straight at the fine deflection: the same meshes.
    let mut later = OcctBackend::new();
    later.set_geom_cache_dir(Some(dir.path().to_path_buf()));
    later.set_shared_meshes(false);
    let hs2 = memo_parts(&mut later);
    same_meshes(&later.collision_meshes(&hs2), &want, "later run");
    let stats = later.mesh_memo_stats();
    assert_eq!(stats.recorded, 0, "nothing new to record");
    assert_eq!(stats.remembered, recorded, "every refusal remembered once");
    // One by one, too.
    let mut single = OcctBackend::new();
    single.set_geom_cache_dir(Some(dir.path().to_path_buf()));
    single.set_shared_meshes(false);
    let hs3 = memo_parts(&mut single);
    let one: Vec<_> = hs3.iter().map(|&h| single.collision_mesh(h)).collect();
    same_meshes(&one, &want, "one by one");
    assert!(single.mesh_memo_stats().remembered >= 1);
}

/// The pairs of the exact-pair memo test, and how many of them the memo may remember: the
/// plate against every part both ways (separation-first one way), the plate against itself and
/// two placements of one pin (each pair's shapes share TShapes), and a stale handle (fails).
fn memo_pairs(b: &mut OcctBackend) -> (Vec<(Handle, Handle, bool)>, usize) {
    let (plate, parts) = plate_and_parts(b);
    let mut pairs: Vec<(Handle, Handle, bool)> = Vec::new();
    for &(_, part) in &parts {
        pairs.push((plate, part, true));
        pairs.push((part, plate, false));
    }
    let memoizable = pairs.len();
    let pin = b.cylinder(4.0, 12.0).expect("pin");
    let one = b
        .locate(pin, [0.0, 0.0, 1.0], 0.3, [200.0, 0.0, 0.0])
        .expect("placed");
    let two = b
        .locate(pin, [0.0, 0.0, 1.0], 0.0, [203.0, 0.0, 0.0])
        .expect("placed");
    let mark = b.arena_mark();
    let gone = b.box3(1.0, 1.0, 1.0).expect("box");
    b.arena_truncate(mark).expect("released");
    pairs.extend([
        (plate, plate, true),
        (one, two, true),
        (two, one, false),
        (plate, gone, true),
    ]);
    (pairs, memoizable)
}

// Value: protects=a run that answers exact pairs from the persistent memo gives the measured
// results bit for bit, at its own eps; a pair whose shapes share a TShape or whose measurement
// failed is measured again, never answered; fails_when=a key misses an input (the order, eps,
// whether the separation was asked, the placement), a shared or failed pair is remembered, or
// an entry answers another pair; why_new=the exact pairs' memo is new; seam=OcctBackend::
// exact_pairs_on (exact_pair_keys, record_exact_pairs); no_claim=a shape that carries a mesh
// (left out by `carries_mesh`; no backend call meshes an arena shape in place).
#[test]
fn the_exact_pair_memo_gives_the_measured_results() {
    let mut plain = OcctBackend::new();
    plain.set_geom_cache_dir(None);
    let (pairs, memoizable) = memo_pairs(&mut plain);
    let want = plain.exact_pairs_on(&pairs, 1e-6, 4);
    let want_wide = plain.exact_pairs_on(&pairs, 0.25, 4);
    assert_ne!(want, want_wide, "the two eps decide some pair differently");
    assert!(want.iter().any(|p| matches!(p.common, Some(Err(_)))));
    assert_eq!(
        plain.pair_memo_stats(),
        datum_occt::CollisionMemoStats::default()
    );
    let dir = tempfile::tempdir().expect("temp dir");
    let cached = || {
        let mut b = OcctBackend::new();
        b.set_geom_cache_dir(Some(dir.path().to_path_buf()));
        b
    };
    // The first run measures and records every memoizable pair.
    let mut first = cached();
    let (pairs1, _) = memo_pairs(&mut first);
    assert_eq!(first.exact_pairs_on(&pairs1, 1e-6, 4), want);
    let stats = first.pair_memo_stats();
    assert_eq!((stats.remembered, stats.recorded), (0, memoizable as u64));
    // A later run (fresh shapes, as a later process builds them) answers them on any number of
    // threads, measures the rest again, and records nothing new.
    for threads in [1, 4] {
        let mut later = cached();
        let (pairs2, _) = memo_pairs(&mut later);
        assert_eq!(
            later.exact_pairs_on(&pairs2, 1e-6, threads),
            want,
            "{threads} threads"
        );
        let stats = later.pair_memo_stats();
        assert_eq!(
            (stats.remembered, stats.recorded),
            (memoizable as u64, 0),
            "{threads} threads"
        );
    }
    // Another eps is another key: measured, not answered.
    let mut wide = cached();
    let (pairs3, _) = memo_pairs(&mut wide);
    assert_eq!(wide.exact_pairs_on(&pairs3, 0.25, 4), want_wide);
    assert_eq!(wide.pair_memo_stats().remembered, 0);
    // So is each pair the other way round (its separation asked or not as before).
    let flip = |p: &[(Handle, Handle, bool)]| -> Vec<(Handle, Handle, bool)> {
        p.iter().map(|&(a, b, first)| (b, a, first)).collect()
    };
    let mut reverse = cached();
    let (pairs4, _) = memo_pairs(&mut reverse);
    let (plain_pairs, _) = memo_pairs(&mut plain);
    assert_eq!(
        reverse.exact_pairs_on(&flip(&pairs4), 1e-6, 4),
        plain.exact_pairs_on(&flip(&plain_pairs), 1e-6, 4)
    );
    assert_eq!(reverse.pair_memo_stats().remembered, 0);
}
