//! What a body made of triangles shares with another is what its faces enclose, or an error, whoever is
//! asked: distances, common volumes, the batches of the assembly's checks and the booleans
//! (`src/triangle_bodies.cpp`).

mod common;

use std::f64::consts::PI;

use common::tessellated::{read, step, stl, Triangles};
use common::{seconds, Numbers};
use datum_core::geom::{
    circle_outline, BooleanOp, GeometryBackend, GeometryError, GeometryResult, Handle, PairMeasure,
    PairQuery, ProfileAxis,
};
use datum_occt::OcctBackend;

/// A ball round the origin of `n` rows of triangles.
fn ball(n: usize, radius: f64) -> Triangles {
    let mut out = Triangles::default();
    let turn = PI / n as f64;
    for (i, j) in (0..=n).flat_map(|i| (0..2 * n).map(move |j| (i, j))) {
        let (down, round) = (turn * i as f64, turn * j as f64);
        let r = radius * down.sin();
        out.corners
            .push([r * round.cos(), r * round.sin(), radius * down.cos()]);
    }
    let at = |i: usize, j: usize| match i {
        0 => 0,
        _ if i == n => (2 * n * n) as u32,
        _ => (2 * n * i + j % (2 * n)) as u32,
    };
    let mut triangles = Vec::new();
    for (i, j) in (0..n).flat_map(|i| (0..2 * n).map(move |j| (i, j))) {
        let four = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
        if i + 1 < n {
            triangles.push([four[0], four[1], four[2]]);
        }
        if i > 0 {
            triangles.push([four[0], four[2], four[3]]);
        }
    }
    out.faces = vec![triangles];
    out
}

/// The body of a file with `mesh`, a STEP or an STL.
fn body(b: &mut OcctBackend, mesh: &Triangles, as_step: bool) -> Handle {
    match as_step {
        true => read(b, &step(&[("body", "TESSELLATED_SOLID", mesh)])),
        false => read(b, &stl(mesh)),
    }
}

/// What two bodies share, by those who ask the kernel for their common.
fn by_commons(
    b: &mut OcctBackend,
    x: Handle,
    y: Handle,
) -> Vec<(&'static str, GeometryResult<f64>)> {
    let query = PairQuery {
        a: x,
        a_at: None,
        b: y,
        b_at: None,
        measure: PairMeasure::SeparationThenCommon { apart_above: 1e-3 },
    };
    let pair = b.exact_pairs(&[(x, y, true)], 1e-3).remove(0);
    let both = b.compound(&[x, y]).expect("both");
    let within = b.interference_within(both);
    vec![
        ("the collision check", pair.common.unwrap_or(Ok(0.0))),
        (
            "a query",
            b.pair_queries(&[query]).remove(0).then.unwrap_or(Ok(0.0)),
        ),
        (
            "a group",
            within.map(|pairs| pairs.iter().map(|p| p.volume).sum()),
        ),
    ]
}

/// The same by what a boolean leaves or makes.
fn by_booleans(
    b: &mut OcctBackend,
    x: Handle,
    y: Handle,
) -> Vec<(&'static str, GeometryResult<f64>)> {
    let [vx, vy] = [x, y].map(|h| b.volume(h).expect("volume"));
    let mut made = |op, parts: &[Handle]| b.construct(op, parts).and_then(|h| b.volume(h));
    vec![
        ("cut", made(BooleanOp::Cut, &[x, y]).map(|v| vx - v)),
        ("fuse", made(BooleanOp::Fuse, &[x, y]).map(|v| vx + vy - v)),
        ("intersect", made(BooleanOp::Intersect, &[x, y])),
    ]
}

// Value: protects=what two bodies of triangles nearly in one place share is never told too small, by a check or by a boolean; fails_when=the kernel loses all the lines in which their faces cross and what it says is believed (two balls 0.0006 mm apart: 0 of 513 mm³, so that `interference(a, b) <= 1` passed, and a `cut` with 1e-5 of the 0.04 mm³ that are left); why_new=a common was held against a second measurement only where a volume counts it twice; seam=TriangleCheck, require_shared; no_claim=that the kernel finds the volume.
#[test]
fn what_two_balls_of_triangles_share_is_never_lost() {
    let mut b = OcctBackend::new();
    for (n, by, as_step) in [
        (14, [-0.0004, 0.0003, -0.0004], false),
        (13, [0.0002, 0.0005, 0.0001], true),
    ] {
        let mesh = ball(n, 5.0);
        let one = body(&mut b, &mesh, as_step);
        let turn = 0.01f64.to_radians();
        let other = (b.locate(one, [1.0, 0.0, 0.0], turn, by)).expect("placed");
        // It leaves no more than a layer on half of the surface, as thick as its way.
        let way = by.iter().map(|x| x * x).sum::<f64>().sqrt() + 5.0 * turn;
        let (least, most) = (mesh.volume() - way * PI * 25.0, mesh.volume() + 1e-3);
        let mut said = by_commons(&mut b, one, other);
        if as_step {
            said.extend(by_booleans(&mut b, one, other));
        }
        for (who, volume) in said {
            match volume {
                Ok(v) => assert!(least <= v && v <= most, "{who}: {v}, not {least} to {most}"),
                // (No boolean is right, and what they share is known without one.)
                Err(GeometryError {
                    between: Some([low, high]),
                    ..
                }) => assert!(
                    least <= low && low <= high && high <= most,
                    "{who}: {low} to {high}, not within {least} to {most}"
                ),
                Err(e) => {
                    let boolean = ["cut", "fuse", "intersect"].contains(&who);
                    assert_eq!(e.code.as_deref() == Some("E0417"), boolean, "{who}: {e:?}");
                    assert!(e.message.contains("made of triangles"), "{who}: {e:?}");
                }
            }
        }
    }
}

/// A round body of random size, the largest measure below 8 mm.
fn round(b: &mut OcctBackend, r: &mut Numbers) -> Handle {
    let mut some = |from: f64, to: f64| from + (to - from) * (1.0 + r.next()) / 2.0;
    match some(0.0, 3.0) as usize {
        0 => b.cylinder(some(2.0, 7.0), some(2.0, 7.0)),
        1 => b.sphere(some(2.0, 7.0)),
        _ => {
            let circle = circle_outline((some(2.0, 3.0), 0.0), some(0.5, 1.0)).to_vec();
            let face = b.profile_outline(&circle).expect("circle");
            b.revolve_profile(face, ProfileAxis::Y, 2.0 * PI)
        }
    }
    .expect("a round body")
}

// Value: protects=a round body close to one of triangles is apart from it, and the gap is told, also a small one; fails_when=the second measurement alone decides, which along one direction sees a steep triangle of the round body reach across the gap; why_new=the check could leave a good fit open; seam=TriangleCheck::allows; no_claim=gaps below 0.002 mm.
#[test]
fn a_small_gap_beside_triangles_stays_a_gap() {
    let mut b = OcctBackend::new();
    let mut reach = 0;
    // (In the first seven of these a triangle does.)
    for seed in [48, 201, 218, 290, 324, 361, 364].into_iter().chain(0..12) {
        let mut r = Numbers(seed);
        let one = body(&mut b, &ball(6 + seed as usize % 8, 5.0), seed % 2 == 0);
        let gap = [0.002, 0.01, 0.05, 0.2][seed as usize % 4];
        let other = round(&mut b, &mut r);
        // Along a line towards the ball until it is as near as that.
        let way = r.three(1.0);
        let length = way.iter().map(|x| x * x).sum::<f64>().sqrt();
        let axis = r.three(1.0);
        let mut other = (b.locate(other, axis, 3.0 * r.next(), way.map(|x| -40.0 * x / length)))
            .expect("placed");
        let mut is = b.separation(one, other).expect("gap");
        while is > 1.001 * gap {
            let [x, y, z] = way.map(|x| (is - gap) * x / length);
            other = b.translate(other, x, y, z).expect("moved");
            is = b
                .separation(one, other)
                .unwrap_or_else(|e| panic!("{seed}: {e:?}"));
        }
        for (x, y) in [(one, other), (other, one)] {
            assert_eq!(b.separation_exceeds(x, y, 0.5 * gap), Ok(true), "{seed}");
            let pair = b.exact_pairs(&[(x, y, true)], 1e-3).remove(0);
            assert_eq!((pair.apart, pair.common), (Some(Ok(true)), None), "{seed}");
        }
        let (volume, error) = b.overlap(one, other).expect("measured");
        reach += usize::from(volume > error + 1e-4);
    }
    // (The Rust kernel measures nothing on triangles that could reach across.)
    assert!(
        !cfg!(feature = "opencascade") || reach > 3,
        "too few triangles reach across a gap here"
    );
}

/// A round plate of `n` flanks, its top at 5 mm.
fn plate(n: usize, radius: f64) -> Triangles {
    let mut out = Triangles::default();
    for z in [0.0, 5.0] {
        out.corners.extend((0..n).map(|k| {
            let round = 2.0 * PI * k as f64 / n as f64;
            [radius * round.cos(), radius * round.sin(), z]
        }));
    }
    let n = n as u32;
    let flanks = (0..n).flat_map(|k| {
        let l = (k + 1) % n;
        [[k, l, n + l], [k, n + l, n + k]]
    });
    let lids = (1..n - 1).flat_map(|k| [[0, k + 1, k], [n, n + k, n + k + 1]]);
    out.faces = vec![flanks.chain(lids).collect()];
    out
}

// Value: protects=a boolean of a body of triangles with many others takes about as long as one without triangles, and what it made is held against every two of them that meet; fails_when=each two operands are looked at, also those far apart (this fuse took 23 s instead of 1, and one of 10,000 bosses needs 50 million lists), or two that share something are left out, and a good fuse is an error; why_new=the longest had three operands; seam=require_shared; no_claim=how long the kernel takes, and operands that all meet.
#[test]
fn a_plate_of_triangles_with_many_bosses_is_fused_in_time() {
    const SIDE: usize = 40;
    let mut b = OcctBackend::new();
    let mut r = Numbers(5);
    let round = body(&mut b, &plate(60, 300.0), true);
    let square = b.box3(600.0, 600.0, 5.0).expect("plate");
    let square = (b.translate(square, -300.0, -300.0, 0.0)).expect("placed");
    // Those of the first row stand in the plate, the others over it, where the kernel has little to do.
    let boss = b.box3(2.0, 2.0, 6.0).expect("boss");
    let bosses: Vec<Handle> = (0..SIDE * SIDE)
        .map(|k| {
            let [x, y] = [k / SIDE, k % SIDE].map(|i| 9.0 * i as f64 - 180.0);
            let z = if k < SIDE { 4.0 } else { 10.0 };
            b.translate(boss, x, y, z).expect("placed")
        })
        .collect();
    let group = b.compound(&bosses).expect("group");
    let mut took = |plate: Handle| {
        let own = b.volume(plate).expect("volume");
        let all = [&[plate][..], &bosses].concat();
        [
            (
                BooleanOp::Fuse,
                &all[..],
                24.0 * all.len() as f64 - 24.0 - 4.0 * SIDE as f64,
            ),
            (BooleanOp::Cut, &[plate, group], -4.0 * SIDE as f64),
        ]
        .map(|(op, parts, more)| {
            let (took, made) = seconds(|| b.construct(op, parts).expect("made"));
            let volume = b.volume(made).expect("volume");
            assert!(
                (volume - own - more).abs() < 1e-3,
                "{op:?}: {volume}, {own}"
            );
            took
        })
    };
    let (usual, is) = (took(square), took(round));
    println!("fuse, cut: {is:.1?} s, and {usual:.1?} s without triangles");
    for (is, usual) in is.into_iter().zip(usual) {
        assert!(is < 6.0 * usual, "{is} s, not {usual} s");
    }

    // Bodies that lie anywhere, some operands of several: what is made of them is right.
    let mut some = |from: f64, to: f64| from + (to - from) * (1.0 + r.next()) / 2.0;
    for case in 0..4 {
        let radius = some(10.0, 20.0);
        let mut operands = vec![body(&mut b, &plate(30, radius), true)];
        for k in 0..12 {
            let mut parts = Vec::new();
            for of in 0..1 + k % 3 {
                let part = b.box3(some(1.0, 6.0), some(1.0, 6.0), some(1.0, 9.0));
                // (Those of one operand are apart.)
                let at = [
                    some(-20.0, 14.0),
                    some(-20.0, 14.0),
                    12.0 * f64::from(of) - 3.0,
                ];
                parts
                    .push((b.translate(part.expect("part"), at[0], at[1], at[2])).expect("placed"));
            }
            operands.push(b.compound(&parts).expect("operand"));
        }
        let mut made = |op, parts: &[Handle]| {
            let made = b.construct(op, parts);
            let made = made.unwrap_or_else(|e| panic!("case {case}: {op:?}: {e:?}"));
            (made, b.volume(made).expect("volume"))
        };
        // What all hold together is what the others hold, and what those leave of the plate.
        let (_, all) = made(BooleanOp::Fuse, &operands);
        let (others, volume) = made(BooleanOp::Fuse, &operands[1..]);
        let (_, left) = made(BooleanOp::Cut, &[operands[0], others]);
        let off = (all - volume - left).abs();
        assert!(off < 1e-6 * all, "case {case}: {all}, {volume}, {left}");
    }
}
