//! What a body made of triangles shares with another is what its faces enclose, or an error, whoever is
//! asked: distances, common volumes, the batches of the assembly's checks and the booleans
//! (`src/triangle_bodies.cpp`).

mod common;

use std::f64::consts::PI;

use common::tessellated::{read, step, stl, Triangles};
use common::Numbers;
use datum_core::geom::{
    circle_outline, BooleanOp, GeometryBackend, GeometryResult, Handle, PairMeasure, PairQuery,
    ProfileAxis,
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
    assert!(reach > 3, "too few triangles reach across a gap here");
}
