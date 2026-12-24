//! A body of triangles only (a tessellated STEP) has no surface the kernel's booleans, distances and
//! rays could see. Whatever is asked about one is answered like for the exact body, or is `E0418`.

mod common;

use common::Numbers;
use datum_core::geom::{
    BooleanOp, GeometryBackend, GeometryResult, Handle, PairMeasure, PairQuery, Placement,
};
use datum_occt::OcctBackend;
use std::path::Path;

/// A 10 x 20 x 30 box of six TRIANGULATED_FACEs, with a corner in the origin.
const BOX: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/tests/fixtures/triangles_only_box.step"
);

/// `h`, moved.
fn offset(b: &mut OcctBackend, h: Handle, by: [f64; 3]) -> Handle {
    b.translate(h, by[0], by[1], by[2]).expect("move")
}

/// Every question about how `a` and `b` stand to each other, answered by a number.
fn answers(b: &mut OcctBackend, x: Handle, y: Handle) -> Vec<(String, GeometryResult<f64>)> {
    let mut out: Vec<(String, GeometryResult<f64>)> = Vec::new();
    let still = Placement {
        axis: [0.0, 0.0, 1.0],
        angle: 0.0,
        trans: [0.0; 3],
    };
    for (order, p, q) in [("ab", x, y), ("ba", y, x)] {
        let mut say = |what: &str, answer| out.push((format!("{what} {order}"), answer));
        say("distance", b.distance(p, q));
        say("separation", b.separation(p, q));
        let apart = b.separation_exceeds(p, q, 1e-3);
        say("apart", apart.map(f64::from));
        say("common", b.common_volume(p, q));
        for op in [BooleanOp::Cut, BooleanOp::Fuse, BooleanOp::Intersect] {
            let made = match op {
                BooleanOp::Cut => b.cut(p, q),
                BooleanOp::Fuse => b.fuse(p, q),
                BooleanOp::Intersect => b.intersect(p, q),
            };
            say(&format!("{op:?}"), made.and_then(|h| b.volume(h)));
            let made = b.construct(op, &[p, q]);
            say(
                &format!("constructed {op:?}"),
                made.and_then(|h| b.volume(h)),
            );
        }
        let left = b.cut_measures(&[(p, q)]).remove(0);
        say("left by a cut", left.and_then(|m| m.volume));
        let pair = b.exact_pairs(&[(p, q, true)], 1e-3).remove(0);
        say("pair", pair.common.unwrap_or(Ok(0.0)));
        for placed in [None, Some(still)] {
            let query = PairQuery {
                a: p,
                a_at: placed,
                b: q,
                b_at: None,
                measure: PairMeasure::SeparationThenCommon { apart_above: 1e-3 },
            };
            let answer = b.pair_queries(&[query]).remove(0);
            say("query", answer.then.unwrap_or(Ok(0.0)));
        }
        let both = b.compound(&[p, q]).expect("both");
        say("pieces", b.connected_pieces(both).map(|n| n as f64));
        let shared = b.interference_within(both);
        say("within", shared.map(|s| s.iter().map(|o| o.volume).sum()));
    }
    out
}

// Value: protects=no check passes and no boolean is built on a body of triangles the kernel does not see: each answer is that of the exact body, or E0418; fails_when=a body inside such a one shares nothing with it, a group is as far from something as its other members, or two that are apart are refused; why_new=interference, clearance and the collision check passed with a part wholly inside another; seam=none; no_claim=checks on triangles alone (collision meshes, volumes).
#[test]
fn a_body_of_triangles_is_answered_like_the_exact_one_or_refused() {
    let mut r = Numbers(71);
    let mut b = OcctBackend::new();
    let triangles = b.import_step(Path::new(BOX)).expect("import").0;
    let exact = b.box3(10.0, 20.0, 30.0).expect("box");
    let far = offset(&mut b, exact, [200.0, 0.0, 0.0]);
    let (mut told, mut refused) = (0, 0);
    // Size and place of the other body: inside, around, across a wall, on a wall, beside.
    let mut others = vec![
        ([4.0, 4.0, 4.0], [3.0, 5.0, 5.0]),
        ([40.0, 40.0, 40.0], [-5.0, -5.0, -5.0]),
        ([4.0, 4.0, 4.0], [8.0, 5.0, 5.0]),
        ([4.0, 4.0, 4.0], [10.0, 5.0, 5.0]),
        ([4.0, 4.0, 4.0], [12.0, 5.0, 5.0]),
    ];
    for _ in 0..20 {
        let size = [(); 3].map(|()| 1.0 + 12.0 * (1.0 + r.next()));
        let at = [20.0, 40.0, 60.0].map(|span| span * (0.25 + 0.75 * r.next()));
        others.push((size, at));
    }
    for (k, (size, at)) in others.into_iter().enumerate() {
        let other = b.box3(size[0], size[1], size[2]).expect("other");
        let other = offset(&mut b, other, at);
        let mirrored = k % 2 == 1;
        let grouped = k % 3 == 2;
        let [seen, truth] = [triangles, exact].map(|mut h| {
            if mirrored {
                h = b.mirror(h, 1.0, 0.0, 0.0).expect("mirror");
                h = offset(&mut b, h, [10.0, 0.0, 0.0]);
            }
            if grouped {
                h = b.compound(&[h, far]).expect("group");
            }
            h
        });
        let what = format!("{size:?} at {at:?}, mirrored {mirrored}, grouped {grouped}");
        let truths = answers(&mut b, truth, other);
        for ((question, is), (_, should)) in answers(&mut b, seen, other).into_iter().zip(truths) {
            match is {
                Ok(is) => {
                    let should = should.unwrap_or_else(|e| panic!("{what}: {question}: {e:?}"));
                    let off = (is - should).abs();
                    assert!(
                        off < 1e-6 * (1.0 + should),
                        "{what}: {question}: {is}, not {should}"
                    );
                    told += 1;
                }
                Err(e) => {
                    assert_eq!(
                        e.code.as_deref(),
                        Some("E0418"),
                        "{what}: {question}: {e:?}"
                    );
                    refused += 1;
                }
            }
        }
    }
    assert!(
        told > 100 && refused > 100,
        "{told} told, {refused} refused"
    );
}

// Value: protects=a question about one such body alone is refused as well; fails_when=a ray or a point against it ends the process, or a region of triangles holds nothing; why_new=`datum inspect --ray` died with a segmentation fault; seam=none; no_claim=what is measured on the triangles themselves.
#[test]
fn a_body_of_triangles_alone_is_refused_where_its_surface_is_asked_for() {
    let mut b = OcctBackend::new();
    let triangles = b.import_step(Path::new(BOX)).expect("import").0;
    let block = b.box3(4.0, 4.0, 4.0).expect("block");
    let block = offset(&mut b, block, [3.0, 5.0, 5.0]);
    let grouped = b.compound(&[block, triangles]).expect("group");
    for h in [triangles, grouped] {
        let mut answers = vec![
            b.ray_hits(h, &[[-5.0, 5.0, 5.0, 1.0, 0.0, 0.0]]).map(drop),
            b.classify_points(h, &[[5.0, 5.0, 5.0]], 1e-4).map(drop),
            b.faces_in_region(block, h).map(drop),
            b.fillet_in(block, h, 1.0).map(drop),
            b.chamfer_in(block, h, 1.0).map(drop),
        ];
        for answer in answers.drain(..) {
            let e = answer.expect_err("the kernel cannot tell");
            assert_eq!(e.code.as_deref(), Some("E0418"), "{e:?}");
        }
        assert!(b.section_curves(h, 2, 6.0).is_err());
    }
}
