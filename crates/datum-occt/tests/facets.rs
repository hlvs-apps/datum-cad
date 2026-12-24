//! A body of triangles only (a tessellated STEP) gets a plane face for each of them where the file is
//! read (`src/facets.cpp`). Whatever is asked about it afterwards is answered like for the exact body.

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

// Value: protects=every measure, boolean and check of a body of triangles is that of the exact body, alone, mirrored and in a group; fails_when=such a body reaches the kernel without surfaces: a body inside it shares nothing with it, a group is as far from something as its other members; why_new=interference, clearance and the collision check passed with a part wholly inside another; seam=none; no_claim=bodies that are round in truth.
#[test]
fn a_body_of_triangles_is_answered_like_the_exact_one() {
    let mut r = Numbers(71);
    let mut b = OcctBackend::new();
    let triangles = b.import_step(Path::new(BOX)).expect("import").0;
    let exact = b.box3(10.0, 20.0, 30.0).expect("box");
    let far = offset(&mut b, exact, [200.0, 0.0, 0.0]);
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
            match (is, should) {
                (Ok(is), Ok(should)) => {
                    let off = (is - should).abs();
                    assert!(
                        off < 1e-6 * (1.0 + should),
                        "{what}: {question}: {is}, not {should}"
                    );
                }
                (Err(_), Err(_)) => {}
                (is, should) => panic!("{what}: {question}: {is:?}, not {should:?}"),
            }
        }
    }
}

// Value: protects=whatever looks at the surface of one body does so on a body of triangles: rays, points, sections, regions, rounded edges, a box, a sweep; fails_when=one of them passes over it, or ends the process; why_new=`datum inspect --ray` and a sweep died with a segmentation fault, and `fillet` rounded only the exact members of a union; seam=none; no_claim=bodies that are round in truth.
#[test]
fn a_body_of_triangles_alone_has_a_surface() {
    let mut b = OcctBackend::new();
    let triangles = b.import_step(Path::new(BOX)).expect("import").0;
    let exact = b.box3(10.0, 20.0, 30.0).expect("box");
    let block = b.box3(4.0, 4.0, 4.0).expect("block");
    let block = offset(&mut b, block, [100.0, 0.0, 0.0]);
    let plate = b.box3(50.0, 50.0, 12.0).expect("plate");
    let mut said = Vec::new();
    for body in [triangles, exact] {
        for h in [body, b.compound(&[block, body]).expect("group")] {
            let ray = [-5.0, 5.0, 5.0, 1.0, 0.0, 0.0];
            let hits = b.ray_hits(h, &[ray]).expect("rays");
            let points = b.classify_points(h, &[[5.0; 3], [11.0; 3]], 1e-4);
            let cut = b.section_curves(h, 2, 6.0).expect("section");
            let bounds = b.measure_bbox_tight(h).expect("box");
            let mut sizes = [bounds.min, bounds.max].concat();
            let bodies = [
                b.fillet(h, 1.0),
                b.chamfer(h, 1.0),
                b.prism_solid(h, 3.0, 0.0, 0.0),
                b.fillet_in(plate, body, 1.0),
                b.chamfer_in(plate, body, 1.0),
            ];
            for made in bodies {
                sizes.push(b.volume(made.expect("made")).expect("volume"));
            }
            said.push((
                sizes,
                format!("{hits:?} {:?}", points.expect("points")),
                cut.len(),
                b.faces_in_region(plate, body).expect("region").len(),
            ));
        }
    }
    let (seen, truth) = said.split_at(2);
    for ((is, a, c, e), (should, b, d, f)) in seen.iter().zip(truth) {
        for (is, should) in is.iter().zip(should) {
            assert!(
                (is - should).abs() < 1e-6 * (1.0 + should.abs()),
                "{is}, not {should}"
            );
        }
        assert_eq!((a, c, e), (b, d, f));
    }
}

/// A STEP file of one body, the groups of `triangles` each a face of it, with the coordinates as
/// other programs write them.
fn tessellated(kind: &str, corners: &[[f64; 3]], faces: &[Vec<[u32; 3]>]) -> String {
    use std::fmt::Write;
    let whole = std::fs::read_to_string(BOX).expect("the box");
    let (before, rest) = whole.split_once("#15 = ").expect("its solid");
    let (_, after) = rest.split_once("\n#28 = ").expect("its units");
    let ids: Vec<String> = (0..faces.len())
        .map(|k| format!("#{}", 1000 + 2 * k))
        .collect();
    let mut out = format!("{before}#15 = {kind}('',({}),$);\n", ids.join(","));
    for (k, face) in faces.iter().enumerate() {
        let id = 1000 + 2 * k;
        let mut used: Vec<u32> = face.iter().flatten().copied().collect();
        used.sort_unstable();
        used.dedup();
        let number = |i: u32| used.binary_search(&i).expect("a corner of it") + 1;
        let points = used.iter().map(|&i| {
            let [x, y, z] = corners[i as usize];
            format!("({x:.7},{y:.7},{z:.7})")
        });
        let points: Vec<String> = points.collect();
        let turns =
            (face.iter()).map(|t| format!("({},{},{})", number(t[0]), number(t[1]), number(t[2])));
        let turns: Vec<String> = turns.collect();
        let all: Vec<String> = (1..=used.len()).map(|n| n.to_string()).collect();
        let n = used.len();
        writeln!(
            out,
            "#{id} = TRIANGULATED_FACE('',#{},{n},((0.,0.,1.)),$,({}),({}));\n\
             #{} = COORDINATES_LIST('',{n},({}));",
            id + 1,
            all.join(","),
            turns.join(","),
            id + 1,
            points.join(","),
        )
        .expect("write");
    }
    out + "#28 = " + after
}

fn read(b: &mut OcctBackend, text: &str) -> Handle {
    let dir = tempfile::tempdir().expect("a directory");
    let file = dir.path().join("body.step");
    std::fs::write(&file, text).expect("write");
    b.import_step(&file).expect("import").0
}

/// The volume in the closed surface of `faces`.
fn volume_in(corners: &[[f64; 3]], faces: &[Vec<[u32; 3]>]) -> f64 {
    let of = |t: &[u32; 3]| {
        let [a, b, c] = t.map(|i| corners[i as usize]);
        a[0] * (b[1] * c[2] - b[2] * c[1])
            + a[1] * (b[2] * c[0] - b[0] * c[2])
            + a[2] * (b[0] * c[1] - b[1] * c[0])
    };
    faces.iter().flatten().map(of).sum::<f64>() / 6.0
}

/// The mesh of `h`, in groups of triangles that lie side by side, each corner of a group once.
fn mesh(b: &mut OcctBackend, h: Handle, deflection: f64) -> (Vec<[f64; 3]>, Vec<Vec<[u32; 3]>>) {
    let mesh = b.triangulate(h, deflection).expect("mesh");
    // A face of the shape has corners of its own, so its triangles are a range of numbers.
    let mut faces: Vec<Vec<[u32; 3]>> = Vec::new();
    let mut end = 0;
    for t in mesh.tris {
        let shares = faces
            .last()
            .is_some_and(|f| f.iter().flatten().any(|i| t.contains(i)));
        if !shares && t.iter().all(|&i| i >= end) {
            faces.push(Vec::new());
        }
        end = end.max(t[0].max(t[1]).max(t[2]) + 1);
        faces.last_mut().expect("a face").push(t);
    }
    (mesh.positions, faces)
}

// Value: protects=a tessellated STEP of any body, with hollows, holes and round faces, is a solid with the volume in its triangles, and shares with another body what the exact one does; fails_when=its triangles are not joined at their corners, a hollow is filled, or a file that has them the wrong way round is read as a negative body; why_new=the kernel read each as a body it could not see; seam=none; no_claim=files whose triangles do not close.
#[test]
fn the_triangles_of_any_body_make_a_solid() {
    let mut r = Numbers(2024);
    let mut b = OcctBackend::new();
    for k in 0..12 {
        let mut some = |from: f64, to: f64| from + (to - from) * (1.0 + r.next()) / 2.0;
        let block = b
            .box3(some(8.0, 20.0), some(8.0, 20.0), some(8.0, 20.0))
            .expect("block");
        let ball = b.sphere(some(6.0, 14.0)).expect("ball");
        let ball = offset(
            &mut b,
            ball,
            [some(0.0, 20.0), some(0.0, 20.0), some(0.0, 20.0)],
        );
        let drill = b.cylinder(some(2.0, 6.0), 60.0).expect("drill");
        let drill = offset(&mut b, drill, [some(2.0, 8.0), some(2.0, 8.0), -20.0]);
        let hollow = b.cylinder(1.0, 1.0).expect("hollow");
        let hollow = offset(&mut b, hollow, [6.5, some(1.0, 7.0), some(1.0, 7.0)]);
        let made = b.fuse(block, ball).expect("fuse");
        let made = if k % 3 == 0 {
            made
        } else {
            b.cut(made, drill).expect("drill")
        };
        let made = b.cut(made, hollow).expect("hollow");
        let deflection = 0.2;
        let (corners, mut faces) = mesh(&mut b, made, deflection);
        let volume = volume_in(&corners, &faces);
        if k % 4 == 1 {
            faces = vec![faces.concat()]; // one face with everything
        }
        if k % 4 == 2 {
            faces.iter_mut().flatten().for_each(|t| t.swap(1, 2)); // inside out
        }
        let seen = read(&mut b, &tessellated("TESSELLATED_SOLID", &corners, &faces));
        let what = format!("body {k}");
        let s = b.survey(seen).expect("survey");
        let solids = b.solids_of(made).expect("solids").len();
        assert_eq!(s.solids, solids, "{what}: {s:?}");
        assert!(s.open.is_empty(), "{what}: {s:?}");
        let is = b.volume(seen).expect("volume");
        assert!(
            (is - volume).abs() < 1e-4,
            "{what}: {is} mm^3, not {volume}"
        );
        if k % 4 == 0 && solids == 1 {
            b.valid_single_solid(seen).expect("a valid solid");
        }
        let other = b.box3(9.0, 9.0, 9.0).expect("other");
        let other = offset(
            &mut b,
            other,
            [some(-5.0, 12.0), some(-5.0, 12.0), some(-5.0, 12.0)],
        );
        let (is, should) = (b.common_volume(seen, other), b.common_volume(made, other));
        let (is, should) = (is.expect("common"), should.expect("common"));
        let off = deflection * b.surface_area(made).expect("area");
        assert!(
            (is - should).abs() <= off,
            "{what}: {is} mm^3 shared, not {should}"
        );
        let apart = [seen, made].map(|h| b.separation(h, other).expect("separation"));
        assert!(
            (apart[0] - apart[1]).abs() <= 2.0 * deflection,
            "{what}: {apart:?}"
        );
    }
}

// Value: protects=triangles that do not close are a surface, whose inside no check claims to know, and several bodies in one stay several; fails_when=a body with a hole in its skin passes for a solid; why_new=a solid is made of what the file calls one; seam=none; no_claim=what the kernel does with an STL.
#[test]
fn triangles_that_do_not_close_are_a_surface() {
    let mut b = OcctBackend::new();
    let block = b.box3(10.0, 10.0, 10.0).expect("block");
    let beside = offset(&mut b, block, [30.0, 0.0, 0.0]);
    let two = b.compound(&[block, beside]).expect("two");
    let small = b.box3(2.0, 2.0, 2.0).expect("small");
    let small = offset(&mut b, small, [4.0, 4.0, 4.0]);
    let (corners, faces) = mesh(&mut b, two, 0.1);
    let both = read(&mut b, &tessellated("TESSELLATED_SOLID", &corners, &faces));
    assert_eq!(b.survey(both).expect("survey").solids, 2);
    assert!((b.common_volume(both, small).expect("common") - 8.0).abs() < 1e-6);
    // The file calls the same triangles a surface: closed, so that what is in it can be told.
    let skin = read(&mut b, &tessellated("TESSELLATED_SHELL", &corners, &faces));
    assert_eq!(b.survey(skin).expect("survey").solids, 0);
    assert!((b.volume(skin).expect("volume") - 2000.0).abs() < 1e-6);
    assert!((b.common_volume(skin, small).expect("common") - 8.0).abs() < 1e-6);
    let (corners, faces) = mesh(&mut b, block, 0.1);
    for kind in ["TESSELLATED_SOLID", "TESSELLATED_SHELL"] {
        let open = read(&mut b, &tessellated(kind, &corners, &faces[1..]));
        assert_eq!(b.survey(open).expect("survey").solids, 0, "{kind}");
        assert!((b.surface_area(open).expect("area") - 500.0).abs() < 1e-6);
        assert!(b.common_volume(open, small).is_err(), "{kind}");
    }
}
