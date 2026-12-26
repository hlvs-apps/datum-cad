// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Round bodies that only touch, share a border or fill each other, in crooked places: the volumes of the fuse, the cut
//! and the common part are known by formula.
use occt_bop::{BooleanOperation, Operation};
use occt_gp::{Ax1, Ax2, Dir, Pnt, Trsf, Vec3};
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::{Location, Shape};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn part(i: u32, k: u32) -> f64 {
    (u64::from(i) * 7919 + u64::from(k) * 104_729).rem_euclid(10_007) as f64 / 10_007.0
}

/// A place that differs with `i`.
fn place(i: u32) -> Trsf {
    let mut turn = Trsf::new();
    let axis = Dir::new(part(i, 1) - 0.5, part(i, 2) - 0.5, part(i, 3) - 0.5).unwrap();
    turn.set_rotation(&Ax1::new(Pnt::new(0., 0., 0.), axis), 3.0 * part(i, 4));
    let mut t = Trsf::translation(&Vec3::new(100. * part(i, 5) - 50., 100. * part(i, 6) - 50., 100. * part(i, 7) - 50.));
    t.multiply(&turn);
    t
}

fn block(a: [f64; 3], b: [f64; 3]) -> (Shape, f64) {
    let s = MakeBox::from_corners(&Pnt::new(a[0], a[1], a[2]), &Pnt::new(b[0], b[1], b[2])).solid().unwrap();
    (s.as_shape().clone(), (0..3).map(|k| b[k] - a[k]).product())
}
fn axes(p: [f64; 3], d: [f64; 3]) -> Ax2 {
    Ax2::from_pnt_dir(Pnt::new(p[0], p[1], p[2]), Dir::new(d[0], d[1], d[2]).unwrap())
}
fn ball(p: [f64; 3], r: f64) -> (Shape, f64) {
    (MakeOneAxis::sphere_axes(axes(p, [0., 0., 1.]), r).solid().unwrap().as_shape().clone(), 4. / 3. * PI * r * r * r)
}
fn drum(p: [f64; 3], d: [f64; 3], r: f64, h: f64) -> (Shape, f64) {
    (MakeOneAxis::cylinder_axes(axes(p, d), r, h).solid().unwrap().as_shape().clone(), PI * r * r * h)
}
fn cone(p: [f64; 3], d: [f64; 3], r: f64, q: f64, h: f64) -> (Shape, f64) {
    let s = MakeOneAxis::cone_axes(axes(p, d), r, q, h).unwrap().solid().unwrap();
    (s.as_shape().clone(), PI * h * (r * r + r * q + q * q) / 3.)
}
fn ring(p: [f64; 3], d: [f64; 3], r: f64, q: f64) -> (Shape, f64) {
    (MakeOneAxis::torus_axes(axes(p, d), r, q).solid().unwrap().as_shape().clone(), 2. * PI * PI * r * q * q)
}

/// The same body turned about the axis Z.
fn turned(b: &Body, angle: f64) -> Body {
    let mut t = Trsf::new();
    t.set_rotation(&Ax1::new(Pnt::new(0., 0., 0.), Dir::new(0., 0., 1.).unwrap()), angle);
    (b.0.moved(&Location::new(&t)), b.1)
}

const Z: [f64; 3] = [0., 0., 1.];
const X: [f64; 3] = [1., 0., 0.];

type Body = (Shape, f64);

/// The name, the two bodies and the volume of what they have in common.
fn contacts(r: f64) -> Vec<(&'static str, Body, Body, f64)> {
    let plate = || block([-20., -20., -4.], [20., 20., 0.]);
    let half = 2. / 3. * PI * r * r * r;
    let twice = |name, b: Body| { let c = turned(&b, 0.7 * r); let v = b.1; (name, b, c, v) };
    vec![
        twice("the same ball turned", ball([0., 0., 0.], r)),
        twice("the same drum turned", drum([0., 0., 0.], Z, r, 6.)),
        twice("the same cone turned", cone([0., 0., 0.], Z, r, 1.5 * r, 6.)),
        twice("the same ring turned", ring([0., 0., 0.], Z, r + 2., 1.)),
        ("a ring in a ring that touch", ring([0., 0., 0.], Z, r + 2., 1.), ring([0., 0., 0.5], Z, r + 2., 0.5), PI * PI * (r + 2.) / 2.),
        ("a ring on a ring aslant", ring([0., 0., 0.], Z, r + 2., 1.), ring([0., 0., 1.5 * 0.7f64.sin()], Z, r + 2. + 1.5 * 0.7f64.cos(), 0.5), 0.),
        ("a cone in a cone that touch", cone([0., 0., 0.], Z, r + 3., r, 6.), cone([1., 0., 0.], Z, r + 2., r - 1., 6.), 2. * PI * ((r + 2.) * (r + 2.) + (r + 2.) * (r - 1.) + (r - 1.) * (r - 1.))),
        ("a cone on the tip of a cone", cone([0., 0., 0.], Z, r, 0., 6.), cone([0., 0., 12.], [0., 0., -1.], r, 0., 6.), 0.),
        ("a ball on a block", plate(), ball([0., 0., r], r), 0.),
        ("a drum that lies on a block", plate(), drum([-3., 0., r], X, r, 6.), 0.),
        ("a drum that stands on a block", plate(), drum([0., 0., 0.], Z, r, 6.), 0.),
        ("a ring on a block", plate(), ring([0., 0., 1.], Z, r + 2., 1.), 0.),
        ("a ring that stands on a block", plate(), ring([0., 0., r + 3.], X, r + 2., 1.), 0.),
        ("a cone on its tip", plate(), cone([0., 0., 0.], Z, 0., r, 5.), 0.),
        ("a ball beside a ball", ball([0., 0., 0.], r), ball([r + 2., 0., 0.], 2.), 0.),
        ("a ball above a ball", ball([0., 0., 0.], r), ball([0., 0., r + 2.], 2.), 0.),
        ("a ball in a ball that touch", ball([0., 0., 0.], r + 1.), ball([1., 0., 0.], r), 2. * half),
        ("a ball beside a drum", drum([0., 0., -5.], Z, r, 10.), ball([r + 2., 0., 0.], 2.), 0.),
        ("a ball on a drum", drum([0., 0., -5.], Z, r, 5.), ball([0., 0., 2.], 2.), 0.),
        ("a ball in a drum", drum([0., 0., -9.], Z, r, 18.), ball([0., 0., 0.], r), 2. * half),
        ("a ball at the end of a drum", drum([0., 0., 0.], Z, r, 9.), ball([0., 0., 9.], r), half),
        ("a ring round a drum", drum([0., 0., -5.], Z, r, 10.), ring([0., 0., 0.], Z, r + 1., 1.), 0.),
        ("drums side by side", drum([0., 0., 0.], Z, r, 6.), drum([r + 2., 0., 1.], Z, 2., 6.), 0.),
        ("drums across each other that touch", drum([0., 0., -9.], Z, r, 18.), drum([-9., r + 2., 0.], X, 2., 18.), 0.),
        ("drums in line", drum([0., 0., 0.], Z, r, 6.), drum([0., 0., 6.], Z, r, 3.), 0.),
        ("a drum in a drum that touch", drum([0., 0., 0.], Z, r + 1., 6.), drum([1., 0., 0.], Z, r, 6.), PI * r * r * 6.),
        ("a cone on a drum", drum([0., 0., 0.], Z, r, 6.), cone([0., 0., 6.], Z, r, 0., 4.), 0.),
        ("a cone on a cone", cone([0., 0., 0.], Z, 0., r, 4.), cone([0., 0., 0.], [0., 0., -1.], 0., r, 4.), 0.),
        ("a ball in a corner", block([-9., -9., -9.], [9., 9., 9.]), ball([9. - r, 9. - r, 9. - r], r), 2. * half),
        ("a drum in a corner", block([-9., -9., -9.], [9., 9., 9.]), drum([9. - r, 9. - r, -9.], Z, r, 18.), PI * r * r * 18.),
        ("a ball half in a block", plate(), ball([0., 0., 0.], r.min(4.)), 2. / 3. * PI * r.min(4.).powi(3)),
        ("a ring half in a block", plate(), ring([0., 0., 0.], Z, r + 2., 1.), PI * PI * (r + 2.)),
        ("a ring on a ring", ring([0., 0., 0.], Z, r + 3., 1.), ring([0., 0., 1.5], Z, r + 3., 0.5), 0.),
        ("a ring in a wider ring that touch outside", ring([0., 0., 0.], Z, r + 3., 1.), ring([0., 0., 0.], Z, r + 3.5, 0.5), PI * PI * (r + 3.5) / 2.),
        ("a ball in a ring", ring([0., 0., 0.], Z, r + 1., 1.), ball([0., 0., 0.], r), 0.),
        ("a ball in a cone", cone([0., 0., 0.], Z, 0., 3. * r, 3. * r), ball([0., 0., 2f64.sqrt() * r], r), 2. * half),
        ("a ring in a drum", drum([0., 0., -5.], Z, r + 4., 10.), ring([0., 0., 0.], Z, r + 3., 1.), 2. * PI * PI * (r + 3.)),
    ]
}

/// What came out, but for the right volume: how often, and for which places.
fn faults(name: &str, places: std::ops::Range<u32>, size: f64) -> BTreeMap<String, Vec<u32>> {
    faults_as(name, places, size, [false; 2])
}

/// The same with the first or the second body as a copy with splines for surfaces.
fn faults_as(name: &str, places: std::ops::Range<u32>, size: f64, splines: [bool; 2]) -> BTreeMap<String, Vec<u32>> {
    faults_beside(name, places, size, splines, [0.; 3])
}

/// The same with the second body moved away by `aside`.
fn faults_beside(name: &str, places: std::ops::Range<u32>, size: f64, splines: [bool; 2], aside: [f64; 3]) -> BTreeMap<String, Vec<u32>> {
    let mut bad = BTreeMap::<String, Vec<u32>>::new();
    for i in places {
        let r = [1.0, 2.0, 2.5, 5.0][(i % 4) as usize];
        let (_, mut a, mut b, common) = contacts(r).into_iter().find(|c| c.0 == name).unwrap();
        for (body, _) in [(&mut a, splines[0]), (&mut b, splines[1])].into_iter().filter(|x| x.1) {
            body.0 = occt_brepbuilder2::modifier::nurbs_convert::NurbsConvert::new(&body.0).unwrap().shape().clone();
        }
        let mut hair = Trsf::default();
        hair.set_translation(&Vec3::new(aside[0], aside[1], aside[2]));
        b.0 = b.0.moved(&Location::new(&hair));
        let mut t = place(i);
        t.set_scale_factor(size).unwrap();
        let moved = |s: &Shape, copy: bool| match copy {
            true => occt_brepbuilder2::modifier::Transform::new(s, &t, true).unwrap().shape().unwrap().clone(),
            false => s.moved(&Location::new(&t)),
        };
        let (sa, sb) = (moved(&a.0, size != 1. || i & 8 > 0), moved(&b.0, size != 1. || i & 16 > 0));
        for (op, right) in [(Operation::Fuse, a.1 + b.1 - common), (Operation::Cut, a.1 - common), (Operation::Common, common)] {
            let done = std::panic::catch_unwind(|| {
                let mut x = BooleanOperation::with_shapes(sa.clone(), sb.clone(), op);
                x.set_run_parallel(false);
                x.build();
                if x.has_errors() {
                    // (Shown when the test fails.)
                    println!("{name} {splines:?} at {i}, {op:?}: {:?}", x.report().errors().iter().map(|a| (a.kind, a.why.clone())).collect::<Vec<_>>());
                    return "refused";
                }
                let volume = occt_gprop::brep_gprop::volume_properties_eps(x.shape(), 1e-6, false, false).unwrap().0.mass();
                if (volume / size.powi(3) - right).abs() < 1e-5 * (a.1 + b.1) { "" } else { "a wrong volume" }
            });
            let how = done.unwrap_or("a panic");
            if !how.is_empty() {
                bad.entry(format!("{how} of {op:?}")).or_default().push(i);
            }
        }
    }
    bad
}

/// The planes and the balls miss each other's pole by the last digit and cross in a circle of 1e-8 mm there. Its curve
/// on the ball has no numbers, and OCCT goes on without it.
#[test]
fn balls_that_touch_at_their_poles_do_not_stop_the_program() {
    let bad = [faults("a ball above a ball", 0..12, 1.), faults("a ball on a block", 412..413, 1.), faults("the same cone turned", 23..24, 200.)];
    assert!(bad.iter().all(|b| b.is_empty()), "{bad:?}");
}

/// Rounding lets the ball cross a wall or a drum in a line of 5e-7 mm, which is no hole. OCCT's cut and fuse are wrong.
#[test]
fn a_ball_in_a_corner_and_beside_a_drum_makes_no_hole_there() {
    let bad: Vec<_> = [("a ball in a corner", 7), ("a ball in a corner", 67), ("a ball beside a drum", 399), ("a ball beside a drum", 471)]
        .into_iter().map(|(name, i)| (name, i, faults(name, i..i + 1, 1.))).filter(|b| !b.2.is_empty()).collect();
    assert!(bad.is_empty(), "{bad:?}");
}

/// A hollow that touches the wall of its body from within leaves a vertex inside that wall, which is also the only one of a
/// closed edge. OCCT then takes the edge for one without length, and joins or cuts with a wall in the same plane wrongly.
#[test]
fn a_hollow_that_touches_a_wall_from_within_keeps_its_edges() {
    let hollows = [
        ("a bore from below", drum([9., 2., -1.], [0., 0., 1.], 1., 4.).0, 3. * PI),
        ("a bore between two walls", drum([5., 4., -1.], [0., 0., 1.], 4., 4.).0, 48. * PI),
        ("a closed drum", drum([9., 2., 1.], [0., 0., 1.], 1., 2.).0, 2. * PI),
        ("a ball on the floor", ball([5., 4., 1.], 1.).0, 4. / 3. * PI),
    ];
    let mut bad = Vec::new();
    for i in 0..3 {
        let at = Location::new(&place(i));
        let volume_of = |a: &Shape, b: &Shape, op: Operation| {
            let mut x = BooleanOperation::with_shapes(a.clone(), b.clone(), op);
            x.set_run_parallel(false);
            x.build();
            assert!(!x.has_errors(), "{:?}", x.report().errors().iter().map(|a| (a.kind, a.why.clone())).collect::<Vec<_>>());
            (x.shape().clone(), occt_gprop::brep_gprop::volume_properties_eps(x.shape(), 1e-6, false, false).unwrap().0.mass())
        };
        for (name, hollow, lost) in &hollows {
            let (body, _) = volume_of(&block([0.; 3], [10., 8., 6.]).0.moved(&at), &hollow.moved(&at), Operation::Cut);
            for (height, below) in [(6., 480. - lost), (4., 320. - lost)] {
                let other = block([0.; 3], [10., 8., height]).0.moved(&at);
                for (op, right) in [(Operation::Common, below), (Operation::Fuse, 480.), (Operation::Cut, 480. - lost - below)] {
                    let volume = volume_of(&body, &other, op).1;
                    if (volume - right).abs() > 1e-4 {
                        bad.push((*name, i, height, op, volume, right));
                    }
                }
            }
        }
    }
    assert!(bad.is_empty(), "{bad:?}");
}

/// The window of Viviani: a drum through the middle of a ball touches it from within, and the line where they cross runs
/// through that point to and fro. Where the pole of the ball lies there, the line has an angle of its own at its end.
#[test]
fn a_drum_touches_a_ball_from_within_at_its_pole() {
    let common = 16. / 3. * (PI / 2. - 2. / 3.);
    let (ball, drum) = (ball([0.; 3], 2.).0, drum([1., 0., 0.], [0., 0., 1.], 1., 5.).0);
    for angle in [-PI / 2., PI / 2., 0.] {
        let mut turn = Trsf::new();
        turn.set_rotation(&Ax1::new(Pnt::new(0., 0., 0.), Dir::new(0., 1., 0.).unwrap()), angle);
        for at in [Trsf::new(), place(0), place(1)] {
            let ball = ball.moved(&Location::new(&turn)).moved(&Location::new(&at));
            for (op, right) in [
                (Operation::Common, common),
                (Operation::Fuse, 5. * PI + 32. / 3. * PI - common),
                (Operation::Cut, 32. / 3. * PI - common),
            ] {
                let mut x = BooleanOperation::with_shapes(ball.clone(), drum.moved(&Location::new(&at)), op);
                x.build();
                assert!(!x.has_errors(), "{angle} {op:?} {:?}", x.report().errors().iter().map(|a| (a.kind, a.why.clone())).collect::<Vec<_>>());
                let volume = occt_gprop::brep_gprop::volume_properties_eps(x.shape(), 1e-9, false, false).unwrap().0.mass();
                assert!((volume - right).abs() < 1e-6, "{angle} {op:?} {volume}, right {right}");
            }
        }
    }
}

/// A pin in a bore, a ring in its groove, a ball in its seat: two faces that touch along a line, or lie in one place all over.
/// The bounds of their pieces do not tell them apart, their distance does. The same as splines: then OCCT finds only
/// stretches of the line, by the last digits.
#[test]
fn faces_that_touch_along_a_line_are_not_refused() {
    let names = [
        "the same ball turned", "the same ring turned", "a ring in a ring that touch", "a ring on a ring", "a ball in a ring", "a ball in a cone",
        "a ring in a wider ring that touch outside", "a ring in a drum", "a ring round a drum", "a ball in a drum", "a drum in a drum that touch",
    ];
    let bad: Vec<_> = names
        .iter()
        .flat_map(|name| [[false; 2], [false, true], [true, false], [true; 2]].map(|splines| (name, splines, faults_as(name, 1..3, 1., splines))))
        .filter(|(.., f)| !f.is_empty())
        .collect();
    assert!(bad.is_empty(), "{bad:?}");
}

/// Rounding moves a body by a hair, and then OCCT finds a line of contact in stretches, twice, or as a loop that does not
/// close. The ball that just fits into a ring was their whole common then, in OCCT too.
#[test]
fn bodies_that_miss_their_contact_by_a_hair_are_no_worse() {
    let names = [
        "a ball in a ring", "a ring on a ring aslant", "a ring in a ring that touch", "a ring round a drum", "a cone in a cone that touch",
        "a cone on the tip of a cone", "a drum in a drum that touch",
    ];
    let hairs = [[3e-11, 1e-11, -2e-11], [-6e-10, 5e-10, 6e-10], [7e-9, 0., -7e-9]];
    let mut bad = Vec::new();
    for (name, aside) in names.iter().flat_map(|name| hairs.map(|aside| (name, aside))) {
        for splines in [[false; 2], [true, false]] {
            let faults = faults_beside(name, 1..3, 1., splines, aside);
            if !faults.is_empty() {
                bad.push((name, aside, splines, faults));
            }
        }
    }
    // (The angle between two faces that touch along their edge says nothing of which lies inside.)
    bad.extend([(&"a ring on a ring", [0.; 3], [false; 2], faults("a ring on a ring", 0..4, 1.))].into_iter().filter(|x| !x.3.is_empty()));
    assert!(bad.is_empty(), "{bad:?}");
}

#[test]
#[ignore = "takes long"]
fn bodies_that_touch_everywhere() {
    let many = std::env::var("PLACES").ok().and_then(|x| x.parse().ok()).unwrap_or(200);
    let size = std::env::var("SIZE").ok().and_then(|x| x.parse().ok()).unwrap_or(1.);
    let names: Vec<&str> = contacts(1.).iter().map(|c| c.0).collect();
    let bad: Vec<String> = names.iter().filter_map(|n| {
        let f = faults(n, 0..many, size);
        (!f.is_empty()).then(|| format!("{n}: {}", f.iter().map(|(k, l)| format!("{k} {} times: {:?}", l.len(), &l[..l.len().min(6)])).collect::<Vec<_>>().join("; ")))
    }).collect();
    assert!(bad.is_empty(), "of {many} places:\n{}", bad.join("\n"));
}

/// A circle made of splines has lines where two of its parts meet. A ray through one was taken for a ray that touches the
/// face; where the body has no other face there was no second ray, and a point inside was outside.
#[test]
fn a_ray_through_a_line_where_two_parts_of_a_spline_meet_is_no_touch() {
    use occt_topo::top_abs::State;
    for (name, body, middle) in [("ball", ball([0., 0., 0.], 5.), 0.), ("ring", ring([0., 0., 0.], Z, 7., 1.), 7.)] {
        let body = occt_brepbuilder2::modifier::nurbs_convert::NurbsConvert::new(&body.0).unwrap().shape().clone();
        let mut inside = occt_classify::brep_class3d::SolidClassifier::new(&body).unwrap();
        for i in 0..48 {
            let (turn, far) = (f64::from(i / 4) * PI / 6., f64::from(i % 4) * 0.4);
            let (sin, cos) = turn.sin_cos();
            for (out, state) in [(middle + 0.7 * far, State::In), (middle + 5.5, State::Out)] {
                inside.perform(&Pnt::new(out * cos, out * sin, 0.3), 1e-7).unwrap();
                assert_eq!(inside.state(), state, "{name}, {i}: {out} from the axis");
            }
        }
    }
}
