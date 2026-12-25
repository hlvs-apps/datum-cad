//! How far a curve lies beside its chords (`src/chords.cpp`): where a face ends in the parameters of its
//! surface, and whether an edge leaves a region, is told from chords. Held against the formula of splines
//! that are made from numbers.

mod common;

use common::splines::{plate, Spline};
use common::tessellated::read;
#[cfg(not(feature = "rust-kernel"))]
use common::Numbers;
use datum_core::geom::GeometryBackend;
#[cfg(not(feature = "rust-kernel"))]
use datum_occt::beside_chord;
use datum_occt::OcctBackend;

#[cfg(not(feature = "rust-kernel"))]
fn bound(s: &Spline, part: [f64; 2], aside: f64) -> f64 {
    let poles: Vec<[f64; 4]> = s.poles.iter().map(|[x, y, w]| [*x, *y, 0.0, *w]).collect();
    beside_chord(&poles, &s.inner, part, aside).expect("told")
}

// Value: protects=a spline, with weights or without, is nowhere further from its chord than is said, and a
// short piece of it not much closer; fails_when=a few places between the ends of a chord are taken for the
// curve: one that winds meets the chord there and leaves it in between; why_new=the shapes of the other
// tests bend one way between two places; seam=Chords::off; no_claim=none
// (The Rust kernel has no chords: `src/chords.cpp` serves the checks of the C++ side.)
#[cfg(not(feature = "rust-kernel"))]
#[test]
fn a_curve_is_never_further_from_its_chord_than_told() {
    // On the chord at both ends and in the middle, 0.046875 beside it at a quarter; and a curve of degree 12
    // that is on it at every 32nd up to an eighth.
    let bezier = |poles: Vec<[f64; 3]>| Spline {
        poles,
        inner: Vec::new(),
    };
    let third = 1.0 / 3.0;
    let s = bezier(vec![
        [0.0, 0.0, 1.0],
        [third, 0.5 * third, 1.0],
        [2.0 * third, -0.5 * third, 1.0],
        [1.0, 0.0, 1.0],
    ]);
    assert!((s.beside_chord([0.0, 1.0], 4) - 0.046875).abs() < 1e-12);
    assert!(bound(&s, [0.0, 1.0], 0.0) >= 0.046875);

    let mut numbers = Numbers(17);
    let mut next = || 0.5 * (numbers.next() + 1.0);
    let (mut told, mut seen, mut followed) = (0.0, 0.0, 0);
    for case in 0..3000 {
        let degree = 1 + (12.0 * next()) as usize;
        let knots = (6.0 * next()) as usize;
        let rational = case % 2 == 1;
        let poles = (0..=degree + knots)
            .map(|i| {
                let [x, y, w] = [next(), next(), next()];
                let weight = if rational { 0.1 + 6.0 * w } else { 1.0 };
                [3.0 * i as f64 + 8.0 * x, 20.0 * y, weight]
            })
            .collect();
        let inner = (0..knots)
            .map(|i| (i as f64 + 0.1 + 0.8 * next()) / knots as f64)
            .collect();
        let spline = Spline { poles, inner };
        let from = [0.0, 0.8 * next()][case / 2 % 2];
        let long = (1.0 - from) * [1.0, 0.2, 0.01][case % 3] * (0.1 + 0.9 * next());
        let part = [from, from + long];
        let (most, near) = (bound(&spline, part, 0.0), spline.beside_chord(part, 400));
        assert!(
            most >= near - 1e-9,
            "case {case}: {near} beside, told {most}: {spline:?} {part:?}"
        );
        if case % 3 == 2 {
            told += most;
            seen += near;
        }
        // The curve that runs beside it, where a spline follows that.
        if case % 50 == 0 && degree > 1 && !rational {
            let aside = 0.2 * next();
            let at = |t: f64| {
                let h = 1e-6;
                let (p, a, b) = (
                    spline.at(t),
                    spline.at((t - h).max(0.0)),
                    spline.at((t + h).min(1.0)),
                );
                let long = (b[0] - a[0]).hypot(b[1] - a[1]);
                [
                    p[0] + aside * (b[1] - a[1]) / long,
                    p[1] - aside * (b[0] - a[0]) / long,
                ]
            };
            let (a, b) = (at(part[0]), at(part[1]));
            let near = (1..200).map(|k| {
                let s = f64::from(k) / 200.0;
                let p = at(part[0] + s * (part[1] - part[0]));
                (p[0] - a[0] - s * (b[0] - a[0])).hypot(p[1] - a[1] - s * (b[1] - a[1]))
            });
            let near = near.fold(0.0, f64::max);
            let most = bound(&spline, part, aside);
            assert!(
                most >= near - 1e-4,
                "case {case}: {near} beside, told {most}: {aside} {spline:?}"
            );
            followed += usize::from(most < 1e3);
        }
    }
    assert!(followed > 10, "{followed} offsets followed");
    assert!(told < 1.6 * seen, "short pieces: {told} told, {seen} seen");
}

/// An edge from (0, 0) to (100, 0) with `n` waves `deep` mm deep, down where each begins and ends.
fn waves(n: usize, deep: f64) -> Spline {
    // A cubic spline with four spans for each wave and all its poles on a cosine is one about as deep.
    let spans = 4 * n;
    let poles = (0..spans + 3)
        .map(|i| {
            // (Where a pole of a cubic spline with even knots stands: the mean of the three knots at it.)
            let knot = |k: usize| k.saturating_sub(2).min(spans) as f64 / spans as f64;
            let t = (knot(i) + knot(i + 1) + knot(i + 2)) / 3.0;
            let turn = std::f64::consts::TAU * n as f64 * t;
            [100.0 * t, -0.5 * deep * (1.0 - turn.cos()), 1.0]
        })
        .collect();
    let inner = (1..spans).map(|k| k as f64 / spans as f64).collect();
    Spline { poles, inner }
}

// Value: protects=a ball in a tooth of a plate is seen to cross the plate, however many teeth its edge has;
// fails_when=where the face ends is told from the ends and the middle of a 64th of the edge: with 128 teeth
// these lie on the roots, and the teeth counted as beside the face; why_new=no other edge winds between two
// such places; seam=Sheet::part_of, Sheet::beside; no_claim=none
#[test]
fn a_ball_in_a_tooth_of_an_edge_crosses_the_plate() {
    let mut b = OcctBackend::new();
    for n in [64, 128] {
        let edge = waves(n, 1.0);
        let body = read(&mut b, &plate(&edge, 10.0, 2.0));
        for (tooth, on_it) in [(n / 4, true), (n / 2 + 1, true), (n / 3, false)] {
            let middle = (tooth as f64 + if on_it { 0.5 } else { 0.0 }) / n as f64;
            let [x, _] = edge.at(middle);
            let ball = b.sphere(0.12).expect("ball");
            let ball = b.translate(ball, x, -0.55, 2.01).expect("placed");
            #[cfg(not(feature = "rust-kernel"))]
            let crosses = !b.face_crossings(body, ball).expect("looked").is_empty();
            // (Nothing but the boolean looks for crossings there.)
            #[cfg(feature = "rust-kernel")]
            let crosses = b.common_volume(body, ball).expect("measured") > 0.0;
            assert_eq!(crosses, on_it, "{n} teeth, tooth {tooth}");
        }
    }
}
