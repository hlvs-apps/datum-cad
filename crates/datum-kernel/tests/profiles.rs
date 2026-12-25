//! Flat faces and what is drawn from them, against formulas.
#![cfg(feature = "kernel")]

use std::f64::consts::PI;

use datum_kernel::{new_ctx, Digests, OcctCtx, UniquePtr};

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// `x` is `y` but for a billionth.
#[track_caller]
fn near(x: f64, y: f64) {
    assert!((x - y).abs() <= 1e-9 * y.abs().max(1.0), "{x} is not {y}");
}

/// The volume of `face`, drawn up by 1.
#[track_caller]
fn drawn(c: &mut UniquePtr<OcctCtx>, face: usize) -> f64 {
    let solid = c.pin_mut().extrude(face, 1.0).unwrap();
    c.volume(solid).unwrap()
}

#[test]
fn an_ellipse_holds_its_area_whichever_axis_is_the_longer() {
    let mut c = ctx();
    for (rx, ry) in [(6.0, 4.0), (4.0, 6.0), (5.0, 5.0), (300.0, 0.25)] {
        let face = c.pin_mut().profile_ellipse(rx, ry).unwrap();
        near(c.pin_mut().surface_area(face).unwrap(), PI * rx * ry);
        near(drawn(&mut c, face), PI * rx * ry);
    }
    for (rx, ry) in [
        (0.0, 1.0),
        (1.0, -1.0),
        (f64::NAN, 1.0),
        (1.0, f64::INFINITY),
    ] {
        assert!(c.pin_mut().profile_ellipse(rx, ry).is_err());
    }
}

/// The area inside the closed cubic spline through `points`, whose parameter grows by the chord from point to
/// point. At the first point it has the tangent of the polynomial through the first four points (three, where
/// there are no more); at the others its second derivative is continuous. No kernel is asked.
fn spline_area(points: &[[f64; 2]]) -> f64 {
    let n = points.len();
    let place = |i: usize| points[i % n];
    let steps: Vec<f64> = (0..n)
        .map(|i| (place(i + 1)[0] - place(i)[0]).hypot(place(i + 1)[1] - place(i)[1]))
        .collect();
    let at = |i: usize| steps[..i].iter().sum::<f64>();
    let tangent = |axis: usize| {
        let near = n.min(4);
        let others = |i: usize| (0..near).filter(move |&j| j != i);
        let slope = |i: usize| match i {
            0 => others(0).map(|j| -1.0 / at(j)).sum::<f64>(),
            _ => {
                let above: f64 = others(i).filter(|&j| j != 0).map(|j| -at(j)).product();
                above / others(i).map(|j| at(i) - at(j)).product::<f64>()
            }
        };
        (0..near).map(|i| slope(i) * points[i][axis]).sum::<f64>()
    };
    // The slopes at the points: a system of three diagonals, dominated by the middle one, so this settles.
    let slopes = |axis: usize| {
        let mut m = vec![tangent(axis); n + 1];
        let rise = |i: usize| (place(i + 1)[axis] - place(i)[axis]) / steps[i];
        for _ in 0..200 {
            for i in 1..n {
                let (before, after) = (steps[i - 1], steps[i]);
                let right = 3.0 * (after * rise(i - 1) + before * rise(i));
                m[i] = (right - after * m[i - 1] - before * m[i + 1]) / (2.0 * (before + after));
            }
        }
        m
    };
    let slopes = [slopes(0), slopes(1)];
    // Half the integral of x dy - y dx, a polynomial of degree 5 on each span: three Gauss points are exact.
    let mut area = 0.0;
    for i in 0..n {
        let h = steps[i];
        for (at, weight) in [(-(0.6f64.sqrt()), 5.0), (0.0, 8.0), (0.6f64.sqrt(), 5.0)] {
            let t = (1.0 + at) / 2.0;
            let [(x, dx), (y, dy)] = [0, 1].map(|axis| {
                let (p, q) = (place(i)[axis], place(i + 1)[axis]);
                let (u, v) = (h * slopes[axis][i], h * slopes[axis][i + 1]);
                let (a, b) = (2.0 * (p - q) + u + v, 3.0 * (q - p) - 2.0 * u - v);
                let value = ((a * t + b) * t + u) * t + p;
                (value, (3.0 * a * t + 2.0 * b) * t + u)
            });
            area += weight / 18.0 * (x * dy - y * dx) / 2.0;
        }
    }
    area
}

#[test]
fn a_spline_goes_through_its_points_and_holds_the_area_inside_either_way_round() {
    let mut c = ctx();
    let around: Vec<[f64; 2]> = (0..40)
        .map(|i| f64::from(i) * PI / 20.0)
        .map(|a| {
            [
                (20.0 + (3.0 * a).cos()) * a.cos(),
                (15.0 + (5.0 * a).sin()) * a.sin(),
            ]
        })
        .collect();
    let outlines = [
        &[
            [6.0, 0.0],
            [2.0, 4.0],
            [-5.0, 2.0],
            [-4.0, -2.0],
            [0.0, -3.0],
        ][..],
        &[[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]],
        &[[0.0, 0.0], [5.0, 0.0], [3.0, 6.0]],
        &around,
    ];
    for outline in outlines {
        let mut points = outline.to_vec();
        for _ in 0..2 {
            let face = c.pin_mut().profile_spline(points.as_flattened()).unwrap();
            let area = spline_area(&points).abs();
            near(c.pin_mut().surface_area(face).unwrap(), area);
            near(drawn(&mut c, face), area);
            points.reverse();
        }
    }
}

#[test]
fn a_spline_that_meets_itself_is_an_error() {
    let mut c = ctx();
    let mut said = |points: &[[f64; 2]]| {
        let made = c.pin_mut().profile_spline(points.as_flattened());
        made.unwrap_err().what().to_string()
    };
    // An eight, and one through a point twice.
    let eight = [[-4.0, -2.0], [4.0, 2.0], [4.0, -2.0], [-4.0, 2.0]];
    assert!(said(&eight).contains("crosses itself"), "{}", said(&eight));
    let twice = [
        [0.0, 0.0],
        [5.0, 5.0],
        [5.0, -5.0],
        [0.0, 0.0],
        [-5.0, -5.0],
        [-5.0, 5.0],
    ];
    said(&twice);
    said(&[[0.0, 0.0], [1.0, 0.0]]);
    said(&[[0.0, 0.0], [1.0, 0.0], [f64::NAN, 1.0]]);
    // All on one line: nothing inside.
    said(&[[0.0, 0.0], [1.0, 0.0], [3.0, 0.0]]);
}

/// A corner of an outline from which a line runs.
fn corner(x: f64, y: f64) -> [f64; 7] {
    [x, y, 0.0, 0.0, 0.0, 0.0, 0.0]
}

#[test]
fn an_offset_outline_has_round_corners_outside_and_sharp_ones_inside() {
    let mut c = ctx();
    let square = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
    let square = c.pin_mut().profile(square.as_flattened()).unwrap();
    // An L of two bars 6 mm wide: five corners stand out, one points in.
    let l = [
        [0.0, 0.0],
        [20.0, 0.0],
        [20.0, 6.0],
        [6.0, 6.0],
        [6.0, 20.0],
        [0.0, 20.0],
    ];
    let l = c.pin_mut().profile(l.as_flattened()).unwrap();
    let ball = c.pin_mut().profile_ellipse(5.0, 5.0).unwrap();
    for (face, distance, area) in [
        (square, 2.0, 100.0 + 80.0 + 4.0 * PI),
        (square, -2.0, 36.0),
        (l, 1.0, 204.0 + 80.0 + 5.0 * PI / 4.0 - 1.0),
        // Inwards the corner that points in becomes an arc about it.
        (l, -1.0, 204.0 - 80.0 + 5.0 - PI / 4.0),
        (ball, 1.0, 36.0 * PI),
        (ball, -2.0, 9.0 * PI),
    ] {
        let moved = c.pin_mut().offset_profile(face, distance).unwrap();
        near(c.pin_mut().surface_area(moved).unwrap(), area);
        near(drawn(&mut c, moved), area);
    }
    let mut said = |face, distance| {
        let made = c.pin_mut().offset_profile(face, distance);
        made.unwrap_err().what().to_string()
    };
    assert!(said(square, 0.0).contains("non-zero"));
    said(square, -5.0);
    said(square, -7.0);
    said(ball, -6.0);
    // The bars of a dumbbell part from their link: two loops.
    let dumbbell = [
        [0.0, 0.0],
        [10.0, 0.0],
        [10.0, 4.0],
        [20.0, 4.0],
        [20.0, 0.0],
        [30.0, 0.0],
        [30.0, 10.0],
        [20.0, 10.0],
        [20.0, 6.0],
        [10.0, 6.0],
        [10.0, 10.0],
        [0.0, 10.0],
    ];
    let dumbbell = c.pin_mut().profile(dumbbell.as_flattened()).unwrap();
    let two = c.pin_mut().offset_profile(dumbbell, -2.0).unwrap_err();
    assert!(
        two.what().contains("splits into 2 separate loops"),
        "{}",
        two.what()
    );
}

#[test]
fn rounded_corners_lose_what_the_formula_says_also_beside_holes() {
    let mut c = ctx();
    // What a corner of 90 degrees loses.
    let lost = |r: f64| r * r * (1.0 - PI / 4.0);
    let square = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
    let square = c.pin_mut().profile(square.as_flattened()).unwrap();
    let all = c.pin_mut().fillet_profile(square, 2.0, &[]).unwrap();
    near(
        c.pin_mut().surface_area(all).unwrap(),
        100.0 - 4.0 * lost(2.0),
    );
    // Smooth all round now.
    let again = c.pin_mut().fillet_profile(all, 1.0, &[]).unwrap_err();
    assert!(again.what().contains("no sharp corner"));
    let two = [0.0, 0.0, 3.0, 10.0, 10.0, 1.0];
    let two = c.pin_mut().fillet_profile(square, 0.0, &two).unwrap();
    near(
        c.pin_mut().surface_area(two).unwrap(),
        100.0 - lost(3.0) - lost(1.0),
    );
    let far = c.pin_mut().fillet_profile(square, 0.0, &[5.0, 0.0, 1.0]);
    assert!(far
        .unwrap_err()
        .what()
        .contains("(5.0000, 0.0000) is not a single vertex"));
    let large = c.pin_mut().fillet_profile(square, 6.0, &[]).unwrap_err();
    assert!(large.what().contains("does not fit"), "{}", large.what());

    // A plate with a square hole, which runs clockwise: its corners gain what those outside lose.
    let plate = [
        corner(0.0, 0.0),
        corner(20.0, 0.0),
        corner(20.0, 20.0),
        corner(0.0, 20.0),
        corner(6.0, 6.0),
        corner(6.0, 12.0),
        corner(12.0, 12.0),
        corner(12.0, 6.0),
    ];
    let plate = c
        .pin_mut()
        .profile_area(plate.as_flattened(), &[4, 4])
        .unwrap();
    let round = c.pin_mut().fillet_profile(plate, 1.0, &[]).unwrap();
    near(c.pin_mut().surface_area(round).unwrap(), 400.0 - 36.0);
    near(drawn(&mut c, round), 364.0);
    assert_eq!(c.face_total(round).unwrap(), 1);
}
