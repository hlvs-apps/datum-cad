//! W6a: the pure-Rust `route::Route` reproduces the kernel's `sweep_point_path` SPINE —
//! the same curve on the same chord-length parameterization — measured against the real
//! OCCT curve through `GeometryBackend::sample_point_path_spine`.
//!
//! Stated tolerance: positions within 1e-7 mm and first derivatives within 1e-7 (relative to
//! their size) at every point parameter, every span midpoint and quarter point, for open
//! paths of 2 / 3 / 4 / many points (the kernel's degree-1 / degree-2 / clamped-cubic cases)
//! and closed loops of 3 / 4 / many points (C1 seam with the one-sided Lagrange tangent).

use datum_core::geom::{GeometryBackend, PathUp, PointPathSpec};
use datum_core::route::Route;
use datum_occt::OcctBackend;
use std::f64::consts::TAU;

const POS_TOL: f64 = 1e-7;
const DER_TOL: f64 = 1e-7;

/// The `up` only matters to the route's frame checks: a direction no tangent here nears.
fn spec(points: Vec<(f64, f64, f64)>, closed: bool) -> PointPathSpec {
    PointPathSpec {
        points,
        closed,
        up: PathUp::Fixed((0.37, -0.61, 0.70)),
    }
}

/// An irregular 3D point list (uneven spacing, varying curvature, a climb).
fn wiggle(n: usize) -> Vec<(f64, f64, f64)> {
    (0..n)
        .map(|i| {
            let x = i as f64;
            (
                12.0 * x + 3.0 * (x * 0.9).sin(),
                25.0 * (x * 0.45).sin() + 2.0 * x,
                4.0 * (x * 0.3).cos() + 0.7 * x,
            )
        })
        .collect()
}

/// A loop with unequal spacing in 3D.
fn ring(n: usize) -> Vec<(f64, f64, f64)> {
    (0..n)
        .map(|i| {
            let a = TAU * (i as f64 + 0.3 * (i as f64 * 1.7).sin()) / n as f64;
            (60.0 * a.cos(), 35.0 * a.sin(), 8.0 * (2.0 * a).sin())
        })
        .collect()
}

/// Compare the route against the kernel at every point parameter plus three points per
/// span; return the worst position and relative derivative differences.
fn compare(b: &mut OcctBackend, s: &PointPathSpec) -> (f64, f64) {
    let route = Route::from_point_path(s).unwrap();
    let knots = route.point_params().to_vec();
    let mut params = Vec::new();
    for w in knots.windows(2) {
        for f in [0.0, 0.25, 0.5, 0.75] {
            params.push(w[0] + f * (w[1] - w[0]));
        }
    }
    params.push(*knots.last().unwrap());
    let kernel = b.sample_point_path_spine(s, &params).unwrap();
    assert_eq!(kernel.len(), params.len());
    let (mut dp, mut dd) = (0.0_f64, 0.0_f64);
    for (&u, k) in params.iter().zip(&kernel) {
        let p = route.point_at_param(u);
        let d = route.derivative_at_param(if u >= route.param_length() && s.closed {
            // The loop's end parameter IS its start: compare the derivative there from
            // the curve's own start (the seam is C1, so both sides agree).
            0.0
        } else {
            u
        });
        let e: f64 = (0..3)
            .map(|i| (p[i] - k.point[i]).powi(2))
            .sum::<f64>()
            .sqrt();
        let m: f64 = (0..3).map(|i| k.derivative[i].powi(2)).sum::<f64>().sqrt();
        let ed: f64 = (0..3)
            .map(|i| (d[i] - k.derivative[i]).powi(2))
            .sum::<f64>()
            .sqrt();
        dp = dp.max(e);
        dd = dd.max(ed / m.max(1e-12));
    }
    eprintln!(
        "{} points (closed {}): max |dP| {dp:.2e} mm, max |dP'|/|P'| {dd:.2e}",
        s.points.len(),
        s.closed
    );
    (dp, dd)
}

#[test]
fn the_route_is_the_kernel_spine_for_open_paths() {
    let mut b = OcctBackend::new();
    for n in [2usize, 3, 4, 5, 9, 40] {
        let s = spec(wiggle(n), false);
        let (dp, dd) = compare(&mut b, &s);
        assert!(
            dp <= POS_TOL && dd <= DER_TOL,
            "open n={n}: pos {dp:.3e} der {dd:.3e}"
        );
    }
}

#[test]
fn the_route_is_the_kernel_spine_for_closed_loops() {
    let mut b = OcctBackend::new();
    for n in [3usize, 4, 5, 9, 64] {
        let s = spec(ring(n), true);
        let (dp, dd) = compare(&mut b, &s);
        assert!(
            dp <= POS_TOL && dd <= DER_TOL,
            "closed n={n}: pos {dp:.3e} der {dd:.3e}"
        );
    }
}

#[test]
fn the_route_is_the_kernel_spine_for_a_dense_tower_loop() {
    // A long loop like a conveyor's: straights, a vertical tower, tight turns, 300+ points.
    let mut pts = Vec::new();
    for i in 0..60 {
        pts.push((i as f64 * 5.0, 0.0, 0.0));
    }
    for i in 0..=30 {
        let a = std::f64::consts::FRAC_PI_2 * i as f64 / 30.0;
        pts.push((300.0 + 80.0 * a.sin(), 0.0, 80.0 - 80.0 * a.cos()));
    }
    for i in 1..40 {
        pts.push((380.0, 0.0, 80.0 + i as f64 * 5.0));
    }
    for i in 0..=30 {
        let a = std::f64::consts::PI * i as f64 / 30.0;
        pts.push((380.0 + 20.0 - 20.0 * a.cos(), 20.0 * a.sin(), 280.0));
    }
    for i in 1..96 {
        let z = 280.0 - i as f64 * (280.0 / 96.0);
        pts.push((420.0, 0.0, z));
    }
    for i in 1..84 {
        pts.push((420.0 - i as f64 * 5.0, 0.0, 0.0));
    }
    pts.pop();
    let s = spec(pts, true);
    let (dp, dd) = compare(&mut OcctBackend::new(), &s);
    assert!(
        dp <= POS_TOL && dd <= DER_TOL,
        "tower loop: pos {dp:.3e} der {dd:.3e}"
    );
}

#[test]
fn spine_sampling_rejects_bad_input() {
    let mut b = OcctBackend::new();
    let s = spec(wiggle(5), false);
    let route = Route::from_point_path(&s).unwrap();
    let past = route.param_length() + 1.0;
    let e = b.sample_point_path_spine(&s, &[past]).unwrap_err();
    assert!(
        e.message.contains("sample_point_path_spine"),
        "{}",
        e.message
    );
    let bad = spec(vec![(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)], false);
    assert!(b.sample_point_path_spine(&bad, &[0.0]).is_err());
}
