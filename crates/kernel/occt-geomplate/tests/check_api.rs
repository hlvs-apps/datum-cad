// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Calls that the comparisons with OCCT do not make: in another order, with points that are no numbers, far away, all in
//! one place or on a line, and with settings at their ends. Each has to give an answer or an error, and in time.

use occt_brepadaptor::CurveAdaptor;
use occt_geom::{Curve, GeomAdaptorCurve, HCurve, Line, Shape, TrimmedCurve};
use occt_geomplate::average_plane::{AxesOption, NormalOption};
use occt_geomplate::plate::{LinearXYZConstraint, PinpointConstraint, Plate};
use occt_geomplate::{BuildAveragePlane, BuildPlateSurface, CurveConstraint, MakeApprox, PlateSurface, PointConstraint, Settings};
use occt_gp::{Dir, Pnt, Vec3, XY, XYZ};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{mpsc, Arc};
use std::time::Duration;

/// splitmix64, as in the oracles.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn uniform(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * ((self.next() >> 11) as f64 / 9_007_199_254_740_992.0)
    }
    fn pick<T: Copy>(&mut self, from: &[T]) -> T {
        from[(self.next() % from.len() as u64) as usize]
    }
}

fn segment(a: Pnt, b: Pnt) -> CurveAdaptor {
    let d = Vec3::from_points(&a, &b);
    let line: HCurve = Arc::new(Curve::Line(Line::from_pnt_dir(a, Dir::from_vec(d).unwrap())));
    let t: HCurve = Arc::new(Curve::Trimmed(TrimmedCurve::new(line, 0., d.magnitude(), true, true).unwrap()));
    CurveAdaptor::Geom(GeomAdaptorCurve::new(&t).unwrap())
}

/// Runs `one` for each case; the numbers of the cases that panic or take more than a minute.
fn bad_cases(n: u64, one: impl Fn(u64) + Send + Sync + 'static) -> Vec<String> {
    let one = Arc::new(one);
    let mut bad = vec![];
    for k in 0..n {
        let (tx, rx) = mpsc::channel();
        let one = one.clone();
        std::thread::spawn(move || tx.send(catch_unwind(AssertUnwindSafe(|| one(k))).is_ok()));
        match rx.recv_timeout(Duration::from_secs(60)) {
            Ok(true) => {}
            Ok(false) => bad.push(format!("case {k} panics")),
            Err(_) => bad.push(format!("case {k} takes more than 60 s")),
        }
    }
    bad
}

fn square(b: &mut BuildPlateSurface, size: f64) {
    let p = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)].map(|(x, y)| Pnt::new(x * size, y * size, 0.));
    for i in 0..4 {
        b.add_curve(CurveConstraint::new(segment(p[i], p[(i + 1) % 4]), 0, 10, 1e-4, 1e-2, 0.1).unwrap());
    }
}

/// Disc2dContour needs the points that Perform puts on the curves. Without them it has to refuse.
#[test]
fn contour_without_points() {
    let flat = Arc::new(occt_geom::Surface::Plane(occt_geom::Plane::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::new(0., 0., 1.).unwrap())));
    let mut b = BuildPlateSurface::with_surface(flat, Settings::default()).unwrap();
    square(&mut b, 1.);
    b.set_nb_bounds(9);
    assert!(b.perform().is_err());
    assert!(b.disc_2d_contour().is_err() && b.disc_3d_contour(0).is_err() && b.errors_of(1).is_err());
}

/// Sense(), Order() and Curves2d() follow the curves that are there: after Init() none. A curve that was added after
/// Perform() has no place yet.
#[test]
fn answers_after_init() {
    let mut b = BuildPlateSurface::new(Settings::default()).unwrap();
    square(&mut b, 1.);
    b.perform().unwrap();
    assert_eq!(b.curves2d().unwrap().len(), 4);
    b.init();
    assert!(b.curves2d().unwrap().is_empty() && b.sense().unwrap().is_empty() && b.order().unwrap().is_empty());
    assert!(b.errors_of(1).is_err());
    for _ in 0..2 {
        square(&mut b, 1.);
        let _ = (b.sense(), b.order(), b.curves2d(), b.errors_of(3), b.disc_2d_contour(), b.disc_3d_contour(0));
    }
    assert!(b.sense().is_err() && b.order().is_err() && b.curves2d().is_err());
}

/// A flat contour gives a flat surface through it, whatever its size.
#[test]
fn flat_contours_stay_flat() {
    for size in [1e-2, 1., 1e2, 1e4] {
        let mut b = BuildPlateSurface::new(Settings::default()).unwrap();
        square(&mut b, size);
        b.perform().unwrap();
        assert!(b.is_done(), "size {size}");
        let s = b.surface().unwrap();
        let (u0, u1, v0, v1) = s.bounds();
        for i in 0..=10 {
            for j in 0..=10 {
                // The box follows the axes of the average plane, which lie along the diagonals.
                let p = s.d0(u0 + (u1 - u0) * f64::from(i) / 10., v0 + (v1 - v0) * f64::from(j) / 10.).unwrap();
                assert!(p.z().abs() < 1e-9 * size && p.distance(&Pnt::new(size / 2., size / 2., 0.)) < 1.001 * size, "size {size}: {p:?}");
            }
        }
    }
}

#[test]
fn wild_points_and_settings() {
    let bad = bad_cases(600, |k| {
        let mut r = Rng(0x11f + 7919 * k);
        let size = r.pick(&[1e-9, 1e-3, 1., 1., 1e3, 1e9, 1e160]);
        let shape = r.next() % 7;
        let point = |r: &mut Rng| {
            let (x, y, z) = (r.uniform(-1., 1.), r.uniform(-1., 1.), r.uniform(-1., 1.));
            match shape {
                0 => Pnt::new(size, size, size),
                1 => Pnt::new(size * x, size * 2. * x, 0.),
                2 => Pnt::new(size * x, size * y, 0.),
                3 if r.next().is_multiple_of(9) => Pnt::new(f64::NAN, size * y, z),
                4 if r.next().is_multiple_of(9) => Pnt::new(f64::INFINITY, size * y, z),
                _ => Pnt::new(size * x, size * y, size * z),
            }
        };
        let settings = Settings {
            degree: r.pick(&[1, 2, 3, 3, 5, 9, 10, 40]),
            nb_pts_on_cur: r.pick(&[-3, 0, 1, 2, 5, 10, 25]),
            nb_iter: r.pick(&[0, 1, 2, 5]),
            tol2d: r.pick(&[0., 1e-9, 1e-5, 1., f64::NAN]),
            tol3d: r.pick(&[0., 1e-9, 1e-4, 1., 1e9, f64::NAN]),
            tol_ang: r.pick(&[0., 1e-2, 10., f64::NAN]),
        };
        let Ok(mut b) = BuildPlateSurface::new(settings) else { return };
        for _ in 0..r.next() % 6 {
            let (p, q) = (point(&mut r), point(&mut r));
            if !(p.distance(&q) > 1e-300) || !p.distance(&q).is_finite() {
                continue;
            }
            let order = r.pick(&[-1, 0, 0, 0]);
            let _ = CurveConstraint::new(segment(p, q), order, r.pick(&[0, 1, 2, 7]), r.pick(&[0., 1e-4]), 1e-2, 0.1).map(|c| b.add_curve(c));
        }
        for _ in 0..r.next() % 9 {
            b.add_point(PointConstraint::new(point(&mut r), r.pick(&[-1, 0, 0]), 1e-4).unwrap());
        }
        b.set_nb_bounds((r.next() % 4) as usize);
        let _ = b.perform();
        let _ = (b.errors_of(1), b.errors_of(0), b.disc_3d_contour(1), b.sense(), b.order(), b.curves2d());
        if b.surface().is_some() {
            let _ = b.disc_2d_contour();
        }
        let Some(s) = b.surface() else { return };
        let _ = (s.d2(0.1, 0.2), s.real_bounds());
        let (nb, deg) = (r.pick(&[0, 1, 4, 9]), r.pick(&[0, 1, 3, 8, 14, 30, 60]));
        let (tol, enlarge) = (r.pick(&[0., 1e-9, 1e-3, f64::NAN]), r.pick(&[0., 1., 1.1, -1., 50., f64::NAN]));
        let continuity = r.pick(&[Shape::C0, Shape::C1, Shape::C2, Shape::G1, Shape::CN]);
        let _ = MakeApprox::new(s, tol, nb, deg, r.pick(&[0., 1e-3, 1.]), r.pick(&[-2, -1, 0, 1, 2]), continuity, enlarge);
    });
    assert!(bad.is_empty(), "{bad:?}");
}

#[test]
fn wild_plates() {
    let bad = bad_cases(400, |k| {
        let mut r = Rng(0x91a7 + 104_729 * k);
        let mut p = Plate::new();
        let size = r.pick(&[1e-12, 1e-3, 1., 1e6, 1e200]);
        let pin = |r: &mut Rng| {
            let xy = XY::new(size * r.pick(&[0., 0.5, 1., f64::NAN, 0.25, 0.3]), size * r.uniform(-1., 1.));
            PinpointConstraint::new(xy, XYZ::new(1., r.uniform(-1., 1.), 0.), r.pick(&[0, 0, 0, 1, 2, 5, 12]), r.pick(&[0, 0, 0, 1, 3, 11]))
        };
        for _ in 0..r.next() % 12 {
            let c = pin(&mut r);
            p.load(&c);
        }
        if r.next().is_multiple_of(3) {
            let pins: Vec<_> = (0..r.next() % 5).map(|_| pin(&mut r)).collect();
            if let Ok(c) = LinearXYZConstraint::sampled_curve(&pins, (r.next() % 4) as usize) {
                p.load(&c);
            }
            let places: Vec<XY> = pins.iter().map(|p| p.pnt2d()).collect();
            if let Ok(c) = LinearXYZConstraint::global_translation(&places) {
                p.load(&c);
            }
        }
        let _ = p.solve_ti(r.pick(&[-1, 0, 1, 2, 3, 6, 9, 10]), r.pick(&[0., 0.1, 1., 10., 1e7, f64::NAN]));
        let q = XY::new(0.3 * size, 0.2 * size);
        let _ = (p.evaluate(q), p.evaluate_derivative(q, 2, 1), p.evaluate_derivative(q, 9, 9), p.coef_pol(), p.uv_box(), p.continuity());
        let flat = Arc::new(occt_geom::Surface::Plane(occt_geom::Plane::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::new(0., 0., 1.).unwrap())));
        let s = PlateSurface::new(flat, p);
        let _ = MakeApprox::new(&s, 1e-3, 4, 8, 0.1, 0, Shape::C1, 1.1);
    });
    assert!(bad.is_empty(), "{bad:?}");
}

/// The plane that lies best between points of a known plane is that plane.
#[test]
fn average_plane_of_a_plane() {
    let mut r = Rng(5);
    for k in 0..300 {
        let size = 10f64.powf(r.uniform(-2., 3.));
        let n = Dir::new(r.uniform(-1., 1.), r.uniform(-1., 1.), r.uniform(0.1, 1.)).unwrap();
        let (n, o) = (Vec3(n.xyz()), Vec3::new(r.uniform(-9., 9.), 1., 2.) * size);
        let e1 = n.crossed(&Vec3::new(1., 0.3, 0.2)).normalized().unwrap();
        let e2 = n.crossed(&e1);
        let pts: Vec<Pnt> = (0..4 + r.next() % 20).map(|_| Pnt((o + e1 * (size * r.uniform(-1., 1.)) + e2 * (size * r.uniform(-3., 3.))).xyz())).collect();
        let option = if k % 2 == 0 { NormalOption::Inertia } else { NormalOption::MaxFlow };
        let b = BuildAveragePlane::from_points(&pts, pts.len(), 1e-7, AxesOption::Inertia, option).unwrap();
        let Ok(plane) = b.plane() else { panic!("case {k}: no plane") };
        for p in &pts {
            let off = plane.pln().distance(p);
            assert!(off < 1e-9 * size * 10., "case {k}: {off:e} off at size {size}");
        }
    }
}
