//! W3b kernel primitives against the REAL OCCT kernel: `sphere`, the general
//! `revolve_profile`, the upright `sweep_point_path`, arena mark/truncate (P3), and the FEM
//! region queries (`classify_points`, `faces_in_region`) plus deterministic STEP export.
//!
//! Every geometric assertion is a MEASURED quantity checked against a closed form (sphere
//! volume, Pappus for revolutions and sweeps) or an exact extent (section faces, tight
//! boxes) — never bytes, except where byte-determinism IS the contract (STEP export).

use datum_core::geom::{
    ArenaMark, GeometryBackend, Handle, PathUp, PointClass, PointPathSpec, ProfileAxis,
};
use datum_occt::OcctBackend;
use std::f64::consts::{PI, TAU};

fn close(got: f64, want: f64, rel: f64, what: &str) {
    assert!(
        (got - want).abs() <= rel * want.abs().max(1e-12),
        "{what}: got {got}, want {want} (rel ±{rel:.1e})"
    );
}

fn err_text<T: std::fmt::Debug>(r: datum_core::geom::GeometryResult<T>) -> String {
    match r {
        Ok(v) => panic!("expected an error, got Ok({v:?})"),
        Err(e) => e.message,
    }
}

/// A regular `n`-gon of circumradius `r` centred on `(cx, cy)` (CCW), and its exact area.
fn ngon(n: usize, r: f64, cx: f64, cy: f64) -> (Vec<(f64, f64)>, f64) {
    let pts = (0..n)
        .map(|i| {
            let a = TAU * i as f64 / n as f64;
            (cx + r * a.cos(), cy + r * a.sin())
        })
        .collect();
    let area = 0.5 * n as f64 * r * r * (TAU / n as f64).sin();
    (pts, area)
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<(f64, f64)> {
    vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
}

// ---------------------------------------------------------------------------------------
// sphere
// ---------------------------------------------------------------------------------------

#[test]
fn sphere_volume_matches_four_thirds_pi_r_cubed_and_is_centred() {
    let mut b = OcctBackend::new();
    let s = b.sphere(12.0).expect("sphere");
    close(
        b.volume(s).unwrap(),
        4.0 / 3.0 * PI * 6.0_f64.powi(3),
        1e-6,
        "sphere volume",
    );
    let bb = b.measure_bbox_tight(s).unwrap();
    for k in 0..3 {
        close(bb.min[k], -6.0, 1e-6, "sphere min");
        close(bb.max[k], 6.0, 1e-6, "sphere max");
    }
}

#[test]
fn sphere_rejects_degenerate_diameters() {
    let mut b = OcctBackend::new();
    for d in [0.0, -3.0, f64::NAN, f64::INFINITY] {
        let m = err_text(b.sphere(d));
        assert!(
            m.contains("diameter must be positive and finite"),
            "{d}: {m}"
        );
    }
}

// ---------------------------------------------------------------------------------------
// revolve_profile
// ---------------------------------------------------------------------------------------

#[test]
fn an_off_axis_rectangle_revolves_into_an_annulus() {
    let mut b = OcctBackend::new();
    let face = b.profile(&rect(10.0, 0.0, 15.0, 8.0)).unwrap();
    let ring = b
        .revolve_profile(face, ProfileAxis::Y, TAU)
        .expect("annulus");
    // π (R² − r²) h = π (225 − 100) 8.
    close(
        b.volume(ring).unwrap(),
        PI * 125.0 * 8.0,
        1e-9,
        "annulus volume",
    );
    // Re-seated onto +Z: the radial extent is the outer radius, the height is along Z.
    let bb = b.measure_bbox_tight(ring).unwrap();
    close(bb.max[0], 15.0, 1e-6, "outer radius");
    assert!(bb.min[2].abs() < 1e-6, "base on Z = 0: {bb:?}");
    close(bb.max[2], 8.0, 1e-6, "height along +Z");
}

#[test]
fn a_partial_revolve_is_the_matching_wedge_starting_in_the_xz_half_plane() {
    let mut b = OcctBackend::new();
    let face = b.profile(&rect(10.0, 0.0, 15.0, 8.0)).unwrap();
    let quarter = b
        .revolve_profile(face, ProfileAxis::Y, PI / 2.0)
        .expect("quarter");
    close(
        b.volume(quarter).unwrap(),
        PI * 125.0 * 8.0 / 4.0,
        1e-9,
        "quarter volume",
    );
    // Counter-clockwise about +Z from the +X half-plane: the first quadrant.
    let bb = b.measure_bbox_tight(quarter).unwrap();
    assert!(
        bb.min[0] > -1e-6 && bb.min[1] > -1e-6,
        "first quadrant: {bb:?}"
    );
    close(bb.max[1], 15.0, 1e-6, "reaches +Y");
    let third = b.revolve_profile(face, ProfileAxis::Y, 2.0).expect("2 rad");
    close(
        b.volume(third).unwrap(),
        2.0 * 0.5 * (225.0 - 100.0) * 8.0,
        1e-9,
        "2 rad wedge",
    );
}

#[test]
fn the_rectangle_on_the_axis_matches_the_legacy_rectangular_revolve() {
    let mut b = OcctBackend::new();
    let legacy = b.revolve(6.0, 9.0, 1.25).unwrap();
    let face = b.profile(&rect(0.0, 0.0, 6.0, 9.0)).unwrap();
    let general = b.revolve_profile(face, ProfileAxis::Y, 1.25).unwrap();
    let (vl, vg) = (b.volume(legacy).unwrap(), b.volume(general).unwrap());
    close(vg, vl, 1e-9, "same wedge volume");
    assert!(
        b.common_volume(legacy, general).unwrap() > 0.999 * vl,
        "same placement"
    );
}

#[test]
fn a_polygon_torus_and_a_tilted_axis_obey_pappus() {
    let mut b = OcctBackend::new();
    // A 64-gon of radius 2 centred 10 mm off the axis: V = 2π · 10 · A exactly.
    let (pts, area) = ngon(64, 2.0, 10.0, 3.0);
    let face = b.profile(&pts).unwrap();
    let torus = b.revolve_profile(face, ProfileAxis::Y, TAU).expect("torus");
    close(
        b.volume(torus).unwrap(),
        TAU * 10.0 * area,
        1e-9,
        "polygon torus",
    );
    // A tilted axis through (1, -2) along (1, 2): the centroid (10, 3) sits at distance
    // |(9, 5) x (1, 2)| / √5 = |18 − 5| / √5 from it.
    let axis = ProfileAxis {
        point: (1.0, -2.0),
        dir: (1.0, 2.0),
    };
    let r_bar = 13.0 / 5.0_f64.sqrt();
    let tilted = b.revolve_profile(face, axis, TAU).expect("tilted axis");
    close(
        b.volume(tilted).unwrap(),
        TAU * r_bar * area,
        1e-9,
        "tilted-axis torus",
    );
}

#[test]
fn a_profile_crossing_its_axis_is_rejected() {
    let mut b = OcctBackend::new();
    let face = b.profile(&rect(-2.0, 0.0, 5.0, 4.0)).unwrap();
    let m = err_text(b.revolve_profile(face, ProfileAxis::Y, TAU));
    assert!(
        m.starts_with("revolve_profile:") && m.contains("crosses the revolve axis"),
        "{m}"
    );
    // Touching the axis is fine: a solid cylinder of radius 5.
    let touch = b.profile(&rect(0.0, 0.0, 5.0, 4.0)).unwrap();
    let cyl = b.revolve_profile(touch, ProfileAxis::Y, TAU).unwrap();
    close(
        b.volume(cyl).unwrap(),
        PI * 25.0 * 4.0,
        1e-9,
        "axis-touching cylinder",
    );
    // A profile wholly on the other side of the axis revolves as well.
    let left = b.profile(&rect(-15.0, 0.0, -10.0, 8.0)).unwrap();
    let ring = b.revolve_profile(left, ProfileAxis::Y, TAU).unwrap();
    close(
        b.volume(ring).unwrap(),
        PI * 125.0 * 8.0,
        1e-9,
        "left-side annulus",
    );
}

#[test]
fn revolve_profile_rejects_degenerate_requests() {
    let mut b = OcctBackend::new();
    let face = b.profile(&rect(10.0, 0.0, 15.0, 8.0)).unwrap();
    for angle in [0.0, -1.0, TAU + 0.1, f64::NAN] {
        let m = err_text(b.revolve_profile(face, ProfileAxis::Y, angle));
        assert!(
            m.contains("angle must be greater than 0 and at most 2π"),
            "{angle}: {m}"
        );
    }
    let zero = ProfileAxis {
        point: (0.0, 0.0),
        dir: (0.0, 0.0),
    };
    assert!(err_text(b.revolve_profile(face, zero, 1.0)).contains("non-zero"));
    let nan = ProfileAxis {
        point: (f64::NAN, 0.0),
        dir: (0.0, 1.0),
    };
    assert!(err_text(b.revolve_profile(face, nan, 1.0)).contains("finite"));
    let solid = b.box3(1.0, 1.0, 1.0).unwrap();
    assert!(err_text(b.revolve_profile(solid, ProfileAxis::Y, 1.0)).contains("not a face"));
    let lifted = b.translate(face, 0.0, 0.0, 2.0).unwrap();
    assert!(err_text(b.revolve_profile(lifted, ProfileAxis::Y, 1.0)).contains("z = 0 plane"));
    assert!(
        err_text(b.revolve_profile(Handle(9999), ProfileAxis::Y, 1.0)).contains("out of range")
    );
}

// ---------------------------------------------------------------------------------------
// sweep_point_path
// ---------------------------------------------------------------------------------------

const UP: PathUp = PathUp::Fixed((0.0, 0.0, 1.0));

fn circle_loop(n: usize, r: f64) -> Vec<(f64, f64, f64)> {
    (0..n)
        .map(|i| {
            let a = TAU * i as f64 / n as f64;
            (r * a.cos(), r * a.sin(), 0.0)
        })
        .collect()
}

/// The closed "peanut" r(θ) = 30 (1 + 0.4 cos 2θ): concave at its waist, so its curvature
/// changes sign four times — exactly where a Frenet frame flips.
fn peanut(n: usize) -> Vec<(f64, f64, f64)> {
    (0..n)
        .map(|i| {
            let t = TAU * i as f64 / n as f64;
            let r = 30.0 * (1.0 + 0.4 * (2.0 * t).cos());
            (r * t.cos(), r * t.sin(), 0.0)
        })
        .collect()
}

fn closed(points: Vec<(f64, f64, f64)>) -> PointPathSpec {
    PointPathSpec {
        points,
        closed: true,
        up: UP.clone(),
    }
}

fn open(points: Vec<(f64, f64, f64)>) -> PointPathSpec {
    PointPathSpec {
        points,
        closed: false,
        up: UP.clone(),
    }
}

#[test]
fn a_circle_swept_along_a_closed_planar_loop_has_pappus_volume() {
    let mut b = OcctBackend::new();
    let (pts, area) = ngon(64, 2.0, 0.0, 0.0);
    let face = b.profile(&pts).unwrap();
    let tube = b
        .sweep_point_path(face, &closed(circle_loop(64, 20.0)))
        .expect("closed tube");
    // Section centroid on the spine, section ⊥ tangent: V = A · L, L = 2π · 20.
    close(
        b.volume(tube).unwrap(),
        area * TAU * 20.0,
        1e-4,
        "torus-like tube",
    );
    // A closed tube has no caps: its z extent is the profile's, centred on the loop plane.
    let bb = b.measure_bbox_tight(tube).unwrap();
    close(bb.max[2], 2.0, 1e-3, "tube top");
    close(bb.min[2], -2.0, 1e-3, "tube bottom");
}

#[test]
fn a_tube_along_a_closed_3d_loop_has_pappus_volume() {
    let mut b = OcctBackend::new();
    let (pts, area) = ngon(48, 1.0, 0.0, 0.0);
    let face = b.profile(&pts).unwrap();
    let curve = |t: f64| (30.0 * t.cos(), 30.0 * t.sin(), 5.0 * (2.0 * t).sin());
    let points: Vec<_> = (0..96).map(|i| curve(TAU * i as f64 / 96.0)).collect();
    let tube = b.sweep_point_path(face, &closed(points)).expect("3D loop");
    // L by fine numeric integration of the same analytic curve the points sample.
    let steps = 200_000;
    let mut len = 0.0;
    let mut prev = curve(0.0);
    for i in 1..=steps {
        let p = curve(TAU * i as f64 / steps as f64);
        len += ((p.0 - prev.0).powi(2) + (p.1 - prev.1).powi(2) + (p.2 - prev.2).powi(2)).sqrt();
        prev = p;
    }
    close(b.volume(tube).unwrap(), area * len, 1e-3, "3D loop tube");
}

/// The (min, max) of a section cut face's boundary along each axis.
fn face_extent(face: &[[[f64; 3]; 2]]) -> ([f64; 3], [f64; 3]) {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for seg in face {
        for p in seg {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
    }
    (lo, hi)
}

#[test]
fn the_profile_stays_upright_and_never_flips_through_inflections() {
    // An asymmetric section that sits on top of the spine (y in [0, 3]) and to the LEFT of
    // travel (x in [0, 4]): any twist or Frenet flip would push material below z = 0 or to
    // the right of the path.
    let mut b = OcctBackend::new();
    let face = b.profile(&rect(0.0, 0.0, 4.0, 3.0)).unwrap();
    let track = b
        .sweep_point_path(face, &closed(peanut(72)))
        .expect("peanut track");
    let bb = b.measure_bbox_tight(track).unwrap();
    assert!(
        bb.min[2].abs() < 1e-3 && (bb.max[2] - 3.0).abs() < 1e-3,
        "upright everywhere: {bb:?}"
    );

    // Stations where the tangent is along ±Y (θ = 0, π) and ±X (θ = π/2, 3π/2 — the concave
    // waist): each cut face is the 4 × 3 section, on the left of travel (CCW loop).
    let cut_y = b.section(track, 1, 0.0, true).expect("section y = 0");
    let mut xs: Vec<([f64; 3], [f64; 3])> = cut_y.faces.iter().map(|f| face_extent(f)).collect();
    xs.sort_by(|a, b| a.0[0].total_cmp(&b.0[0]));
    assert_eq!(xs.len(), 2, "two crossings of y = 0");
    // θ = π (x = −42, travel −Y): left is +X. θ = 0 (x = 42, travel +Y): left is −X.
    for ((lo, hi), (x0, x1)) in xs.iter().zip([(-42.0, -38.0), (38.0, 42.0)]) {
        assert!(
            (lo[0] - x0).abs() < 2e-2 && (hi[0] - x1).abs() < 2e-2,
            "x span {lo:?} {hi:?}"
        );
        assert!(
            lo[2].abs() < 1e-3 && (hi[2] - 3.0).abs() < 1e-3,
            "z span {lo:?} {hi:?}"
        );
    }
    let cut_x = b.section(track, 0, 0.0, true).expect("section x = 0");
    let mut ys: Vec<([f64; 3], [f64; 3])> = cut_x.faces.iter().map(|f| face_extent(f)).collect();
    ys.sort_by(|a, b| a.0[1].total_cmp(&b.0[1]));
    assert_eq!(ys.len(), 2, "two crossings of x = 0");
    // θ = 3π/2 (y = −18, travel +X): left is +Y. θ = π/2 (y = 18, travel −X): left is −Y.
    for ((lo, hi), (y0, y1)) in ys.iter().zip([(-18.0, -14.0), (14.0, 18.0)]) {
        assert!(
            (lo[1] - y0).abs() < 2e-2 && (hi[1] - y1).abs() < 2e-2,
            "y span {lo:?} {hi:?}"
        );
        assert!(
            lo[2].abs() < 1e-3 && (hi[2] - 3.0).abs() < 1e-3,
            "z span {lo:?} {hi:?}"
        );
    }
}

#[test]
fn an_open_s_curve_keeps_the_profile_upright_and_a_straight_open_path_is_a_prism() {
    let mut b = OcctBackend::new();
    let face = b.profile(&rect(-1.0, 0.0, 1.0, 2.0)).unwrap();
    let s_curve: Vec<_> = (0..=40)
        .map(|i| {
            let x = i as f64 * 2.0;
            (x, 12.0 * (x * PI / 40.0).sin(), 0.0)
        })
        .collect();
    let s = b.sweep_point_path(face, &open(s_curve)).expect("S curve");
    let bb = b.measure_bbox_tight(s).unwrap();
    assert!(
        bb.min[2].abs() < 1e-3 && (bb.max[2] - 2.0).abs() < 1e-3,
        "upright S: {bb:?}"
    );
    // Collinear OPEN points are a valid straight sweep: a 2 × 2 × 30 prism.
    let line = open(vec![(0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (30.0, 0.0, 0.0)]);
    let prism = b.sweep_point_path(face, &line).expect("straight path");
    close(b.volume(prism).unwrap(), 4.0 * 30.0, 1e-6, "straight prism");
}

/// A climb that turns VERTICAL (the conveyor's tower): 40 mm flat along +X, a 30 mm-radius
/// quarter bend up, then 40 mm straight up — with the per-point `up` turning from +Z to −X
/// with the path (the climb angle φ: up = (−sin φ, 0, cos φ)).
type P3 = (f64, f64, f64);

fn tower() -> (Vec<P3>, Vec<P3>) {
    let mut pts = Vec::new();
    let mut ups = Vec::new();
    for i in 0..8 {
        pts.push((i as f64 * 5.0, 0.0, 0.0));
        ups.push((0.0, 0.0, 1.0));
    }
    for i in 0..=24 {
        let phi = PI / 2.0 * i as f64 / 24.0;
        pts.push((40.0 + 30.0 * phi.sin(), 0.0, 30.0 * (1.0 - phi.cos())));
        ups.push((-phi.sin(), 0.0, phi.cos()));
    }
    for i in 1..=8 {
        pts.push((70.0, 0.0, 30.0 + i as f64 * 5.0));
        ups.push((-1.0, 0.0, 0.0));
    }
    (pts, ups)
}

#[test]
fn a_per_point_up_carries_the_profile_upright_up_a_vertical_tower() {
    let mut b = OcctBackend::new();
    let (pts, ups) = tower();
    // Fixed +Z cannot frame the vertical run.
    let face = b.profile(&rect(-2.0, 0.0, 2.0, 3.0)).unwrap();
    let m = err_text(b.sweep_point_path(face, &open(pts.clone())));
    assert!(m.contains("runs parallel to `up`"), "{m}");
    let spec = PointPathSpec {
        points: pts,
        closed: false,
        up: PathUp::PerPoint(ups),
    };
    let climb = b.sweep_point_path(face, &spec).expect("tower climb");
    // Pappus with the section centroid 1.5 mm off the spine toward `up` — the INSIDE of
    // the bend: 80 mm of straights plus a quarter turn at radius 30 − 1.5. The interpolated
    // spine is not exactly the line-arc-line, so compare loosely.
    let want = 12.0 * 80.0 + 12.0 * (30.0 - 1.5) * PI / 2.0;
    close(
        b.volume(climb).unwrap(),
        want,
        2e-3,
        "tower volume (Pappus)",
    );
    // On the flat run the profile sits on top of the path (z in [0, 3]) ...
    let flat = b.section(climb, 0, 10.0, true).expect("x = 10 cut");
    assert_eq!(flat.faces.len(), 1);
    let (lo, hi) = face_extent(&flat.faces[0]);
    assert!(
        lo[2].abs() < 1e-3 && (hi[2] - 3.0).abs() < 1e-3,
        "flat: {lo:?} {hi:?}"
    );
    assert!(
        (lo[1] + 2.0).abs() < 1e-3 && (hi[1] - 2.0).abs() < 1e-3,
        "flat width: {lo:?} {hi:?}"
    );
    // ... and on the tower its `up` side faces −X (x in [67, 70]).
    let up_run = b.section(climb, 2, 60.0, true).expect("z = 60 cut");
    assert_eq!(up_run.faces.len(), 1);
    let (lo, hi) = face_extent(&up_run.faces[0]);
    assert!(
        (lo[0] - 67.0).abs() < 1e-2 && (hi[0] - 70.0).abs() < 1e-2,
        "tower: {lo:?} {hi:?}"
    );
    assert!(
        (lo[1] + 2.0).abs() < 1e-3 && (hi[1] - 2.0).abs() < 1e-3,
        "tower width: {lo:?} {hi:?}"
    );
}

#[test]
fn point_path_sweeps_are_deterministic() {
    let build = || {
        let mut b = OcctBackend::new();
        let face = b.profile(&rect(0.0, 0.0, 4.0, 3.0)).unwrap();
        let h = b.sweep_point_path(face, &closed(peanut(72))).unwrap();
        (h, b.volume(h).unwrap())
    };
    let (h1, v1) = build();
    let (h2, v2) = build();
    assert_eq!(h1, h2);
    assert_eq!(v1.to_bits(), v2.to_bits(), "same source, same volume bits");
}

#[test]
fn degenerate_point_paths_are_rejected() {
    let mut b = OcctBackend::new();
    let face = b.profile(&rect(-1.0, -1.0, 1.0, 1.0)).unwrap();
    let cases: Vec<(PointPathSpec, &str)> = vec![
        (open(vec![(0.0, 0.0, 0.0)]), "at least 2 points"),
        (
            closed(vec![(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)]),
            "at least 3 points",
        ),
        (
            open(vec![(0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (10.0, 0.0, 0.0)]),
            "points 0 and 1 coincide",
        ),
        (
            closed(vec![
                (0.0, 0.0, 0.0),
                (10.0, 0.0, 0.0),
                (5.0, 8.0, 0.0),
                (0.0, 0.0, 0.0),
            ]),
            "points 3 and 0 coincide",
        ),
        (
            closed(vec![
                (0.0, 0.0, 0.0),
                (10.0, 0.0, 0.0),
                (20.0, 0.0, 0.0),
                (5.0, 0.0, 0.0),
            ]),
            "collinear",
        ),
        (
            open(vec![(0.0, 0.0, 0.0), (f64::NAN, 0.0, 0.0)]),
            "point 1 is not finite",
        ),
        (
            PointPathSpec {
                up: PathUp::Fixed((0.0, 0.0, 0.0)),
                ..open(vec![(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)])
            },
            "`up` must be a finite, non-zero direction",
        ),
        (
            open(vec![(0.0, 0.0, 0.0), (0.0, 0.0, 10.0), (0.0, 0.0, 20.0)]),
            "runs parallel to `up`",
        ),
        (
            PointPathSpec {
                up: PathUp::PerPoint(vec![(0.0, 0.0, 1.0)]),
                ..open(vec![(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)])
            },
            "one direction per point (1 directions for 2 points)",
        ),
        (
            PointPathSpec {
                up: PathUp::PerPoint(vec![(0.0, 0.0, 1.0), (0.0, 0.3, -1.0)]),
                ..open(vec![(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)])
            },
            "points 0 and 1 differ by more than 90°",
        ),
    ];
    for (spec, want) in cases {
        let m = err_text(b.sweep_point_path(face, &spec));
        assert!(
            m.starts_with("sweep_point_path:") && m.contains(want),
            "{want}: {m}"
        );
    }
    let solid = b.box3(1.0, 1.0, 1.0).unwrap();
    let line = open(vec![(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)]);
    assert!(err_text(b.sweep_point_path(solid, &line)).contains("not a face"));
}

#[test]
fn a_bend_tighter_than_the_profile_is_a_fold_error() {
    let mut b = OcctBackend::new();
    let (pts, _) = ngon(32, 6.0, 0.0, 0.0);
    let face = b.profile(&pts).unwrap();
    let m = err_text(b.sweep_point_path(face, &closed(circle_loop(48, 5.0))));
    assert!(m.contains("folds on itself"), "{m}");
}

#[test]
fn a_path_crossing_itself_is_a_self_intersection_error() {
    let mut b = OcctBackend::new();
    let (pts, _) = ngon(32, 1.5, 0.0, 0.0);
    let face = b.profile(&pts).unwrap();
    // A figure-eight (lemniscate of Gerono): smooth, bends gently, crosses itself at 0.
    let eight: Vec<_> = (0..96)
        .map(|i| {
            let t = TAU * i as f64 / 96.0;
            (20.0 * t.cos(), 10.0 * (2.0 * t).sin(), 0.0)
        })
        .collect();
    let m = err_text(b.sweep_point_path(face, &closed(eight)));
    assert!(m.contains("intersects itself"), "{m}");
    // A coil whose turns (1 mm pitch) are closer than the 3 mm section: the turns overlap.
    let coil: Vec<_> = (0..=96)
        .map(|i| {
            let t = 2.0 * TAU * i as f64 / 96.0;
            (10.0 * t.cos(), 10.0 * t.sin(), t / TAU)
        })
        .collect();
    let m = err_text(b.sweep_point_path(face, &open(coil)));
    assert!(m.contains("intersects itself"), "{m}");
}

// ---------------------------------------------------------------------------------------
// arena mark / truncate (P3)
// ---------------------------------------------------------------------------------------

#[test]
fn the_arena_stays_bounded_across_a_long_sampling_loop() {
    let mut b = OcctBackend::new();
    let base = b.box3(20.0, 20.0, 20.0).unwrap();
    let mark: ArenaMark = b.arena_mark();
    let len0 = b.arena_len().expect("tracked");
    let mut stale = Vec::new();
    for i in 0..300 {
        // A pose-sampling step: a few temporaries and a measurement.
        let pin = b.cylinder(4.0, 30.0).unwrap();
        let moved = b.translate(pin, 2.0 + (i % 10) as f64, 10.0, -5.0).unwrap();
        let cut = b.cut(base, moved).unwrap();
        let v = b.volume(cut).unwrap();
        assert!(v < 8000.0);
        assert!(b.arena_len().unwrap() > len0);
        b.arena_truncate(mark).expect("truncate");
        assert_eq!(b.arena_len(), Some(len0), "bounded after iteration {i}");
        if i % 100 == 0 {
            stale.push(cut);
        }
    }
    // The pre-mark shape is intact; every released handle is refused, even once the arena
    // has re-grown over its slot.
    close(
        b.volume(base).unwrap(),
        8000.0,
        1e-9,
        "pre-mark shape survives",
    );
    for k in 0..4 {
        b.box3(1.0 + k as f64, 1.0, 1.0).unwrap();
    }
    for h in stale {
        let m = err_text(b.volume(h));
        assert!(m.contains("stale"), "{m}");
    }
}

#[test]
fn a_stale_mark_is_refused_and_handles_are_deterministic() {
    let run = || {
        let mut b = OcctBackend::new();
        let a = b.box3(1.0, 1.0, 1.0).unwrap();
        let outer = b.arena_mark();
        let _t1 = b.box3(2.0, 2.0, 2.0).unwrap();
        let inner = b.arena_mark();
        let _t2 = b.box3(3.0, 3.0, 3.0).unwrap();
        b.arena_truncate(outer).unwrap();
        let fresh = b.box3(4.0, 4.0, 4.0).unwrap();
        let _more = b.box3(5.0, 5.0, 5.0).unwrap();
        // `inner` names a region the outer truncate already gave up.
        let m = err_text(b.arena_truncate(inner));
        assert!(m.contains("stale"), "{m}");
        // Re-using the outer mark is fine (the loop pattern).
        b.arena_truncate(outer).unwrap();
        assert_eq!(b.arena_len(), Some(1));
        close(b.volume(a).unwrap(), 1.0, 1e-9, "survivor");
        fresh
    };
    let (h1, h2) = (run(), run());
    assert_eq!(h1, h2, "same call sequence, same handles");
    assert_ne!(h1, Handle(1), "a reused slot carries a new generation");
}

// ---------------------------------------------------------------------------------------
// FEM region queries
// ---------------------------------------------------------------------------------------

#[test]
fn classify_points_reports_inside_on_and_outside() {
    let mut b = OcctBackend::new();
    let region = b.box3(10.0, 10.0, 10.0).unwrap();
    let pts = [
        [5.0, 5.0, 5.0],
        [0.0, 5.0, 5.0],
        [10.0 + 5e-4, 5.0, 5.0],
        [10.0 + 5e-2, 5.0, 5.0],
        [20.0, 5.0, 5.0],
        [-1.0, -1.0, -1.0],
    ];
    let got = b.classify_points(region, &pts, 1e-3).expect("classify");
    use PointClass::*;
    assert_eq!(
        got,
        vec![Inside, OnBoundary, OnBoundary, Outside, Outside, Outside]
    );
    // A two-solid region classifies against the union.
    let other = b.box3(10.0, 10.0, 10.0).unwrap();
    let far = b.translate(other, 30.0, 0.0, 0.0).unwrap();
    let both = b.compound(&[region, far]).unwrap();
    let got = b
        .classify_points(
            both,
            &[[35.0, 5.0, 5.0], [20.0, 5.0, 5.0], [5.0, 5.0, 5.0]],
            1e-3,
        )
        .unwrap();
    assert_eq!(got, vec![Inside, Outside, Inside]);
}

#[test]
fn classify_points_rejects_bad_inputs() {
    let mut b = OcctBackend::new();
    let region = b.box3(10.0, 10.0, 10.0).unwrap();
    assert!(err_text(b.classify_points(region, &[[1.0, 1.0, 1.0]], 0.0)).contains("tolerance"));
    assert!(
        err_text(b.classify_points(region, &[[f64::NAN, 1.0, 1.0]], 1e-3)).contains("not finite")
    );
    let face = b.profile(&rect(0.0, 0.0, 1.0, 1.0)).unwrap();
    let m = err_text(b.classify_points(face, &[[0.5, 0.5, 0.0]], 1e-3));
    assert!(
        m.starts_with("classify_points:") && m.contains("not a solid"),
        "{m}"
    );
    assert!(
        !m.contains("E0483"),
        "the fillet_in code does not leak: {m}"
    );
}

#[test]
fn faces_in_region_selects_exactly_the_enclosed_faces() {
    let mut b = OcctBackend::new();
    let part = b.box3(10.0, 20.0, 30.0).unwrap();
    // A slab around the x = 0 face.
    let slab = b.box3(2.0, 40.0, 40.0).unwrap();
    let slab = b.translate(slab, -1.0, -10.0, -5.0).unwrap();
    let got = b.faces_in_region(part, slab).expect("x = 0 face");
    assert_eq!(got.len(), 1, "{got:?}");
    close(got[0].area, 600.0, 1e-9, "face area");
    let c = got[0].centroid;
    assert!(c[0].abs() < 1e-9 && (c[1] - 10.0).abs() < 1e-9 && (c[2] - 15.0).abs() < 1e-9);
    // Deterministic: the same query returns the same records.
    assert_eq!(b.faces_in_region(part, slab).unwrap(), got);
    // A region covering only HALF of that face selects nothing (all-or-nothing rule).
    let half = b.box3(2.0, 10.0, 40.0).unwrap();
    let half = b.translate(half, -1.0, -1.0, -5.0).unwrap();
    assert_eq!(b.faces_in_region(part, half).unwrap(), vec![]);
    // A cylinder's top cap, but not its curved side.
    let cyl = b.cylinder(10.0, 8.0).unwrap();
    let cap = b.box3(12.0, 12.0, 1.0).unwrap();
    let cap = b.translate(cap, -6.0, -6.0, 7.5).unwrap();
    let got = b.faces_in_region(cyl, cap).unwrap();
    assert_eq!(got.len(), 1, "{got:?}");
    close(got[0].area, PI * 25.0, 1e-9, "cap area");
    close(got[0].centroid[2], 8.0, 1e-9, "cap height");
}

#[test]
fn faces_in_region_rejects_an_unusable_region() {
    let mut b = OcctBackend::new();
    let part = b.box3(10.0, 10.0, 10.0).unwrap();
    let face = b.profile(&rect(0.0, 0.0, 1.0, 1.0)).unwrap();
    let m = err_text(b.faces_in_region(part, face));
    assert!(
        m.starts_with("faces_in_region:") && m.contains("not a solid"),
        "{m}"
    );
}

// ---------------------------------------------------------------------------------------
// deterministic single-shape STEP export (the FEM hand-off to gmsh)
// ---------------------------------------------------------------------------------------

fn scratch(name: &str) -> std::path::PathBuf {
    let d = std::env::temp_dir().join(format!("datum-w3b-{name}-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d
}

#[test]
fn a_single_shape_step_export_is_byte_deterministic_across_paths_and_rebuilds() {
    // The new primitives' results (a revolve and a closed point-path tube, compounded —
    // no boolean, whose kernel output need not be byte-stable across rebuilds).
    let build = || {
        let mut b = OcctBackend::new();
        let face = b.profile(&rect(10.0, 0.0, 15.0, 8.0)).unwrap();
        let ring = b.revolve_profile(face, ProfileAxis::Y, TAU).unwrap();
        let (pts, _) = ngon(16, 1.0, 0.0, 0.0);
        let sec = b.profile(&pts).unwrap();
        let tube = b
            .sweep_point_path(sec, &closed(circle_loop(32, 30.0)))
            .unwrap();
        let ball = b.sphere(6.0).unwrap();
        let part = b.compound(&[ring, tube, ball]).unwrap();
        (b, part)
    };
    let (mut b1, p1) = build();
    let (mut b2, p2) = build();
    let (d1, d2) = (scratch("a"), scratch("b"));
    let (f1, f2, f3) = (
        d1.join("part.step"),
        d2.join("part.step"),
        d1.join("again.step"),
    );
    b1.write_step(p1, &f1).unwrap();
    b2.write_step(p2, &f2).unwrap();
    let bytes1 = std::fs::read(&f1).unwrap();
    assert!(bytes1.starts_with(b"ISO-10303-21;"));
    assert_eq!(
        bytes1,
        std::fs::read(&f2).unwrap(),
        "same shape + same file name, other dir"
    );
    b1.write_step(p1, &f1).unwrap();
    assert_eq!(
        bytes1,
        std::fs::read(&f1).unwrap(),
        "rewriting the same path"
    );
    // The FILE_NAME / product name follow the file name, nothing else does.
    b1.write_step(p1, &f3).unwrap();
    let other = String::from_utf8(std::fs::read(&f3).unwrap()).unwrap();
    let first = String::from_utf8(bytes1).unwrap();
    assert_eq!(first.lines().count(), other.lines().count());
    for (a, b) in first.lines().zip(other.lines()) {
        assert!(
            a == b || b.contains("again"),
            "only the name differs: {a} / {b}"
        );
    }
    let _ = std::fs::remove_dir_all(d1);
    let _ = std::fs::remove_dir_all(d2);
}

/// The insertion-channel cutter of a curved insert (the re-entrant spool fixture, whose
/// silhouette has B-spline segments) must stay STEP-exportable: its clearance offset used
/// to leave `Geom_OffsetCurve` edges the STEP writer cannot translate.
#[test]
fn a_swept_outline_cutter_of_a_curved_insert_writes_step() {
    let mut b = OcctBackend::new();
    let fixture = format!(
        "{}/../../examples/vendor/widget.step",
        env!("CARGO_MANIFEST_DIR")
    );
    let (spool, _) = b
        .import_step(std::path::Path::new(&fixture))
        .expect("widget fixture");
    let cutter = b
        .swept_outline(spool, 0.0, 0.0, 1.0, 40.0, 0.3)
        .expect("cutter");
    assert!(b.volume(cutter).unwrap() > 0.0);
    let block = b.box3(60.0, 40.0, 40.0).unwrap();
    let carved = b.cut(block, cutter).expect("carve");
    let dir = scratch("cutter");
    for (h, name) in [(cutter, "cutter.step"), (carved, "carved.step")] {
        let f = dir.join(name);
        b.write_step(h, &f)
            .unwrap_or_else(|e| panic!("{name}: {}", e.message));
        let text = std::fs::read_to_string(&f).unwrap();
        assert!(text.starts_with("ISO-10303-21;") && !text.contains("OFFSET_CURVE"));
    }
    let _ = std::fs::remove_dir_all(dir);
}

// ---------------------------------------------------------------------------------------
// review regressions (W3b review of ff2a00e)
// ---------------------------------------------------------------------------------------

/// `n` points evenly spaced (by arc length) around a stadium: straights of length `len`
/// at y = ±r, half-circle turns of radius `r`, counter-clockwise from (−len/2, −r). Also
/// returns its perimeter.
fn stadium(len: f64, r: f64, n: usize) -> (Vec<(f64, f64, f64)>, f64) {
    let arc = PI * r;
    let per = 2.0 * len + 2.0 * arc;
    let pts = (0..n)
        .map(|k| {
            let s = per * k as f64 / n as f64;
            if s < len {
                (-len / 2.0 + s, -r, 0.0)
            } else if s < len + arc {
                let a = -PI / 2.0 + (s - len) / r;
                (len / 2.0 + r * a.cos(), r * a.sin(), 0.0)
            } else if s < 2.0 * len + arc {
                (len / 2.0 - (s - len - arc), r, 0.0)
            } else {
                let a = PI / 2.0 + (s - 2.0 * len - arc) / r;
                (-len / 2.0 + r * a.cos(), r * a.sin(), 0.0)
            }
        })
        .collect();
    (pts, per)
}

#[test]
fn a_long_stadium_is_not_a_false_self_intersection_at_any_point_count() {
    // Straights 12 mm apart, radius-6 turns, a 2 × 8 section standing on the spine: ~10 mm
    // of real clearance between the runs. A spurious zero BRepExtrema distance between the
    // runs' (bbox-disjoint) stretches used to reject this depending only on the count.
    let mut b = OcctBackend::new();
    let face = b.profile(&rect(-1.0, 0.0, 1.0, 8.0)).unwrap();
    for (len, n) in [(1000.0, 1009), (1000.0, 1000), (2000.0, 2000)] {
        let (pts, per) = stadium(len, 6.0, n);
        let track = b
            .sweep_point_path(face, &closed(pts))
            .unwrap_or_else(|e| panic!("L={len} n={n}: {}", e.message));
        // Section centroid above the spine, every bend horizontal: V = A · L.
        close(
            b.volume(track).unwrap(),
            16.0 * per,
            2e-4,
            "stadium track volume",
        );
    }
}

#[test]
fn a_long_open_coil_is_swept_from_stretches_with_end_caps() {
    // 15 turns used to fail as one pipe ("the pipe operation failed").
    let mut b = OcctBackend::new();
    let (sec, area) = ngon(16, 1.0, 0.0, 0.0);
    let face = b.profile(&sec).unwrap();
    for pitch in [10.0, 3.5] {
        let turns = 15.0;
        let per_turn = 24;
        let n = (turns * per_turn as f64) as usize;
        let coil: Vec<_> = (0..=n)
            .map(|i| {
                let t = TAU * i as f64 / per_turn as f64;
                (15.0 * t.cos(), 15.0 * t.sin(), pitch * t / TAU)
            })
            .collect();
        let h = b
            .sweep_point_path(face, &open(coil))
            .unwrap_or_else(|e| panic!("pitch {pitch}: {}", e.message));
        let len = turns * (TAU * 15.0).hypot(pitch);
        close(
            b.volume(h).unwrap(),
            area * len,
            2e-3,
            "coil volume (A · L)",
        );
        // A closed solid with its two end caps: z from the start section to the end one.
        let bb = b.measure_bbox_tight(h).unwrap();
        assert!(
            bb.min[2] > -1.01 && bb.max[2] < turns * pitch + 1.01,
            "{bb:?}"
        );
    }
}

#[test]
fn a_partial_revolve_of_a_profile_left_of_its_axis_starts_in_the_plus_x_half_plane() {
    let mut b = OcctBackend::new();
    let left = b.profile(&rect(-15.0, 0.0, -10.0, 8.0)).unwrap();
    let quarter = b.revolve_profile(left, ProfileAxis::Y, PI / 2.0).unwrap();
    close(
        b.volume(quarter).unwrap(),
        PI * 125.0 * 8.0 / 4.0,
        1e-9,
        "quarter volume",
    );
    let bb = b.measure_bbox_tight(quarter).unwrap();
    assert!(
        bb.min[0] > -1e-6 && bb.min[1] > -1e-6,
        "first quadrant: {bb:?}"
    );
}

#[test]
fn faces_in_region_samples_the_face_interior_as_documented() {
    // The interior test is a 9 × 9 grid: a 4 mm hole in the region under a 100 × 100 face,
    // off the grid, is not seen — the face is still selected (documented; FEM facets use
    // classify_points instead, which does see the hole).
    let mut b = OcctBackend::new();
    let part = b.box3(100.0, 100.0, 10.0).unwrap();
    let slab = b.box3(120.0, 120.0, 2.0).unwrap();
    let slab = b.translate(slab, -10.0, -10.0, 9.0).unwrap();
    let hole = b.cylinder(4.0, 10.0).unwrap();
    let hole = b.translate(hole, 7.0, 7.0, 5.0).unwrap();
    let region = b.cut(slab, hole).unwrap();
    let got = b.faces_in_region(part, region).unwrap();
    assert_eq!(got.len(), 1, "{got:?}");
    close(got[0].area, 10_000.0, 1e-9, "the top face");
    let at_hole = b
        .classify_points(region, &[[7.0, 7.0, 10.0]], 1e-3)
        .unwrap();
    assert_eq!(at_hole, vec![PointClass::Outside]);
}
