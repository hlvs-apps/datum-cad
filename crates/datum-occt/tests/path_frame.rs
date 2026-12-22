//! The PATH FRAME (`datum_core::path_frame`) is EXACTLY the frame the kernel's sweep seats a
//! profile in: a point of the profile placed by the pure-Rust frame at arc length `s` lies on
//! the swept solid's wall. Measured, not assumed: from each such point the wall is found by
//! bisection along the profile's in-plane outward normal (point classification against the
//! real OCCT sweep), and its offset must be within [`WALL_TOL`] — on a climbing + turning S
//! with a fixed `up`, with a per-point banking `up`, on a `sub_path` stretch (also across a
//! loop's seam), on an arc and on a helix. Then the language: `on_path` of a thin slab of the
//! section sits inside the sweep, and `rack_along` along the climbing S builds as one valid
//! solid with one tooth per `π · module` of its pitch line.

use datum_core::geom::{lower, GeometryBackend, Handle, PathUp, PointClass, PointPathSpec};
use datum_core::path_frame::{rack_layout, PathFrame, RackSpec, Rail};
use datum_core::pipeline::compile;
use datum_core::route::Route;
use datum_occt::OcctBackend;
use std::f64::consts::{PI, TAU};

/// The largest offset (mm) allowed between the frame-placed profile point and the swept
/// wall. Between the sections it seats exactly, `BRepOffsetAPI_MakePipeShell` approximates
/// the swept walls by B-spline surfaces within its 3D tolerance of 1e-4 mm (OCCT's
/// default); the measured offsets are printed (a few 1e-5 mm on the ramp).
const WALL_TOL: f64 = 1e-4;
/// Near a section the kernel SEATS exactly (an end of the sweep), the wall must agree
/// with the frame much more closely: a frame that differed from the kernel's would show
/// there in full.
const SEATED_TOL: f64 = 1e-6;

type P3 = (f64, f64, f64);

/// The ramp's S (LANGUAGE: the quintic transition of the user's `rampe.datum`): heading +X,
/// shifted 111.1 mm sideways over 197.3 mm, smallest plan radius ~82 mm; the side view laid
/// along the TRUE plan length σ: flat 5 mm, a R 100 valley up to 50°, straight, a R 60 crest
/// ending flat at σ(144 mm), flat on. One point per mm of the start direction.
fn ramp_points() -> Vec<P3> {
    let (a1, lang, quer) = (5.0, 197.3, 111.1);
    let hq = |t: f64| t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
    let hq1 = |t: f64| 30.0 * t * t * (1.0 - t) * (1.0 - t);
    let plan = |s: f64| -> (f64, f64) {
        if s <= a1 {
            return (s, 0.0);
        }
        let t = ((s - a1) / lang).min(1.0);
        (s, -quer * hq(t))
    };
    // σ(s): the plan length, by fine trapezoids.
    let speed = |s: f64| {
        if s <= a1 {
            1.0
        } else {
            let t = ((s - a1) / lang).min(1.0);
            (1.0 + (quer / lang * hq1(t)).powi(2)).sqrt()
        }
    };
    let sigma = |s: f64| {
        let n = 2000;
        let h = s / n as f64;
        (0..n)
            .map(|i| 0.5 * h * (speed(i as f64 * h) + speed((i + 1) as f64 * h)))
            .sum::<f64>()
    };
    let (sa, r1, r2, ph) = (5.0, 100.0, 60.0, 50f64.to_radians());
    let st = sigma(144.0);
    let s1 = sa + r1 * ph.sin();
    let s2 = st - r2 * ph.sin();
    let z1 = r1 * (1.0 - ph.cos());
    let ztop = z1 + ph.tan() * (s2 - s1) + r2 * (1.0 - ph.cos());
    let z = |sg: f64| {
        if sg <= sa {
            0.0
        } else if sg <= s1 {
            let u = (sg - sa) / r1;
            r1 * (1.0 - (1.0 - u * u).sqrt())
        } else if sg <= s2 {
            z1 + ph.tan() * (sg - s1)
        } else if sg <= st {
            let u = (st - sg) / r2;
            ztop - r2 * (1.0 - (1.0 - u * u).sqrt())
        } else {
            ztop
        }
    };
    (0..=212)
        .map(|i| {
            let s = i as f64;
            let (x, y) = plan(s);
            (x, y, z(sigma(s)))
        })
        .collect()
}

fn ramp(up: PathUp) -> PointPathSpec {
    PointPathSpec {
        points: ramp_points(),
        closed: false,
        up,
    }
}

/// The ramp with a per-point `up` BANKED about the travel direction by up to 20°.
fn banked_ramp() -> PointPathSpec {
    let pts = ramp_points();
    let n = pts.len();
    let ups = (0..n)
        .map(|i| {
            let (a, b) = (pts[i.saturating_sub(1)], pts[(i + 1).min(n - 1)]);
            let t = [b.0 - a.0, b.1 - a.1, b.2 - a.2];
            let tn = (t[0] * t[0] + t[1] * t[1] + t[2] * t[2]).sqrt();
            let t = [t[0] / tn, t[1] / tn, t[2] / tn];
            // Horizontal left of travel, and the bank.
            let l = [-t[1], t[0], 0.0];
            let ln = (l[0] * l[0] + l[1] * l[1]).sqrt();
            let bank = 20f64.to_radians() * (PI * i as f64 / (n - 1) as f64).sin();
            (bank.sin() * l[0] / ln, bank.sin() * l[1] / ln, bank.cos())
        })
        .collect();
    ramp(PathUp::PerPoint(ups))
}

/// A section away from the spine (the ramp's rail wall: X −30 .. −22, Y 0 .. 36).
fn wall_section() -> Vec<(f64, f64)> {
    vec![(-30.0, 0.0), (-22.0, 0.0), (-22.0, 36.0), (-30.0, 36.0)]
}

/// Probe points on the section's sides (their middles) with their in-plane outward normals.
fn probes(section: &[(f64, f64)]) -> Vec<([f64; 3], [f64; 3])> {
    let n = section.len();
    let mut out = Vec::new();
    for i in 0..n {
        let (a, b) = (section[i], section[(i + 1) % n]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l = dx.hypot(dy);
        // CCW outline: the outward normal is (dy, -dx).
        let nrm = [dy / l, -dx / l, 0.0];
        out.push(([a.0 + 0.5 * dx, a.1 + 0.5 * dy, 0.0], nrm));
    }
    out
}

/// The signed offset (mm, + outward) of the solid's wall from each frame-placed probe,
/// found by bisection on point classification (all probes batched per round).
fn wall_offsets(b: &mut OcctBackend, solid: Handle, probes: &[([f64; 3], [f64; 3])]) -> Vec<f64> {
    let span = 0.05;
    let mut lo = vec![-span; probes.len()];
    let mut hi = vec![span; probes.len()];
    let at = |i: usize, d: f64| {
        let (q, n) = probes[i];
        [q[0] + d * n[0], q[1] + d * n[1], q[2] + d * n[2]]
    };
    let ends: Vec<[f64; 3]> = (0..probes.len())
        .flat_map(|i| [at(i, -span), at(i, span)])
        .collect();
    let cls = b.classify_points(solid, &ends, 1e-9).unwrap();
    for i in 0..probes.len() {
        assert_eq!(cls[2 * i], PointClass::Inside, "probe {i} inside end");
        assert_eq!(cls[2 * i + 1], PointClass::Outside, "probe {i} outside end");
    }
    for _ in 0..24 {
        let mids: Vec<[f64; 3]> = (0..probes.len())
            .map(|i| at(i, 0.5 * (lo[i] + hi[i])))
            .collect();
        let cls = b.classify_points(solid, &mids, 1e-9).unwrap();
        for i in 0..probes.len() {
            let m = 0.5 * (lo[i] + hi[i]);
            match cls[i] {
                PointClass::Inside => lo[i] = m,
                PointClass::Outside => hi[i] = m,
                PointClass::OnBoundary => {
                    lo[i] = m;
                    hi[i] = m;
                }
            }
        }
    }
    (0..probes.len()).map(|i| 0.5 * (lo[i] + hi[i])).collect()
}

/// Place each probe in the rail frame at each station; the worst wall offset.
fn worst_offset(
    b: &mut OcctBackend,
    solid: Handle,
    rail: &Rail,
    section: &[(f64, f64)],
    stations: &[f64],
) -> f64 {
    let local = probes(section);
    let mut placed = Vec::new();
    for &s in stations {
        let f: PathFrame = rail.frame(s).unwrap();
        for (q, n) in &local {
            placed.push((f.point(*q), f.dir(*n)));
        }
    }
    let offs = wall_offsets(b, solid, &placed);
    if std::env::var_os("PATH_FRAME_DEBUG").is_some() {
        for (k, d) in offs.iter().enumerate() {
            eprintln!(
                "  station {:.3} probe {} offset {d:.3e}",
                stations[k / local.len()],
                k % local.len()
            );
        }
    }
    offs.into_iter().fold(0.0_f64, |m, d| m.max(d.abs()))
}

/// Stations spread over `[a, b]`, irrational spacing so they do not sit on the kernel's
/// stretch boundaries.
fn spread(a: f64, b: f64, n: usize) -> Vec<f64> {
    (0..n)
        .map(|k| a + (b - a) * ((k as f64 + 0.5) / n as f64 + 0.013 * (k as f64 * 2.17).sin()))
        .map(|s| s.clamp(a, b))
        .collect()
}

#[test]
fn the_frame_is_the_sweeps_section_on_a_climbing_turning_s() {
    let mut b = OcctBackend::new();
    let section = wall_section();
    let face = b.profile(&section).unwrap();
    for (what, spec) in [
        ("fixed up", ramp(PathUp::Fixed((0.0, 0.0, 1.0)))),
        ("banked per-point up", banked_ramp()),
    ] {
        let sweep = b.sweep_point_path(face, &spec).expect(what);
        let rail = Rail::points(&spec).unwrap();
        let l = rail.length();
        let seated = worst_offset(&mut b, sweep, &rail, &section, &[1e-3, l - 1e-3]);
        let worst = worst_offset(&mut b, sweep, &rail, &section, &spread(0.0, l, 8));
        eprintln!(
            "[path-frame] {what}: length {l:.4} mm, wall offset next to the seated end sections \
             {seated:.3e} mm, worst over 8 stations x 4 sides {worst:.3e} mm"
        );
        assert!(
            seated <= SEATED_TOL,
            "{what}: {seated:.3e} mm off at the seated ends"
        );
        assert!(
            worst <= WALL_TOL,
            "{what}: the swept wall is {worst:.3e} mm off the frame"
        );
    }
}

#[test]
fn a_sub_path_sweep_is_the_stretch_of_the_same_sweep() {
    let mut b = OcctBackend::new();
    let section = wall_section();
    let face = b.profile(&section).unwrap();
    let spec = banked_ramp();
    let rail = Rail::points(&spec).unwrap();
    let route = Route::from_point_path(&spec).unwrap();
    let (s0, s1) = (37.3, 191.9);
    let piece = b
        .sweep_point_path_range(face, &spec, route.param_at_arc(s0), route.param_at_arc(s1))
        .expect("stretch");
    let sub = rail.window(s0, s1).unwrap();
    assert!((sub.length() - (s1 - s0)).abs() < 1e-9);
    let worst = worst_offset(&mut b, piece, &sub, &section, &spread(0.0, sub.length(), 8));
    eprintln!("[path-frame] sub_path stretch: worst wall offset {worst:.3e} mm");
    assert!(worst <= WALL_TOL, "sub_path stretch: {worst:.3e} mm");
    // Its end caps sit exactly at the window's ends: the frame there is the cap's plane.
    let whole = b.sweep_point_path(face, &spec).unwrap();
    let v_whole = b.volume(whole).unwrap();
    let v_piece = b.volume(piece).unwrap();
    assert!(v_piece > 0.0 && v_piece < v_whole);

    // A loop's stretch across its seam.
    let loop_pts: Vec<P3> = (0..72)
        .map(|i| {
            let a = TAU * i as f64 / 72.0;
            (150.0 * a.cos(), 90.0 * a.sin(), 12.0 * (2.0 * a).sin())
        })
        .collect();
    let ring = PointPathSpec {
        points: loop_pts,
        closed: true,
        up: PathUp::Fixed((0.0, 0.0, 1.0)),
    };
    let rail = Rail::points(&ring).unwrap();
    let route = Route::from_point_path(&ring).unwrap();
    let l = rail.length();
    let (s0, s1) = (l - 60.0, l + 85.0);
    let small = vec![(-3.0, 0.0), (3.0, 0.0), (3.0, 5.0), (-3.0, 5.0)];
    let f2 = b.profile(&small).unwrap();
    let across = b
        .sweep_point_path_range(f2, &ring, route.param_at_arc(s0), route.param_at_arc(s1))
        .expect("across the seam");
    let sub = rail.window(s0, s1).unwrap();
    let worst = worst_offset(&mut b, across, &sub, &small, &spread(0.0, sub.length(), 8));
    eprintln!("[path-frame] loop stretch across the seam: worst wall offset {worst:.3e} mm");
    assert!(worst <= WALL_TOL, "across the seam: {worst:.3e} mm");
}

/// Compile `fn part() -> Solid { <body> }` and lower it on a fresh OCCT backend.
fn build(body: &str) -> (OcctBackend, Handle) {
    let src =
        format!("fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}");
    let result = compile(&src);
    assert!(result.accepted(), "{body}\n{:#?}", result.diagnostics);
    let mut b = OcctBackend::new();
    // Built for real every time (the build time is reported), never read from a cache.
    b.set_geom_cache_dir(None);
    let h = lower(result.design.as_ref().expect("design"), &mut b)
        .unwrap_or_else(|e| panic!("{body}\n{e:#?}"));
    (b, h)
}

#[test]
fn a_stretch_past_a_loops_seam_builds_as_the_same_stretch_inside_the_first_lap() {
    // Value: protects=a sub-path, and a rack, that starts past the seam of its closed base
    // builds, and is the very stretch it names; fails_when=the kernel is handed a start past the
    // loop's length and refuses it (E0443, "the stretch to sweep lies outside the spine");
    // why_new=the language test reads the stored stretch only; seam=none
    let points: Vec<String> = (0..64)
        .map(|i| {
            let a = TAU * i as f64 / 64.0;
            format!(
                "({:.9}mm, {:.9}mm, 0.0mm)",
                100.0 * a.cos(),
                100.0 * a.sin()
            )
        })
        .collect();
    let ring = format!(
        "let p = closed_point_path([{}], (0, 0, 1));\nlet lap = path_length(p);\n\
         let a = sub_path(p, 500.0mm, 1100.0mm);\n",
        points.join(", ")
    );
    let measure = |solid: &str| {
        let (mut b, h) = build(&format!("{ring}return {solid};"));
        assert!(b.valid_single_solid(h).unwrap(), "{solid}");
        (b.volume(h).unwrap(), b.measure_bbox_tight(h).unwrap())
    };
    let sweep = |path: &str| format!("sweep(rect_profile(4.0mm, 3.0mm), {path})");
    let rack = |path: &str, s0: &str, s1: &str| {
        format!("rack_along({path}, 1.0mm, 20deg, 4.0mm, (0.0mm, 0.0mm), (-1, 0), {s0}, {s1})")
    };
    for (past, inside) in [
        (
            sweep("sub_path(a, 200.0mm, 300.0mm)"),
            sweep("sub_path(p, 700.0mm - lap, 800.0mm - lap)"),
        ),
        (
            rack("a", "200.0mm", "240.0mm"),
            rack("p", "700.0mm - lap", "740.0mm - lap"),
        ),
    ] {
        let ((v0, b0), (v1, b1)) = (measure(&past), measure(&inside));
        assert!((v0 - v1).abs() < 1e-6 * v1, "{past}: {v0} mm³, want {v1}");
        for (x, y) in b0
            .min
            .iter()
            .chain(&b0.max)
            .zip(b1.min.iter().chain(&b1.max))
        {
            assert!((x - y).abs() < 1e-6, "{past}: box {b0:?}, want {b1:?}");
        }
    }
}

#[test]
fn arc_and_helix_frames_are_their_sweeps_sections() {
    let section = vec![(4.0, -2.0), (9.0, -2.0), (9.0, 3.0), (4.0, 3.0)];
    let poly =
        "polygon_profile([(4.0mm, -2.0mm), (9.0mm, -2.0mm), (9.0mm, 3.0mm), (4.0mm, 3.0mm)])";
    let (mut b, h) = build(&format!("return sweep({poly}, arc_path(40.0mm, 150deg));"));
    let rail = Rail::arc(40.0, 150f64.to_radians()).unwrap();
    let worst = worst_offset(&mut b, h, &rail, &section, &spread(0.0, rail.length(), 10));
    eprintln!("[path-frame] arc: worst wall offset {worst:.3e} mm");
    assert!(worst <= WALL_TOL, "arc: {worst:.3e} mm");
    // A helix section is the AXIAL section: x radial, y along the axis (shorter than a pitch).
    let (mut b, h) = build(&format!(
        "return sweep({poly}, helix_path(30.0mm, 12.0mm, 2));"
    ));
    let rail = Rail::helix(30.0, 12.0, 2.0).unwrap();
    let worst = worst_offset(&mut b, h, &rail, &section, &spread(0.0, rail.length(), 10));
    eprintln!("[path-frame] helix: worst wall offset {worst:.3e} mm");
    assert!(worst <= 1e-4, "helix: {worst:.3e} mm");
}

/// The ramp as datum source.
fn ramp_source(up: &str) -> String {
    let pts: Vec<String> = ramp_points()
        .iter()
        .map(|(x, y, z)| format!("({x:.9}mm, {y:.9}mm, {z:.9}mm)"))
        .collect();
    format!("point_path([{}], {up})", pts.join(", "))
}

#[test]
fn on_path_places_a_slab_of_the_section_inside_the_sweep() {
    // The section shrunk by 0.01 mm, 0.02 mm thick along the path, at six stations: it lies
    // inside the sweep; grown by 0.01 mm it sticks out all round. (Thin: the section sits up
    // to 47 mm off the spine and the fixed-`up` frame twists by up to ~0.006 rad/mm on the
    // climbing turn, so a thick straight slab would leave the curved sweep by its own
    // straightness, not by the frame.)
    let path = ramp_source("(0, 0, 1)");
    let rect = |d: f64| {
        format!(
            "polygon_profile([({:.3}mm, {:.3}mm), ({:.3}mm, {:.3}mm), ({:.3}mm, {:.3}mm), ({:.3}mm, {:.3}mm)])",
            -30.0 + d, d, -22.0 - d, d, -22.0 - d, 36.0 - d, -30.0 + d, 36.0 - d
        )
    };
    for (grow, want_out) in [(0.01, false), (-0.01, true)] {
        let vol = |keep: &str| {
            let body = format!(
                "let path = {path};\nlet wall = sweep({}, path);\n\
                 let slab = extrude({}, 0.02mm, datum_z());\n\
                 let parts = [{keep} for s in [12.5mm, 60mm, 95.5mm, 131mm, 170mm, 230mm]];\n\
                 return union(..parts);",
                rect(0.0),
                rect(grow)
            );
            let (mut b, h) = build(&body);
            b.volume(h).unwrap()
        };
        let slabs = vol("on_path(slab, path, s)");
        let inside = vol("intersect(on_path(slab, path, s), wall)");
        let left = slabs - inside;
        let slab = (8.0 - 2.0 * grow) * (36.0 - 2.0 * grow) * 0.02 * 6.0;
        assert!((slabs - slab).abs() < 1e-6 * slab, "{slabs} vs {slab}");
        eprintln!(
            "[path-frame] on_path slab (inset {grow} mm): {left:.3e} mm³ of {slab:.1} mm³ outside the sweep"
        );
        if want_out {
            // Grown 0.01 mm: a 0.01 mm skin of the 88 mm perimeter, 0.02 mm deep, x 6.
            let skin = 0.01 * 2.0 * (8.0 + 36.0) * 0.02 * 6.0;
            assert!(
                (left - skin).abs() < 0.05 * skin,
                "grown slab: {left} vs skin {skin}"
            );
        } else {
            assert!(
                left.abs() < 1e-4 * slab,
                "inset slab: {left} mm³ outside the sweep"
            );
        }
    }
}

#[test]
fn a_rack_along_the_climbing_s_builds_as_one_solid_with_one_tooth_per_pitch() {
    let spec = ramp(PathUp::Fixed((0.0, 0.0, 1.0)));
    let rail = Rail::points(&spec).unwrap();
    let (s0, s1) = (5.0, rail.length() - 5.0);
    // The ramp's rack: module 1, 20°, pitch line X −20.75, teeth toward +X, Y 31.5 .. 36.5.
    let rack = RackSpec {
        module: 1.0,
        pressure_angle: 20f64.to_radians(),
        width: 5.0,
        pitch_point: (-20.75, 34.0),
        pitch_z: 0.0,
        dir: (1.0, 0.0),
        s0,
        s1,
        backing: 1.25 + 2.0,
        backlash: 0.0,
    };
    let layout = rack_layout(&rail, &rack).expect("layout");
    // The teeth are spaced by the pitch line's ROLLING advance (what a carried pinion rolls).
    let locus = rail.rolling([-20.75, 34.0, 0.0], s0, s1).unwrap().length();
    let want = locus / PI;
    let teeth = layout.teeth.len() as f64;
    eprintln!(
        "[path-frame] rack: spine {:.3} mm, pitch line {locus:.3} mm, {teeth} teeth ({want:.3} pitches), {} gaps",
        s1 - s0,
        layout.gaps.len()
    );
    assert!(
        (teeth - want).abs() <= 1.0,
        "{teeth} teeth for {want} pitches"
    );

    let path = ramp_source("(0, 0, 1)");
    let body = format!(
        "let path = {path};\nreturn rack_along(path, 1.0mm, 20deg, 5.0mm, (-20.75mm, 34.0mm), (1, 0), {s0}mm, {s1:.9}mm);"
    );
    let t = std::time::Instant::now();
    let (mut b, h) = build(&body);
    let built = t.elapsed();
    assert!(
        b.valid_single_solid(h).unwrap(),
        "the rack is one valid solid"
    );
    let v = b.volume(h).unwrap();
    // The band minus the gaps inside it: each gap removes its trapezoid between root and tip
    // (½ (gap at root + gap at tip) · 2.25 m) over the 5 mm face width.
    let tan = 20f64.to_radians().tan();
    let gap_area = 0.5 * ((PI / 2.0 - 2.5 * tan) + (PI / 2.0 + 2.0 * tan)) * 2.25;
    let band = (1.0 + 1.25 + 3.25) * 5.0;
    let band_len = rail
        .locus([-20.75, 34.0, 0.0], layout.band_from, layout.band_to)
        .unwrap()
        .length();
    let full_gaps = layout.gaps.len() as f64 - 1.0; // the two end gaps are half in the band
    let expect = band * band_len - full_gaps * gap_area * 5.0;
    eprintln!("[path-frame] rack volume {v:.2} mm³ (estimate {expect:.2}), built in {built:.2?}");
    assert!(
        (v - expect).abs() < 0.03 * expect,
        "rack volume {v} vs {expect}"
    );
}

/// A rack whose pitch point sits `z = 5.75` along the frame (a pinion ahead of the carriage's
/// station), both tooth directions. On a straight path its band (the profile-plane band swept
/// `z` further along) holds every gap: the solid is valid, it has one tooth per π of rolling
/// advance and holds the band's volume less every gap's full volume (a gap that missed the
/// band, or only grazed it, would leave its volume in). On the ramp (a climbing S, fixed `up`)
/// the frame turns too much over `z`: the band would miss its gaps where the path curves — the
/// rack is refused (`E0524`, with its `s`), never built with plain band where teeth belong.
#[test]
fn an_offset_rack_cuts_every_gap_on_a_straight_and_is_refused_where_it_would_not() {
    let tan = 20f64.to_radians().tan();
    let gap_area = 0.5 * ((PI / 2.0 - 2.5 * tan) + (PI / 2.0 + 2.0 * tan)) * 2.25;
    for (x, dir) in [(-20.75, 1.0), (20.75, -1.0)] {
        let body = format!(
            "let path = point_path([(0mm, 0mm, 0mm), (100mm, 0mm, 0mm), (200mm, 0mm, 0mm)], (0, 0, 1));\n\
             return rack_along(path, 1.0mm, 20deg, 3.4mm, ({x}mm, 34.0mm, 5.75mm), ({dir}, 0), 10mm, 180mm, 2.5mm);"
        );
        let (mut b, h) = build(&body);
        assert!(
            b.valid_single_solid(h).unwrap(),
            "the rack is one valid solid"
        );
        let v = b.volume(h).unwrap();
        let spec = PointPathSpec {
            points: vec![(0.0, 0.0, 0.0), (100.0, 0.0, 0.0), (200.0, 0.0, 0.0)],
            closed: false,
            up: PathUp::Fixed((0.0, 0.0, 1.0)),
        };
        let rail = Rail::points(&spec).unwrap();
        let rack = RackSpec {
            module: 1.0,
            pressure_angle: 20f64.to_radians(),
            width: 3.4,
            pitch_point: (x, 34.0),
            pitch_z: 5.75,
            dir: (dir, 0.0),
            s0: 10.0,
            s1: 180.0,
            backing: 2.5,
            backlash: 0.0,
        };
        let layout = rack_layout(&rail, &rack).expect("layout");
        let teeth = layout.teeth.len() as f64;
        assert!((teeth - 170.0 / PI).abs() <= 1.0, "{teeth} teeth");
        let band = (1.0 + 1.25 + 2.5) * 3.4 * (layout.band_to - layout.band_from);
        let one_gap = gap_area * 3.4;
        let expect = band - (layout.gaps.len() as f64 - 1.0) * one_gap;
        eprintln!("[path-frame] offset rack dir {dir}: volume {v:.3} mm³ (estimate {expect:.3})");
        assert!(
            (v - expect).abs() < 0.25 * one_gap,
            "rack volume {v} vs {expect}"
        );
        // On the ramp: refused where the band would miss.
        let path = ramp_source("(0, 0, 1)");
        let src = format!(
            "fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\nlet path = {path};\n\
             return rack_along(path, 1.0mm, 20deg, 3.4mm, ({x}mm, 34.0mm, 5.75mm), ({dir}, 0), 10mm, 200mm, 2.5mm);\n}}"
        );
        let r = compile(&src);
        let d = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0524"))
            .unwrap_or_else(|| panic!("expected E0524, got {:#?}", r.diagnostics));
        assert!(
            d.message
                .contains("keep the pitch point in the profile plane"),
            "{}",
            d.message
        );
    }
}

#[test]
fn a_rack_on_a_loop_may_start_at_its_seam() {
    // A tooth centred at s = 0 of a closed loop: the band starts half a pitch before the
    // seam and is swept as one stretch across it.
    let pts: Vec<String> = (0..48)
        .map(|i| {
            let a = TAU * i as f64 / 48.0;
            format!(
                "({:.9}mm, {:.9}mm, {:.9}mm)",
                120.0 * a.cos(),
                80.0 * a.sin(),
                6.0 * (2.0 * a).sin()
            )
        })
        .collect();
    let body = format!(
        "let p = closed_point_path([{}], (0, 0, 1));\nreturn rack_along(p, 1.5mm, 20deg, 4.0mm, (-10.0mm, 2.0mm), (1, 0), 0.0mm, 90.0mm);",
        pts.join(", ")
    );
    let (mut b, h) = build(&body);
    assert!(
        b.valid_single_solid(h).unwrap(),
        "one valid solid across the seam"
    );
    assert!(b.volume(h).unwrap() > 0.0);
}

/// A rack of module 1 on a ring of radius `r`, its pitch line `x` inside it and `z` ahead, up to
/// `short` before a whole lap, built. Every gap must be OPEN: from its middle on the pitch line
/// the nearest wall either way is a tooth's flank, a quarter pitch off (the closing gap's far
/// one further). Its volume.
fn open_ring_rack(r: f64, x: f64, z: f64, short: f64) -> f64 {
    let at = format!("R = {r}, pitch point ({x}, 6, {z}), {short} short");
    let (mut b, h) = build(&format!(
        "let p = closed_point_path([({r}mm * cos(i * 5deg), {r}mm * sin(i * 5deg), 0mm) for i in 0..72], (0, 0, 1));\n\
         return rack_along(p, 1.0mm, 20deg, 4.0mm, ({x}mm, 6.0mm, {z}mm), (-1, 0), 0mm, path_length(p) - {short}mm, 3mm);"
    ));
    assert!(b.valid_single_solid(h).unwrap(), "{at}");
    let pitch_r = r - x;
    let teeth = ((TAU * r - short) * pitch_r / r / PI).floor() as usize + 1;
    let mut rays = Vec::new();
    for k in 0..=teeth {
        let (sin, cos) = ((k as f64 - 0.5) * PI / pitch_r).sin_cos();
        let (px, py) = (pitch_r * cos - z * sin, pitch_r * sin + z * cos);
        rays.push([px, py, 6.0, -sin, cos, 0.0]);
        rays.push([px, py, 6.0, sin, -cos, 0.0]);
    }
    let hits = b.ray_hits(h, &rays).unwrap();
    for (i, t) in hits.iter().enumerate() {
        let near = t.iter().copied().fold(f64::INFINITY, f64::min);
        let closing = i == 1 || i + 2 == hits.len();
        assert!(
            near > 0.74 && (closing || near < 0.80),
            "{at}: gap {} of {teeth} teeth has a wall {near:.4} mm from its middle",
            i / 2
        );
    }
    b.volume(h).unwrap()
}

#[test]
fn a_rack_all_round_a_loop_closes_on_itself() {
    // Value: protects=a rack whose last tooth stands about a pitch before its first builds, with
    // all its teeth alike; fails_when=the two end gaps, one all but on the other, are united into
    // one tool and the kernel leaves a face in the gap (E0417), or the ring sized for exactly 100
    // teeth is refused for the 2.5e-5 mm its spline is short; why_new=no test closed a rack on
    // its loop; seam=none; no_claim=the drive over the closure (datum-core's
    // path_rail_review_fixes.rs)
    // The pitch line on radius 50 + x rolls 100 teeth and 2π·x a lap: a ring for the first two,
    // a closure of 0.05 mm for the last.
    std::thread::scope(|s| {
        for x in [0.0, 0.00003_f64, 0.008] {
            s.spawn(move || {
                let got = open_ring_rack(58.0 + x, 8.0, 0.0, 1.0);
                // 100 pitches of the band's ring (from 4.25 mm under the pitch line to 1 mm over
                // it, 4 mm wide) less 100 gaps of 13.32 mm³, each 0.04 less where its flat
                // section ends at the round tip. One gap left uncut, or one tooth lost, is over
                // 13.
                let ring = PI * ((51.0 + x).powi(2) - (45.75 + x).powi(2)) * 4.0;
                let gap = 4.0
                    * 2.0
                    * (PI / 4.0 * 2.25 + 20f64.to_radians().tan() * (1.0 - 1.5625_f64) / 2.0);
                let want = ring * 50.0 / (50.0 + x) - 100.0 * gap;
                assert!((got - want).abs() < 6.0, "x = {x}: {got} mm³, want {want}");
                eprintln!("[path-frame] closed rack, x = {x}: {got:.3} mm³ for {want:.3}");
            });
        }
    });
}

#[test]
fn a_rack_that_almost_closes_leaves_its_end_gaps_open() {
    // Value: protects=the end gaps of a loop rack that closes with room to spare, its pitch
    // point ahead of the profile plane too; fails_when=the closing halves part in the gap's
    // middle while the band ends elsewhere, and a fin of band 0.04 .. 0.21 mm thick is left
    // standing in the gap, written as OK; why_new=the closing test's volume bound is wider than
    // such a fin; seam=none
    std::thread::scope(|s| {
        for (r, x, z) in [(58.3, 30.0, 0.6), (58.15, 8.0, 1.0), (58.15, 8.0, -1.0)] {
            // As many teeth as fit: the last a pitch or more before the first.
            let short = PI * r / (r - x) + 0.01;
            s.spawn(move || open_ring_rack(r, x, z, short));
        }
    });
}

#[test]
fn segment_path_wall_follows_track_at_the_transitions() {
    let source = r#"
        fn main() {
            process fdm;
            let p = segment_path((10mm, 20mm, 30mm), -90deg, [
                path_line(25mm), path_turn(100mm, 90deg, 20mm), path_line(25mm),
                path_bend(120mm, 30deg, 15mm), path_line(200mm),
                path_bend(120mm, -30deg, 15mm), path_line(25mm)
            ]);
            emit sweep(polygon_profile([(-30mm, 0mm), (-22mm, 0mm), (-22mm, 36mm), (-30mm, 36mm)]), p);
        }
    "#;
    let result = compile(source);
    assert!(result.accepted(), "{:#?}", result.diagnostics);
    let design = result.design.unwrap();
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let wall = lower(&design, &mut b).unwrap();
    let rail = Rail::from_design(&design, datum_core::ir::PathId(0)).unwrap();
    let s = 70.0 + 100.0 * std::f64::consts::FRAC_PI_2;
    let stations = [
        25.0,
        45.0,
        s - 45.0,
        s - 25.0,
        s,
        s + 15.0,
        rail.length() - 25.0,
    ];
    let worst = worst_offset(&mut b, wall, &rail, &wall_section(), &stations);
    assert!(worst <= WALL_TOL, "segment_path offset {worst:.3e} mm");
}

/// Integrating across a section centred on the spine cancels the curvature
/// terms, even as the bank changes. Its volume is area times spine length.
#[test]
fn exchange_volume_tracks_banked_spine_length() {
    let mut b = OcctBackend::new();
    let spec = banked_ramp();
    let section = [(-12., -8.), (12., -8.), (12., 8.), (-12., 8.)];
    let face = b.profile(&section).unwrap();
    let sweep = b.sweep_point_path(face, &spec).unwrap();
    let expected = 24.0 * 16.0 * Rail::points(&spec).unwrap().length();
    let (volume, area) = (b.volume(sweep).unwrap(), b.surface_area(sweep).unwrap());
    assert!(area > 0.0);
    assert!((volume - expected).abs() < area * 1.0e-5);
}
