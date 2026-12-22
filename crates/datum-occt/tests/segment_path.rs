//! A sweep along a `segment_path` is EXACT where the path is (issue #40): a line's walls are
//! planes and an arc's planes, cylinders and tori, in the solid, its volume and its STEP file;
//! only a clothoid transition's walls are splines. The solid stands in the frames
//! `path_frame` gives (a part placed `on_path` fits it), whole or a `sub_path` of it, and a
//! path that folds or crosses itself is refused.

use datum_core::geom::{lower, GeometryBackend, Handle, PointClass, StubBackend, StubNode};
use datum_core::ir::{Design, PathId};
use datum_core::path_frame::Rail;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_6, PI};

/// The whole path, or a `sub_path` of it: the last path of the design is the one swept.
fn design(segments: &str, profile: &str, path: &str) -> Design {
    let source = format!(
        "fn main() {{ process fdm;
            let p = segment_path((10mm, 20mm, 30mm), -90deg, [{segments}]);
            emit sweep({profile}, {path}); }}"
    );
    let result = compile(&source);
    assert!(result.accepted(), "{:#?}", result.diagnostics);
    result.design.unwrap()
}

fn swept(design: &Design) -> (OcctBackend, Handle) {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let solid = lower(design, &mut b).unwrap();
    (b, solid)
}

fn refusal(segments: &str, profile: &str) -> (String, String) {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let refused = lower(&design(segments, profile, "p"), &mut b).unwrap_err();
    let d = &refused[0];
    (d.code.clone().unwrap_or_default(), d.message.clone())
}

/// Lines, both turns, a climb and a descent, no transition.
const PLAIN: &str = "path_line(25mm), path_turn(100mm, 90deg), path_line(10mm),
    path_bend(120mm, 30deg), path_line(80mm), path_bend(90mm, -30deg),
    path_turn(70mm, -135deg), path_line(15mm)";
/// The same with transitions, one of them all there is of its curve.
const EASED: &str = "path_line(25mm), path_turn(100mm, 90deg, 20mm), path_line(10mm),
    path_bend(120mm, 30deg, 62.83185307179586mm), path_line(80mm), path_bend(90mm, -30deg, 15mm),
    path_turn(70mm, -135deg, 25mm), path_line(15mm)";
/// 8 wide, 36 high, 26 mm to the left of the path (mm).
const WALL: &str = "polygon_profile([(22mm, 0mm), (30mm, 0mm), (30mm, 36mm), (22mm, 36mm)])";

/// The walls of the 8 x 36 section at arc length `s`: at the middle of each side, `gap` inside
/// is inside the solid and `gap` outside is out of it.
fn stands_in_frame(b: &mut OcctBackend, solid: Handle, rail: &Rail, s: f64, gap: f64) {
    let f = rail.frame(s).unwrap();
    let sides = [
        ([22.0, 18.0], [-1.0, 0.0]),
        ([30.0, 18.0], [1.0, 0.0]),
        ([26.0, 0.0], [0.0, -1.0]),
        ([26.0, 36.0], [0.0, 1.0]),
    ];
    for (at, out) in sides {
        let p = |k: f64| f.point([at[0] + k * out[0], at[1] + k * out[1], 0.0]);
        let class = b.classify_points(solid, &[p(-gap), p(gap)], 1e-9).unwrap();
        assert_eq!(
            class,
            [PointClass::Inside, PointClass::Outside],
            "s = {s}, side {out:?}: a wall lies more than {gap} mm off its frame"
        );
    }
}

fn step_text(b: &mut OcctBackend, solid: Handle, name: &str) -> String {
    let dir = std::env::temp_dir().join(format!("datum-segment-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("sweep.step");
    b.write_step(solid, &file).unwrap();
    let text = std::fs::read_to_string(&file).unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
    text
}

#[test]
fn a_plain_path_is_swept_as_true_planes_cylinders_and_tori() {
    // Value: protects=round is round: arcs in the source are arcs in the solid and its STEP;
    // fails_when=the spine or a wall is fitted (a B-spline appears, the volume misses Pappus)
    let d = design(PLAIN, WALL, "p");
    let (mut b, solid) = swept(&d);
    let text = step_text(&mut b, solid, "plain");
    assert!(!text.contains("B_SPLINE"), "a plain path left a spline");
    assert!(text.contains("CYLINDRICAL_SURFACE") && text.contains("CIRCLE"));
    // Pappus: the section's centroid, 26 left and 18 up, moves on a radius of its own.
    let centroid = 25.0
        + (100.0 - 26.0) * FRAC_PI_2
        + 10.0
        + (120.0 - 18.0) * FRAC_PI_6
        + 80.0
        + (90.0 + 18.0) * FRAC_PI_6
        + (70.0 + 26.0) * 0.75 * PI
        + 15.0;
    let want = 8.0 * 36.0 * centroid;
    let got = b.volume(solid).unwrap();
    assert!((got - want).abs() < 1e-9 * want, "{got} mm³, want {want}");

    // A round section gives tori round the arcs and cylinders along the lines.
    let pipe = design(PLAIN, "circle_profile(6mm)", "p");
    let (mut b, solid) = swept(&pipe);
    let text = step_text(&mut b, solid, "pipe");
    assert!(text.contains("TOROIDAL_SURFACE") && !text.contains("B_SPLINE"));
    let length = Rail::from_design(&pipe, PathId(0)).unwrap().length();
    let (got, want) = (b.volume(solid).unwrap(), 9.0 * PI * length);
    assert!((got - want).abs() < 1e-9 * want, "{got} mm³, want {want}");
}

#[test]
fn the_sweep_stands_in_the_path_frames() {
    // Value: protects=what is placed on the path fits what is swept along it; fails_when=an
    // arc turns the wrong way or about the wrong centre, or a transition's spline is not the
    // one the frames are read from
    std::thread::scope(|scope| {
        // Exact walls to 1e-7 mm, a transition's within the pipe's own 1e-4.
        for (segments, gap) in [(PLAIN, 1e-7), (EASED, 1e-4)] {
            for path in ["p", "sub_path(p, 60mm, 480mm)"] {
                scope.spawn(move || {
                    let d = design(segments, WALL, path);
                    let rail = Rail::from_design(&d, PathId(d.paths.len() - 1)).unwrap();
                    let (mut b, solid) = swept(&d);
                    for k in 0..24 {
                        let s = rail.length() * (f64::from(k) + 0.37) / 24.0;
                        stands_in_frame(&mut b, solid, &rail, s, gap);
                    }
                });
            }
        }
    });
}

#[test]
fn a_transition_alone_is_a_spline_and_its_volume_follows_the_path() {
    // Value: protects=the exact pieces of an eased path; fails_when=the whole path is fitted
    // again, or a transition is left out or doubled
    let d = design(EASED, "circle_profile(6mm)", "p");
    let (mut b, solid) = swept(&d);
    let text = step_text(&mut b, solid, "eased");
    for kind in [
        "TOROIDAL_SURFACE",
        "CYLINDRICAL_SURFACE",
        "B_SPLINE_SURFACE",
    ] {
        assert!(text.contains(kind), "no {kind}");
    }
    let length = Rail::from_design(&d, PathId(0)).unwrap().length();
    let (got, want) = (b.volume(solid).unwrap(), 9.0 * PI * length);
    assert!((got - want).abs() < 1e-5 * want, "{got} mm³, want {want}");
}

#[test]
fn a_sub_path_is_cut_out_of_the_pieces() {
    // Value: protects=a stretch from inside one piece to inside another; fails_when=a cut
    // piece keeps its whole length, or a sliver of a piece beside a joint reaches the kernel
    let quarter = 100.0 * FRAC_PI_2;
    for (from, to) in [
        (10.0, 60.0),                        // a line's end and into the turn
        (25.0, 25.0 + quarter),              // the turn alone, joint to joint
        (25.0 - 2e-6, 25.0 + quarter),       // from a hair before its joint
        (40.0, 41.0),                        // inside one arc
        (30.0, 25.0 + quarter + 10.0 + 5.0), // over a whole line into the climb
    ] {
        let d = design(
            PLAIN,
            "circle_profile(6mm)",
            &format!("sub_path(p, {from:.9}mm, {to:.9}mm)"),
        );
        let (mut b, solid) = swept(&d);
        let (got, want) = (b.volume(solid).unwrap(), 9.0 * PI * (to - from));
        assert!(
            (got - want).abs() < 1e-4,
            "[{from}, {to}]: {got} mm³, want {want}"
        );
    }
}

#[test]
fn a_stretch_may_end_a_hair_inside_a_transition() {
    // Value: protects=a joint typed with four decimals as a stretch's end; fails_when=the guided
    // pipe is asked for so short a spline (E0443), at the wide section worst; seam=none
    std::thread::scope(|scope| {
        for hair in [1e-6, 2.2e-5, 1e-4, 9e-4, 1.1e-3] {
            scope.spawn(move || {
                let section = "rect_profile(60mm, 8mm)";
                // Into the first transition, and from the end of the second.
                for (from, to) in [(5.0, 25.0 + hair), (45.0 - hair, 60.0)] {
                    let stretch = format!("sub_path(p, {from:.7}mm, {to:.7}mm)");
                    let d = design(EASED, section, &stretch);
                    let (mut b, solid) = swept(&d);
                    let (got, want) = (b.volume(solid).unwrap(), 480.0 * (to - from));
                    assert!(
                        (got - want).abs() < 1e-3,
                        "{stretch}: {got} mm³, want {want}"
                    );
                }
            });
        }
    });
}

#[test]
fn a_hair_of_a_tight_bend_still_carries_a_far_section_round() {
    // Value: protects=a stretch that starts in the last 9e-6 mm of a bend of radius 0.01 mm:
    // the section, 95 mm outside, moves 0.085 mm in it; fails_when=pieces are left out by their
    // length alone (98.43 mm³, a valid solid); seam=none
    let section = "polygon_profile([(-100mm, 0mm), (-90mm, 0mm), (-90mm, 10mm), (-100mm, 10mm)])";
    let d = design(
        "path_turn(0.01mm, 90deg), path_line(10mm)",
        section,
        "sub_path(p, 0.015699mm, 1mm)",
    );
    let (mut b, solid) = swept(&d);
    let bend = 0.01 * FRAC_PI_2;
    let want = 100.0 * ((1.0 - bend) + (bend - 0.015699) * (95.0 + 0.01) / 0.01);
    let got = b.volume(solid).unwrap();
    assert!((got - want).abs() < 1e-3, "{got} mm³, want {want}");
}

#[test]
fn patterns_of_sewn_sweeps_fuse_with_the_body_they_enter() {
    // Value: protects=a sweep as a member of a union or pattern in a boolean; fails_when=a
    // sewn solid is only flagged reversed, which a boolean ignores inside a compound (E0417 on
    // a sound design, helix sweeps had it before segment paths did); why_new=every other test
    // sweeps one solid; seam=none
    let line =
        "sweep(rect_profile(4mm, 6mm), segment_path((-5mm, 40mm, 20mm), 0deg, [path_line(20mm)]))";
    let coil = "move(sweep(rect_profile(2mm, 2mm), helix_path(10mm, 5mm, 3)), 20mm, 20mm, 15mm)";
    for (sweep, pitch) in [(line, 40), (coil, 60)] {
        let measure = |body: &str| {
            let result = compile(&format!("fn main() {{ process fdm; emit {body}; }}"));
            assert!(result.accepted(), "{:#?}", result.diagnostics);
            let (mut b, solid) = swept(&result.design.unwrap());
            b.volume(solid).unwrap()
        };
        let block = "box(160mm, 160mm, 20mm)";
        let two = format!("linear_pattern({sweep}, 2, {pitch}mm, datum_z())");
        let sum = measure(block) + 2.0 * measure(sweep);
        let common = measure(&format!("intersect({block}, {sweep})"));
        let got = measure(&format!("fuse({block}, {two})"));
        assert!(common > 1.0, "{sweep}: enters the block");
        assert!(
            (got - (sum - common)).abs() < 1e-6 * sum,
            "{sweep}: {got} mm³"
        );
    }
}

#[test]
fn a_path_that_folds_or_meets_itself_is_refused() {
    // Value: protects=no self-intersecting solid is ever returned; fails_when=the exact walls
    // are sewn without the checks a point path's sweep has
    // The section reaches 30 mm to the left: into a left turn of radius 28, not a right one.
    let (code, why) = refusal("path_line(20mm), path_turn(28mm, 90deg)", WALL);
    assert_eq!(code, "E0496", "{why}");
    assert!(
        why.contains("bends at radius 28 mm") && why.contains("reaches 30 mm"),
        "{why}"
    );
    swept(&design(
        "path_line(20mm), path_turn(28mm, -90deg)",
        WALL,
        "p",
    ));
    // An eased one is as tight at its peak.
    let (code, _) = refusal("path_line(20mm), path_turn(28mm, 90deg, 10mm)", WALL);
    assert_eq!(code, "E0496");
    // A round outline reaches furthest between the points it is sampled at: 100 mm here, into a
    // bend 0.06 mm tighter.
    let sector = "sector_profile(80mm, 100mm, -85deg, 91deg)";
    for (transition, radius, fits) in [("", 99.94, false), (", R", 99.94, false), ("", 100.1, true)]
    {
        let transition = transition.replace('R', &format!("{:.9}mm", radius * PI / 4.0));
        let segments =
            format!("path_line(20mm), path_turn({radius}mm, 45deg{transition}), path_line(20mm)");
        if fits {
            swept(&design(&segments, sector, "p"));
        } else {
            let (code, why) = refusal(&segments, sector);
            assert_eq!(code, "E0496", "{segments}: {why}");
            assert!(why.contains("folds on itself"), "{segments}: {why}");
        }
    }
    // Round a full circle into its own start, and across its own line.
    for closed in [
        "path_turn(40mm, 360deg)",
        "path_line(90mm), path_turn(20mm, 270deg), path_line(60mm)",
        "path_line(90mm), path_turn(20mm, 270deg, 15mm), path_line(60mm)",
    ] {
        let (code, why) = refusal(closed, "circle_profile(6mm)");
        assert_eq!(code, "E0496", "{closed}: {why}");
        assert!(why.contains("intersects itself"), "{closed}: {why}");
    }
    // Over it in height it passes: up, level, round and across.
    let over = "path_line(120mm), path_bend(40mm, 30deg), path_bend(40mm, -30deg),
        path_turn(60mm, 270deg), path_line(120mm)";
    swept(&design(over, "circle_profile(6mm)", "p"));
}

#[test]
fn a_path_of_many_short_pieces_is_one_sound_solid() {
    // Value: protects=a path put together by a loop, down to the shortest piece allowed;
    // fails_when=sewing loses a short wall, or neighbours but one under a wide section are
    // taken for a crossing; no_claim=its time (66 s when every pair of pieces was measured,
    // 0.5 s now)
    let mut segments = vec!["path_line(1mm)"; 60];
    segments.extend(["path_turn(60mm, 1deg)"; 60]);
    segments.extend([
        "path_line(0.0002mm)",
        "path_turn(35mm, -0.001deg)",
        "path_line(0.0002mm)",
    ]);
    let d = design(&segments.join(", "), "rect_profile(60mm, 8mm)", "p");
    let (mut b, solid) = swept(&d);
    let length = 60.0 + 60.0 * PI / 3.0 + 0.0004 + 35.0 * 0.001_f64.to_radians();
    let (got, want) = (b.volume(solid).unwrap(), 480.0 * length);
    assert!((got - want).abs() < 1e-9 * want, "{got} mm³, want {want}");
}

#[test]
fn the_kernel_is_asked_for_the_authored_pieces() {
    // Value: protects=one piece per line and arc, three per eased curve; fails_when=a line or
    // an arc is sampled again; seam=the request the lowering makes (the stub records it)
    let pieces = |segments: &str| {
        let mut stub = StubBackend::new();
        let h = lower(&design(segments, "circle_profile(6mm)", "p"), &mut stub).unwrap();
        match stub.node(h) {
            Some(StubNode::SegmentPathSweep { path, .. }) => path.pieces.len(),
            other => panic!("expected a segment sweep, got {other:?}"),
        }
    };
    assert_eq!(pieces(PLAIN), 8);
    // Two of the four curves keep an arc between their transitions; one is all transition.
    assert_eq!(pieces(EASED), 4 + 3 + 2 + 3 + 3);
}
