//! The path-frame builtins through the language, without the kernel: `path_length`,
//! `sub_path`, `on_path`, `trace_path`, `path_stations`, `rack_along` — their values, the IR
//! they emit, their E-codes at `datum check` (E0520–E0524) with spans on the call, their
//! fuel (per stored point / station, never hundreds of steps per tooth) and determinism.

use datum_core::diag::Diagnostic;
use datum_core::eval::{evaluate_with_fuel, DEFAULT_FUEL};
use datum_core::ir::{Path, PointPathUp, ShapeKind};
use datum_core::lexer::lex;
use datum_core::parser::parse;
use datum_core::pipeline::compile;

fn program(body: &str) -> String {
    format!("fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}")
}

fn accepted(body: &str) -> datum_core::ir::Design {
    let r = compile(&program(body));
    assert!(r.accepted(), "{body}\n{:#?}", r.diagnostics);
    r.design.expect("design")
}

/// The first error with `code`; its span must cover `needle`.
fn rejected(body: &str, code: &str, needle: &str) -> Diagnostic {
    let src = program(body);
    let r = compile(&src);
    let d = r
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some(code))
        .cloned()
        .unwrap_or_else(|| panic!("{body}: expected {code}, got {:#?}", r.diagnostics));
    let at = src.rfind(needle).expect("needle");
    assert!(
        d.span.start <= at && at + needle.len() <= d.span.end,
        "{code} span {:?} must cover {needle:?} at {at}: {}",
        d.span,
        d.message
    );
    d
}

const LINE: &str = "point_path([(0.0mm, 0.0mm, 0.0mm), (50.0mm, 0.0mm, 0.0mm), (100.0mm, 0.0mm, 0.0mm)], (0, 0, 1))";

fn ring(r: f64, n: usize) -> String {
    let pts: Vec<String> = (0..n)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / n as f64;
            format!("({:.9}mm, {:.9}mm, 0.0mm)", r * a.cos(), r * a.sin())
        })
        .collect();
    format!("closed_point_path([{}], (0, 0, 1))", pts.join(", "))
}

#[test]
fn path_length_reads_the_spine() {
    accepted(&format!(
        "let p = {LINE};\nrequire(path_length(p) > 99.9999999mm);\nrequire(path_length(p) < 100.0000001mm);\n\
         let a = arc_path(20.0mm, 90deg);\nrequire(path_length(a) > 31.4159265mm);\nrequire(path_length(a) < 31.4159266mm);\n\
         return box(1.0mm, 1.0mm, 1.0mm);"
    ));
}

#[test]
fn on_path_is_a_rotate_and_a_move_into_the_frame() {
    // Along +X with `up` +Z: local Z → +X, Y → +Z, X → Y × Z = +Y.
    let d = accepted(&format!(
        "let p = {LINE};\nreturn on_path(box(1.0mm, 2.0mm, 3.0mm), p, 30.0mm);"
    ));
    let n = d.shapes.len();
    let (t, r) = (&d.shapes[n - 1], &d.shapes[n - 2]);
    let ShapeKind::Translate { dx, dy, dz } = &t.kind else {
        panic!("{:?}", t.kind)
    };
    assert!((dx.value - 30.0).abs() < 1e-7 && dy.value.abs() < 1e-9 && dz.value.abs() < 1e-9);
    let ShapeKind::Rotate { ax, ay, az, angle } = &r.kind else {
        panic!("{:?}", r.kind)
    };
    // The rotation (x, y, z) → (y, z, x) is 120° about (1, 1, 1).
    let k = 1.0 / 3f64.sqrt();
    assert!(
        (ax.value - k).abs() < 1e-9 && (ay.value - k).abs() < 1e-9 && (az.value - k).abs() < 1e-9
    );
    assert!((angle.value - 2.0 * std::f64::consts::PI / 3.0).abs() < 1e-9);
    assert_eq!(t.inputs, vec![datum_core::ir::ShapeId(n - 2)]);
}

#[test]
fn stations_and_traces_follow_the_point_not_the_spine() {
    // Ring of radius 100, counter-clockwise: local +X points INTO the ring, so (20, 0, 0)
    // runs on radius 80 — 0.8 of the spine. 205 mm of spine ≈ 164 mm of its line: 17
    // stations 10 mm apart (0 … 160).
    let r = ring(100.0, 64);
    accepted(&format!(
        "let p = {r};\nlet st = path_stations(p, (20.0mm, 0.0mm, 0.0mm), 10.0mm, 0.0mm, 205.0mm);\n\
         require(len(st) == 17);\nrequire(st[1] > 12.49mm);\nrequire(st[1] < 12.51mm);\n\
         let t = trace_path(p, (20.0mm, 0.0mm, 0.0mm), 0.0mm, 300.0mm);\n\
         require(path_length(t) > 239.9mm);\nrequire(path_length(t) < 240.1mm);\n\
         return sweep(circle_profile(2.0mm), t);"
    ));
    // The trace is a point path with one `up` per point, all +Z here.
    let d = accepted(&format!(
        "let p = {r};\nreturn sweep(circle_profile(2.0mm), trace_path(p, (20.0mm, 3.0mm, 0.0mm), 10.0mm, 90.0mm));"
    ));
    let Some(Path::Points { points, closed, up }) = d.paths.last() else {
        panic!("{:?}", d.paths.last())
    };
    assert!(!closed);
    let PointPathUp::PerPoint(ups) = up else {
        panic!("{up:?}")
    };
    assert_eq!(ups.len(), points.len());
    for (x, y, z) in points {
        assert!(((x.value.powi(2) + y.value.powi(2)).sqrt() - 80.0).abs() < 1e-3);
        assert!((z.value - 3.0).abs() < 1e-9);
    }
    for (_, _, z) in ups {
        assert!((z.value - 1.0).abs() < 1e-9);
    }
}

#[test]
fn a_sub_path_is_a_stretch_of_its_base_and_composes() {
    let d = accepted(&format!(
        "let p = {LINE};\nlet a = sub_path(p, 10.0mm, 90.0mm);\nlet b = sub_path(a, 5.0mm, 25.0mm);\n\
         require(path_length(b) > 19.999999mm);\nrequire(path_length(b) < 20.000001mm);\n\
         return sweep(rect_profile(2.0mm, 2.0mm), b);"
    ));
    let Some(Path::Sub { base, from, to }) = d.paths.last() else {
        panic!("{:?}", d.paths.last())
    };
    assert_eq!(base.0, 0, "composed onto the point path itself");
    assert!((from.value - 15.0).abs() < 1e-9 && (to.value - 35.0).abs() < 1e-9);
}

/// The stretch the last sweep of `body`'s design is laid along.
fn swept_stretch(body: &str) -> (f64, f64) {
    let d = accepted(body);
    let sweep = d.shapes.iter().rev().find_map(|s| match s.kind {
        ShapeKind::Sweep { path, .. } => Some(path),
        _ => None,
    });
    match &d.paths[sweep.expect("a sweep").0] {
        Path::Sub { from, to, .. } => (from.value, to.value),
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_stretch_that_starts_past_a_loops_seam_is_laid_from_inside_its_first_lap() {
    // Value: protects=every stretch of a loop is stored as the kernel takes it (`from` in
    // [0, L)); fails_when=a sub-path of a sub-path across the seam, a rack on one, or a rack whose
    // band is pushed past the seam keeps a start past L, and the build refuses it as `outside the
    // spine`; why_new=only a start before the seam was wrapped; seam=none; no_claim=the sweep
    // itself (datum-occt's path_frame.rs)
    // A ring of 200π = 628.3 mm (its spline's length to 1e-3).
    let lap = 200.0 * std::f64::consts::PI;
    let across = format!(
        "let p = {};\nlet a = sub_path(p, 500.0mm, 1100.0mm);\n",
        ring(100.0, 64)
    );
    let near = |got: (f64, f64), from: f64, to: f64| {
        assert!(
            (got.0 - from).abs() < 2e-3 && (got.1 - to).abs() < 2e-3,
            "{got:?}, want {from} .. {to}"
        );
    };
    let sweep = |path: &str| {
        swept_stretch(&format!(
            "{across}return sweep(rect_profile(2.0mm, 2.0mm), {path});"
        ))
    };
    near(sweep("a"), 500.0, 1100.0);
    near(
        sweep("sub_path(a, 200.0mm, 300.0mm)"),
        700.0 - lap,
        800.0 - lap,
    );
    // Right at the seam: from its start, not from its end.
    near(
        sweep("sub_path(a, path_length(p) - 500.0mm, 300.0mm)"),
        0.0,
        800.0 - lap,
    );
    // A module 0.5 rack on the ring's own line (its teeth on the outside), its pitch point `z`
    // ahead along the frame: the band runs from half a pitch before its first tooth to half a
    // pitch past its last, `z` further on.
    let pitch = 0.5 * std::f64::consts::PI;
    let rack = |path: &str, z: f64, s0: &str, s1: &str| {
        swept_stretch(&format!(
            "{across}return rack_along({path}, 0.5mm, 20deg, 4.0mm, (0.0mm, 0.0mm, {z}mm), (-1, 0), {s0}, {s1});"
        ))
    };
    let band = |first: f64, range: f64, z: f64| {
        let last = first + pitch * (range / pitch).floor();
        (first + z - pitch / 2.0, last + z + pitch / 2.0)
    };
    let (from, to) = band(700.0 - lap, 60.0, 0.0);
    near(rack("a", 0.0, "200.0mm", "260.0mm"), from, to);
    let (from, to) = band(-0.2, 60.0, 1.5);
    assert!(from > 0.5, "the band starts past the seam");
    let got = rack(
        "p",
        1.5,
        "path_length(p) - 0.2mm",
        "path_length(p) + 59.8mm",
    );
    near(got, from, to);
    // Before the seam, as ever.
    let (from, to) = band(lap, 60.0, 0.0);
    near(rack("p", 0.0, "0.0mm", "60.0mm"), from, to);
}

#[test]
fn a_rack_is_one_band_one_union_of_gaps_and_one_cut() {
    let d = accepted(&format!(
        "let p = {LINE};\nreturn rack_along(p, 1.0mm, 20deg, 5.0mm, (0.0mm, 10.0mm), (0, 1), 10.0mm, 90.0mm);"
    ));
    let root = d.shapes.last().unwrap();
    assert!(matches!(root.kind, ShapeKind::Cut), "{:?}", root.kind);
    let band = &d.shapes[root.inputs[0].0];
    let tool = &d.shapes[root.inputs[1].0];
    assert!(matches!(band.kind, ShapeKind::Sweep { .. }));
    assert!(matches!(tool.kind, ShapeKind::Union));
    // 80 mm of straight pitch line: teeth at 10, 10 + π, … ≤ 90 → 26 teeth, 27 gaps.
    assert_eq!(tool.inputs.len(), 27);
    let ShapeKind::Sweep { path, .. } = band.kind else {
        unreachable!()
    };
    let Path::Sub { from, to, .. } = &d.paths[path.0] else {
        panic!("{:?}", d.paths[path.0])
    };
    let half = std::f64::consts::PI / 2.0;
    assert!((from.value - (10.0 - half)).abs() < 1e-7, "{from:?}");
    assert!(
        (to.value - (10.0 + 25.0 * std::f64::consts::PI + half)).abs() < 1e-6,
        "{to:?}"
    );
}

#[test]
fn every_path_query_error_is_its_code_at_the_call() {
    let l = LINE;
    rejected(
        &format!("let p = {l};\nreturn on_path(box(1.0mm, 1.0mm, 1.0mm), p, 100.5mm);"),
        "E0520",
        "100.5mm",
    );
    rejected(
        "return sweep(rect_profile(1.0mm, 1.0mm), sub_path(arc_path(10.0mm, 90deg), 1.0mm, 2.0mm));",
        "E0520",
        "arc_path(10.0mm, 90deg)",
    );
    rejected(
        &format!("let p = {l};\nlet s = path_stations(p, (0.0mm, 0.0mm, 0.0mm), -3.5mm, 0.0mm, 10.0mm);\nreturn box(1.0mm, 1.0mm, 1.0mm);"),
        "E0520",
        "3.5mm",
    );
    rejected(
        &format!("let p = {l};\nreturn sweep(circle_profile(1.0mm), trace_path(p, (0.0mm, 1.0mm, 0.0mm), 20.0mm, 120.0mm));"),
        "E0520",
        "20.0mm, 120.0mm",
    );
    // A vertical climb with a fixed vertical `up`: no upright frame.
    rejected(
        "let vertical = point_path([(0.0mm, 0.0mm, 0.0mm), (0.0mm, 0.0mm, 50.0mm)], (0, 0, 1));\nreturn on_path(box(1.0mm, 1.0mm, 1.0mm), vertical, 10.0mm);",
        "E0521",
        "vertical",
    );
    // The arc's centre is (radius, 0, 0) in the frame: its line stalls.
    rejected(
        "let a = arc_path(10.0mm, 90deg);\nlet s = path_stations(a, (10.0mm, 0.0mm, 0.0mm), 1.0mm, 0.0mm, 5.0mm);\nreturn box(1.0mm, 1.0mm, 1.0mm);",
        "E0522",
        "path_stations(a",
    );
    rejected(
        &format!("let p = {l};\nreturn rack_along(p, 0.0mm, 20deg, 5.0mm, (0.0mm, 10.0mm), (0, 1), 10.0mm, 90.0mm);"),
        "E0523",
        "rack_along(p",
    );
    rejected(
        &format!("let p = {l};\nreturn rack_along(p, 1.0mm, 35deg, 5.0mm, (0.0mm, 10.0mm), (0, 1), 10.0mm, 90.0mm);"),
        "E0523",
        "rack_along(p",
    );
    // Teeth pointing to the centre of a 6 mm ring, pitch line on radius 3, module 2: the
    // gaps collide at the tips.
    let small = ring(6.0, 24);
    let d = rejected(
        &format!("let p = {small};\nreturn rack_along(p, 2.0mm, 20deg, 3.0mm, (3.0mm, 0.0mm), (1, 0), 0.0mm, 10.0mm);"),
        "E0524",
        "rack_along(p",
    );
    assert!(d.message.contains("at s = "), "{}", d.message);
}

/// The least fuel `src` evaluates with.
fn min_fuel(src: &str) -> u64 {
    let lexed = lex(src);
    let parsed = parse(lexed.tokens, src.len());
    assert!(parsed.errors.is_empty());
    let ok = |f: u64| !evaluate_with_fuel(&parsed.program, f).has_errors();
    assert!(ok(DEFAULT_FUEL), "{src}");
    let (mut lo, mut hi) = (1u64, DEFAULT_FUEL);
    while lo < hi {
        let mid = (lo + hi) / 2;
        if ok(mid) {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    lo
}

#[test]
fn path_queries_cost_per_call_not_per_tooth() {
    let r = ring(100.0, 64);
    let calls = |n: usize| {
        let body = format!(
            "let p = {r};\nlet ss = [on_path(box(1.0mm, 1.0mm, 1.0mm), p, i * 1.0mm) for i in 0..{n}];\nreturn union(..ss);"
        );
        min_fuel(&program(&body))
    };
    let per_on_path = (calls(40) - calls(20)) as f64 / 20.0;
    eprintln!("[path-frame] fuel per on_path call (with its box and list cell): {per_on_path}");
    assert!(per_on_path <= 20.0, "{per_on_path}");
    let stations = |pitch: f64| {
        let body = format!(
            "let p = {r};\nlet st = path_stations(p, (0.0mm, 0.0mm, 0.0mm), {pitch}mm, 0.0mm, 600.0mm);\nreturn box(1.0mm, 1.0mm, 1.0mm);"
        );
        min_fuel(&program(&body))
    };
    // 601 vs 301 stations: one step each for the list cell, plus the frames solving it.
    let per_station = (stations(1.0) - stations(2.0)) as f64 / 300.0;
    eprintln!("[path-frame] fuel per station: {per_station}");
    assert!((1.0..=3.0).contains(&per_station), "{per_station}");
    let rack = |s1: f64| {
        let body = format!(
            "let p = {r};\nreturn rack_along(p, 1.0mm, 20deg, 4.0mm, (-25.0mm, 0.0mm), (-1, 0), 0.0mm, {s1}mm);"
        );
        min_fuel(&program(&body))
    };
    let teeth = 100.0 / std::f64::consts::PI * (100.0 + 25.0) / 100.0;
    let per_tooth = (rack(300.0) - rack(200.0)) as f64 / teeth;
    eprintln!("[path-frame] fuel per rack tooth: {per_tooth:.2}");
    assert!(per_tooth <= 20.0, "{per_tooth}");
}

#[test]
fn path_queries_are_deterministic() {
    let r = ring(60.0, 40);
    let body = format!(
        "let p = {r};\nlet t = trace_path(p, (5.0mm, 2.0mm, 0.0mm), 3.0mm, 200.0mm);\n\
         let st = path_stations(p, (5.0mm, 2.0mm, 0.0mm), 7.0mm, 3.0mm, 200.0mm);\n\
         let parts = [on_path(box(1.0mm, 1.0mm, 1.0mm), p, s) for s in st];\n\
         return union(sweep(circle_profile(1.0mm), t), rack_along(p, 1.0mm, 20deg, 3.0mm, (-8.0mm, 0.0mm), (-1, 0), 5.0mm, 150.0mm), ..parts);"
    );
    let a = format!("{:?}", accepted(&body));
    let b = format!("{:?}", accepted(&body));
    assert_eq!(a, b);
}

fn segment_rail(segments: &str) -> datum_core::path_frame::Rail {
    let d = accepted(&format!(
        "let p = segment_path((10mm, 20mm, 30mm), -90deg, [{segments}]);\nreturn sweep(circle_profile(1.0mm), p);"
    ));
    datum_core::path_frame::Rail::from_design(&d, datum_core::ir::PathId(0)).unwrap()
}

#[test]
fn segment_path_tangent_join_positions_and_grade() {
    // South, turn left into +X, then climb at 30 deg.
    let p = segment_rail(
        "path_line(60mm), path_turn(100mm, 90deg), path_line(10mm),
        path_bend(120mm, 30deg), path_line(200mm), path_bend(120mm, -30deg),
        path_line(20mm), path_turn(90mm, -90deg), path_line(10mm)",
    );
    let a = std::f64::consts::FRAC_PI_6;
    let s = 60. + 300. * a;
    assert!((p.length() - (300. + (300. + 240. + 270.) * a)).abs() < 1e-4);
    let mid = p.frame(s + 10. + 120. * a + 100.).unwrap();
    let end = p.frame(p.length()).unwrap();
    assert!((mid.z[2] - 0.5).abs() < 1e-6);
    assert!((end.origin[0] - (10. + 100. + 10. + 120. + 200. * a.cos() + 20. + 90.)).abs() < 1e-9);
    assert!((end.origin[1] - (20. - 60. - 100. - 90. - 10.)).abs() < 1e-9);
    assert!((end.origin[2] - (30. + 240. * (1. - a.cos()) + 100.)).abs() < 1e-9);
    for i in 0..=1000 {
        let f = p.frame(60. + (s - 60.) * i as f64 / 1000.).unwrap();
        let r = (f.origin[0] - 110.).hypot(f.origin[1] + 40.);
        assert!((r - 100.).abs() < 0.001, "radius {r}");
        assert!((f.origin[2] - 30.).abs() < 1e-5);
    }
}

#[test]
fn segment_path_clothoid_transition_lengths_and_symmetry() {
    let p = segment_rail("path_line(25mm), path_turn(100mm, 90deg, 20mm), path_line(25mm),
        path_bend(120mm, 30deg, 15mm), path_line(200mm), path_bend(120mm, -30deg, 15mm), path_line(25mm)");
    let s = 70. + 100. * std::f64::consts::FRAC_PI_2;
    let length = s + 120. * std::f64::consts::FRAC_PI_3 + 30. + 225.;
    assert!((p.length() - length).abs() < 1e-4);
    // End of first clothoid. Reference Fresnel integral of tangent
    // (sin(s²/4000), -cos(s²/4000)) from station 0 to 20 mm.
    let f = p.frame(45.).unwrap();
    assert!((f.origin[0] - 10.666190627679).abs() < 1e-5);
    assert!((f.origin[1] + 24.980009257123).abs() < 1e-5);
    let corner = p.frame(s).unwrap();
    assert!((corner.origin[0] - 10. + corner.origin[1] - 20.).abs() < 1e-5);
    for i in 0..=1000 {
        let f = p.frame(s + (p.length() - s) * i as f64 / 1000.).unwrap();
        assert!((f.origin[1] - corner.origin[1]).abs() < 1e-5);
    }
}

#[test]
fn malformed_segments_fail_at_check() {
    for (segments, why) in [
        ("path_line(-1mm)", "positive"),
        ("path_bend(20mm, 90deg)", "grade"),
        ("path_turn(20mm, 45deg, 30mm)", "transition"),
        ("path_bend(20mm, 20deg), path_turn(20mm, 40deg)", "level"),
        ("path_turn(20mm, 0deg)", "nonzero"),
        ("path_turn(10mm, 361deg)", "360"),
        ("(10mm, 0deg, 0deg, 2mm)", "transition needs"),
        ("(10mm, 5deg, 5deg, 0mm)", "not both"),
    ] {
        let src = format!("let p = segment_path((0mm, 0mm, 0mm), 0deg, [{segments}]); return sweep(circle_profile(2mm), p);");
        let d = rejected(
            &src,
            "E0528",
            if why == "nonzero" { "0deg" } else { segments },
        );
        assert!(d.message.contains(why), "{}", d.message);
    }
}

/// The work of the kernel and the evaluator is bounded whatever the list.
#[test]
fn a_segment_path_past_its_limits_is_refused() {
    for (segments, why) in [
        ("[path_line(1mm) for i in 0..2501]", "exceeds 2500"),
        (
            "[path_turn(100mm, 350deg, 600mm) for i in 0..60]",
            "exceed 10000",
        ),
    ] {
        let call = format!("segment_path((0mm, 0mm, 0mm), 0deg, {segments})");
        let d = rejected(
            &format!("return sweep(circle_profile(2mm), {call});"),
            "E0528",
            segments,
        );
        assert!(d.message.contains(why), "{}", d.message);
    }
}

/// Sections stand at a path's own points, and a segment path has none.
#[test]
fn sections_along_a_segment_path_are_refused_with_the_way_out() {
    let call = "sweep_sections([circle_profile(2mm), circle_profile(3mm)], p)";
    let d = rejected(
        &format!("let p = segment_path((0mm, 0mm, 0mm), 0deg, [path_line(20mm)]); return {call};"),
        "E0442",
        call,
    );
    assert!(d.message.contains("point_path"), "{}", d.message);
}

#[test]
fn path_point_reads_the_rise_and_the_moving_frame() {
    accepted(
        "let p = segment_path((0mm, 0mm, 0mm), 0deg, [path_bend(78mm, 36deg, 12mm), path_bend(66mm, -36deg, 12mm)]);
         let (x, y, rise) = path_point(p, path_length(p));
         require(rise > 34.585353mm);
         require(rise < 34.585354mm);
         let (u, v, w) = path_point(p, path_length(p), (7mm, 3mm, 0mm));
         require(v > 6.99999mm);
         require(v < 7.00001mm);
         require(w - rise > 2.99999mm);
         return box(x, v, rise);",
    );
    rejected(
        &format!("let p = {LINE}; let (x,y,z) = path_point(p, -1mm); return box(x,y,z);"),
        "E0520",
        "-1mm",
    );
}
