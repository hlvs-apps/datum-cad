//! Review fixes on the path-rail branch, through the language and without the kernel:
//!
//! - a station pitch so small that the station count passes `usize::MAX` is `E0522` (too many
//!   stations), never an overflow (a panic in a debug build, an empty list in a release one);
//! - a `sub_path`'s frames are a window of its base path's (built and paid for once), so many
//!   sub-paths of a long point path cost what they do, not one spline fit of the whole base
//!   each;
//! - a `rack_drive` whose carriage range takes the pinion off the rack's teeth (more than half
//!   a tooth pitch past its first or last tooth) is `E0526`;
//! - a `rack_drive` whose `rail_along` and pinion `pivot` are not in the same assembly is
//!   `E0526` at the `rack_drive`, never skipped silently.

use datum_core::diag::Diagnostic;
use datum_core::discharge::Status;
use datum_core::pipeline::compile;

fn program(body: &str) -> String {
    format!("fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}")
}

/// The first diagnostic of `src` with `code`; its span must cover the last `needle`.
fn rejected_at(src: &str, code: &str, needle: &str) -> Diagnostic {
    let r = compile(src);
    let d = r
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some(code))
        .cloned()
        .unwrap_or_else(|| panic!("expected {code}, got {:#?}", r.diagnostics));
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

/// 1e-23 mm: 100 mm of path holds 1e25 such steps, past `usize::MAX`.
const TINY: &str = "0.00000000000000000000001mm";

#[test]
fn a_station_pitch_too_small_to_count_is_e0522_not_an_overflow() {
    for f in ["path_stations", "rolling_stations"] {
        let src = program(&format!(
            "let p = {LINE};\nlet st = {f}(p, (0.0mm, 3.0mm, 0.0mm), {TINY}, 0.0mm, 100.0mm);\n\
             require(len(st) > 0);\nreturn box(1.0mm, 1.0mm, 1.0mm);"
        ));
        let d = rejected_at(&src, "E0522", &format!("{f}(p"));
        assert!(d.message.contains("stations"), "{f}: {}", d.message);
    }
    // `rack_along`'s teeth stand at half-pitch rolling stations: a tiny module is the same.
    let src = program(&format!(
        "let p = {LINE};\nreturn rack_along(p, {TINY}, 20deg, 4.0mm, (0.0mm, 3.0mm), (0, 1), 0.0mm, 100.0mm);"
    ));
    let d = rejected_at(&src, "E0522", "rack_along(p");
    assert!(d.message.contains("stations"), "{}", d.message);
}

/// A straight 10 000-point path (the most a point path holds) and `k` distinct sub-paths of
/// it, each asked its length (which needs its frames).
fn many_sub_paths(k: usize) -> String {
    program(&format!(
        "let p = point_path([(i * 0.1mm, 0.0mm, 0.0mm) for i in 0..10000], (0, 0, 1));\n\
         let ls = [path_length(sub_path(p, i * 1.0mm, i * 1.0mm + 10.0mm)) for i in 0..{k}];\n\
         require(ls[0] > 9.999mm);\nrequire(ls[0] < 10.001mm);\n\
         return box(1.0mm, 1.0mm, 1.0mm);"
    ))
}

#[test]
fn many_sub_paths_of_a_long_point_path_window_its_frames_instead_of_refitting_them() {
    // Value: protects=many sub-paths of a long point path compile within the default fuel and
    // agree with one; fails_when=a sub-path's frames stop windowing its base and the loop runs
    // out of fuel or diverges; why_new=sub_path frames were built by Rail::from_design per
    // sub-path; seam=none; no_claim=the spine sharing itself (the path_frame unit test)
    // A hundred and one windows of a 10 000-point path compile within the default fuel and
    // read the same length as one (the spine they share is the unit test
    // `path_frame::tests::a_window_shares_its_base_spine_and_reads_the_same_frames`; this
    // asserts no wall-clock time, which load would make flaky).
    for k in [1, 101] {
        let r = compile(&many_sub_paths(k));
        assert!(r.accepted(), "{k} sub-paths: {:#?}", r.diagnostics);
    }
}

/// A carriage on a climbing S (100 mm along +X, 20 mm sideways, 10 mm up) with a pinion that
/// rolls on a rack on its left (pitch line x 8, y 6): the `path_rail_lang` machine with the
/// rack's tooth range `RACK`, the carriage's range `RANGE`, what `machine` returns (`RET`:
/// `ASSEMBLY`) and how `main` emits it (`MAIN`). `st` are the tooth stations of a rack from
/// 5 mm; the carriage's home is `st[8]`, a pinion gap facing the rack there.
const MACHINE: &str = r#"
struct Seat { d: Length }
fn main() { process fdm; MAIN }
fn smooth(t: Dimensionless) -> Dimensionless { return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t); }
fn up_marker(x: Length, y: Length) -> Solid {
    return move(rotate(cylinder(0.1mm, 0.1mm, datum_z()), 1, 0, 0, -90deg), x, y, 0mm);
}
fn machine() -> RET {
    let path = point_path([(100.0mm * i / 20, 20.0mm * smooth(i / 20), 10.0mm * smooth(i / 20)) for i in 0..21], (0, 0, 1));
    let st = rolling_stations(path, (8.0mm, 6.0mm, 0mm), 3.14159265358979mm, 5.0mm, 95.0mm);
    let rack = rack_along(path, 1.0mm, 20deg, 4.0mm, (8.0mm, 6.0mm), (-1, 0), RACK);
    let track = fuse(sweep(polygon_profile([(-12.0mm, -3.0mm), (12.0mm, -3.0mm), (12.0mm, 10.0mm), (10.0mm, 10.0mm), (10.0mm, 0.0mm), (-12.0mm, 0.0mm)]), path), rack);
    let home = st[8];
    let carriage = on_path(move(box(10.0mm, 3.0mm, 10.0mm), -5.0mm, 0.5mm, -5.0mm), path, home);
    let frame = on_path(cylinder(0.1mm, 0.1mm, datum_z()), path, home);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, frame), path, RANGE);
    let gear = move(rotate(rotate(spur_gear(1.0mm, 10, 20deg, 4.0mm), 0, 0, 1, 18deg), 1, 0, 0, -90deg), 2.75mm, 4.0mm, 0mm);
    let pinion = on_path(gear, path, home);
    let seat = on_path(up_marker(2.75mm, 4.0mm), path, home);
    pivot(provide(carriage.post, Seat { d: 1mm }, seat), provide(pinion.bore, Seat { d: 1.2mm }, seat));
    rack_drive(rack, pinion);
    return ASSEMBLY;
}
"#;

const WHOLE: &str = "assembly(track, carriage, pinion)";

fn machine(rack: &str, range: &str, assembly: &str) -> String {
    MACHINE
        .replace("MAIN", "emit machine();")
        .replace("RET", "Part")
        .replace("RACK", rack)
        .replace("RANGE", range)
        .replace("ASSEMBLY", assembly)
}

/// The machine as TWO deliverables, `(first, second)` of type `ret`: each emitted on its own.
fn two_deliverables(ret: &str, pair: &str) -> String {
    MACHINE
        .replace("MAIN", "let (a, b) = machine(); emit a; emit b;")
        .replace("RET", ret)
        .replace("RACK", "5.0mm, 95.0mm")
        .replace("RANGE", "20.0mm, 80.0mm")
        .replace("ASSEMBLY", pair)
}

fn accepted(src: &str) {
    let r = compile(src);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
}

#[test]
fn a_carriage_range_past_the_racks_teeth_is_e0526() {
    // Value: protects=the pinion stays on the rack's teeth over the whole carriage range;
    // fails_when=the phase check extrapolates the tooth pattern along the whole path, so a
    // carriage travelling past the rack's last (or before its first) tooth passes; why_new=
    // RackDrive kept the first tooth only; seam=none
    accepted(&machine("5.0mm, 95.0mm", "20.0mm, 80.0mm", WHOLE));
    // The same rack cut short to its first four teeth (5 .. 15 mm): the carriage's range 20 ..
    // 80 mm runs the pinion off its end.
    let d = rejected_at(
        &machine("5.0mm, 15.0mm", "20.0mm, 80.0mm", WHOLE),
        "E0526",
        "rack_drive(rack, pinion)",
    );
    assert!(
        d.message.contains("past the rack's last tooth")
            && d.message.contains("range s = 20.0000mm .. 80.0000mm"),
        "{}",
        d.message
    );
    // A rack that starts at the 7th station (in phase with the home): the range's start lies
    // before its first tooth.
    let d = rejected_at(
        &machine("st[7], 95.0mm", "20.0mm, 80.0mm", WHOLE),
        "E0526",
        "rack_drive(rack, pinion)",
    );
    assert!(
        d.message.contains("before the rack's first tooth"),
        "{}",
        d.message
    );
}

#[test]
fn half_a_tooth_pitch_past_the_end_tooth_is_the_limit() {
    // The last tooth at st[18]: the contact may run on 0.4 of a pitch past it, not 0.6 (the
    // allowance is half a pitch, the middle of the gap after the last tooth).
    accepted(&machine(
        "5.0mm, st[18]",
        "20.0mm, st[18] + 0.4 * (st[19] - st[18])",
        WHOLE,
    ));
    let d = rejected_at(
        &machine(
            "5.0mm, st[18]",
            "20.0mm, st[18] + 0.6 * (st[19] - st[18])",
            WHOLE,
        ),
        "E0526",
        "rack_drive(rack, pinion)",
    );
    assert!(
        d.message.contains("past the rack's last tooth"),
        "{}",
        d.message
    );
}

#[test]
fn a_drive_split_across_assemblies_is_e0526_not_skipped() {
    // Value: protects=a rack_drive is coupled or refused, never dropped; fails_when=only one of
    // its rail_along and pivot is in a deliverable's assembly, the drive is skipped without a
    // word and the pinion turns freely as the carriage travels; why_new=rack_drive_diagnostics
    // skipped a drive unless both were in the graph; seam=none
    // A sub-assembly is no split: the graph is over the leaf parts, both joints are in it.
    accepted(&machine(
        "5.0mm, 95.0mm",
        "20.0mm, 80.0mm",
        "assembly(track, assembly(carriage, pinion))",
    ));
    // Nor is a second deliverable that reuses some of the machine's parts beside the whole
    // machine: the drive is coupled in the machine, and nothing in the partial one both
    // travels and turns the pinion.
    for partial in ["assembly(carriage, pinion)", "assembly(track, carriage)"] {
        accepted(&two_deliverables(
            "(Part, Part)",
            &format!("(assembly(track, carriage, pinion), {partial})"),
        ));
    }
    // The track and the carriage one deliverable, the pinion another: the first holds the
    // `rail_along`, not the `pivot`, and no assembly holds both — the drive is coupled nowhere.
    let d = rejected_at(
        &two_deliverables("(Part, Solid)", "(assembly(track, carriage), pinion)"),
        "E0526",
        "rack_drive(rack, pinion)",
    );
    assert!(
        d.message.contains("same assembly")
            && d.message
                .contains("holds its `rail_along` but not the pinion's `pivot`"),
        "{}",
        d.message
    );
    // The carriage and the pinion one deliverable, the track another: the `pivot` without the
    // `rail_along`.
    // An assembly that holds both but is never emitted couples nothing: still E0526.
    let with_preview = two_deliverables("(Part, Solid)", "(assembly(track, carriage), pinion)")
        .replace(
            "    return (assembly(track, carriage), pinion);",
            "    let preview = assembly(track, carriage, pinion);\n    return (assembly(track, carriage), pinion);",
        );
    assert!(
        with_preview.contains("let preview"),
        "the fixture's return line moved"
    );
    rejected_at(&with_preview, "E0526", "rack_drive(rack, pinion)");
    let d = rejected_at(
        &two_deliverables("(Part, Solid)", "(assembly(carriage, pinion), track)"),
        "E0526",
        "rack_drive(rack, pinion)",
    );
    assert!(
        d.message.contains("same assembly")
            && d.message
                .contains("holds the pinion's `pivot` but not its `rail_along`"),
        "{}",
        d.message
    );
}

/// A carriage (a pin) on a ring (r 60 mm), its path `PATH` traced through 96 points a lap, its
/// range `LO` .. `HI`; `lap` is one lap of the ring. What `main` emits: `EMIT`.
const RING: &str = r#"
struct Seat { d: Length }
fn turn(i: Count) -> (Length, Length, Length) {
    return (60mm * cos(i * 3.75deg), 60mm * sin(i * 3.75deg), 0mm);
}
fn main() {
    process fdm;
    let ring = closed_point_path([turn(i) for i in 0..96], (0, 0, 1));
    let lap = path_length(ring);
    let path = PATH;
    let track = sweep(rect_profile(14mm, 8mm), ring);
    let carriage = on_path(move(cylinder(4mm, 1mm, datum_z()), 0mm, 8mm, 0mm), path, LO);
    let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), path, LO);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, LO, HI, LO);
    let lid = move(box(10mm, 10mm, 2mm), 0mm, 0mm, 40mm);
    EMIT
}
"#;

/// The program's design for each `emit`, in order.
fn ring(path: &str, lo: &str, hi: &str, emit: &str) -> Vec<datum_core::ir::Design> {
    let src = RING
        .replace("PATH", path)
        .replace("LO", lo)
        .replace("HI", hi)
        .replace("EMIT", emit);
    let r = compile(&src);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    let d = r.design.expect("design");
    r.emits
        .iter()
        .map(|e| d.scoped_to(e.shape.expect("a shape")))
        .collect()
}

/// The motion check of an assembly without the kernel: the stub boxes nothing, so a pair seen
/// to move reads INDETERMINATE and one taken for still is left out.
fn motion(d: &datum_core::ir::Design) -> datum_core::motion_check::MotionReport {
    let graph = datum_core::assembly::build_graph(d);
    datum_core::motion_check::check_motion(d, &graph, &mut datum_core::geom::StubBackend::new())
}

#[test]
fn an_open_path_that_repeats_its_own_geometry_is_still_seen_to_move() {
    // Value: protects=a carriage that runs whole laps over one stretch of space between two
    // samples is never taken for one that stands still, whatever makes the path come back to
    // where it was; fails_when=the starting samples are spread by the range alone (or only by
    // whole laps of a CLOSED path): on an open path tracing one circle 18 times, a range of 16
    // laps puts all 17 on one pose, the pair is skipped as never moving and the sweep reads
    // PASS with nothing measured; why_new=the sample spacing asked whether the path is closed;
    // seam=none (the stub boxes nothing, so a pair seen to move reads INDETERMINATE);
    // no_claim=the collision such a sweep finds (datum-occt's path_rail_fixes)
    let open = |laps: usize| {
        format!(
            "point_path([turn(i) for i in 0..{}], (0, 0, 1))",
            96 * laps + 1
        )
    };
    let emit = "let demo = assembly(track, carriage); emit demo;";
    let report = motion(&ring(&open(18), "1.25 * lap", "17.25 * lap", emit)[0]);
    assert_eq!(report.sweeps.len(), 1);
    assert_eq!(report.sweeps[0].pairs.len(), 1, "{report:#?}");
    assert_eq!(report.status(), Status::Indeterminate, "{report:#?}");
    // One lap of the closed ring starts from the 17 samples it always did.
    let report = motion(&ring("ring", "0mm", "lap", emit)[0]);
    assert_eq!(report.sweeps[0].samples, 17, "{report:#?}");
}

#[test]
fn only_an_assembly_that_holds_the_joint_is_told_its_sweep_is_not_resolved() {
    // Value: protects=an emitted assembly is judged on its own joints; fails_when=a range too
    // many laps long for the sweep's samples puts an INDETERMINATE pair (#0 / #0) on every
    // emitted assembly, one without the joint too, and that one cannot pass; why_new=the
    // undersampled sweep fell back to members 0 and 0 when no edge held the joint; seam=none
    let d = ring(
        "ring",
        "0mm",
        "5000.0 * lap",
        "nest(provide(track.top, Seat { d: 4mm }, move(cylinder(4mm, 1mm, datum_z()), 0mm, 0mm, 4mm)), \
         provide(lid.foot, Seat { d: 4mm }, move(cylinder(4mm, 1mm, datum_z()), 0mm, 0mm, 40mm)));\n    \
         emit assembly(track, carriage); emit assembly(track, lid);",
    );
    let whole = motion(&d[0]);
    assert_eq!(whole.status(), Status::Indeterminate, "{whole:#?}");
    let other = motion(&d[1]);
    assert_eq!(other.status(), Status::Pass, "{other:#?}");
}

#[test]
fn a_run_not_shown_to_end_clear_of_the_track_is_no_run_off() {
    // Value: protects=a carriage is said to run off its path (E0366) only once it is shown clear of
    // its track; where that cannot be shown the claim is INDETERMINATE and says so, naming what
    // stood in the way; fails_when=a clear end that could not be shown is taken for one, or the
    // reason is lost; why_new=every run-off of the tests was measured to its end; seam=none
    // (the stub boxes nothing, so no part can be shown apart from another)
    const ON_A_LINE: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let path = point_path([(0mm, 0mm, 0mm), (60mm, 0mm, 0mm)], (0, 0, 1));
    let track = move(box(60mm, 10mm, 5mm), 0mm, -5mm, -10mm);
    let carriage = move(box(10mm, 10mm, 5mm), 25mm, -5mm, 0mm);
    let frame = on_path(cylinder(1mm, 1mm, datum_z()), path, 30mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 20mm, 40mm);
    let demo = assembly(ORDER);
    emit demo;
}
"#;
    for (order, carriage, clear_of) in [
        (
            "track, carriage",
            1,
            "where it would be clear of the track is",
        ),
        (
            "carriage, track",
            0,
            "where the two would be clear of each other is",
        ),
    ] {
        let r = compile(&ON_A_LINE.replace("ORDER", order));
        assert!(r.accepted(), "{:#?}", r.diagnostics);
        let d = r.design.expect("design");
        let graph = datum_core::assembly::build_graph(&d);
        let solved = datum_core::assembly::solve(&d, &graph);
        let loose = datum_core::assembly::loose_parts(&d, &graph, &solved);
        let report = datum_core::retention::prove_retention(
            &d,
            &graph,
            &solved,
            &loose,
            &mut datum_core::geom::StubBackend::new(),
        );
        assert_eq!(report.results.len(), 2, "{report:#?}");
        for r in &report.results {
            assert_eq!(r.status, Status::Indeterminate, "{}", r.detail);
            let want = format!("{clear_of} not shown (part #{carriage} could not be measured)");
            assert!(r.detail.contains(&want), "{order}: {}", r.detail);
        }
    }
}
