//! `rail_along` on the kernel: a carriage threaded out past its path's end must be shown out of
//! its guide (not merely clear of it along the way), and a closed path swept over whole laps
//! must still be checked between them.
use datum_core::assembly::{build_graph, solve};
use datum_core::discharge::Status;
use datum_occt::OcctBackend;

fn design(src: &str) -> datum_core::ir::Design {
    let compiled = datum_core::pipeline::compile(src);
    assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
    compiled.design.expect("design")
}

// A straight keyhole guide (a 4.5 mm bore under a 3.4 mm neck) from x = -50 to 110 with a wall
// across each end (`LEFT`, `RIGHT`), and the carriage's path only 0..60 mm of it: two pins with
// 4 mm heads ride the bore, a block above the track. Past the path's end the carriage's frame
// runs straight on, still in the guide.
const LONG_GUIDE: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let path = point_path([(0mm,0mm,0mm),(60mm,0mm,0mm)],(0,0,1));
    let body = box(160mm, 14mm, 8mm);
    let bore = move(rotate(cylinder(4.5mm, 162mm, datum_z()), 0, 1, 0, 90deg), -1mm, 7mm, 4mm);
    let slot = move(box(162mm, 3.4mm, 5mm), -1mm, 5.3mm, 4mm);
    let walls = fuse(move(box(2mm, 14mm, 16mm), LEFT, 0mm, 0mm), move(box(2mm, 14mm, 16mm), RIGHT, 0mm, 0mm));
    let track = move(fuse(cut(body, fuse(bore, slot)), walls), -50mm, -7mm, -4mm);
    let head = rotate(cylinder(4mm, 1mm, datum_z()), 0, 1, 0, 90deg);
    let pin = fuse(head, move(box(1mm, 2.4mm, 6mm), 0mm, -1.2mm, 0mm));
    let carriage = fuse(move(box(12mm, 10mm, 3mm), 24mm, -5mm, 5mm),
                        move(pin, 26.5mm, 0mm, 0mm), move(pin, 32.5mm, 0mm, 0mm));
    let frame = on_path(cylinder(1mm, 1mm, datum_z()), path, 30mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 20mm, 40mm);
    let demo = assembly(track, carriage);
    emit demo;
}
"#;

#[test]
fn a_carriage_threaded_past_its_path_end_must_have_left_its_guide() {
    // Value: protects=threading out proves the carriage FREE of its guide at the end of the
    // run, not only that the run is clear; fails_when=the run stops a carriage length past the
    // path's end, still inside a guide that runs on past it (closed by a wall further on),
    // and the mounting order claims a threading that cannot be done; why_new=every threading
    // test had the guide end with the path; seam=none
    let walled = design(&LONG_GUIDE.replace("LEFT", "0mm").replace("RIGHT", "158mm"));
    let graph = build_graph(&walled);
    let solved = solve(&walled, &graph);
    let order =
        datum_core::insertion::solve_order(&walled, &graph, &solved, &mut OcctBackend::new());
    assert!(
        order.threadings.is_empty() && order.has_no_order(),
        "{order:#?}"
    );
    // The same guide open at its left end (both walls on the right): the carriage runs on past
    // the path's start through the rest of the guide and out of it there.
    let open = design(
        &LONG_GUIDE
            .replace("LEFT", "150mm")
            .replace("RIGHT", "158mm"),
    );
    let graph = build_graph(&open);
    let solved = solve(&open, &graph);
    let order = datum_core::insertion::solve_order(&open, &graph, &solved, &mut OcctBackend::new());
    assert!(
        order.is_ordered() && order.threadings.get(&1).is_some_and(|t| t.entry == 0.0),
        "{order:#?}"
    );
}

// A carriage on a CLOSED loop (r 60 mm) whose bore has a bump in its floor at s = 290 mm: two
// pins with 4 mm heads ride the 4.5 mm bore under a 3.4 mm neck. It travels along `WAY` (the
// loop itself, or an open path traced through points of the same circle again and again) from
// `LO`, a point 40 mm past a lap's start, to `HI`; `lap` is one lap of that finer circle.
const BUMPED_LOOP: &str = r#"
struct Seat { d: Length }
fn turn(i: Count) -> (Length, Length, Length) {
    return (60mm * cos(i * 3.75deg), 60mm * sin(i * 3.75deg), 0mm);
}
fn main() {
    process fdm;
    let pts = [(60mm * cos(i * 15deg), 60mm * sin(i * 15deg), 0mm) for i in 0..24];
    let path = closed_point_path(pts, (0, 0, 1));
    let lap = path_length(closed_point_path([turn(i) for i in 0..96], (0, 0, 1)));
    let way = WAY;
    let body = sweep(rect_profile(14mm, 8mm), path);
    let bore = sweep(circle_profile(4.5mm), path);
    let slot = sweep(polygon_profile([(-1.7mm, 0mm), (1.7mm, 0mm), (1.7mm, 6mm), (-1.7mm, 6mm)]), path);
    let bump = on_path(move(box(2mm, 1.5mm, 2mm), -1mm, -2.25mm, -1mm), path, 290mm);
    let track = fuse(cut(body, fuse(bore, slot)), bump);
    let pin = fuse(move(cylinder(4mm, 1mm, datum_z()), 0mm, 0mm, -0.5mm),
                   move(box(2.4mm, 6mm, 1mm), -1.2mm, 0mm, -0.5mm));
    let local = fuse(move(box(10mm, 3mm, 12mm), -5mm, 5mm, -6mm),
                     move(pin, 0mm, 0mm, -3mm), move(pin, 0mm, 0mm, 3mm));
    let carriage = on_path(local, way, LO);
    let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), way, LO);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), way, LO, HI, LO);
    let demo = assembly(track, carriage);
    emit demo;
}
"#;

fn motion(way: &str, lo: &str, hi: &str) -> datum_core::motion_check::MotionReport {
    let d = design(
        &BUMPED_LOOP
            .replace("WAY", way)
            .replace("LO", lo)
            .replace("HI", hi),
    );
    let graph = build_graph(&d);
    datum_core::motion_check::check_motion(&d, &graph, &mut OcctBackend::new())
}

#[test]
fn a_path_swept_over_whole_laps_is_still_checked_between_them() {
    // Value: protects=coordinates a whole number of laps apart (the same pose) never hide the
    // motion between the sweep's samples, on a loop and on an open path that traces one circle
    // again and again; fails_when=a range of exactly 16 laps puts all 17 starting samples on one
    // pose, nothing seems to move, every pair is skipped and the bump in the bore reads PASS
    // (the open path did while the sample spacing asked whether the path is closed); why_new=no
    // sweep ran past one lap; seam=none
    const OPEN: &str = "point_path([turn(i) for i in 0..1729], (0, 0, 1))";
    // The range starts at the build pose, so no sample differs from it either.
    for (way, lo, hi) in [
        ("path", "40mm", "40mm + 16 * path_length(path)"),
        ("path", "40mm", "40mm + path_length(path)"),
        (OPEN, "40mm + lap", "40mm + 17 * lap"),
    ] {
        let report = motion(way, lo, hi);
        assert_eq!(report.status(), Status::Fail, "{hi}: {report:#?}");
        // The pins (3 mm either side of the frame) meet the bump (s 289 .. 291, any lap).
        let at = report.sweeps[0]
            .pairs
            .iter()
            .find(|p| p.status == Status::Fail)
            .and_then(|p| p.at)
            .map(|s| s % (120.0 * std::f64::consts::PI));
        assert!(
            at.is_some_and(|s| (284.0..=296.0).contains(&s)),
            "{hi}: collision at {at:?} of a lap"
        );
    }
}
