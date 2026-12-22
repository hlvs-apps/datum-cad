//! `rail_along` on the kernel: a carriage threaded out past its path's end must be shown out of
//! its guide (not merely clear of it along the way), a run-off is searched for until the
//! carriage is clear of its track, a path swept over whole laps must still be checked
//! between them, and a TRACK that travels over a carriage that holds without it is judged as the
//! same carriage on that track is.
use datum_core::assembly::{build_graph, solve, ClaimKind};
use datum_core::discharge::Status;
use datum_core::retention::ClaimResult;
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

/// The insertion order of `src`'s assembly on the kernel.
fn mounted(src: &str) -> datum_core::insertion::InsertionOrder {
    let d = design(src);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    datum_core::insertion::solve_order(&d, &graph, &solved, &mut OcctBackend::new())
}

#[test]
fn a_carriage_threaded_past_its_path_end_must_have_left_its_guide() {
    // Value: protects=threading out proves the carriage FREE of its guide at the end of the
    // run, not only that the run is clear; fails_when=the run stops a carriage length past the
    // path's end, still inside a guide that runs on past it (closed by a wall further on),
    // and the mounting order claims a threading that cannot be done; why_new=every threading
    // test had the guide end with the path; seam=none
    let order = mounted(&LONG_GUIDE.replace("LEFT", "0mm").replace("RIGHT", "158mm"));
    assert!(
        order.threadings.is_empty() && !order.is_ordered(),
        "{order:#?}"
    );
    // The same guide open at its left end (both walls on the right): the carriage runs on past
    // the path's start through the rest of the guide and out of it there.
    let order = mounted(
        &LONG_GUIDE
            .replace("LEFT", "150mm")
            .replace("RIGHT", "158mm"),
    );
    assert!(
        order.is_ordered() && order.threadings.get(&1).is_some_and(|t| t.entry == 0.0),
        "{order:#?}"
    );
}

#[test]
fn only_a_collision_on_the_path_blocks_its_end_for_good() {
    // Value: protects=a guide that ends in a loading pocket past the path's end (the slot wide
    // enough there to lift the carriage out) is never called impossible to mount: past the end
    // only the straight run on is blocked, which decides nothing; fails_when=a collision on
    // that extra stretch reads as a blocked end and the order as impossible (E0737);
    // why_new=the run past the path's end goes on until it is clear of every part, so it meets
    // walls far from the path; seam=none; no_claim=finding the way out of the pocket
    let pocket = LONG_GUIDE
        .replace(
            "let walls =",
            "let pocket = move(box(20mm, 5mm, 8mm), 138mm, 4.5mm, 0.5mm);\n    let walls =",
        )
        .replace("fuse(bore, slot)", "fuse(bore, slot, pocket)");
    assert_ne!(pocket, LONG_GUIDE, "the pocket was not put in");
    let order = mounted(&pocket.replace("LEFT", "0mm").replace("RIGHT", "158mm"));
    assert!(order.is_indeterminate(), "{order:#?}");
    assert!(
        order.detail.contains("past the path's end") && order.detail.contains("part #0"),
        "{}",
        order.detail
    );
    // Walls the carriage meets while its frame is still on the path (x 2 .. 4 and 56 .. 58 of
    // 0 .. 60) do block both ends.
    let order = mounted(&LONG_GUIDE.replace("LEFT", "52mm").replace("RIGHT", "106mm"));
    assert!(order.has_no_order(), "{order:#?}");
}

#[test]
fn a_separate_part_in_a_carriages_way_never_proves_that_there_is_no_order() {
    // Value: protects=a carriage that only a part of its own keeps in, one that could be mounted
    // after the threading, is not called impossible to mount: an end stop under an arm of the
    // carriage (set once the carriage has run past it), the base with a wall at each end of the
    // track (the track set down on it with the carriage in); fails_when=a collision with any part
    // that is fixed to the track reads as "no order" (E0737); why_new=every wall of the tests was
    // the track's own; seam=none; no_claim=finding those orders
    let open = LONG_GUIDE
        .replace("LEFT", "150mm")
        .replace("RIGHT", "158mm");
    const STOP: &str = r#"
    let host = cut(track, move(box(2.4mm, 2.4mm, 3mm), 4.8mm, 3.8mm, 2mm));
    let stop = fuse(move(box(2mm, 10mm, 5mm), 5mm, -5mm, 4mm), move(box(2mm, 2mm, 2.5mm), 5mm, 4mm, 2.2mm));
    let foot = move(cylinder(1mm, 1mm, datum_z()), 6mm, -4mm, 4mm);
    glue(provide(host.stop, Seat { d: 1mm }, foot), provide(stop.foot, Seat { d: 1mm }, foot));
    let demo = assembly(host, carriage, stop);"#;
    let stopped = |at: &str| {
        let src = open
            .replace("
    let demo = assembly(track, carriage);", STOP)
            .replace(
                "fuse(move(box(12mm, 10mm, 3mm), 24mm,",
                "fuse(move(box(24mm, 4mm, 2mm), 2mm + AT, -2mm, 10mm), move(box(2mm, 4mm, 5mm), 24mm + AT, -2mm, 7mm), move(box(12mm, 10mm, 3mm), 24mm + AT,",
            )
            .replace("26.5mm", "26.5mm + AT")
            .replace("32.5mm", "32.5mm + AT")
            .replace("path, 30mm)", "path, 30mm + AT)")
            .replace("20mm, 40mm", "20mm, 58mm");
        assert_eq!(src.matches("AT").count(), 6, "{src}");
        mounted(&src.replace("AT", at))
    };
    let order = stopped("26mm");
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(order.order, [0, 1, 2]);
    const BASE: &str = r#"
    let end = move(box(2mm, 14mm, 20mm), -3mm, -7mm, -8mm);
    let base = fuse(move(box(90mm, 14mm, 4mm), -15mm, -7mm, -8mm), end, move(end, 64mm, 0mm, 0mm));
    let foot = move(cylinder(1mm, 1mm, datum_z()), 10mm, 0mm, -4mm);
    glue(provide(base.track, Seat { d: 1mm }, foot), provide(track.foot, Seat { d: 1mm }, foot));
    let demo = assembly(base, track, carriage);"#;
    let on_a_base = open
        .replace(
            "fuse(cut(body, fuse(bore, slot)), walls), -50mm",
            "cut(body, fuse(bore, slot)), 0mm",
        )
        .replace("box(160mm,", "box(60mm,")
        .replace(
            "
    let demo = assembly(track, carriage);",
            BASE,
        );
    for (order, hit) in [
        (stopped("0mm"), "`carriage` and `stop` collide"),
        (mounted(&on_a_base), "`base` and `carriage` collide"),
    ] {
        assert!(order.is_indeterminate(), "{order:#?}");
        assert!(
            order.detail.contains(hit) && order.detail.contains("mounted at another step"),
            "{}",
            order.detail
        );
    }
}

#[test]
fn a_carriage_that_also_rests_on_its_track_is_threaded() {
    // Value: protects=a `rest` on the track holds nothing: the sweep alone says whether the
    // carriage comes out past what it rests on; fails_when=it counts as a tie and the machine reads
    // "no order" (E0737), or it excuses a shoulder in the way; why_new=every threaded carriage was
    // joined by `rail_along`s alone; seam=none
    const FOOT: &str = r#"
    let shoe = fuse(carriage, move(box(2mm, 2mm, 1.5mm), 29mm, 3mm, 4mm));
    let sole = move(cylinder(1mm, 1mm, datum_z()), 30mm, 4mm, 4mm);
    rest(provide(host.floor, Seat { d: 1mm }, sole), provide(shoe.sole, Seat { d: 1mm }, sole));
    let demo = assembly(host, shoe);"#;
    let resting = |host: &str| {
        mounted(
            &LONG_GUIDE
                .replace("LEFT", "150mm")
                .replace("RIGHT", "158mm")
                .replace(
                    "
    let demo = assembly(track, carriage);",
                    &format!(
                        "
    let host = {host};{FOOT}"
                    ),
                ),
        )
    };
    let order = resting("fuse(track, move(box(1mm, 1mm, 1mm), 50mm, 6mm, 3.5mm))");
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(order.threadings.keys().collect::<Vec<_>>(), [&1]);
    let order = resting("fuse(track, move(box(1mm, 1mm, 1mm), 10mm, 3.5mm, 3.5mm), move(box(1mm, 1mm, 1mm), 50mm, 3.5mm, 3.5mm))");
    assert!(order.has_no_order(), "{order:#?}");
}

/// [`LONG_GUIDE`] with a T-bolt turned into the groove at x = -30, in the carriage's way out on
/// the left: its head lies across a chamber under the neck and its disc between two arcs, so it
/// comes out only turned a quarter turn (part #2). And a plug sealed in a cell on the track's side, which
/// never comes out (part #3).
fn with_a_bolt_and_a_sealed_plug(left: &str, right: &str) -> String {
    const PARTS: &str = r#"
    let ring = cut(move(cylinder(9mm, 1mm, datum_z()), -30mm, 0mm, 3.9mm),
                   fuse(move(cylinder(6.6mm, 3mm, datum_z()), -30mm, 0mm, 3mm), move(box(12mm, 3.4mm, 3mm), -36mm, -1.7mm, 3mm)));
    let cell = cut(move(box(10mm, 10mm, 8mm), 0mm, 6mm, -4mm), move(box(4.2mm, 4.2mm, 2.2mm), 2.9mm, 8.9mm, -1.1mm));
    let chamber = move(cylinder(8mm, 3mm, datum_z()), -30mm, 0mm, -1.5mm);
    let host = fuse(cut(track, chamber), ring, cell);
    let bolt = fuse(move(cylinder(6mm, 0.6mm, datum_z()), -30mm, 0mm, 4.2mm),
                    move(cylinder(2mm, 4.5mm, datum_z()), -30mm, 0mm, 0mm),
                    move(box(3mm, 7mm, 2mm), -31.5mm, -3.5mm, -1mm));
    let plug = move(box(4mm, 4mm, 2mm), 3mm, 9mm, -1mm);
    let a = move(cylinder(1mm, 1mm, datum_z()), -30mm, 0mm, 4.2mm);
    let b = move(cylinder(1mm, 1mm, datum_z()), 5mm, 11mm, -1mm);
    glue(provide(host.a, Seat { d: 1mm }, a), provide(bolt.a, Seat { d: 1mm }, a));
    glue(provide(host.b, Seat { d: 1mm }, b), provide(plug.b, Seat { d: 1mm }, b));
    let demo = assembly(host, carriage, bolt, plug);"#;
    LONG_GUIDE
        .replace("LEFT", left)
        .replace("RIGHT", right)
        .replace("\n    let demo = assembly(track, carriage);", PARTS)
}

#[test]
fn an_undecided_threading_counts_only_for_the_state_it_was_met_in() {
    // Value: protects=the verdict on the parts left at the end is about those parts: a threading
    // that could not be decided while another part was in its way, and was certified once that
    // one was out, leaves a sealed part trapped for certain (E0737); fails_when=the undecided
    // threading of an earlier state is kept and the end reads INDETERMINATE; why_new=every
    // undecided threading of the tests was met in the last state; seam=none
    // (Its right end is closed by a wall on the path itself, at x = 56.)
    let order = mounted(&with_a_bolt_and_a_sealed_plug("104mm", "106mm"));
    assert!(order.has_no_order(), "{order:#?}");
    assert_eq!(order.blocked, [3], "{}", order.detail);
    assert!(order.detail.contains("are trapped"), "{}", order.detail);
    // With a wall across the left end too the carriage is still undecided at the end: that one
    // does explain the parts left, and the verdict stays INDETERMINATE.
    let order = mounted(&with_a_bolt_and_a_sealed_plug("0mm", "106mm"));
    assert!(order.is_indeterminate(), "{order:#?}");
    assert_eq!(order.blocked, [1, 3], "{}", order.detail);
    assert!(
        order.detail.contains("the carriage #1") && order.detail.contains("part #0"),
        "{}",
        order.detail
    );
}

/// Every retention claim's direction (whether it points along +X), status and detail on the
/// kernel.
fn claims(src: &str) -> Vec<(bool, Status, String)> {
    let d = design(src);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let loose = datum_core::assembly::loose_parts(&d, &graph, &solved);
    datum_core::retention::prove_retention(&d, &graph, &solved, &loose, &mut OcctBackend::new())
        .results
        .into_iter()
        .map(|r| (r.claim.axis[0] > 0.0, r.status, r.detail))
        .collect()
}

#[test]
fn a_stop_the_guide_carries_the_carriage_to_past_its_path_is_no_run_off() {
    // Value: protects=a carriage is only said to run off (E0366) once it is clear of its track:
    // a guide that carries on past the path to a wall further out holds it, which is not proven
    // but no failure either; fails_when=the search ends a carriage length past the path's end;
    // why_new=every run-off test had the guide or the stop end with the path; seam=none;
    // no_claim=that the stop past the path's end retains it (INDETERMINATE by design)
    let walled = claims(&LONG_GUIDE.replace("LEFT", "0mm").replace("RIGHT", "158mm"));
    assert_eq!(walled.len(), 2, "{walled:#?}");
    for (_, status, detail) in &walled {
        assert_eq!(*status, Status::Indeterminate, "{detail}");
        assert!(
            detail.contains("after its frame has left the path"),
            "{detail}"
        );
    }
    // Open at its left end: that way it does run off, the other way it meets the wall.
    let open = claims(
        &LONG_GUIDE
            .replace("LEFT", "150mm")
            .replace("RIGHT", "158mm"),
    );
    for (right, status, detail) in &open {
        let want = if *right {
            Status::Indeterminate
        } else {
            Status::Fail
        };
        assert_eq!(*status, want, "{detail}");
    }
}

/// [`LONG_GUIDE`] with a square board nested in a pocket on top of `HOST` (`track` or
/// `carriage`: 1 mm deep at `X`, `Z` its top) under a lid glued to that part: the lid keeps
/// the board from lifting out, only the pocket's own part keeps it from spinning. `ORDER` the
/// assembly's parts, the first one the ground.
fn with_a_board(walls: (&str, &str), host: &str, (x, z): (&str, &str), order: &str) -> String {
    const BOARD: &str = r#"
    let host = cut(HOST, move(box(8mm, 8mm, 3mm), X - 4mm, -4mm, Z - 1mm));
    let board = move(box(7.8mm, 7.8mm, 1mm), X - 3.9mm, -3.9mm, Z - 1mm);
    let floor = move(cylinder(1mm, 1mm, datum_z()), X, 0mm, Z - 1mm);
    nest(provide(host.pocket, Seat { d: 4mm }, floor), provide(board.seat, Seat { d: 4mm }, floor));
    let lid = move(box(10mm, 10mm, 2mm), X - 5mm, -5mm, Z);
    let top = move(cylinder(1mm, 1mm, datum_z()), X, 0mm, Z);
    glue(provide(host.top, Seat { d: 4mm }, top), provide(lid.foot, Seat { d: 4mm }, top));
    let demo = assembly(ORDER);"#;
    LONG_GUIDE
        .replace("LEFT", walls.0)
        .replace("RIGHT", walls.1)
        .replace(
            "\n    let demo = assembly(track, carriage);",
            &BOARD
                .replace("HOST", host)
                .replace("X", x)
                .replace("Z", z)
                .replace("ORDER", order),
        )
}

#[test]
fn a_part_held_by_an_unproven_part_is_unproven_not_loose() {
    // Value: protects=a part whose only blocker has an unproven claim of its own is
    // INDETERMINATE with it, never loose (E0366) and never retained; fails_when=a blocker that
    // is not proven retained counts as no blocker at all; why_new=every nested part of the
    // tests hung on a part that is held or loose for certain; seam=none; no_claim=that the
    // blocker's own claim is unprovable
    // The verdicts on the nested board (part #2) and on the part that carries it (part #1).
    let spin = |src: &str| {
        let d = design(src);
        let graph = build_graph(&d);
        let solved = solve(&d, &graph);
        let mut loose = datum_core::assembly::loose_parts(&d, &graph, &solved);
        let report = datum_core::retention::prove_retention(
            &d,
            &graph,
            &solved,
            &loose,
            &mut OcctBackend::new(),
        );
        datum_core::retention::apply_retention(&mut loose, &report);
        // The worst status of a part's claims of one kind, with that claim's detail.
        let of = |m: usize, kind: ClaimKind| {
            let rank = |s: Status| match s {
                Status::Pass => 0,
                Status::Indeterminate => 1,
                Status::Fail => 2,
            };
            let r = report
                .results
                .iter()
                .filter(|r| r.member == m && r.claim.kind == kind)
                .max_by_key(|r| rank(r.status))
                .unwrap_or_else(|| panic!("no {kind:?} claim of #{m}: {report:#?}"));
            (r.status, r.detail.clone())
        };
        // The lid closed over the board holds it down, whatever becomes of the part under it.
        assert_eq!(of(2, ClaimKind::Lift).0, Status::Pass, "{report:#?}");
        (of(1, ClaimKind::Travel), of(2, ClaimKind::Spin), loose)
    };
    // The track travels over a carriage fixed to the ground and carries the board. The board
    // is proven exactly when the track is.
    let over = |walls| {
        with_a_board(
            walls,
            "track",
            ("-40mm", "4mm"),
            "carriage, host, board, lid",
        )
    };
    // Stopped on its path both ways (walls at x = 2 .. 4 and 56 .. 58 of 0 .. 60).
    let (travel, (status, detail), loose) = spin(&over(("52mm", "106mm")));
    assert_eq!(travel.0, Status::Pass, "{travel:?}");
    assert_eq!(status, Status::Pass, "{detail}; {travel:?}");
    assert!(!loose.has_definite_loose(), "{loose:#?}");
    // Stopped only past the path's end: never proven, on whichever side the claim is made.
    let (travel, (status, detail), loose) = spin(&over(("0mm", "158mm")));
    assert_eq!(travel.0, Status::Indeterminate, "{travel:?}");
    assert_eq!(status, Status::Indeterminate, "{detail}");
    assert!(!loose.has_definite_loose(), "{loose:#?}");
    // Nor is a carriage stopped only there, and what it carries.
    let carried = |walls| {
        with_a_board(
            walls,
            "carriage",
            ("30mm", "8mm"),
            "track, host, board, lid",
        )
    };
    let (travel, (status, detail), loose) = spin(&carried(("0mm", "158mm")));
    assert_eq!(travel.0, Status::Indeterminate, "{travel:?}");
    assert_eq!(status, Status::Indeterminate, "{detail}");
    assert!(
        detail.contains("part #1") && detail.contains("own retention is not proven"),
        "{detail}"
    );
    assert!(!loose.has_definite_loose(), "{loose:#?}");
    // One that does run off its path (open at the left end) holds nothing.
    let (travel, (status, detail), loose) = spin(&carried(("150mm", "158mm")));
    assert_eq!(travel.0, Status::Fail, "{travel:?}");
    assert_eq!(status, Status::Fail, "{detail}");
    assert!(loose.has_definite_loose(), "{loose:#?}");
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

#[test]
fn a_loop_is_shown_captured_round_a_lap_however_far_back_its_range_starts() {
    // Value: protects=the capture over a whole lap is read at stations a lap apart in all;
    // fails_when=they are laid from the range's start in home-relative coordinates, where a
    // start 1e20 mm back leaves no digits for a lap: every station is one pose and a guide with
    // an opening in it (5 mm of its roof at s = 200 mm) reads captured over the whole loop;
    // why_new=no range reached further back than a lap; seam=none; no_claim=an opening between
    // two stations
    let open = BUMPED_LOOP
        .replace(
            "let track = fuse(cut(body, fuse(bore, slot)), bump);",
            "let gap = on_path(move(box(5mm, 6mm, 30mm), -2.5mm, -0.5mm, -15mm), path, 200mm);\n    \
             let track = cut(body, fuse(bore, slot, gap));",
        )
        .replace("WAY", "path")
        .replace("LO, HI, LO", "FROM, 60mm, 40mm")
        .replace("LO", "40mm");
    assert!(open.contains("gap") && open.contains("FROM"), "{open}");
    for from in ["40mm", "-100000000000000000000mm"] {
        let got = claims(&open.replace("FROM", from));
        assert_eq!(got.len(), 2, "{got:#?}");
        for (_, status, detail) in &got {
            assert_eq!(*status, Status::Indeterminate, "{from}: {detail}");
            assert!(detail.contains("is not shown at s = "), "{from}: {detail}");
        }
    }
}

/// Every retention claim's verdict on the kernel, and the errors they give.
fn results(src: &str) -> (Vec<ClaimResult>, Vec<datum_core::Diagnostic>) {
    let d = design(src);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let loose = datum_core::assembly::loose_parts(&d, &graph, &solved);
    let report = datum_core::retention::prove_retention(
        &d,
        &graph,
        &solved,
        &loose,
        &mut OcctBackend::new(),
    );
    let errors = datum_core::retention::retention_diagnostics(&d, &report);
    (report.results, errors)
}

/// The run-off verdicts of member `m`, by the end of the path the CARRIAGE runs to: its start,
/// its end. `track`: `m` is the track, which travels the other way than its carriage.
fn ends(results: &[ClaimResult], m: usize, track: bool) -> [(Status, String); 2] {
    [false, true].map(|to_end| {
        let mut found = results.iter().filter(|r| {
            r.member == m
                && r.claim.kind == ClaimKind::Travel
                && ((r.claim.axis[0] > 0.0) != track) == to_end
        });
        let r = found.next().unwrap_or_else(|| panic!("{results:#?}"));
        assert!(found.next().is_none(), "{results:#?}");
        (r.status, r.detail.clone())
    })
}

/// `src` (a track #0, a carriage #1) with the CARRIAGE as the ground and the track over it.
fn over_the_carriage(src: &str) -> String {
    let out = src.replace("assembly(track, carriage)", "assembly(carriage, track)");
    assert_ne!(out, src, "the ground was not swapped");
    out
}

#[test]
fn a_track_over_a_fixed_carriage_is_judged_as_the_carriage_on_it_is() {
    // Value: protects=the run-off proof is about the two bodies' relative motion: a track that
    // travels over a fixed carriage gets the verdicts the same carriage gets on the same track
    // standing still, each end of the path from the track's opposite direction; fails_when=the
    // track's side is not driven, the capture is read with the carriage where it stands at every
    // station (a pass without proof), one end is proven twice and the open one not at all, or a
    // stop past the path's end or a guide open sideways reads retained; why_new=only the
    // carriage's side was ever driven; seam=none; no_claim=curved paths (the CLI test's S)
    use Status::{Fail, Indeterminate, Pass};
    let walls = |l: &str, r: &str| LONG_GUIDE.replace("LEFT", l).replace("RIGHT", r);
    // (Walls at x = 2 .. 4 and 56 .. 58 of the path's 0 .. 60 stop it on the path; one at
    // x = -50 .. -48 or 108 .. 110 only past its end.)
    let held = walls("52mm", "106mm");
    let open_sideways = held.replace(
        "move(box(162mm, 3.4mm, 5mm), -1mm, 5.3mm, 4mm)",
        "move(box(162mm, 5mm, 5mm), -1mm, 4.5mm, 4mm)",
    );
    assert_ne!(open_sideways, held, "the neck was not widened");
    for (what, src, want) in [
        ("stopped at both ends", held, [Pass, Pass]),
        (
            "open at the path's end",
            walls("50mm", "52mm"),
            [Pass, Fail],
        ),
        (
            "open at the path's start",
            walls("106mm", "108mm"),
            [Fail, Pass],
        ),
        (
            "stopped past the path's ends",
            walls("0mm", "158mm"),
            [Indeterminate; 2],
        ),
        (
            "a neck as wide as the pins",
            open_sideways,
            [Indeterminate; 2],
        ),
    ] {
        let carriage = ends(&results(&src).0, 1, false);
        let (got, errors) = results(&over_the_carriage(&src));
        let track = ends(&got, 1, true);
        for (k, want) in want.into_iter().enumerate() {
            assert_eq!(carriage[k].0, want, "{what}: the carriage: {carriage:#?}");
            assert_eq!(track[k].0, want, "{what}: the track: {track:#?}");
        }
        // An open end is an E0366 of its own, that end alone.
        let open = want.into_iter().filter(|&s| s == Fail).count();
        assert_eq!(errors.len(), open, "{what}: {errors:#?}");
        for e in &errors {
            assert!(
                e.code.as_deref() == Some("E0366")
                    && e.message.contains("running off its carriage"),
                "{what}: {e:#?}"
            );
        }
    }
}

/// [`LONG_GUIDE`]'s carriage glued by an arm to a base (part #0, the carriage #2): a plate under
/// the track (#1) with a post across the track's way 15 mm past its right end.
const OVER_A_BASE: &str = r#"
    let base = fuse(move(box(260mm, 40mm, 3mm), -100mm, -20mm, -9mm), move(box(3mm, 6mm, 9mm), 125mm, -3mm, -9mm));
    let arm = fuse(carriage, move(box(8mm, 13mm, 2mm), 26mm, 0mm, 6mm), move(box(8mm, 4mm, 14mm), 26mm, 9mm, -6mm));
    let foot = move(cylinder(1mm, 1mm, datum_z()), 30mm, 11mm, -6mm);
    glue(provide(base.top, Seat { d: 1mm }, foot), provide(arm.foot, Seat { d: 1mm }, foot));
"#;

/// [`LONG_GUIDE`] with its walls at `left` and `right`, over [`OVER_A_BASE`]'s base.
fn over_a_base(left: &str, right: &str) -> String {
    LONG_GUIDE
        .replace("LEFT", left)
        .replace("RIGHT", right)
        .replace(
            "    let frame =",
            &format!("{}    let frame =", &OVER_A_BASE[1..]),
        )
        .replace("carriage.rail", "arm.rail")
        .replace("assembly(track, carriage)", "assembly(base, track, arm)")
}

#[test]
fn a_track_is_stopped_by_what_its_carriage_is_fixed_to() {
    // Value: protects=a travelling track's stop is a contact with its carriage's whole rigid
    // body, the base it is fixed to included, and the part named is on that side; fails_when=only
    // the carriage's own part is searched (the wall behind it is named, at s = 10 mm) or the hit
    // is named on the track's side; why_new=a carriage's stops were always on its track;
    // seam=none
    // Toward +X the track (its carriage to the path's start) meets the post after 15 mm; the
    // other way nothing is in its way.
    let got = ends(&results(&over_a_base("52mm", "50mm")).0, 1, true);
    assert_eq!(got[0].0, Status::Pass, "{got:#?}");
    let s: Option<f64> = got[0]
        .1
        .strip_prefix("stopped by part #0 where its carriage, part #2, is at s = ")
        .and_then(|t| t.split("mm").next()?.parse().ok());
    assert!(
        s.is_some_and(|s| (14.5..=15.0).contains(&s)),
        "{s:?}: {got:#?}"
    );
    assert_eq!(got[1].0, Status::Fail, "{got:#?}");
}

/// [`LONG_GUIDE`]'s track (#1, its walls at `left` and `right`: 63 and 115 mm put them at
/// x = 13 and 65) on TWO of its carriages (#2 at
/// s = 30 mm, #3 at 50 mm), both glued to a bar (#0) above them: the track moves, and each
/// carriage owes the proof (the track holds without either). `opening`: the guide has no roof
/// over its bore from x = 34 to 43, where both pins of #2 are at the end of its range.
fn over_two_shoes((left, right): (&str, &str), opening: bool) -> String {
    const SHOES: &str = r#"
    let other = move(carriage, 20mm, 0mm, 0mm);
    let bar = move(box(28mm, 6mm, 3mm), 26mm, -3mm, 8mm);
    let one = move(cylinder(1mm, 1mm, datum_z()), 30mm, 0mm, 8mm);
    let two = move(cylinder(1mm, 1mm, datum_z()), 50mm, 0mm, 8mm);
    glue(provide(bar.one, Seat { d: 1mm }, one), provide(carriage.top, Seat { d: 1mm }, one));
    glue(provide(bar.two, Seat { d: 1mm }, two), provide(other.top, Seat { d: 1mm }, two));
    let second = on_path(cylinder(1mm, 1mm, datum_z()), path, 50mm);
    rail_along(track, provide(other.rail, Seat { d: 4mm }, second), path, 42mm, 58mm);
"#;
    let roof = if opening {
        "fuse(bore, slot, move(box(9mm, 10mm, 6mm), 84mm, 2mm, 4mm))"
    } else {
        "fuse(bore, slot)"
    };
    LONG_GUIDE
        .replace("LEFT", left)
        .replace("RIGHT", right)
        .replace("fuse(bore, slot)", roof)
        .replace("path, 20mm, 40mm)", "path, 22mm, 38mm)")
        .replace(
            "    let frame =",
            &format!("{}    let frame =", &SHOES[1..]),
        )
        .replace(
            "assembly(track, carriage)",
            "assembly(bar, track, carriage, other)",
        )
}

#[test]
fn a_carriage_is_captured_where_it_travels_when_the_solver_moves_its_track() {
    // Value: protects=a carriage that stands still in the world while its track moves is still
    // measured at every station of its travel; fails_when=the stations are read off its world
    // placement: each is then the modeled pose, and a guide open at the end of the range reads
    // retained; why_new=every carriage that made its own claim moved in the world; seam=none
    const STOPPED: (&str, &str) = ("63mm", "115mm");
    let got = results(&over_two_shoes(STOPPED, false)).0;
    for m in [2, 3] {
        for (status, detail) in ends(&got, m, false) {
            assert_eq!(status, Status::Pass, "#{m}: {detail}");
        }
    }
    for (status, detail) in ends(&results(&over_two_shoes(STOPPED, true)).0, 2, false) {
        assert_eq!(status, Status::Indeterminate, "{detail}");
        assert!(detail.contains("is not shown at s = 38.0000mm"), "{detail}");
    }
}

// A track that turns a quarter turn to the left (straight 30 mm at each end) with a wall across
// its start, its carriage drawn at s = 15 mm and posed 15 mm before the path's end.
const ELBOW: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let path = segment_path((0mm, 0mm, 0mm), 0deg, [path_line(30mm), path_turn(40mm, 90deg), path_line(30mm)]);
    let len = path_length(path);
    let body = sweep(rect_profile(14mm, 8mm), path);
    let bore = sweep(circle_profile(4.5mm), path);
    let slot = sweep(polygon_profile([(-1.7mm, 0mm), (1.7mm, 0mm), (1.7mm, 6mm), (-1.7mm, 6mm)]), path);
    let wall = on_path(move(box(14mm, 14mm, 2mm), -7mm, -4mm, -1mm), path, 3mm);
    let track = fuse(cut(body, fuse(bore, slot)), wall);
    let pin = fuse(move(cylinder(4mm, 1mm, datum_z()), 0mm, 0mm, -0.5mm),
                   move(box(2.4mm, 6mm, 1mm), -1.2mm, 0mm, -0.5mm));
    let local = fuse(move(box(10mm, 3mm, 10mm), -5mm, 5mm, -5mm),
                     move(pin, 0mm, 0mm, -3mm), move(pin, 0mm, 0mm, 3mm));
    let carriage = on_path(local, path, 15mm);
    let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), path, 15mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 10mm, len - 10mm, len - 15mm);
    let demo = assembly(carriage, track);
    emit demo;
}
"#;

#[test]
fn each_end_of_a_turning_track_is_claimed_once_whatever_its_pose() {
    // Value: protects=the two claims of a track over a fixed carriage are the two ends of its
    // path, told apart by the tangent where the carriage is; fails_when=they are read off the
    // track's own frame at the modeled pose, here a quarter turn from the way it moves: both
    // read as one end and the open one passes unseen; why_new=every other track is straight or
    // stands at its modeled pose; seam=none
    let got = ends(&results(ELBOW).0, 1, true);
    assert_eq!(got[0].0, Status::Pass, "{got:#?}");
    assert_eq!(got[1].0, Status::Fail, "{got:#?}");
}

/// [`LONG_GUIDE`]'s carriage (#1) with a second pair of pins up out of its top, and a second
/// track (#2) upside down on those, a wall across it at x = 2 and at x = 56 (stopped on its own
/// path at both ends). `LEFT` / `RIGHT` the walls of the first track (#0), beside those.
fn a_track_on_a_carriage(left: &str, right: &str) -> String {
    const UPPER: &str = r#"
    let up = point_path([(0mm,0mm,13mm),(60mm,0mm,13mm)],(0,0,-1));
    let stops = fuse(move(box(2mm, 6mm, 8mm), 52mm, 0mm, 4mm), move(box(2mm, 6mm, 8mm), 106mm, 0mm, 4mm));
    let upper = move(rotate(move(fuse(cut(body, fuse(bore, slot)), stops), -50mm, -7mm, -4mm), 1, 0, 0, 180deg), 0mm, 0mm, 13mm);
    let pins = fuse(move(pin, 26.5mm, 0mm, 0mm), move(pin, 32.5mm, 0mm, 0mm));
    let both = fuse(carriage, move(rotate(pins, 1, 0, 0, 180deg), 0mm, 0mm, 13mm));
    let top = on_path(cylinder(1mm, 1mm, datum_z()), up, 30mm);
    rail_along(upper, provide(both.top, Seat { d: 4mm }, top), up, 20mm, 40mm);
"#;
    LONG_GUIDE
        .replace("LEFT", left)
        .replace("RIGHT", right)
        .replace("box(2mm, 14mm, 16mm)", "box(2mm, 6mm, 12mm)")
        .replace(
            "    let frame =",
            &format!("{}    let frame =", &UPPER[1..]),
        )
        .replace("carriage.rail", "both.rail")
        .replace("assembly(track, carriage)", "assembly(track, both, upper)")
}

#[test]
fn a_track_is_retained_only_as_well_as_the_carriage_it_hangs_on() {
    // Value: protects=a track stopped and captured on its carriage is retained only where that
    // carriage is; fails_when=a carriage whose own run-off is INDETERMINATE lends the track a
    // pass, or one that runs off gives the track an E0366 of its own; why_new=every carriage
    // under a track was the ground; seam=none
    let got = results(&a_track_on_a_carriage("52mm", "106mm")).0;
    for (status, detail) in ends(&got, 1, false).iter().chain(&ends(&got, 2, true)) {
        assert_eq!(*status, Status::Pass, "{detail}");
    }
    // The first carriage is stopped only past its path's ends; then not at all at one of them.
    use Status::{Fail, Indeterminate, Pass};
    for (l, r, want) in [
        ("0mm", "158mm", [Indeterminate; 2]),
        ("50mm", "52mm", [Pass, Fail]),
    ] {
        let (got, errors) = results(&a_track_on_a_carriage(l, r));
        assert_eq!(ends(&got, 1, false).map(|e| e.0), want, "{got:#?}");
        for (status, detail) in ends(&got, 2, true) {
            assert_eq!(status, Indeterminate, "{detail}");
            assert!(
                detail.contains("stopped by its carriage, part #1,")
                    && detail.contains("part #1 there is not proven held"),
                "{detail}"
            );
        }
        let failed = want.into_iter().filter(|&s| s == Fail).count();
        assert_eq!(errors.len(), failed, "{errors:#?}");
    }
}

#[test]
fn a_track_threads_over_its_fixed_carriage() {
    // Value: protects=a track captured on a carriage it hangs on alone is mounted along its path,
    // from the end its carriage comes out of, and blocked where the carriage's own run is;
    // fails_when=only carriages are ever threaded (a false E0737) or the end is the wrong one;
    // why_new=as the verdicts'; seam=none
    let track = |l: &str, r: &str| {
        mounted(&over_the_carriage(
            &LONG_GUIDE.replace("LEFT", l).replace("RIGHT", r),
        ))
    };
    // Open at the path's start, and a turning track open at its end (a wall across its start):
    // the carriage's arc lengths in it, whichever side goes in.
    let elbow = design(ELBOW).path_rails[0].length();
    for (order, entry, seat) in [
        (track("150mm", "158mm"), 0.0, 30.0),
        (mounted(ELBOW), elbow, elbow - 15.0),
    ] {
        let t = order.threadings.get(&1);
        assert!(
            order.is_ordered()
                && t.is_some_and(|t| t.track == 1
                    && t.entry == entry
                    && (t.seat - seat).abs() < 1e-9),
            "{order:#?}"
        );
    }
    let order = track("52mm", "106mm");
    assert!(order.has_no_order(), "{order:#?}");
    let order = track("0mm", "158mm");
    assert!(order.is_indeterminate(), "{order:#?}");
    assert!(order.detail.contains("the track #1"), "{}", order.detail);
}

#[test]
fn a_part_whose_holder_is_out_stays_where_it_is_while_a_carriage_is_threaded() {
    // Value: protects=what is still in while a carriage is threaded out stands where it is, even
    // when the part that would hold it to the carriage is out already; fails_when=the solver
    // carries it along with the carriage, which then never comes clear of it (INDETERMINATE);
    // why_new=no test took a joining part out before the carriage; seam=none
    // (A key in a pocket of the track under the carriage's block, held to it by a clip on top.)
    const KEY: &str = r#"
    let host = cut(track, move(box(4mm, 3mm, 3mm), 28mm, 3mm, 1mm));
    let key = move(box(3.8mm, 2.8mm, 3.4mm), 28.1mm, 3.1mm, 1.1mm);
    let clip = move(box(4mm, 4mm, 2mm), 28mm, -2mm, 8mm);
    let foot = move(cylinder(1mm, 1mm, datum_z()), 30mm, 0mm, 8mm);
    let tip = move(cylinder(1mm, 1mm, datum_z()), 30mm, 4.5mm, 4.5mm);
    glue(provide(carriage.top, Seat { d: 1mm }, foot), provide(clip.foot, Seat { d: 1mm }, foot));
    glue(provide(clip.tip, Seat { d: 1mm }, tip), provide(key.tip, Seat { d: 1mm }, tip));
    let demo = assembly(host, carriage, clip, key);"#;
    let order = mounted(
        &LONG_GUIDE
            .replace("LEFT", "150mm")
            .replace("RIGHT", "158mm")
            .replace("\n    let demo = assembly(track, carriage);", KEY),
    );
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(order.order, [0, 3, 1, 2], "{order:#?}");
    assert!(order.threadings.contains_key(&1), "{order:#?}");
}

// A block on a guide line with a fine ripple (768 mm of 2 mm waves whose heading swings
// `SWING` either way) with an arm of `ARM` straight ahead: every wave swings the arm's tip to the
// side and back. A post on the track beside the line (x 400 .. 410), its inner face at `y = POST`.
const RIPPLED: &str = r#"
struct Seat { d: Length }
fn at(i: Count) -> (Length, Length, Length) {
    return (0.25mm * i, 2mm * tan(SWING) / 6.283185307 * cos(i * 45deg), 0mm);
}
fn main() {
    process fdm;
    let path = point_path([at(i) for i in 0..3073], (0, 0, 1));
    let track = fuse(move(box(768mm, 10mm, 5mm), 0mm, -5mm, -30mm), move(box(10mm, 34mm, 5mm), 400mm, -1mm, -30mm),
                     move(box(10mm, 5mm, 40mm), 400mm, POST, -30mm));
    let local = fuse(move(box(4mm, 4mm, 4mm), -2mm, -2mm, -2mm), move(box(4mm, 4mm, ARM), -2mm, -2mm, 0mm));
    let carriage = on_path(local, path, 0mm);
    let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), path, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 0mm, path_length(path));
    let demo = assembly(track, carriage);
    emit demo;
}
"#;

#[test]
fn a_ripple_in_step_with_the_sweeps_samples_is_still_seen() {
    // Value: protects=what a carriage does BETWEEN two samples is bounded by how its path runs
    // there, so a path whose waves fall in step with the samples (each one, and each midpoint, at
    // a heading of 0) never hides a collision inside its range; fails_when=an interval's travel
    // is read off the poses at its ends and middle alone: the arm that swings 19 mm to the side
    // in every wave seems to run straight, clear of the post it goes through, and reads PASS;
    // why_new=every path of the tests bent slowly against its samples; seam=none
    let swept = |swing: &str, arm: &str, post: &str| {
        let d = design(
            &RIPPLED
                .replace("SWING", swing)
                .replace("ARM", arm)
                .replace("POST", post),
        );
        let graph = build_graph(&d);
        datum_core::motion_check::check_motion(&d, &graph, &mut OcctBackend::new())
    };
    // One wave between two samples, then two of them.
    for (swing, arm) in [("11.1deg", 100.0), ("5.55deg", 200.0)] {
        let report = swept(swing, &format!("{arm}mm"), "8mm");
        assert_eq!(report.status(), Status::Fail, "{swing}: {report:#?}");
        // (Somewhere the arm is beside the post, 6 mm to its side: 31 or 62 mm out on it.)
        let at = report.sweeps[0].pairs[0].at;
        assert!(
            at.is_some_and(|s| (400.0 - arm..=410.0 - 0.3 * arm).contains(&s)),
            "{swing}: {at:?}"
        );
    }
    // The same post out of the arm's reach is certified clear, not left undecided.
    let report = swept("11.1deg", "100mm", "26mm");
    assert_eq!(report.status(), Status::Pass, "{report:#?}");
}

#[test]
fn a_link_a_rippled_path_swings_is_not_certified_on_samples_in_step_with_it() {
    // Value: protects=a part the carriage only tows (a link from its arm's tip to a slide), whose
    // motion no path bounds, is never certified clear on samples that all see it straight;
    // fails_when=the samples along a rippled path are taken to show what hangs on it through a
    // loop: the link swings 19 mm to the side in every wave, through a post it reads clear of;
    // why_new=every loop of the tests hung on a path that bends slowly; seam=none;
    // no_claim=finding the collision (INDETERMINATE will do)
    // (The link and the post's arm over it are 10 mm above the carriage.)
    let src = RIPPLED
        .replace("SWING", "11.1deg")
        .replace("ARM", "100mm")
        .replace("POST, -30mm))", "26mm, -30mm), move(box(10mm, 23mm, 5mm), 400mm, 8mm, 11mm))")
        .replace("box(10mm, 5mm, 40mm)", "box(10mm, 5mm, 46mm)")
        .replace(
            "    let demo = assembly(track, carriage);",
            r#"    let link = move(box(58mm, 4mm, 2mm), 94mm, -2mm, 12mm);
    let slider = move(box(6mm, 6mm, 4mm), 145mm, -3mm, -2mm);
    let tip = move(cylinder(1mm, 1mm, datum_z()), 98mm, 0mm, 12mm);
    let end = move(cylinder(1mm, 1mm, datum_z()), 148mm, 0mm, 12mm);
    pivot(provide(carriage.tip, Seat { d: 1mm }, tip), provide(link.tip, Seat { d: 1.2mm }, tip));
    pivot(provide(slider.end, Seat { d: 1mm }, end), provide(link.end, Seat { d: 1.2mm }, end));
    let way = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 148mm, 0mm, 0mm);
    slide(provide(track.way, Seat { d: 1mm }, way), provide(slider.way, Seat { d: 1.2mm }, way), -5mm, 800mm);
    let demo = assembly(track, carriage, link, slider);"#,
        );
    assert!(src.contains("23mm, 5mm"), "the post has no arm: {src}");
    let d = design(&src);
    let graph = build_graph(&d);
    let report = datum_core::motion_check::check_motion(&d, &graph, &mut OcctBackend::new());
    let sweep = &report.sweeps[0];
    assert!(
        sweep.unsolved.is_empty() && sweep.out_of_range.is_empty(),
        "{sweep:#?}"
    );
    let past_the_post = sweep
        .pairs
        .iter()
        .find(|p| (p.a, p.b) == (0, 2))
        .unwrap_or_else(|| panic!("{sweep:#?}"));
    assert_ne!(past_the_post.status, Status::Pass, "{past_the_post:#?}");
    // The carriage itself is bounded by its path: that pair is certified.
    assert!(
        sweep
            .pairs
            .iter()
            .any(|p| (p.a, p.b) == (0, 1) && p.status == Status::Pass && p.certified),
        "{sweep:#?}"
    );
}

/// [`a_track_on_a_carriage`], the first track (#0, a wall at `left`, one at x = 56) all below the
/// upper one (#2), which ends at x = 100 and is open at its left end: it could leave its
/// carriage (#1) toward +X. A bracket (#3) glues the upper track to the first one; 2 mm past the upper track's
/// right end stands a bolt (#5) that comes out of its housing (#4, on a ledge of the first track,
/// which closes it in) only toward the upper track.
fn under_a_bracket(left: &str) -> String {
    const HELD: &str = r#"
    let bracket = move(box(20mm, 4mm, 21mm), -45mm, 7mm, -4mm);
    let low = move(rotate(cylinder(1mm, 1mm, datum_z()), 1, 0, 0, -90deg), -35mm, 7mm, 0mm);
    let high = move(rotate(cylinder(1mm, 1mm, datum_z()), 1, 0, 0, -90deg), -35mm, 7mm, 13mm);
    glue(provide(track.low, Seat { d: 1mm }, low), provide(bracket.low, Seat { d: 1mm }, low));
    glue(provide(upper.high, Seat { d: 1mm }, high), provide(bracket.high, Seat { d: 1mm }, high));
    let housing = cut(move(box(30mm, 14mm, 26mm), 110mm, -7mm, -4mm), move(box(17mm, 8.4mm, 6.4mm), 109mm, -4.2mm, 9.8mm));
    let bolt = move(box(21mm, 8mm, 6mm), 102mm, -4mm, 10mm);
    let foot = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 110mm, 0mm, 0mm);
    let floor = move(cylinder(1mm, 1mm, datum_z()), 115mm, 0mm, 9.9mm);
    glue(provide(track.end, Seat { d: 1mm }, foot), provide(housing.foot, Seat { d: 1mm }, foot));
    glue(provide(housing.floor, Seat { d: 1mm }, floor), provide(bolt.floor, Seat { d: 1mm }, floor));
"#;
    const LEDGE: &str = "106mm, 0mm, 0mm), move(box(9mm, 14mm, 5mm), 150mm, 0mm, -4mm), \
        move(box(44mm, 14mm, 3.5mm), 150mm, 0mm, -4mm), move(box(3.5mm, 14mm, 12mm), 190.5mm, 0mm, -4mm));";
    let src = a_track_on_a_carriage(left, "106mm")
        .replace("106mm, 0mm, 0mm));", LEDGE)
        .replace("box(2mm, 6mm, 12mm)", "box(2mm, 6mm, 8mm)")
        .replace(
            "fuse(move(box(2mm, 6mm, 8mm), 52mm, 0mm, 4mm), move(box(2mm, 6mm, 8mm), 106mm, 0mm, 4mm))",
            "move(box(2mm, 6mm, 6mm), 106mm, 0mm, 4mm)",
        )
        .replace(
            "fuse(cut(body, fuse(bore, slot)), stops)",
            "cut(fuse(cut(body, fuse(bore, slot)), stops), move(box(20mm, 20mm, 20mm), 150mm, -1mm, -1mm))",
        );
    assert!(
        src.contains("let stops = move(box(2mm, 6mm, 6mm)"),
        "the upper track was not opened"
    );
    assert!(
        src.contains("150mm, -1mm, -1mm") && src.contains(LEDGE),
        "the upper track was not cut short, or the first one has no ledge"
    );
    src.replace(
        "    let demo = assembly(track, both, upper);",
        &format!(
            "{}    let demo = assembly(track, both, upper, bracket, housing, bolt);",
            &HELD[1..]
        ),
    )
}

#[test]
fn only_the_part_that_leaves_moves_even_where_a_part_already_out_closed_a_loop() {
    // Value: protects=while a part is threaded every other one still in stands where it is,
    // whichever side of its path a loop of the design's connectors would move; fails_when=the
    // run is posed with the connectors of a part that is out already: the bracket keeps the
    // upper track on the base and it is the carriage that moves, with the base, the housing and
    // the bolt beside the track, so the track's way through the bolt is never measured and an
    // impossible step is printed as the mounting order; why_new=no part out before a threading
    // closed a loop; seam=none
    // Both guides open at their left end: the carriage comes out of the two at once, never the
    // upper track over it, which would run into the bolt.
    let order = mounted(&under_a_bracket("104mm"));
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(
        order.threadings.keys().copied().collect::<Vec<_>>(),
        [1],
        "{order:#?}"
    );
    // The first one walled at both ends on the path: neither comes out, for certain.
    let order = mounted(&under_a_bracket("52mm"));
    assert!(order.has_no_order(), "{order:#?}");
}

// A guide bent on one arc (r 40 mm, a quarter turn), a wall across its start, over ONE part
// with two pins in it, at s = 26 and 48 mm of its 62.8 mm: two `rail_along`s, the one of the pin
// that comes out of the open end FIRST written first.
const BENT_OVER_TWO: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let path = segment_path((0mm, 0mm, 0mm), 0deg, [path_turn(40mm, 90deg)]);
    let body = sweep(rect_profile(14mm, 8mm), path);
    let bore = sweep(circle_profile(4.5mm), path);
    let slot = sweep(polygon_profile([(-1.7mm, 0mm), (1.7mm, 0mm), (1.7mm, 6mm), (-1.7mm, 6mm)]), path);
    let wall = on_path(move(box(14mm, 14mm, 2mm), -7mm, -4mm, -1mm), path, 3mm);
    let track = fuse(cut(body, fuse(bore, slot)), wall);
    let pin = fuse(move(cylinder(4mm, 1mm, datum_z()), 0mm, 0mm, -0.5mm),
                   move(box(2.4mm, 6mm, 1mm), -1.2mm, 0mm, -0.5mm));
    let plate = move(box(22mm, 26mm, 3mm), 20mm, 4mm, 5mm);
    let shoes = fuse(plate, on_path(pin, path, 26mm), on_path(pin, path, 48mm));
    let near = on_path(cylinder(0.5mm, 0.5mm, datum_z()), path, 48mm);
    rail_along(track, provide(shoes.near, Seat { d: 4mm }, near), path, 44mm, 52mm);
    let far = on_path(cylinder(0.5mm, 0.5mm, datum_z()), path, 26mm);
    rail_along(track, provide(shoes.far, Seat { d: 4mm }, far), path, 22mm, 30mm);
    let demo = assembly(shoes, track);
    emit demo;
}
"#;

#[test]
fn a_track_threads_over_two_shoes_at_once() {
    // Value: protects=a track that rides several fixed carriages is mounted over all of them
    // along its path; fails_when=a track is only threaded while exactly one carriage holds it,
    // and a machine that can be mounted reads "no insertion order" (E0737); why_new=every
    // threaded track hung on one carriage; seam=none
    let order = mounted(&over_two_shoes(("115mm", "117mm"), false));
    assert!(order.is_ordered(), "{order:#?}");
    assert!(
        order
            .threadings
            .get(&1)
            .is_some_and(|t| t.track == 1 && t.entry == 0.0),
        "{order:#?}"
    );
    // Round a bend the pin that leaves its guide last leads: past the path's end, the frame of
    // the first one runs straight on while the other is still in the bend.
    let d = design(BENT_OVER_TWO);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let order = datum_core::insertion::solve_order(&d, &graph, &solved, &mut OcctBackend::new());
    assert!(order.is_ordered(), "{order:#?}");
    let t = &order.threadings[&1];
    assert!(
        t.track == 1 && t.entry > 62.0 && (t.seat - 26.0).abs() < 1e-3,
        "{t:?}"
    );
    // The step is that one's, the other named after it.
    let text = datum_core::mounting::instructions(&d, &graph, &solved, &order).render();
    let (step, other) = (
        "Thread `track` over `shoes` as its track (`shoes` travels along its path from s = 22mm to \
         s = 30mm), the end of its path (s = 62.83mm) first, until `shoes` is at its seat at s = \
         26mm.",
        "`track` is also the track of `shoes` (it travels along its path from s = 44mm to s = 52mm)",
    );
    let at = |t: &str| {
        text.find(t)
            .unwrap_or_else(|| panic!("no {t:?} in\n{text}"))
    };
    assert!(at(step) < at(other), "{text}");
    // Walls across both ends, each met on the path: that is no order, for certain.
    let order = mounted(&over_two_shoes(("63mm", "115mm"), false));
    assert!(order.has_no_order(), "{order:#?}");
}
