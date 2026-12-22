//! `rail_along` on the kernel: a carriage threaded out past its path's end must be shown out of
//! its guide (not merely clear of it along the way), a run-off is searched for until the
//! carriage is clear of its track, a path swept over whole laps must still be checked
//! between them, and a TRACK over a fixed carriage is threaded like the carriage on it is.
use datum_core::assembly::{build_graph, solve, ClaimKind};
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
    assert_ne!(travel.0, Status::Fail, "{travel:?}");
    assert_eq!(status, travel.0, "{detail}; {travel:?}");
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

/// `src` (a track #0, a carriage #1) with the CARRIAGE as the ground and the track over it.
fn over_the_carriage(src: &str) -> String {
    let out = src.replace("assembly(track, carriage)", "assembly(carriage, track)");
    assert_ne!(out, src, "the ground was not swapped");
    out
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
