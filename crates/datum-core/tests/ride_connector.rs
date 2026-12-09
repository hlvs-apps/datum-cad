//! W6b — the `ride(...)` connector in the assembly walk, kernel-free: the stand-in chain
//! (`examples/stand_in_chain.datum`) closes at its build phase, its links' joint centres
//! coincide and sit on the track path, the tensioner's solve MOVES the idler, and the
//! check-phase E-codes (E0750–E0756) fire for the broken variants. The motion check's
//! joint-range sweep (E0757's data) runs with the stub backend too (its clearance needs a
//! kernel: INDETERMINATE there, never a pass).

use datum_core::assembly::{build_graph, solve};
use datum_core::discharge::Status;
use datum_core::pipeline::compile;
use datum_core::route::{JointMeasure, MotionSpan, Verdict};

const STAND_IN: &str = include_str!("../../../examples/stand_in_chain.datum");

fn codes(src: &str) -> Vec<String> {
    let r = compile(src);
    r.diagnostics
        .iter()
        .filter(|d| d.severity == datum_core::Severity::Error)
        .filter_map(|d| d.code.clone())
        .collect()
}

fn messages(src: &str) -> String {
    compile(src)
        .diagnostics
        .iter()
        .map(|d| format!("[{}] {}", d.code.clone().unwrap_or_default(), d.message))
        .collect::<Vec<_>>()
        .join("\n")
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

#[test]
fn the_stand_in_closes_and_places_every_link_on_the_track() {
    let r = compile(STAND_IN);
    assert!(r.accepted(), "{}", messages(STAND_IN));
    let design = r.design.as_ref().expect("a design");
    assert_eq!(design.rides.len(), 1);
    let graph = build_graph(design);
    let solved = solve(design, &graph);
    assert!(solved.disconnected.is_empty(), "{solved:#?}");
    let setups = datum_core::ride::setups(design, &graph);
    let setup = setups[0].as_ref().expect("the ride resolves");
    assert_eq!(setup.links.len(), 8);
    assert!((setup.chain.pitch - 26.0).abs() < 1e-9);
    let placed = setup.place_at(design.rides[0].phase).expect("closes");
    assert!(placed.pose.residual.abs() < 1e-6);
    let track = solved.placement(setup.track_member).expect("track placed");
    // Every joint: both links' joint frames share one centre, ON the path.
    for (j, rj) in setup.joints.iter().enumerate() {
        let n = setup.links.len();
        let (pm, nm) = (setup.links[(j + n - 1) % n], setup.links[j]);
        let wp = solved
            .placement(pm)
            .unwrap()
            .compose(&rj.prev_member_frame)
            .trans;
        let wn = solved
            .placement(nm)
            .unwrap()
            .compose(&rj.next_member_frame)
            .trans;
        assert!(dist(wp, wn) < 1e-6, "joint {j}: {wp:?} vs {wn:?}");
        let on_path = track
            .compose(&setup.track_frame)
            .apply(placed.pose.joints[j].point);
        assert!(dist(wn, on_path) < 1e-6, "joint {j} off the path");
    }
    // Every link stands upright: its modelling +Z is the track's up (a flat track).
    for &m in &setup.links {
        let z = solved.placement(m).unwrap().z_axis();
        assert!((z[2] - 1.0).abs() < 1e-9, "{z:?}");
    }
    // The consecutive-link joints are redundant for placement but NOT an E0365.
    let resolved = datum_core::ride::ride_resolved_joints(design, &graph);
    assert_eq!(resolved.len(), 8);
    assert!(datum_core::assembly::frame_diagnostics(design, &graph, &solved).is_empty());
}

#[test]
fn the_tensioner_solve_moves_the_idler() {
    let r = compile(STAND_IN);
    let design = r.design.as_ref().expect("a design");
    let graph = build_graph(design);
    let solved = solve(design, &graph);
    let setup = datum_core::ride::setups(design, &graph)[0]
        .clone()
        .expect("resolves");
    let idler = setup.idler_member.expect("the stand-in has an idler");
    let t = setup
        .place_at(design.rides[0].phase)
        .expect("closes")
        .pose
        .tension;
    assert!(
        t.abs() > 1e-4,
        "the stand-in's loop needs some travel (t = {t})"
    );
    // Without the ride's tensioner the idler would sit exactly on its seat: the seat is at
    // x = l / 2 = 14.5 mm on the plate top (4.5 mm below the cup bars, whose joint centres
    // are 4 mm + receiver_bottom above them); the tensioner slides it along +X.
    let floor = -(4.0 + design.joints[0].dims.receiver_bottom) - 4.5;
    let p = solved.placement(idler).expect("idler placed").trans;
    assert!((p[0] - (14.5 + t)).abs() < 1e-9, "{p:?} vs t = {t}");
    assert!(p[1].abs() < 1e-9 && (p[2] - floor).abs() < 1e-9, "{p:?}");
    // A different travel range that forces a different closing t moves the idler with it.
    let shifted = STAND_IN.replace("let l = 29mm;", "let l = 27mm;");
    let r2 = compile(&shifted);
    assert!(r2.accepted(), "{}", messages(&shifted));
    let d2 = r2.design.as_ref().unwrap();
    let g2 = build_graph(d2);
    let s2 = solve(d2, &g2);
    let set2 = datum_core::ride::setups(d2, &g2)[0].clone().unwrap();
    let t2 = set2.place_at(0.0).unwrap().pose.tension;
    assert!(
        t2 > t + 1.0,
        "a shorter track needs more travel: {t2} vs {t}"
    );
    let p2 = s2.placement(set2.idler_member.unwrap()).unwrap().trans;
    assert!((p2[0] - (13.5 + t2)).abs() < 1e-9, "{p2:?}");
}

#[test]
fn a_chain_too_long_for_the_tensioner_is_e0745_with_the_residual() {
    let src = STAND_IN.replace("let l = 29mm;", "let l = 60mm;");
    let c = codes(&src);
    assert!(c.contains(&"E0755".to_string()), "{}", messages(&src));
    let m = messages(&src);
    assert!(m.contains("too SHORT"), "{m}");
    let src = STAND_IN.replace("let l = 29mm;", "let l = 2mm;");
    let m = messages(&src);
    assert!(m.contains("[E0755]") && m.contains("too LONG"), "{m}");
}

#[test]
fn a_missing_joint_between_neighbours_is_e0742() {
    let src = STAND_IN.replace("    joint(a4f, b5r);\n", "");
    let c = codes(&src);
    assert!(c.contains(&"E0752".to_string()), "{}", messages(&src));
    // Links out of chain order: b1 and a2 swapped in the list.
    let src = STAND_IN.replace("[a0, b1, a2, b3", "[a0, a2, b1, b3");
    assert!(
        codes(&src).contains(&"E0752".to_string()),
        "{}",
        messages(&src)
    );
}

#[test]
fn a_link_of_another_pitch_is_e0743() {
    let src = STAND_IN.replace(
        "let (b5, b5r, b5f) = ball_link(j, pitch);",
        "let (b5, b5r, b5f) = ball_link(j, pitch + 1mm);",
    );
    let m = messages(&src);
    assert!(m.contains("[E0753]") && m.contains("pitch"), "{m}");
}

#[test]
fn ride_argument_errors_are_e0740() {
    for (from, to) in [
        (
            "closed_point_path(concat(right, left), (0, 0, 1))",
            "point_path(concat(right, left), (0, 0, 1))",
        ),
        (
            "[a0, b1, a2, b3, a4, b5, a6, b7], 0mm, slide",
            "[a0, b1], 0mm, slide",
        ),
        (
            "[0, 1, 2, 3, 4, 5, 6, 7, 8], (1, 0, 0)",
            "[0, 1, 2, 30], (1, 0, 0)",
        ),
        ("(1, 0, 0), -6mm, 4mm, post", "(0, 0, 0), -6mm, 4mm, post"),
        ("(1, 0, 0), -6mm, 4mm, post", "(1, 0, 0), 4mm, -6mm, post"),
        ("0mm, slide)", "0deg, slide)"),
    ] {
        let src = STAND_IN.replace(from, to);
        assert_ne!(src, STAND_IN, "{from}");
        let c = codes(&src);
        assert!(c.contains(&"E0750".to_string()), "{to}: {}", messages(&src));
    }
}

#[test]
fn a_joint_out_of_range_at_the_build_phase_is_e0746() {
    // The flat stand-in twists each joint ~63° on the ends: a ±40° twist range is too small.
    let src = STAND_IN.replace(
        "ball_joint(10mm, 15deg, 80deg, snap, pla, 0.5N, 80N)",
        "ball_joint(10mm, 15deg, 40deg, snap, pla, 0.5N, 80N)",
    );
    let m = messages(&src);
    assert!(m.contains("[E0756]") && m.contains("twist"), "{m}");
}

/// The stand-in with a 5 mm BUMP in the middle of the top straight: at the build phase it
/// lies mid-chord (the joints straddle it), so `check` passes; a joint passing over it
/// tilts ~22° > 15°, which only the circulation sees.
pub fn bumped() -> String {
    STAND_IN.replace(
        "closed_point_path(concat(right, left), (0, 0, 1))",
        "closed_point_path(concat(concat(right, [(5mm, r, 0mm), (0mm, r, 5mm), (-5mm, r, 0mm)]), left), (0, 0, 1))",
    )
}

#[test]
fn a_tilt_only_reached_mid_circulation_passes_check_but_fails_the_motion_sweep() {
    let src = bumped();
    let r = compile(&src);
    assert!(r.accepted(), "{}", messages(&src));
    let design = r.design.as_ref().unwrap();
    let graph = build_graph(design);
    let mut backend = datum_core::geom::StubBackend::new();
    let res = datum_core::ride_motion::check_rides(design, &graph, &mut backend);
    let rm = res[0].as_ref().expect("the ride resolves");
    assert_eq!(rm.span, MotionSpan::PatternPeriod);
    assert_eq!(rm.kinds.len(), 2);
    let m = rm.motion.as_ref().expect("the sweep runs");
    assert!(m.complete);
    let tilt_fail = m.ranges.iter().any(|r| {
        r.measures
            .iter()
            .any(|(meas, d)| *meas == JointMeasure::Tilt && d.verdict == Verdict::Fail)
    });
    assert!(tilt_fail, "{:#?}", m.ranges);
    assert_eq!(rm.status(), Status::Fail);
    // The stand-in itself passes the joint sweep; its clearance needs the kernel.
    let r = compile(STAND_IN);
    let design = r.design.as_ref().unwrap();
    let graph = build_graph(design);
    let res = datum_core::ride_motion::check_rides(design, &graph, &mut backend);
    let rm = res[0].as_ref().expect("resolves");
    assert_eq!(rm.motion.as_ref().unwrap().verdict(), Verdict::Pass);
    let c = rm.clearance.as_ref().expect("attempted");
    assert!(c.unavailable.is_some() || c.status() != Status::Pass);
    assert_eq!(rm.status(), Status::Indeterminate);
}

#[test]
fn the_ride_report_is_deterministic() {
    let r = compile(&bumped());
    let design = r.design.as_ref().unwrap();
    let graph = build_graph(design);
    let a = datum_core::ride_motion::check_rides(
        design,
        &graph,
        &mut datum_core::geom::StubBackend::new(),
    );
    let b = datum_core::ride_motion::check_rides(
        design,
        &graph,
        &mut datum_core::geom::StubBackend::new(),
    );
    let pick = |x: &Vec<Result<datum_core::ride_motion::RideMotion, datum_core::Diagnostic>>| {
        format!(
            "{:?}",
            x[0].as_ref().map(|m| (&m.motion, &m.kinds, &m.span)).ok()
        )
    };
    assert_eq!(pick(&a), pick(&b));
}

#[test]
fn wheel_errors_are_e0750_and_e0751() {
    let with = |w: &str| STAND_IN.replace("0mm, slide);", &format!("0mm, slide, [{w}]);"));
    for w in [
        "wheel(post, (l / 2, 0mm, 0mm), (0, 0, 0), r)",
        "wheel(post, (l / 2, 0mm, 0mm), (0, 0, 1), -2mm)",
        "wheel(post, (1, 0, 0), (0, 0, 1), r)",
        "wheel(a0, (l / 2, 0mm, 0mm), (0, 0, 1), r)",
    ] {
        let src = with(w);
        assert!(
            codes(&src).contains(&"E0750".to_string()),
            "{w}: {}",
            messages(&src)
        );
    }
    // A pitch circle that does not meet the path (the wrap is R 25 mm about this centre).
    let src = with("wheel(post, (l / 2, 0mm, 0mm), (0, 0, 1), 15mm)");
    let m = messages(&src);
    assert!(m.contains("[E0751]") && m.contains("pitch circle"), "{m}");
    // The wheel's sense of turning follows the chain: counter-clockwise about +Z here.
    let src = with("wheel(post, (l / 2, 0mm, 0mm), (0, 0, 1), r)");
    let r = compile(&src);
    assert!(r.accepted(), "{}", messages(&src));
    let d = r.design.as_ref().unwrap();
    let g = build_graph(d);
    let s = datum_core::ride::setups(d, &g)[0].clone().unwrap();
    assert_eq!(s.wheels.len(), 1);
    assert_eq!(s.wheels[0].sign, 1.0);
    let flipped = with("wheel(post, (l / 2, 0mm, 0mm), (0, 0, -1), r)");
    let r = compile(&flipped);
    let d = r.design.as_ref().unwrap();
    let s = datum_core::ride::setups(d, &build_graph(d))[0]
        .clone()
        .unwrap();
    assert_eq!(s.wheels[0].sign, -1.0);
}

#[test]
fn a_rigid_connector_between_parts_that_move_differently_is_e0760() {
    // Links 0 and 1 glued: the glue agrees at the build phase, but the joint between them
    // must swing ~63° on the ends (review W6-2).
    let src = STAND_IN.replace(
        "    joint(a0f, b1r);\n",
        "    joint(a0f, b1r);\n    provide(a0.tab, Seat { d: 1mm }, box(1mm, 1mm, 1mm));\n    \
         provide(b1.tab, Seat { d: 1mm }, box(1mm, 1mm, 1mm));\n    glue(a0.tab, b1.tab);\n",
    );
    let m = messages(&src);
    assert!(
        m.contains("[E0760]") && m.contains("move differently"),
        "{m}"
    );
    // A part (a paddle) glued to two links.
    let src = STAND_IN.replace(
        "    joint(a0f, b1r);\n",
        "    joint(a0f, b1r);\n    let paddle = move(box(4mm, 4mm, 4mm), 20mm, -2mm, -30mm);\n    \
         provide(paddle.p, Seat { d: 1mm }, box(1mm, 1mm, 1mm));\n    \
         provide(paddle.q, Seat { d: 1mm }, move(box(1mm, 1mm, 1mm), 1mm, 0mm, 0mm));\n    \
         provide(a0.tab, Seat { d: 1mm }, box(1mm, 1mm, 1mm));\n    \
         provide(b1.tab, Seat { d: 1mm }, box(1mm, 1mm, 1mm));\n    \
         glue(a0.tab, paddle.p);\n    glue(b1.tab, paddle.q);\n",
    )
    .replace("let chain = assembly(track, post,", "let chain = assembly(track, post, paddle,");
    let m = messages(&src);
    assert!(m.contains("[E0760]"), "{m}");
}

#[test]
fn a_second_ride_is_e0761() {
    let src = STAND_IN.replace(
        "    let chain = assembly(",
        "    ride(track, path, [a0, b1, a2, b3, a4, b5, a6, b7], 0mm, slide);\n    let chain = assembly(",
    );
    let m = messages(&src);
    assert!(m.contains("[E0761]"), "{m}");
}

/// Review W6-4: a travel end BELOW the true maximum closing travel (found by dense
/// sampling) must never PASS, whether or not the sweep's own samples land above it: a sample
/// above it cannot close (FAIL), otherwise the certified envelope reaches past it
/// (INDETERMINATE).
#[test]
fn a_tensioner_envelope_past_its_travel_never_passes() {
    let r = compile(STAND_IN);
    let design = r.design.as_ref().unwrap();
    let graph = build_graph(design);
    let setup = datum_core::ride::setups(design, &graph)[0].clone().unwrap();
    let ride = setup
        .ride(datum_core::route::LinkPattern::uniform("link"))
        .unwrap();
    let mut dense_max = f64::NEG_INFINITY;
    for i in 0..4000 {
        let phase = 54.7 * (i as f64 + 0.5) / 4000.0;
        dense_max = dense_max.max(ride.pose(phase).unwrap().tension);
    }
    let hi = dense_max - 1e-7;
    let src = STAND_IN.replace("-6mm, 4mm, post", &format!("-6mm, {hi:.12}mm, post"));
    let r = compile(&src);
    assert!(r.accepted(), "{}", messages(&src));
    let design = r.design.as_ref().unwrap();
    let graph = build_graph(design);
    let mut backend = datum_core::geom::StubBackend::new();
    let res = datum_core::ride_motion::check_rides(design, &graph, &mut backend);
    let rm = res[0].as_ref().unwrap();
    if let Ok(m) = &rm.motion {
        assert_ne!(m.verdict(), Verdict::Pass, "hi {hi}: {:?}", m.tension);
    }
    assert_ne!(rm.status(), Status::Pass);
}

/// The chain is assembled open and closed by ONE snap at the tensioner's slack end: the
/// slack there must give the closing joint's insertion stroke (lip top + ball radius).
#[test]
fn too_little_slack_for_the_closing_snap_is_e0762() {
    let r = compile(STAND_IN);
    assert!(r.accepted(), "{}", messages(STAND_IN));
    let d = r.design.as_ref().unwrap();
    let g = build_graph(d);
    let s = datum_core::ride::setups(d, &g)[0].clone().unwrap();
    let t = s.place_at(d.rides[0].phase).unwrap().pose.tension;
    let c = datum_core::ride::closing_check(d, &s, &d.rides[0], t).unwrap();
    assert_eq!(c.slack_t, -6.0);
    assert!(c.slack >= c.stroke, "{c:?}");
    let j = &d.joints[0];
    assert!((c.stroke - (j.dims.lip_top + j.dims.d / 2.0)).abs() < 1e-12);
    // A travel of only 4 mm toward the slack end leaves ~8 mm of slack: too little.
    let src = STAND_IN.replace("-6mm, 4mm, post", "-4mm, 4mm, post");
    let m = messages(&src);
    assert!(
        m.contains("[E0762]") && m.contains("insertion stroke"),
        "{m}"
    );
}

/// The ride's assembly argument (last, optional): `thread_from(entry [, direction])` /
/// `drop_in(direction)` reach the IR; the default is the lay-in; bad ones are E0750.
#[test]
fn the_ride_assembly_argument_reaches_the_ir_and_bad_ones_are_e0750() {
    use datum_core::ir::RideAssembly;
    let assembly = |src: &str| {
        let r = compile(src);
        assert!(r.accepted(), "{}", messages(src));
        r.design.unwrap().rides[0].assembly.clone()
    };
    assert_eq!(assembly(STAND_IN), RideAssembly::LayIn);
    let with = |arg: &str| STAND_IN.replace("0mm, slide);", &format!("0mm, slide, {arg});"));
    match assembly(&with("thread_from(200mm)")) {
        RideAssembly::Thread {
            entry, direction, ..
        } => assert_eq!((entry, direction), (200.0, None)),
        other => panic!("{other:?}"),
    }
    match assembly(&with("thread_from(20mm, (0, 0, -2))")) {
        RideAssembly::Thread {
            entry, direction, ..
        } => assert_eq!((entry, direction), (20.0, Some([0.0, 0.0, -1.0]))),
        other => panic!("{other:?}"),
    }
    match assembly(&with("drop_in((0, 0, -1))")) {
        RideAssembly::DropIn { direction, .. } => assert_eq!(direction, [0.0, 0.0, -1.0]),
        other => panic!("{other:?}"),
    }
    for bad in [
        with("thread_from(5)"),
        with("thread_from(5mm, (0, 0, 0))"),
        with("drop_in((0, 0, 0))"),
        with("drop_in(3mm)"),
        with("thread_from(5mm), thread_from(6mm)"),
        STAND_IN.replace("0mm, slide);", "0mm, thread_from(5mm), slide);"),
    ] {
        let c = codes(&bad);
        assert!(c.contains(&"E0750".to_string()), "{}", messages(&bad));
    }
}

/// The stand-in with its left-hand guide post replaced by a ROLLER (a wheel) and a crank
/// arm (review probes `crank_child` / `crank_parent2` / `wheel_locked`): `connect` is the
/// connector block placing them.
fn roller_variant(connect: &str, roller_extra: &str) -> String {
    let mut s = STAND_IN.to_string();
    for (from, to) in [
        (
            "    let post = move(cylinder(14mm, 25mm, datum_z()), -l / 2, 0mm, floor);\n    let body = fuse(plate, post);".to_string(),
            "    let body = plate;\n    provide(body.left_seat, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), -l / 2, 0mm, floor));\n    provide(body.lock, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), -l / 2 + 5mm, 0mm, floor));".to_string(),
        ),
        (
            "fn main() {".to_string(),
            format!("/// The left roller (a wheel) — a plain Ø14 post that turns with the chain.
fn roller() -> Solid {{
    let body = cylinder(14mm, 25mm, datum_z());
    provide(body.seat, Seat {{ d: 14mm }}, box(1mm, 1mm, 1mm));
    provide(body.arm_seat, Seat {{ d: 14mm }}, box(1mm, 1mm, 1mm));
    {roller_extra}
    return body;
}}

/// A crank arm: along +X from r = 8 to 20 mm, at the cup bars' height.
fn crank() -> Solid {{
    let body = move(box(12mm, 4mm, 2mm), 8mm, -2mm, 5mm);
    provide(body.seat, Seat {{ d: 14mm }}, box(1mm, 1mm, 1mm));
    provide(body.roller_seat, Seat {{ d: 14mm }}, box(1mm, 1mm, 1mm));
    return body;
}}

fn main() {{"),
        ),
        (
            "    let path = track_path(l, r);\n".to_string(),
            format!("    let rl = roller();\n    let cr = crank();\n{connect}    let path = track_path(l, r);\n"),
        ),
        (
            "0mm, slide);".to_string(),
            "0mm, slide, [wheel(rl, (-l / 2, 0mm, 0mm), (0, 0, 1), r)]);".to_string(),
        ),
        (
            "assembly(track, post, a0,".to_string(),
            "assembly(track, post, rl, cr, a0,".to_string(),
        ),
    ] {
        assert_eq!(s.matches(&from).count(), 1, "{from}");
        s = s.replacen(&from, &to, 1);
    }
    s
}

fn groups_of(src: &str) -> (datum_core::ride_motion::RideGroups, Vec<String>) {
    let r = compile(src);
    let design = r.design.as_ref().expect("a design");
    let graph = build_graph(design);
    let setup = datum_core::ride::setups(design, &graph)[0].clone().unwrap();
    (
        datum_core::ride_motion::ride_groups(design, &graph, &setup),
        datum_core::assembly::member_display_names(design, &graph),
    )
}

/// Review W6b-bearing: a wheel turns on exactly ONE connector to the structure — its
/// bearing; what hangs on the wheel turns with it whatever the connectors' argument order;
/// a second connector to the structure locks it (`wheel_locked`): E0760.
#[test]
fn a_wheel_turns_on_one_bearing_and_carries_what_hangs_on_it() {
    use datum_core::ride_motion::Carrier;
    let member = |names: &[String], n: &str| names.iter().position(|x| x == n).unwrap();
    // The crank glued to the roller, in either argument order: it turns with the roller.
    for connect in [
        "    glue(track.left_seat, rl.seat);\n    glue(rl.arm_seat, cr.seat);\n",
        "    glue(rl.seat, track.left_seat);\n    glue(cr.seat, rl.arm_seat);\n",
    ] {
        let src = roller_variant(connect, "");
        assert!(codes(&src).is_empty(), "{}", messages(&src));
        let (g, names) = groups_of(&src);
        assert_eq!(g.carriers[member(&names, "rl")], Carrier::Wheel(0));
        assert_eq!(
            g.carriers[member(&names, "cr")],
            Carrier::Wheel(0),
            "{connect}"
        );
        assert!(g.bearings[0].is_some() && g.locked.is_empty(), "{g:?}");
        assert!(!g.wheel_idler[0]);
    }
    // The roller glued to a crank that is glued to the frame: the crank is FRAME, the
    // roller turns on its glue to it (its bearing).
    let src = roller_variant(
        "    glue(track.left_seat, cr.seat);\n    glue(cr.roller_seat, rl.seat);\n",
        "",
    );
    assert!(codes(&src).is_empty(), "{}", messages(&src));
    let (g, names) = groups_of(&src);
    assert_eq!(g.carriers[member(&names, "cr")], Carrier::Static);
    assert_eq!(g.carriers[member(&names, "rl")], Carrier::Wheel(0));
    // A second glue between the roller and the track locks it.
    let src = roller_variant(
        "    glue(track.left_seat, rl.seat);\n    glue(track.lock, rl.lock);\n    glue(rl.arm_seat, cr.seat);\n",
        "provide(body.lock, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), 5mm, 0mm, 0mm));",
    );
    let m = messages(&src);
    assert!(
        m.contains("[E0760]") && m.contains("the wheel rl is held by 2 connectors"),
        "{m}"
    );
    // The idler on its one slide seat is fine (the stand-in), and its seat is its one.
    let (g, _) = groups_of(STAND_IN);
    assert!(g.slide_seat.is_some() && g.locked.is_empty(), "{g:?}");
}

/// B2 (motion speed): link kinds are STRUCTURAL — two links are the same kind when their
/// rigid groups (the link + its lock collars / paddle) are identical constructions placed
/// identically along their connectors, though the collars are distinct parts — so the
/// locked stand-in's cup links are ONE kind and its motion check takes the pattern period.
/// And a chain joint's own lock collar is one of that joint's parts (the joint proofs'
/// pair, left out of the clearance pairs).
#[test]
fn links_carrying_identical_collars_are_one_kind_and_a_collar_is_its_joints_part() {
    const LOCKED: &str = include_str!("../../../examples/stand_in_locked_chain.datum");
    let r = compile(LOCKED);
    assert!(r.accepted(), "{}", messages(LOCKED));
    let design = r.design.as_ref().unwrap();
    let graph = build_graph(design);
    let mut backend = datum_core::geom::StubBackend::new();
    let res = datum_core::ride_motion::check_rides(design, &graph, &mut backend);
    let rm = res[0].as_ref().expect("the ride resolves");
    assert_eq!(rm.kinds.len(), 2, "{:?}", rm.kinds);
    assert_eq!(rm.kinds[0].links, vec![0, 2, 4, 6]);
    assert_eq!(rm.span, MotionSpan::PatternPeriod);
    let setup = datum_core::ride::setups(design, &graph)[0].clone().unwrap();
    let names = datum_core::assembly::member_display_names(design, &graph);
    let parts = datum_core::ride_motion::joint_parts(design, &graph, &setup);
    assert_eq!(parts.len(), 8);
    for p in &parts {
        assert_eq!(p.len(), 3, "two links and the collar: {p:?}");
        assert!(names[p[2]].starts_with('c'), "{}", names[p[2]]);
    }
    // A collar of another construction on one cup link makes that link its own kind.
    let odd = LOCKED.replacen(
        "let c2 = collar(j, pitch);",
        "let c2 = move(collar(j, pitch), 0mm, 0mm, 0mm);",
        1,
    );
    let r = compile(&odd);
    assert!(r.accepted(), "{}", messages(&odd));
    let design = r.design.as_ref().unwrap();
    let graph = build_graph(design);
    let res = datum_core::ride_motion::check_rides(design, &graph, &mut backend);
    let rm = res[0].as_ref().unwrap();
    assert_eq!(rm.kinds.len(), 3, "{:?}", rm.kinds);
}

#[test]
fn a_ride_must_be_fully_emitted() {
    for emits in [
        "emit box(3mm, 4mm, 5mm);",
        "emit track;",
        "let partial = assembly(track, a0); partial.material = pla; emit chain; emit partial;",
    ] {
        let src = STAND_IN.replace("emit chain;", emits);
        let m = messages(&src);
        assert!(m.contains("[E0751]"), "{emits}: {m}");
    }
    let src = STAND_IN.replace(
        "emit chain;",
        "track.material = pla; emit chain; emit track;",
    );
    assert!(codes(&src).is_empty(), "{}", messages(&src));
}
