//! `rail_along` + `rack_drive` with the real kernel (`datum assembly` / `datum check`) on
//! `examples/path_rail_drive.datum`: a carriage that travels a climbing S, a pinion rolled on a
//! rack along it. The example passes; a pinion half a tooth off and a bump in the groove fail
//! with their code at their `s`.

use std::process::Command;

fn example() -> String {
    let p = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/path_rail_drive.datum"
    );
    std::fs::read_to_string(p).expect("the example")
}

fn scratch(name: &str) -> std::path::PathBuf {
    let dir =
        std::env::temp_dir().join(format!("datum_cli_path_rail_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn run(dir: &std::path::Path, args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let mut text = String::from_utf8_lossy(&out.stdout).to_string();
    text.push_str(&String::from_utf8_lossy(&out.stderr));
    (out.status.code(), text)
}

fn write(dir: &std::path::Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write source");
    p.to_string_lossy().to_string()
}

/// The arc length a motion collision is reported at (`collide at driver <s>`).
fn collision_s(out: &str) -> Option<f64> {
    let at = out.find("collide at driver ")? + "collide at driver ".len();
    out[at..].split_whitespace().next()?.parse().ok()
}

// Value: protects=the whole path-travel connector end to end on the kernel: the sweep over s with
// the pinion turning, the run-off proof at both ends (end wall, glued stop) with the capture in the
// groove, the threading of a captured carriage from the open end, reported as absolute s;
// fails_when=any of them regresses (a loose carriage, a trapped order, a collision of the pinion
// with the rack, driver values shown relative to the home); why_new=rail_along is new;
// seam=none; no_claim=other examples
#[test]
fn the_example_travels_rolls_is_held_and_threads_in() {
    let dir = scratch("pass");
    let src = write(&dir, "drive.datum", &example());
    let (code, out) = run(&dir, &["assembly", &src]);
    assert_eq!(code, Some(0), "{out}");
    for want in [
        "PASS: motion of rail_along #0 from 30.000mm to 80.000mm",
        "RETAINED: part #1 along its path run-off — stopped by part #0 at s = 108.47",
        "RETAINED: part #1 along its path run-off — stopped by part #4 at s = 17.22",
        "captured in its guide on the way",
        "Thread `carriage` onto its guide on `part-0` (it travels along its path from s = 30mm to \
         s = 80mm), in at the start of its path (s = 0mm) and along the path to its seat at s = \
         56.85mm.",
    ] {
        assert!(out.contains(want), "missing {want:?} in\n{out}");
    }
}

// Value: protects=the machine the README shows: a rack that moves two fingers through closed loops of
// links, on one stroke with its pinion, every screw reachable, a mounting order that ends with the
// plate of the robot; fails_when=a change of the checks makes a loop, the rack, a cap or a screw of it
// fail or undecided; why_new=the README tells people to try it, and `cli_every_design.rs` leaves it out;
// seam=none; no_claim=its other openings and sizes
#[test]
fn the_gripper_moves_through_its_stroke_and_can_be_mounted() {
    let dir = scratch("gripper");
    let example = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/gripper.datum");
    let (code, out) = run(&dir, &["assembly", example]);
    assert_eq!(code, Some(0), "{out}");
    for want in [
        "== assembly `on_robot` ==",
        "== assembly `gripper` ==",
        "PASS: motion of rail_along #1 from 22.000mm to 40.569mm (257 samples",
        "Seat `adapter_on_robot «adapter»` in its pocket in `housing`, moving toward +Y.",
    ] {
        assert!(out.contains(want), "missing {want:?} in\n{out}");
    }
}

/// The example with its CARRIAGE as the ground: the track, with its rack and its glued stop,
/// travels over it.
fn over_the_carriage() -> String {
    let src = example().replace(
        "return assembly(t.part, carriage, pinion, cap, stop);",
        "return assembly(carriage, t.part, pinion, cap, stop);",
    );
    assert_ne!(src, example(), "the ground was not swapped");
    src
}

/// The `s` of the `RETAINED: part #1 along its path run-off` line that names `stop`.
fn stopped_at(out: &str, stop: &str) -> f64 {
    let line = out
        .lines()
        .find(|l| l.starts_with("RETAINED: part #1 along its path run-off") && l.contains(stop))
        .unwrap_or_else(|| panic!("no run-off stopped by {stop:?} in\n{out}"));
    line.split("at s = ")
        .nth(1)
        .and_then(|t| t.split("mm").next()?.parse().ok())
        .unwrap_or_else(|| panic!("no s in {line}"))
}

// Value: protects=the same machine with its carriage held and the TRACK travelling over it, end to
// end: held at both ends at the same s as the carriage on the standing track, the pinion on the
// carriage rolled by the moving rack, the track threaded over the carriage; fails_when=the track's
// run-off is not proven (INDETERMINATE) or its threading not tried (a false E0737), or the
// instructions tell the carriage to move; why_new=every example grounds the track; seam=none;
// no_claim=the glued stop held to the track by anything but its bond
#[test]
fn the_example_with_the_track_travelling_over_its_carriage_passes_too() {
    let dir = scratch("over");
    let src = write(&dir, "over.datum", &over_the_carriage());
    let (code, out) = run(&dir, &["assembly", &src]);
    assert_eq!(code, Some(0), "{out}");
    for want in [
        "PASS: motion of rail_along #0 from 30.000mm to 80.000mm",
        "with the carriage captured in its guide on the way",
        "Thread `part-1` over `carriage` as its track (`carriage` travels along its path from s = \
         30mm to s = 80mm), the start of its path (s = 0mm) first, until `carriage` is at its seat \
         at s = 56.85mm.",
    ] {
        assert!(out.contains(want), "missing {want:?} in\n{out}");
    }
    // (The carriage itself is what the track's end wall and its glued stop run into.)
    let (a, b) = (
        stopped_at(
            &out,
            "before the carriage leaves the path (its end s = 125.8",
        ),
        stopped_at(
            &out,
            "before the carriage leaves the path (its end s = 0.0000mm)",
        ),
    );
    assert!(
        (108.4..=108.5).contains(&a) && (17.2..=17.3).contains(&b),
        "stopped at s = {a} and {b}\n{out}"
    );
}

// Value: protects=the machine of issue #47 end to end: a roof over the stretch the carriage travels
// keeps its pinion and its cap on it, so the three are put together on the bench and threaded in
// as one unit, the pinion rolling on the curved rack, before the end stop closes the way;
// fails_when=the carriage is only threaded once it is bare: NO-ORDER (E0737's verdict) for a
// machine that can be mounted; why_new=the example's track is open above; seam=none;
// no_claim=other loads (path_rail_loaded)
#[test]
fn a_carriage_under_a_roof_is_threaded_in_with_its_pinion_and_cap() {
    let dir = scratch("roof");
    let roofed = example().replace(
        "    return Track { part: fuse(body, rack, wall), rack: rack };",
        "    let roof = sweep(polygon_profile([(-20.0mm, 19.5mm), (20.0mm, 19.5mm), (20.0mm, 23.0mm), (-20.0mm, 23.0mm)]), sub_path(path, 30.0mm, 100.0mm));\n    return Track { part: fuse(body, rack, wall, roof), rack: rack };",
    );
    assert_ne!(roofed, example(), "the roof was not put on");
    let src = write(&dir, "roof.datum", &roofed);
    let (code, out) = run(&dir, &["assembly", &src]);
    assert_eq!(code, Some(0), "{out}");
    let steps = "Mounting instructions (verified order):
1. Place `part-0` (the base).
2. Pre-assemble `carriage`, `pinion`, `cap` on their own (they go in together later): start with `carriage`.
3. Lay `pinion` onto its pin on `carriage` (it turns freely), moving along (0.257, 0.099, -0.961).
4. Bond `cap` to `carriage` with adhesive, moving along (0.257, 0.099, -0.961).
5. Allow the group's adhesive joints to cure. Thread `carriage`, `pinion` and `cap` as one unit onto its guide on `part-0` (`carriage` travels along its path from s = 30mm to s = 80mm), in at the start of its path (s = 0mm) and along the path to its seat at s = 56.85mm. Keep `pinion` in place on the way: nothing fastens it to the others.
6. Bond `stop` to `part-0` with adhesive, moving along (0.005, 0.000, -1.000).
";
    assert!(out.contains(steps), "{out}");
}

// Value: protects=the static phase check of a rack-driven pinion; fails_when=a pinion with a
// tooth facing a rack tooth passes `datum check` or the message misses the s / the fix;
// why_new=rack_drive is new; seam=none; no_claim=the sweep's own collision of the same pinion
#[test]
fn a_pinion_half_a_tooth_off_is_e0527_at_the_carriage_s() {
    let dir = scratch("phase");
    let src = write(
        &dir,
        "phase.datum",
        &example().replace("drive(15deg)", "drive(0deg)"),
    );
    let (code, out) = run(&dir, &["check", &src]);
    assert_ne!(code, Some(0), "{out}");
    assert!(out.contains("[E0527]"), "{out}");
    assert!(
        out.contains("out of phase at s = 56.8477mm")
            && out.contains("(0.500 of a tooth pitch)")
            && out.contains("a tooth on a tooth")
            && out.contains("15.0000° about its axis"),
        "{out}"
    );
}

// Value: protects=the motion sweep of a rail_along along a curved path finds a collision where
// it happens and reports it as the arc length s; fails_when=the bump is missed (a pass), or the s
// is relative to the home or off; why_new=rail_along is new; seam=none; no_claim=insertion
// verdicts of the bumped track
#[test]
fn a_bump_in_the_groove_is_a_motion_collision_at_its_s() {
    let dir = scratch("bump");
    let bumped = example().replace(
        "    return Track { part: fuse(body, rack, wall), rack: rack };",
        "    let bump = on_path(move(box(3.0mm, 4.5mm, 2.0mm), -1.5mm, -6.5mm, -1.0mm), path, 70.0mm);\n    return Track { part: fuse(body, rack, wall, bump), rack: rack };",
    );
    assert_ne!(bumped, example(), "the bump was not put in");
    let src = write(&dir, "bump.datum", &bumped);
    let (code, out) = run(&dir, &["assembly", &src]);
    assert_eq!(code, Some(1), "{out}");
    assert!(out.contains("FAIL: motion of rail_along #0"), "{out}");
    let s = collision_s(&out).unwrap_or_else(|| panic!("no collision s in\n{out}"));
    // The tenon (±3 mm along the path) meets the bump (s 69 .. 71) from about s = 66.
    assert!((64.0..=72.0).contains(&s), "collision at s = {s}\n{out}");
    assert!(out.contains("`carriage`"), "{out}");
}
