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
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_path_rail_{name}_{}",
        std::process::id()
    ));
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
        "PASS: motion of rail_along #0 from 18.000mm to 190.000mm",
        "RETAINED: part #1 along its path run-off — stopped by part #0 at s = 191.9",
        "RETAINED: part #1 along its path run-off — stopped by part #4 at s = 16.0",
        "captured in its guide on the way",
        "Thread `carriage` onto its guide on `part-0` (it travels along its path from s = 18mm to \
         s = 190mm), in at the start of its path (s = 0mm) and along the path to its seat at s = \
         77.61mm.",
    ] {
        assert!(out.contains(want), "missing {want:?} in\n{out}");
    }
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
        out.contains("out of phase at s = 77.6092mm")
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
        "    let bump = on_path(move(box(3.0mm, 4.5mm, 2.0mm), -1.5mm, -6.5mm, -1.0mm), path, 120.0mm);\n    return Track { part: fuse(body, rack, wall, bump), rack: rack };",
    );
    assert_ne!(bumped, example(), "the bump was not put in");
    let src = write(&dir, "bump.datum", &bumped);
    let (code, out) = run(&dir, &["assembly", &src]);
    assert_eq!(code, Some(1), "{out}");
    assert!(out.contains("FAIL: motion of rail_along #0"), "{out}");
    let s = collision_s(&out).unwrap_or_else(|| panic!("no collision s in\n{out}"));
    // The tenon (±3 mm along the path) meets the bump (s 119 .. 121) from about s = 116.
    assert!((114.0..=122.0).contains(&s), "collision at s = {s}\n{out}");
    assert!(out.contains("`carriage`"), "{out}");
}
