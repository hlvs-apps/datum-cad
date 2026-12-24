//! W6b / T12 — the `ride(...)` connector through the CLI, on the 8-link stand-in chain
//! (`examples/stand_in_chain.datum`, the W7 gate candidate): `datum check` (the loop closes
//! at the build phase), `datum assembly` (placed links, joint proofs, insertion order) and
//! `datum simulate --motion` (a proven circulation span: joint ranges, tensioner, clearance)
//! are all green; the broken variants are caught where they should be — a chain too long for
//! the tensioner at `check` (E0755), a tilt only reached mid-circulation (E0757) and a
//! collision only at some phase (E0759) by `simulate --motion` (both pass `check`).

use std::path::{Path, PathBuf};
use std::process::Command;

fn stand_in() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/stand_in_chain.datum")
}

fn source() -> String {
    std::fs::read_to_string(stand_in()).expect("read the stand-in")
}

fn tmp(stem: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("cli_ride_{stem}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create the test dir");
    dir
}

fn write(stem: &str, src: &str) -> String {
    let p = tmp(stem).join("chain.datum");
    std::fs::write(&p, src).expect("write the source");
    p.display().to_string()
}

fn run(args: &[&str]) -> (Option<i32>, String, String) {
    run_with_cache(args, None)
}

fn run_with_cache(args: &[&str], cache: Option<&Path>) -> (Option<i32>, String, String) {
    let mut command = Command::new(env!("CARGO_BIN_EXE_datum"));
    command.args(args).env("NO_COLOR", "1");
    if let Some(cache) = cache {
        command.env("DATUM_GATE_CACHE", cache);
    }
    let out = command.output().expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// Everything before the (wall-clock) timings block.
fn deterministic(stdout: &str) -> &str {
    stdout.split("timings (wall clock").next().unwrap_or(stdout)
}

#[test]
fn the_stand_in_checks_clean() {
    let p = stand_in();
    let (code, stdout, stderr) = run(&["check", p.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(stderr.is_empty(), "no warnings expected:\n{stderr}");
}

#[test]
fn the_stand_in_simulates_a_proven_period_green_and_deterministically() {
    let p = stand_in();
    let (code, stdout, stderr) = run(&["simulate", "--motion", p.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    for want in [
        "MOTION: ride #0 — 8 links, pitch 26.000 mm",
        "kinds K1: links 0, 2, 4, 6; K2: links 1, 3, 5, 7",
        "span: the link pattern's period",
        "K1→K2  tilt",
        "K2→K1  twist",
        "tensioner: closing travel sampled",
        "chord deviation: K1",
        "0 colliding, 0 undecided",
        "verdict: PASS",
        "timings (wall clock",
    ] {
        assert!(stdout.contains(want), "missing `{want}`:\n{stdout}");
    }
    assert!(!stdout.contains("FAIL"), "{stdout}");
    // Byte-identical report run to run (the timings excluded).
    let (_, again, _) = run(&["simulate", "--motion", p.to_str().unwrap()]);
    assert_eq!(deterministic(&stdout), deterministic(&again));
}

#[test]
fn the_stand_in_assembles_with_its_links_on_the_track() {
    let p = stand_in();
    let (code, stdout, stderr) = run(&["assembly", p.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("as link 0 of ride #0"),
        "the instructions set the links on the track:\n{stdout}"
    );
    assert!(stdout.contains("no loose parts"), "{stdout}");
    assert!(
        stdout.contains("ORDERED"),
        "a closed snap chain must order:\n{stdout}"
    );
    assert!(stdout.contains("0 colliding"), "{stdout}");
    assert!(stdout.contains("8 passed, 0 failed"), "{stdout}");
    // Assembled OPEN one snap at a time (each within the 80 N press), laid in, and closed
    // by one snap at the tensioner's slack end.
    assert!(
        stdout.contains("snapped together open one joint at a time (7 snaps, each clear)")
            && stdout.contains("insertion ≤ 62.815N ≤ 80N")
            && stdout.contains("slack 12.333 mm ≥ the closing stroke 9.378 mm"),
        "{stdout}"
    );
}

#[test]
fn a_chain_too_long_for_the_tensioner_is_rejected_at_check() {
    let src = source().replace("let l = 29mm;", "let l = 2mm;");
    let f = write("long", &src);
    let (code, stdout, stderr) = run(&["check", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stderr.contains("[E0755]") && stderr.contains("too LONG"),
        "{stderr}"
    );
}

#[test]
fn a_tilt_only_reached_mid_circulation_is_caught_by_simulate_motion() {
    let src = source().replace(
        "closed_point_path(concat(right, left), (0, 0, 1))",
        "closed_point_path(concat(concat(right, [(5mm, r, 0mm), (0mm, r, 5mm), (-5mm, r, 0mm)]), left), (0, 0, 1))",
    );
    let f = write("bump", &src);
    let (code, stdout, stderr) = run(&["check", &f]);
    assert_eq!(
        code,
        Some(0),
        "the build phase straddles the bump:\n{stdout}\n{stderr}"
    );
    let (code, stdout, stderr) = run(&["simulate", "--motion", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stderr.contains("[E0757]") && stderr.contains("tilt"),
        "{stderr}"
    );
    assert!(stdout.contains("verdict: FAIL"), "{stdout}");
}

#[test]
fn a_paddle_that_hits_a_post_only_at_some_phase_is_caught_by_simulate_motion() {
    // A paddle on every cup link (sticking outward), and a post outside the bottom
    // straight that the paddles sweep through — clear at the build phase.
    let src = source()
        .replace(
            "    return (fuse(fuse(bar, rear), front), rear, front);\n}\n\n/// A ball link",
            "    let paddle = move(box(10mm, 18mm, 4mm), 8mm, -22mm, 0mm);\n    return (fuse(fuse(fuse(bar, rear), front), paddle), rear, front);\n}\n\n/// A ball link",
        )
        .replace(
            "    let body = fuse(plate, post);",
            "    let stop = move(cylinder(6mm, 30mm, datum_z()), 0mm, -r - 15mm, floor);\n    let body = fuse(fuse(plate, post), stop);",
        );
    assert_ne!(src, source());
    let f = write("post", &src);
    let (code, stdout, stderr) = run(&["check", &f]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    let (code, stdout, stderr) = run(&["simulate", "--motion", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(stdout.contains("COLLIDES: a"), "{stdout}");
    assert!(stderr.contains("[E0759]"), "{stderr}");
}

#[test]
fn plain_simulate_notes_the_unchecked_ride() {
    let p = stand_in();
    let (code, stdout, _) = run(&["simulate", p.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}");
    assert!(stdout.contains("not checked for motion here"), "{stdout}");
}

/// The stand-in with a SPROCKET as its idler: the right-hand end wraps the chain at the
/// sprocket's pitch radius (26 mm: six 26 mm pitches round it), and `teeth` radial teeth
/// `step` apart sit between the cup links' sockets. The wheel turns one tooth angle per
/// pitch of chain (`wheel(post, centre, axis, pitch_radius)`).
fn sprocket(teeth: u32, step_deg: u32, pitch_radius: &str) -> String {
    let mut s = source();
    for (from, to) in [
        (
            "    let l = 29mm;\n".to_string(),
            "    let l = 26mm;\n".to_string(),
        ),
        (
            "    let r = 25mm;\n".to_string(),
            "    let r = 26mm;\n".to_string(),
        ),
        (
            "fn idler() -> Solid {\n    let body = cylinder(14mm, 25mm, datum_z());".to_string(),
            // Teeth from just above the cup bars to 2 mm below the joint centres (the
            // sprocket stands on the plate, 4.5 mm under the bars).
            format!(
                "fn idler(j: Joint) -> Solid {{\n    let hub = cylinder(14mm, j.receiver_bottom + \
                 6.5mm, datum_z());\n    let tooth = move(box(15mm, 4mm, j.receiver_bottom - \
                 3.5mm), 7mm, -2mm, 10mm);\n    let body = fuse(hub, ..[rotate(tooth, 0, 0, 1, i \
                 * {step_deg}deg) for i in 0..{teeth}]);"
            ),
        ),
        // The left-hand guide post thinned to Ø4 mm: the sprocket's teeth (tips at 22 mm)
        // sweep a full circle 26 mm from it.
        (
            "    let post = move(cylinder(14mm, 25mm, datum_z()), -l / 2, 0mm, floor);".to_string(),
            "    let post = move(cylinder(4mm, 25mm, datum_z()), -l / 2, 0mm, floor);".to_string(),
        ),
        (
            "    let post = idler();".to_string(),
            "    let post = idler(j);".to_string(),
        ),
        (
            "0mm, slide);".to_string(),
            format!("0mm, slide, [wheel(post, (l / 2, 0mm, 0mm), (0, 0, 1), {pitch_radius})]);"),
        ),
    ] {
        assert_eq!(s.matches(&from).count(), 1, "{from}");
        s = s.replace(&from, &to);
    }
    s
}

#[test]
fn a_sprocket_that_meshes_the_chain_turns_with_it_and_clears() {
    let f = write("sprocket6", &sprocket(6, 60, "r"));
    let (code, stdout, stderr) = run(&["check", &f]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    let (code, stdout, stderr) = run(&["simulate", "--motion", &f]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("wheel post: turns 60.000° per pitch")
            && stdout.contains("symmetric under that turn: checked over the pattern period"),
        "{stdout}"
    );
    assert!(stdout.contains("0 colliding"), "{stdout}");
}

// Value: protects=a wheel part of solids that overlap is taken as unchanged by its turn when it is, and
// only then; fails_when=its volume is added up: no such part is ever symmetric, and a stand-in or the
// complete circulation is checked in its place; or a lug beside the teeth is not seen;
// why_new=every other wheel is one solid; seam=turned_is_same, fills_own_place; no_claim=the collisions
#[test]
fn a_sprocket_of_overlapping_solids_is_symmetric_like_one_solid() {
    let sprocket = sprocket(6, 60, "r");
    let teeth = "let body = fuse(hub, ..[rotate(tooth, 0, 0, 1, i * 60deg) for i in 0..6]);";
    assert_eq!(sprocket.matches(teeth).count(), 1);
    let of = |more: &str| {
        let welded = teeth.replace("let body", "let welded");
        let two = format!("{welded}\n    let body = move(union(welded, {more}), 0mm, 0mm, 0mm);");
        sprocket.replace(teeth, &two)
    };
    let round = "cylinder(17mm, 5mm, datum_z())";
    let lug = "move(box(3mm, 3mm, 5mm), 6mm, -1.5mm, 0mm)";
    for (name, more, symmetric) in [("round", round, true), ("lug", lug, false)] {
        let f = write(&format!("sprocket_{name}"), &of(more));
        let (code, stdout, stderr) = run(&["simulate", "--motion", &f]);
        assert_eq!(code, Some(0), "{stdout}\n{stderr}");
        let said = stdout.contains("symmetric under that turn: checked over the pattern period");
        assert_eq!(said, symmetric, "{stdout}");
    }
}

#[test]
fn a_sprocket_with_the_wrong_tooth_count_hits_the_links() {
    let f = write("sprocket5", &sprocket(5, 72, "r"));
    let (code, stdout, stderr) = run(&["simulate", "--motion", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(stdout.contains("NOT symmetric"), "{stdout}");
    assert!(
        stderr.contains("[E0759]") && stderr.contains("a wheel must MESH the chain"),
        "{stderr}"
    );
}

#[test]
fn a_sprocket_with_the_wrong_pitch_radius_drifts_into_the_links() {
    // 25.5 mm: close enough to meet the 26 mm wrap, but it turns 61.3° per pitch instead
    // of 60°, so its teeth walk into the sockets as the chain runs.
    let f = write("sprocket_r", &sprocket(6, 60, "25.5mm"));
    let (code, stdout, stderr) = run(&["simulate", "--motion", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(stdout.contains("turns 61.302° per pitch"), "{stdout}");
    assert!(stderr.contains("[E0759]"), "{stderr}");
    // Far off the wrap, the pitch circle does not meet the path at all: E0751 at check.
    let f = write("sprocket_r22", &sprocket(6, 60, "22mm"));
    let (code, stdout, stderr) = run(&["check", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stderr.contains("[E0751]") && stderr.contains("pitch circle"),
        "{stderr}"
    );
}

/// Review W6-1: the idler slides with the tensioner on the part its seat connector joins it
/// to; an END STOP in its way is hit only at the phases where the tensioner pushes it there
/// (built at a phase where it is clear, `check` / `assembly` are green).
#[test]
fn an_idler_that_slides_into_an_end_stop_is_caught_by_simulate_motion() {
    let src = source()
        .replace(
            "    let body = fuse(plate, post);",
            "    let stop = move(box(2mm, 6mm, 3mm), l / 2 + 6.8mm, -3mm, floor);\n    \
             let body = fuse(fuse(plate, post), stop);",
        )
        .replace("0mm, slide);", "38.985mm, slide);");
    let f = write("endstop", &src);
    let (code, stdout, stderr) = run(&["check", &f]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    let (code, stdout, stderr) = run(&["simulate", "--motion", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("designed contact post on track: RUNS INTO it"),
        "{stdout}"
    );
    assert!(
        stderr.contains("[E0759]") && stderr.contains("runs into"),
        "{stderr}"
    );
}

/// A part pressed into TWO snap joints at once (a plate with two balls dropped onto a base
/// with two sockets — no ride): their insertion forces add up; at an 80 N hand-press limit
/// the pair needs ~126 N, so no order (review W6-3, kept outside rides).
#[test]
fn a_simultaneous_double_snap_outside_a_ride_still_sums_its_forces() {
    let src = "fn main() {
        process fdm;
        let j = ball_joint(10mm, 15deg, 80deg, snap, pla, 0.5N, 80N);
        let s1 = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
        let s2 = move(j.socket, 40mm, 0mm, 4mm + j.receiver_bottom);
        let base = fuse(move(box(50mm, 12mm, 4mm), 0mm, -6mm, 0mm), s1, s2);
        base.material = pla;
        let b1 = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
        let b2 = move(j.ball, 40mm, 0mm, 4mm + j.receiver_bottom);
        let top = move(box(50mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top);
        let plate = fuse(top, b1, b2);
        plate.material = pla;
        joint(s1, b1);
        joint(s2, b2);
        emit assembly(base, plate);
    }";
    let f = write("press2", src);
    let (code, stdout, stderr) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("NO-ORDER")
            && stdout.contains("through 2 snap joints at once, over the 80 N limit"),
        "{stdout}"
    );
}

/// The stand-in with a ROOF over its top run (glued to the base): an enclosed stretch of
/// channel the links cannot be lowered into. `gap` is the roof's clearance over the
/// ball links' bars; `assembly` the ride's assembly argument (`""` = the default lay-in).
fn roofed(gap: &str, assembly: &str) -> String {
    let src = source();
    let roof = "
/// A roof over the top run (its own frame: the origin on the plate top under the run's
/// middle): a 3 mm slab `gap` above the chain's top, held by an outer wall.
fn roof(top: Length, gap: Length, floor: Length) -> Solid {
    let h = top + gap - floor;
    let slab = move(box(16mm, 32mm, 3mm), -8mm, -12mm, h);
    let wall = move(box(16mm, 4mm, h), -8mm, 16mm, 0mm);
    let body = fuse(slab, wall);
    provide(body.seat, Seat { d: 14mm }, box(1mm, 1mm, 1mm));
    return body;
}

fn main() {";
    let out = src
        .replacen("\nfn main() {", roof, 1)
        .replace(
            "    provide(body.idler_seat, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), l / 2, 0mm, floor));",
            "    provide(body.idler_seat, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), l / 2, 0mm, floor));
    provide(body.roof_seat, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), 0mm, r, floor));",
        )
        .replace(
            "    let track = base(l, r, -(4mm + j.receiver_bottom) - 4.5mm);",
            &format!(
                "    let floor = -(4mm + j.receiver_bottom) - 4.5mm;
    let track = base(l, r, floor);
    let cover = roof(j.mover_top + 4mm, {gap}, floor);
    glue(track.roof_seat, cover.seat);"
            ),
        )
        .replace("assembly(track, post, a0,", "assembly(track, post, cover, a0,")
        .replace("0mm, slide);", &format!("0mm, slide{assembly});"));
    assert!(
        out.contains("cover.seat") && out.contains("roof_seat"),
        "the stand-in moved"
    );
    out
}

/// B1: a chain in an ENCLOSED channel cannot be laid in from above (E0764, pointing at
/// threading); `thread_from(entry)` feeds it in where the channel is open and pulls it along
/// the path with the tensioner at its slack end — certified clear, every joint in range.
#[test]
fn an_enclosed_channel_is_threaded_from_its_entry() {
    let laid = write("roof_laid", &roofed("3mm", ""));
    let (code, stdout, stderr) = run(&["assembly", &laid]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stderr.contains("[E0764]")
            && stderr.contains("cannot be laid into the track")
            && stderr.contains("thread_from(entry)"),
        "{stderr}"
    );
    let threaded = write("roof_thread", &roofed("3mm", ", thread_from(200mm)"));
    let (code, stdout, stderr) = run(&["assembly", &threaded]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    for want in [
        "snapped together open one joint at a time (7 snaps, each clear)",
        "threaded in at the entry (s = 200 mm; 2 links (the head-most of each kind) clear there)",
        "pulled along the path head first until the head is back at the entry",
        "the tensioner held at its slack end (t = -6 mm)",
        "certified clear of the structure where it differs from the circulation",
        "Every joint stayed in range. The remaining poses use the required circulation clearance",
        "closed by one snap at the tensioner's slack end",
    ] {
        assert!(stdout.contains(want), "missing `{want}`:\n{stdout}");
    }
}

/// A roof that does not clear the chain: the threaded link runs into it along the path.
#[test]
fn a_channel_too_low_to_thread_through_is_e0765() {
    let f = write("roof_low", &roofed("-0.5mm", ", thread_from(200mm)"));
    let (code, stdout, stderr) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stderr.contains("[E0765]")
            && stderr.contains("threaded along the path from the entry (s = 200 mm")
            && stderr.contains("runs into cover"),
        "{stderr}"
    );
}

/// An entry under the roof: the links cannot go in there.
#[test]
fn a_threading_entry_where_the_channel_is_closed_is_e0764() {
    let f = write("roof_entry", &roofed("3mm", ", thread_from(93mm)"));
    let (code, stdout, stderr) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stderr.contains("[E0764]")
            && stderr.contains("cannot be put into the track at the entry")
            && stderr.contains("(s = 93 mm)"),
        "{stderr}"
    );
    assert!(!stderr.contains("[E0765]"), "{stderr}");
    // The pull along the path waits for a clear entry (it is not run: no E0765 either way).
    assert!(
        stdout.contains("its pull along the path is checked once the entry is clear"),
        "{stdout}"
    );
}

/// `drop_in(direction)`: every link lowered along one declared direction.
#[test]
fn a_declared_drop_in_direction_lowers_every_link_along_it() {
    let f = write(
        "drop_in",
        &source().replace("0mm, slide);", "0mm, slide, drop_in((0, 0, -1)));"),
    );
    let (code, stdout, stderr) = run(&["assembly", &f]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("dropped into the track along the declared direction (8 links clear)"),
        "{stdout}"
    );
}

/// The stand-in under a ROOF over the whole track, 1 mm above the chain (reaching 50 mm past
/// the top run: a flat side slot), threaded in sideways (review probe `p1c_full_roof`).
fn full_roof(gap: &str, assembly: &str) -> String {
    let roof = "
/// A ROOF over the whole track, `gap` above the chain's top, reaching 50 mm past the top run
/// on the +Y side (a flat side slot), held by a wall beyond the bottom run. Origin: the
/// plate top under the loop's centre.
fn roof(top: Length, gap: Length, floor: Length) -> Solid {
    let h = top + gap - floor;
    let slab = move(box(100mm, 130mm, 3mm), -50mm, -50mm, h);
    let wall = move(box(100mm, 4mm, h), -50mm, -55mm, 0mm);
    let body = fuse(slab, wall);
    provide(body.seat, Seat { d: 14mm }, box(1mm, 1mm, 1mm));
    return body;
}

fn main() {";
    let out = source()
        .replace(
            "    let post = move(cylinder(14mm, 25mm, datum_z()), -l / 2, 0mm, floor);",
            "    let post = move(cylinder(14mm, 15mm, datum_z()), -l / 2, 0mm, floor);",
        )
        .replace(
            "fn idler() -> Solid {\n    let body = cylinder(14mm, 25mm, datum_z());",
            "fn idler() -> Solid {\n    let body = cylinder(14mm, 15mm, datum_z());",
        )
        .replacen("\nfn main() {", roof, 1)
        .replace(
            "    provide(body.idler_seat, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), l / 2, 0mm, floor));",
            "    provide(body.idler_seat, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), l / 2, 0mm, floor));
    provide(body.roof_seat, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, floor));",
        )
        .replace(
            "    let track = base(l, r, -(4mm + j.receiver_bottom) - 4.5mm);",
            &format!(
                "    let floor = -(4mm + j.receiver_bottom) - 4.5mm;
    let track = base(l, r, floor);
    let cover = roof(j.mover_top + 4mm, {gap}, floor);
    glue(track.roof_seat, cover.seat);"
            ),
        )
        .replace("assembly(track, post, a0,", "assembly(track, post, cover, a0,")
        .replace("0mm, slide);", &format!("0mm, slide{assembly});"));
    assert!(
        out.contains("cover.seat") && out.contains("15mm, datum_z()"),
        "the stand-in moved"
    );
    out
}

/// Review W6b-closing (probe `p1c_full_roof`): the chain threads in through a side slot
/// under a roof 1 mm above it, but the closing joint's mover needs its 9.378 mm insertion
/// stroke of room along the snap axis — the slack alone does not make the closing snap
/// possible: E0767, naming the roof.
#[test]
fn a_closing_snap_without_room_for_its_stroke_is_e0767() {
    let f = write(
        "full_roof",
        &full_roof("1mm", ", thread_from(93mm, (0, -1, 0))"),
    );
    let (code, stdout, stderr) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stderr.contains("[E0767]")
            && stderr.contains("cannot rise its 9.378 mm insertion stroke")
            && stderr.contains("runs into cover"),
        "{stderr}"
    );
    // The open stand-in closes with room to spare (and says where).
    let (code, stdout, stderr) = run(&["assembly", stand_in().to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains(
            "closed by one snap at the tensioner's slack end (at s = 0 mm its mover rises the \
             9.378 mm insertion stroke along the snap axis clear of the structure and the chain)"
        ),
        "{stdout}"
    );
}

/// The sprocket stand-in with 2 mm teeth (review probes `spn_ctrl` / `spn_rot`).
fn narrow_sprocket() -> String {
    sprocket(6, 60, "r").replace(
        "move(box(15mm, 4mm, j.receiver_bottom - 3.5mm), 7mm, -2mm, 10mm)",
        "move(box(15mm, 2mm, j.receiver_bottom - 3.5mm), 7mm, -1mm, 10mm)",
    )
}

/// The same track with its path points starting mid-way round the right-hand wrap (the
/// tensioner's points, the build phase and the entry renumbered to match).
fn rotated_path(s: &str) -> String {
    let mut s = s.to_string();
    for (from, to) in [
        (
            "    return closed_point_path(concat(right, left), (0, 0, 1));",
            "    let ra = [(l / 2 + r * sin(i * 22.5deg), -r * cos(i * 22.5deg), 0mm) for i in 4..9];
    let rb = [(l / 2 + r * sin(i * 22.5deg), -r * cos(i * 22.5deg), 0mm) for i in 0..4];
    return closed_point_path(concat(concat(ra, left), rb), (0, 0, 1));",
        ),
        (
            "tensioner([0, 1, 2, 3, 4, 5, 6, 7, 8], (1, 0, 0), -6mm, 4mm, post);",
            "tensioner([0, 1, 2, 3, 4, 14, 15, 16, 17], (1, 0, 0), -6mm, 4mm, post);",
        ),
        (
            "[a0, b1, a2, b3, a4, b5, a6, b7], 0mm, slide,",
            "[a0, b1, a2, b3, a4, b5, a6, b7], 13.614mm, slide,",
        ),
    ] {
        assert_eq!(s.matches(from).count(), 1, "{from}");
        s = s.replace(from, to);
    }
    s
}

/// Review W6b-wheel (probes `spn_ctrl` / `spn_rot`): threading over a sprocket does not
/// depend on where the path's points start — the wheel engages at its wrap (found
/// geometrically) and turns with the head from there, so the same sprocket and entry pass
/// both ways round (the rotated one used to park the wheel until mid-wrap: a false E0765).
#[test]
fn threading_over_a_sprocket_does_not_depend_on_the_paths_start() {
    let base = narrow_sprocket();
    let ctrl = base.replace("(0, 0, 1), r)]);", "(0, 0, 1), r)], thread_from(150mm));");
    let rot = rotated_path(&base).replace(
        "(0, 0, 1), r)]);",
        "(0, 0, 1), r)], thread_from(109.16mm));",
    );
    for (stem, src) in [("spn_ctrl", ctrl), ("spn_rot", rot)] {
        assert!(src.contains("thread_from("), "{stem}");
        let f = write(stem, &src);
        let (code, stdout, stderr) = run(&["assembly", &f]);
        assert_eq!(code, Some(0), "{stem}:\n{stdout}\n{stderr}");
        assert!(
            stdout.contains("pulled along the path head first") && !stderr.contains("[E0765]"),
            "{stem}:\n{stdout}\n{stderr}"
        );
    }
}

/// Review W6b-bearing (probe `crank_child`): a crank arm hanging on a roller wheel turns
/// with it — and here it sweeps into the chain on the wrap: E0759 at some phase.
#[test]
fn a_crank_hanging_on_a_wheel_turns_with_it() {
    let src = source()
        .replace(
            "    let post = move(cylinder(14mm, 25mm, datum_z()), -l / 2, 0mm, floor);\n    let body = fuse(plate, post);",
            "    let body = plate;\n    provide(body.left_seat, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), -l / 2, 0mm, floor));",
        )
        .replacen(
            "fn main() {",
            "fn roller() -> Solid {
    let body = cylinder(14mm, 25mm, datum_z());
    provide(body.seat, Seat { d: 14mm }, box(1mm, 1mm, 1mm));
    provide(body.arm_seat, Seat { d: 14mm }, box(1mm, 1mm, 1mm));
    return body;
}

fn crank() -> Solid {
    let body = move(box(12mm, 4mm, 2mm), 8mm, -2mm, 5mm);
    provide(body.seat, Seat { d: 14mm }, box(1mm, 1mm, 1mm));
    return body;
}

fn main() {",
            1,
        )
        .replace(
            "    let path = track_path(l, r);\n",
            "    let rl = roller();\n    let cr = crank();\n    glue(track.left_seat, rl.seat);\n    glue(cr.seat, rl.arm_seat);\n    let path = track_path(l, r);\n",
        )
        .replace(
            "0mm, slide);",
            "0mm, slide, [wheel(rl, (-l / 2, 0mm, 0mm), (0, 0, 1), r)]);",
        )
        .replace("assembly(track, post, a0,", "assembly(track, post, rl, cr, a0,");
    assert!(
        src.contains("glue(cr.seat, rl.arm_seat)"),
        "the stand-in moved"
    );
    let f = write("crank", &src);
    let (code, stdout, stderr) = run(&["simulate", "--motion", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stderr.contains("[E0759]") && stderr.contains("cr hits"),
        "{stdout}\n{stderr}"
    );
    assert!(stdout.contains("designed contact rl on track"), "{stdout}");
}

/// Review W6b-contact: a designed contact may not RUB — an end stop the idler post presses
/// ~0.1 mm into (≈ 0.7 mm³, which the old 1 mm³ press-fit allowance let pass) is E0759.
fn idler_with_stop(assembly: &str) -> String {
    source()
        .replace(
            "    let body = fuse(plate, post);",
            "    let stop = move(box(2mm, 6mm, 3mm), l / 2 + 7.2mm, -3mm, floor);\n    \
             let body = fuse(fuse(plate, post), stop);",
        )
        .replace("0mm, slide);", &format!("38.985mm, slide{assembly});"))
}

#[test]
fn an_idler_rubbing_its_end_stop_is_caught() {
    let src = idler_with_stop("");
    let f = write("endstop_rub", &src);
    let (code, stdout, stderr) = run(&["simulate", "--motion", &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("designed contact post on track: RUNS INTO it"),
        "{stdout}"
    );
}

/// Review W6b-gate: `build -o` refuses a design whose ride chain cannot be put together by
/// the chain's OWN code (here E0764: links under a roof cannot be laid in) — never the
/// generic E0737 that blames a joint's snap motion — and writes nothing.
#[test]
fn build_reports_the_chains_own_code_and_writes_nothing() {
    let f = write("roof_build", &roofed("3mm", ""));
    let out = PathBuf::from(&f).with_extension("step");
    let (code, stdout, stderr) = run(&["build", "-o", out.to_str().unwrap(), &f]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(
        stderr.contains("[E0764]") && !stderr.contains("[E0737]"),
        "{stderr}"
    );
    assert!(
        stderr.contains("a ride's chain cannot be put together — nothing was written"),
        "{stderr}"
    );
    assert!(!out.exists(), "nothing may be written");
}

/// B2 (motion speed): the LOCKED stand-in (cup links carrying their own lock collars) — one
/// kind for all cup links (their groups are identical constructions), so the pattern period;
/// a joint's own collar left to the joint proofs; green.
#[test]
fn the_locked_stand_in_simulates_its_pattern_period_green() {
    let p =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/stand_in_locked_chain.datum");
    let (code, stdout, stderr) = run(&["simulate", "--motion", p.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    for want in [
        "kinds K1: links 0, 2, 4, 6; K2: links 1, 3, 5, 7",
        "span: the link pattern's period",
        "0 colliding, 0 undecided",
        "verdict: PASS",
    ] {
        assert!(stdout.contains(want), "missing `{want}`:\n{stdout}");
    }
}

/// B2: the conveyor contract's `chain_bend` (real links + their lock collars on the
/// machine's 127.5 mm bend, a copy under tests/fixtures — the link count and pitch DERIVE
/// from the joint, 16 links at the W5c-review envelope): the pattern period, every pair
/// certified clear (its ball links vs their own joints' collars are the joint proofs').
#[test]
fn the_conveyor_chain_bend_simulates_green() {
    let p =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/conveyor_chain_bend/chain_bend");
    let (code, stdout, stderr) = run(&["simulate", "--motion", p.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    for want in [
        "MOTION: ride #0 — ",
        "span: the link pattern's period",
        "0 colliding, 0 undecided",
        "verdict: PASS",
    ] {
        assert!(stdout.contains(want), "missing `{want}`:\n{stdout}");
    }
}

/// Conveyor sprocket item 1: a sprocket with a lug every OTHER pitch (3 lugs, symmetric
/// under 2 tooth angles, not 1) carrying a crank arm above the chain (symmetric under no
/// turn) — threading still checks only the head-most link of each kind (per 2-tooth phase),
/// the crank by its turning envelope, never every link.
#[test]
fn threading_over_a_two_tooth_symmetric_sprocket_with_a_crank_checks_representatives() {
    let src = sprocket(3, 120, "r")
        .replace(
            "    let body = fuse(hub, ..[rotate(tooth, 0, 0, 1, i * 120deg) for i in 0..3]);",
            "    let body = fuse(hub, ..[rotate(tooth, 0, 0, 1, i * 120deg) for i in 0..3]);
    provide(body.crank_seat, Seat { d: 14mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, j.receiver_bottom + 6.5mm));",
        )
        .replacen(
            "fn main() {",
            "/// A crank: a shaft up from the sprocket's hub and an arm over the chain (6 mm clear).
fn crank(j: Joint) -> Solid {
    let h = j.mover_top + 12mm;
    let body = fuse(cylinder(6mm, h, datum_z()), move(box(25mm, 4mm, 3mm), 0mm, -2mm, h));
    provide(body.seat, Seat { d: 14mm }, box(1mm, 1mm, 1mm));
    return body;
}

fn main() {",
            1,
        )
        .replace(
            "    let post = idler(j);",
            "    let post = idler(j);\n    let arm = crank(j);\n    glue(post.crank_seat, arm.seat);",
        )
        .replace("assembly(track, post, a0,", "assembly(track, post, arm, a0,")
        .replace("(0, 0, 1), r)]);", "(0, 0, 1), r)], thread_from(150mm));");
    assert!(
        src.contains("glue(post.crank_seat, arm.seat)") && src.contains("thread_from(150mm)"),
        "the stand-in moved"
    );
    let f = write("two_tooth", &src);
    let (code, stdout, stderr) = run(&["assembly", &f]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("2 links (the head-most of each kind per 2-tooth phase of the wheels")
            && stdout.contains("arm by its turning envelope, every link's entry at its real turn"),
        "{stdout}"
    );
    let (code, stdout, stderr) = run(&["simulate", "--motion", &f]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("span: the link pattern's period"),
        "{stdout}"
    );
    assert!(
        stdout.contains("arm by its turning envelope over the pattern period"),
        "{stdout}"
    );
}

/// Open-chain B9: in the straight layout identical windows of link kinds share one snap /
/// lock verdict (the locked stand-in: 5 of its 7 snaps and 5 of its 7 locks reused), with
/// the same result.
#[test]
fn the_open_chain_reuses_identical_snap_and_lock_windows() {
    let p =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/stand_in_locked_chain.datum");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["assembly", p.to_str().unwrap()])
        .env("NO_COLOR", "1")
        .env("DATUM_ASSEMBLY_PROFILE", "1")
        // The reuse line is printed by the proofs themselves: a warm gate-verdict cache
        // (`~/.cache/datum/gate`, persistent outside a throwaway container) skips them.
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let (stdout, stderr) = (
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    );
    assert_eq!(out.status.code(), Some(0), "{stdout}\n{stderr}");
    assert!(
        stderr.contains("reused verdicts: 5 of 7 snaps, 5 of 7 locks"),
        "{stderr}"
    );
    assert!(
        stdout.contains("snapped together open one joint at a time (7 snaps, each clear"),
        "{stdout}"
    );
}

#[test]
fn per_part_export_of_a_ride_builds_each_part_alone_in_print_orientation() {
    // B22: `datum export` lowers one part at a time; a part with a `union` INSIDE it (here
    // the ball links' lightening holes, cut by one union tool) was solved as an assembly
    // of its own — a one-member graph the ride checks rejected (E0751) — so no ride design
    // could be exported.
    let src = union_link_stand_in();
    let path = write("export_union_link", &src);
    let out = tmp("export_union_link_parts");
    let (code, stdout, stderr) = run(&["export", &path, "-o", out.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(!stderr.contains("E0751"), "{stderr}");
    for part in [
        "track", "post", "a0", "b1", "a2", "b3", "a4", "b5", "a6", "b7",
    ] {
        assert!(out.join(format!("{part}.stl")).exists(), "{part}: {stdout}");
        assert!(out.join(format!("{part}.step")).exists(), "{part}");
    }
    // The ball links print upside down: their STLs are written turned.
    let b1 = stdout
        .lines()
        .find(|l| l.starts_with("part `b1`"))
        .expect("the b1 line");
    assert!(
        b1.contains("STL in print orientation, part (0, 0, -1) up"),
        "{b1}"
    );
}

/// The stand-in chain with its ball links' two lightening holes cut by ONE `union` tool (a
/// union INSIDE a part, like the conveyor's filleted ball link) and printed upside down.
fn union_link_stand_in() -> String {
    let src = source().replace(
        "    let bar = move(box(pitch + 12mm, 8mm, 4mm), -6mm, -4mm, j.mover_top);
    return (fuse(fuse(bar, rear), front), rear, front);",
        "    let holes = union(move(cylinder(3mm, 10mm, datum_z()), pitch / 2 - 4mm, 0mm, j.mover_top - 1mm),
                      move(cylinder(3mm, 10mm, datum_z()), pitch / 2 + 4mm, 0mm, j.mover_top - 1mm));
    let bar = cut(move(box(pitch + 12mm, 8mm, 4mm), -6mm, -4mm, j.mover_top), holes);
    let body = fuse(fuse(bar, rear), front);
    body.print_up = (0, 0, -1);
    return (body, rear, front);",
    );
    assert!(
        src.contains("let holes = union("),
        "the stand-in's ball link changed"
    );
    src
}

#[test]
fn a_load_case_on_a_ride_link_builds_the_link_alone() {
    // B21: FEM analyses a part in its own frame, lowered on its own — a ride link with a
    // union inside it could not be built ("link 0 of this ride is not its own member…",
    // W0804, never measured). The case now measures.
    let src = union_link_stand_in().replace(
        "    let chain = assembly(",
        "    let pull = joint_tension(b1, b1r, b1f, 20N);
    obligation(safety_factor(b1, pull) >= 1, fdm);
    let chain = assembly(",
    );
    assert!(src.contains("joint_tension(b1"));
    let path = write("fem_union_link", &src);
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["simulate", &path])
        .env("NO_COLOR", "1")
        .env("DATUM_FEM_CACHE", "off")
        .output()
        .expect("run datum");
    let (stdout, stderr) = (
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    );
    assert!(
        !stdout.contains("W0804") && !stderr.contains("W0804"),
        "{stdout}\n{stderr}"
    );
    assert!(!stdout.contains("could not be built"), "{stdout}");
    // The link was built, meshed and solved: a measured verdict (this bare stand-in link
    // has a sharp ball-to-bar corner, so its stress may not converge — W0802 names the
    // measured stresses at two mesh sizes; either is a real analysis of the part).
    let line = stdout
        .lines()
        .find(|l| l.contains("safety_factor(b1, pull) >= 1"))
        .unwrap_or_else(|| panic!("no verdict line\n{stdout}\n{stderr}"));
    assert!(
        line.starts_with("PASS") || line.contains("NOT CONVERGED"),
        "Gmsh is required (D10: FEM tests fail, never skip)\n{line}\n{stderr}"
    );
    assert!(
        line.contains(" at h = ") || line.starts_with("PASS"),
        "{line}"
    );
}

#[test]
fn written_threaded_rides_reuse_the_scoped_circulation_and_report_it_once() {
    let dir = tmp("thread_gate");
    let input = dir.join("chain.datum");
    let cache = dir.join("cache");
    let step = dir.join("chain.step");
    let run = |args: &[&str]| run_with_cache(args, Some(&cache));
    let src = roofed("3mm", ", thread_from(200mm)");
    std::fs::write(&input, &src).unwrap();
    let input = input.to_str().unwrap();
    let step = step.to_str().unwrap();

    let (code, stdout, stderr) = run(&["build", input, "-o", step, "--motion"]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(Path::new(step).is_file());
    assert!(
        stdout.contains("PASS: threading circulation proof"),
        "{stdout}"
    );
    assert_eq!(stdout.matches("MOTION: ride").count(), 1, "{stdout}");
    assert!(
        !stderr.contains("motion verdict reused from cache"),
        "{stderr}"
    );

    let (code, stdout, stderr) = run(&["verify", input, "--motion"]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert_eq!(stdout.matches("MOTION: ride").count(), 1, "{stdout}");
    assert!(
        stderr.contains("motion verdict reused from cache"),
        "{stderr}"
    );
}

#[test]
fn a_circulation_collision_blocks_all_threaded_writes() {
    // The slack-end pull clears the stop. Only the closed loop's motion drives
    // the idler far enough into its seat to hit the stop.
    // Fusion resolves the function called by the emitted binding.
    let src = idler_with_stop(", thread_from(200mm)")
        .replace("fn main() {\n    process fdm;", "fn conveyor() -> Part {")
        .replace("emit chain;", "return chain;");
    let src = format!("{src}\nfn main() {{ process fdm; emit conveyor(); }}\n");
    let input = write("thread_gate_collision", &src);
    let output = Path::new(&input).with_extension("step");
    let parts = Path::new(&input).with_file_name("parts");
    let cache = Path::new(&input).with_file_name("cache");
    for args in [
        vec!["assembly", &input],
        vec!["verify", &input],
        vec![
            "export",
            &input,
            "--target",
            "fusion",
            "-o",
            parts.to_str().unwrap(),
            "--allow-indeterminate",
        ],
        vec!["assembly", &input, "-o", output.to_str().unwrap()],
        vec!["build", &input, "-o", output.to_str().unwrap(), "--motion"],
        vec![
            "export",
            &input,
            "-o",
            parts.to_str().unwrap(),
            "--allow-indeterminate",
        ],
    ] {
        let (code, stdout, stderr) = run_with_cache(&args, Some(&cache));
        assert_eq!(code, Some(1), "{args:?}\n{stdout}\n{stderr}");
        assert!(stderr.contains("[E0759]"), "{args:?}\n{stdout}\n{stderr}");
        assert!(
            stdout.contains("FAIL: threading circulation proof"),
            "{stdout}"
        );
        assert!(!stderr.contains("[E0765]"), "{stderr}");
        if args == ["assembly", &input] {
            assert!(
                stdout.contains("pulled along the path head first"),
                "{stdout}"
            );
            assert!(stdout.contains("insertion order:"), "{stdout}");
        }
        assert!(!output.exists() && !parts.exists());
    }
}

#[test]
fn threaded_motion_and_export_use_the_chain_among_separate_emits() {
    let source = source().replace("0mm, slide);", "0mm, slide, thread_from(200mm));");
    for (name, emits) in [
        ("extra_first", "emit spare;\n    emit chain;"),
        ("chain_first", "emit chain;\n    emit spare;"),
    ] {
        let src = source.replace(
            "emit chain;",
            &format!("let spare = box(3mm, 4mm, 5mm);\n    {emits}"),
        );
        let input = write(name, &src);
        let path = Path::new(&input);
        let cache = path.with_file_name("cache");
        let (code, stdout, stderr) =
            run_with_cache(&["simulate", "--motion", &input], Some(&cache));
        assert_eq!(code, Some(0), "{stdout}\n{stderr}");
        assert_eq!(stdout.matches("MOTION: ride").count(), 1, "{stdout}");

        let compiled = datum_core::pipeline::compile_path(path);
        let root = compiled
            .emits
            .iter()
            .find(|e| e.name == "chain")
            .unwrap()
            .shape
            .unwrap();
        let entry = std::fs::read_dir(&cache)
            .unwrap()
            .next()
            .unwrap()
            .unwrap()
            .path();
        let entry: serde_json::Value =
            serde_json::from_slice(&std::fs::read(entry).unwrap()).unwrap();
        let key: serde_json::Value = serde_json::from_str(entry["key"].as_str().unwrap()).unwrap();
        assert_eq!(key["verdict"], "motion");
        assert_eq!(key["roots"], serde_json::json!([root.0]));

        let (code, stdout, stderr) = if name == "extra_first" {
            let parts = path.with_file_name("parts");
            let result = run_with_cache(
                &["export", &input, "-o", parts.to_str().unwrap()],
                Some(&cache),
            );
            assert!(parts.join("spare.stl").is_file(), "{result:?}");
            result
        } else {
            run_with_cache(&["build", &input, "--motion"], Some(&cache))
        };
        assert_eq!(code, Some(0), "{stdout}\n{stderr}");
        assert!(
            stderr.contains("motion verdict reused from cache"),
            "{stderr}"
        );
    }
}
