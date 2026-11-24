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
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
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
            "    let stop = move(cylinder(6mm, 40mm, datum_z()), 0mm, -r - 15mm, -45mm);\n    let body = fuse(fuse(plate, post), stop);",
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
