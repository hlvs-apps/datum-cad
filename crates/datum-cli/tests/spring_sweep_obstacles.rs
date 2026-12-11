//! A printed coil's interval bound over a motion sweep against obstacles that are on neither
//! rigid side of the swept driver (`motion_check::springs`, `SweepProbe::printed_interval`):
//! a part the driver cannot reach, a passive linkage member near the coil, and a second
//! driver's part moving across the coil while the sweep holds the coil's seats still.
//! Requires the default `occt` feature.
#![cfg(feature = "occt")]

use std::fs;
use std::process::Command;

const BLOCK: &str = include_str!("fixtures/spring_still_block.datum");
const ROCKER: &str = include_str!("fixtures/spring_passive_rocker.datum");
const HELD: &str = include_str!("fixtures/spring_held_driver.datum");

/// `datum assembly` on `source`: (exit code, stdout, stderr), ANSI colours stripped.
fn assembly(source: &str) -> (Option<i32>, String, String) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    fs::write(&path, source).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("assembly")
        .arg(&path)
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_FEM_CACHE", "off")
        .env("NO_COLOR", "1")
        .output()
        .unwrap();
    let strip = |bytes: &[u8]| {
        let text = String::from_utf8_lossy(bytes);
        let mut out = String::with_capacity(text.len());
        let mut chars = text.chars();
        while let Some(c) = chars.next() {
            if c == '\u{1b}' {
                for c in chars.by_ref() {
                    if c.is_ascii_alphabetic() {
                        break;
                    }
                }
            } else {
                out.push(c);
            }
        }
        out
    };
    (
        output.status.code(),
        strip(&output.stdout),
        strip(&output.stderr),
    )
}

const UNBOUNDED: &str =
    "general spring capture or clearance between these poses has no certified travel bound";

/// Replace `from` (which must occur) by `to`.
fn edit(source: &str, from: &str, to: &str) -> String {
    assert!(source.contains(from), "{from}");
    source.replace(from, to)
}

// Value: protects=a part only set down (`rest`) on the ground's rigid side beside a printed coil, which nothing couples to the swept carriage, stands still in the sweep: its own box and solid bound it, so the coil's force range over the rail is certified; fails_when=a member on no rigid side whose rest leaves it neutral (no certified sampled travel) aborts the coil's interval bound (W0830 "no certified travel bound"), or the block is treated as still although it is set down on the moving carriage or turns on a free pivot; why_new=issue #28: the Verschalung's rods stand in blind holes of the bottom plate beside the coils and blocked every lift certificate; seam=Scene::stationary (the coupling graph from the moving side, never through the ground's side; only rests and fixing connectors in the still group) and passive_swept_clear's still case; no_claim=does not prove the block cannot slide on its own (a rest's in-plane freedom is the looseness report's), and keeps a part on a free pivot to its full turn
#[test]
fn a_block_set_down_beside_a_coil_stands_still_in_the_carriages_sweep() {
    let (_, report, diagnostics) = assembly(BLOCK);
    assert!(
        report.contains("certified force range for rail #0") && !report.contains("uncertified"),
        "{report}"
    );
    assert!(!diagnostics.contains(UNBOUNDED), "{diagnostics}");
    assert!(
        report.contains("PASS: motion of rail #0"),
        "the sweep's springs are its last open verdict: {report}"
    );

    // The same block set down on a shelf of the CARRIAGE: the rail moves it, and its rest
    // leaves its place on the shelf unbounded, so the coil's interval stays uncertified.
    let carried = edit(
        &edit(
            &edit(
                &edit(
                    BLOCK,
                    "let carriage = cut(box(34mm, 30mm, 3mm), bore);",
                    "let shelf = fuse(move(box(4mm, 4mm, 11mm), 30mm, 26mm, -11mm), \
                     move(box(8mm, 8mm, 1mm), 25mm, 25mm, -11mm));\n    \
                     let carriage = cut(fuse(box(34mm, 30mm, 3mm), shelf), bore);",
                ),
                "let block = box(5mm, 5mm, 8mm);",
                "let block = box(3mm, 3mm, 8mm);",
            ),
            "move(cylinder(1mm, 1mm, datum_z()), 24mm, 24mm, 3mm)",
            "move(cylinder(1mm, 1mm, datum_z()), 25mm, 25mm, -10mm)",
        ),
        "rest(provide(base.stand,",
        "rest(provide(carriage.stand,",
    );
    let (_, report, diagnostics) = assembly(&carried);
    assert!(
        report.contains("collision: 6 pair(s) clear, 0 colliding"),
        "{report}"
    );
    assert!(
        report.contains("uncertified force range for rail #0"),
        "{report}"
    );
    assert!(diagnostics.contains(UNBOUNDED), "{diagnostics}");

    // The block on a free PIVOT of the base instead: nothing moves it either, but it turns on
    // purpose, and its full turn reaches the coil, so the interval stays uncertified.
    let turning = edit(
        BLOCK,
        "rest(provide(base.stand, Seat { d: 1mm }, stand), provide(block.foot, Seat { d: 1mm }, foot));",
        "pivot(provide(base.stand, Seat { d: 1mm }, stand), provide(block.foot, Seat { d: 1.2mm }, foot));",
    );
    let (_, report, diagnostics) = assembly(&turning);
    assert!(
        report.contains("uncertified force range for rail #0"),
        "{report}"
    );
    assert!(diagnostics.contains(UNBOUNDED), "{diagnostics}");
}

// Value: protects=a passive linkage member (a rocker a loop turns) whose travelled box overlaps the printed coil's swept box but whose solid stays millimetres away is cleared by measuring its solid against the coil's swept tube at the samples, with each sample interval's certified travel; fails_when=an overlapping travelled box aborts the coil's interval bound (W0830), or the measured test clears a rocker that runs into the coil; why_new=issue #28: a Verschalung board's travelled box overlapped a coil's swept box by 2 mm at a corner and blocked the lift certificate; seam=passive_swept_clear (the per-interval separation against Envelope::build's swept tube); no_claim=does not clear a fastener riding a passive member (see spring_printed's nut test) or a leaf spring's obstacles this way
#[test]
fn a_passive_rocker_beside_a_coil_is_cleared_by_its_own_solid() {
    let (_, report, diagnostics) = assembly(ROCKER);
    assert!(
        report.contains("certified force range for rail #0") && !report.contains("uncertified"),
        "{report}"
    );
    assert!(!diagnostics.contains(UNBOUNDED), "{diagnostics}");

    // The coil moved onto the rocker's arc: the rocker reaches it at the end of the rail.
    let hit = edit(
        ROCKER,
        "return move(s, 45mm, -20mm, -3mm);",
        "return move(s, 47mm, 7mm, -3mm);",
    );
    let (_, report, diagnostics) = assembly(&hit);
    assert!(report.contains("FAIL: motion of rail #0"), "{report}");
    assert!(
        diagnostics.contains("working spring overlaps `rocker`"),
        "{diagnostics}"
    );
    assert!(
        report.contains("uncertified force range for rail #0"),
        "{report}"
    );
}

// Value: protects=a sweep holds every other driver at its pose, so a coil whose second seat rides such a held driver stands still in that sweep, and a part the swept driver moves across the coil's axis is cleared when its separation from the coil's tube at an end pose exceeds its whole travel; fails_when=the held driver's joint is counted free (the coil's seat on no rigid side: W0830 for every other sweep), or a part that crosses the coil between the witnessed poses is certified; why_new=issue #28: the Verschalung's motor rail sweep left the yoke (on the lift slide, held at 0) on no rigid side, and the motor moves across the coils; seam=Scene::rigid_sides with SweepPlan::held, and static_clear; no_claim=does not subdivide a long travel (a part closer than its whole travel stays uncertified)
#[test]
fn a_driver_held_at_its_pose_keeps_both_coil_seats_still() {
    let (_, report, diagnostics) = assembly(HELD);
    for driver in ["rail #0", "rail #1"] {
        assert!(
            report.contains(&format!("PASS: motion of {driver}")),
            "{driver}: {report}"
        );
        assert!(
            report.contains(&format!("| certified force range for {driver}")),
            "{driver}: {report}"
        );
    }
    assert!(!diagnostics.contains("W0830"), "{diagnostics}");

    // A 50 mm travel carries the cube through the coil between the witnessed poses (both
    // ends and the middle are clear of it): rail #1's interval stays uncertified.
    let through = edit(
        HELD,
        "x_bore), 0mm, 0.5mm, 0mm);",
        "x_bore), -50mm, 0mm, 0mm);",
    );
    let (_, report, diagnostics) = assembly(&through);
    assert!(
        report.contains("| certified force range for rail #0")
            && report.contains("| uncertified force range for rail #1"),
        "{report}"
    );
    assert!(
        diagnostics.contains(&format!("{UNBOUNDED} at driver #1")),
        "{diagnostics}"
    );
}
