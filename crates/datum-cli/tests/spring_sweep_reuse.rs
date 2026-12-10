//! The motion sweeps' finished-pose spring measurements reused across samples and sweeps
//! (`motion_check::springs`, `MeasureRecord`) through the real CLI: `datum assembly` on
//! `fixtures/spring_two_drivers.datum` prints the same report with the reuse on (the default,
//! with the geometry memo) and off (`DATUM_GEOM_MEMO=off`), and the reuse never hides a member
//! that moves into the spring. Requires the default `occt` feature.
#![cfg(feature = "occt")]

use std::path::Path;
use std::process::Command;

/// `datum assembly` on the fixture: (exit code, stdout, stderr without profile lines, the
/// per-sweep spring measurement counts `[measured, reused]`).
fn assembly(memo: bool) -> (Option<i32>, String, String, Vec<[usize; 2]>) {
    let fixture =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/spring_two_drivers.datum");
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("assembly")
        .arg(&fixture)
        .env("DATUM_GEOM_MEMO", if memo { "on" } else { "off" })
        // Both modes must really compute (never a gate verdict cached by another test).
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_ASSEMBLY_PROFILE", "1")
        .output()
        .expect("run datum");
    let stdout = String::from_utf8_lossy(&output.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&output.stderr);
    let (profile, report): (Vec<&str>, Vec<&str>) = stderr
        .lines()
        .partition(|line| line.starts_with("[assembly-profile]"));
    // "springs of joint N: X finished poses measured, Y reused"
    let counts = profile
        .iter()
        .filter_map(|line| {
            let rest = line
                .trim_start_matches("[assembly-profile]")
                .trim()
                .strip_prefix("springs of joint ")?;
            let (_, rest) = rest.split_once(": ")?;
            let (measured, rest) = rest.split_once(" finished poses measured, ")?;
            let reused = rest.strip_suffix(" reused")?;
            Some([measured.parse().ok()?, reused.parse().ok()?])
        })
        .collect();
    (output.status.code(), stdout, report.join("\n"), counts)
}

// Value: protects=a second driver (or a later sample) that moves only members far from a spring reuses the spring's finished-pose measurement, and a member that comes near the spring is measured again; fails_when=the reuse hides rail b's bar entering the coil at the end of its travel (E0839 missing with the memo on), or the report differs between the modes, or nothing is reused; why_new=no test compared the motion sweep's spring verdicts with and without the measurement reuse; seam=Scene::reuse_measure decides moved members by SpringReach (referenced members, box guards); no_claim=does not pin the reuse at machine scale or for compression springs (never reused unless nothing moved)
#[test]
fn spring_measurements_are_reused_only_where_no_member_comes_near() {
    let (on_code, on_out, on_err, on_counts) = assembly(true);
    let (off_code, off_out, off_err, off_counts) = assembly(false);
    assert_eq!(on_code, off_code, "{on_out}\n{off_out}");
    assert_eq!(on_out, off_out);
    assert_eq!(on_err, off_err);
    assert!(
        off_err.contains("working spring overlaps `b`"),
        "the bar enters the coil at the end of rail #1: {off_err}"
    );
    // Both rails reach the coil's finished poses: one count line per sweep in both modes.
    assert_eq!(off_counts.len(), 2, "{off_err}");
    assert_eq!(on_counts.len(), 2, "{on_err}");
    assert!(
        off_counts
            .iter()
            .all(|&[measured, reused]| measured > 0 && reused == 0),
        "every finished pose measured without the memo: {off_counts:?}"
    );
    // With the memo, poses with every rail far from the coil are reused; rail #1's end, with
    // the bar at the coil, is measured again (and fails, above, which ends the sweep).
    assert!(
        on_counts.iter().map(|[_, reused]| reused).sum::<usize>() > 0,
        "nothing reused with the memo on: {on_counts:?}"
    );
    assert!(
        on_counts.iter().all(|&[measured, _]| measured > 0),
        "every sweep measures at least once with the memo on: {on_counts:?}"
    );
}
