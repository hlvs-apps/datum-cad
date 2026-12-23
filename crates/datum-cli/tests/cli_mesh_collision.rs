//! The MESH collision (`datum_core::collide`) through the real CLI: the default run of
//! `datum assembly` really judges the sweeps on collision meshes, and what it reports of a path
//! rail's travel is right. That the report is the same, byte for byte, with every sample measured
//! by the kernel boolean (`DATUM_MESH_COLLISION=off`) is checked on every design by
//! `cli_every_design.rs`. The meshes can only disagree with the kernel within their measured
//! deviation, below any clearance those designs use, so the reports must be identical. Requires
//! the default `occt` feature.

use std::path::Path;
use std::process::Command;

mod designs;

use designs::{mechanism_fixtures, path_rail_barred, path_rail_clear, workspace};

/// `datum assembly <path>` with the meshes on or off: (exit code, stdout, stderr).
fn assemble(path: &Path, meshes: bool) -> (Option<i32>, String, String) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg("assembly").arg(path).current_dir(workspace());
    // Both modes must really run (never a gate verdict cached by another test).
    c.env("DATUM_GATE_CACHE", "off");
    c.env_remove("DATUM_ASSEMBLY_PROFILE");
    c.env_remove("DATUM_MESH_DEBUG");
    c.env("DATUM_MESH_COLLISION", if meshes { "on" } else { "off" });
    let out = c.output().expect("run datum assembly");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// The counts of a `mesh judge:` line ([`judge_counts`]).
#[derive(Clone, Copy, Debug, PartialEq, Default)]
struct Judged {
    meshes: u64,
    triangles: u64,
    apart: u64,
    touch: u64,
}

/// `datum assembly <path>` with `DATUM_ASSEMBLY_PROFILE=1`: the counts of the LAST
/// `mesh judge:` line on stderr (the process totals), and the line itself.
fn judge_counts(path: &Path, meshes: bool) -> (Judged, String) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg("assembly").arg(path).current_dir(workspace());
    c.env("DATUM_GATE_CACHE", "off");
    c.env("DATUM_ASSEMBLY_PROFILE", "1");
    c.env_remove("DATUM_MESH_DEBUG");
    c.env("DATUM_MESH_COLLISION", if meshes { "on" } else { "off" });
    let out = c.output().expect("run datum assembly");
    let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
    let line = stderr
        .lines()
        .rfind(|l| l.contains("mesh judge:"))
        .unwrap_or_else(|| panic!("no `mesh judge:` line with DATUM_ASSEMBLY_PROFILE=1:\n{stderr}"))
        .to_string();
    // "mesh judge: A apart, T touch, … ; K kernel sweeps; M meshes, …"
    let count = |label: &str| -> u64 {
        let words: Vec<&str> = line.split([',', ';', ':']).collect();
        words
            .iter()
            .find_map(|w| {
                let w = w.trim();
                w.strip_suffix(label).and_then(|n| n.trim().parse().ok())
            })
            .unwrap_or_else(|| panic!("no `{label}` count in `{line}`"))
    };
    let counts = Judged {
        meshes: count(" meshes"),
        triangles: count(" triangles"),
        apart: count(" apart"),
        touch: count(" touch"),
    };
    (counts, line)
}

// Value: protects=the parity test compares a run that really judges on meshes; fails_when=no part is meshed (or no pose is decided on the meshes) in the default mode, so both runs measure every sample with the kernel; why_new=the parity test passes whether or not a mesh is ever built; seam=none; no_claim=does not check the verdicts' correctness (the parity test does)
#[test]
fn the_mesh_judge_really_runs_in_the_default_mode() {
    let dir = designs::scratch("cli_mesh_collision");
    let fixtures = mechanism_fixtures(&dir);
    let pivot = fixtures
        .iter()
        .find(|p| p.file_stem().is_some_and(|s| s == "pivot"))
        .expect("the pivot fixture");
    let (judged, line) = judge_counts(pivot, true);
    assert!(judged.meshes > 0, "no part was meshed: {line}");
    assert!(
        judged.apart > 0 && judged.touch > 0,
        "no pose was decided on the meshes: {line}"
    );
    // Switched off, nothing is meshed: the parity test's two runs differ.
    let (judged, line) = judge_counts(pivot, false);
    assert_eq!(judged, Judged::default(), "{line}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// The `(s, overlap mm³)` a report's `… and `<part>` collide at driver` line gives.
fn collision_of(report: &str, part: &str) -> Option<(f64, f64)> {
    let line = report
        .lines()
        .find(|l| l.contains(&format!("and `{part}` collide at driver ")))?;
    let mut words = line.split("collide at driver ").nth(1)?.split_whitespace();
    let s = words.next()?.parse().ok()?;
    let overlap = words.next()?.trim_start_matches('(').strip_suffix("mm³")?;
    Some((s, overlap.parse().ok()?))
}

// Value: protects=the two things the short path rail is in the parity test for: the track's mesh is accepted at the first deflection only by the proven bound of its curved faces, and the carriage's kernel probes run against window clips of the track, whose verdicts are the right ones; fails_when=the bound proves nothing (the track is meshed again four times finer), or a window's clip loses what the carriage meets in it (the parity test misses that: both modes probe the same clips); why_new=nothing compared either on a path rail; seam=none; no_claim=a bound that is too small (mesh_bounds.rs)
#[test]
fn path_rail_travel_is_judged_on_the_meshes_and_in_windows() {
    let dir = designs::scratch("cli_mesh_collision");
    let write = |name: &str, src: String| {
        let p = dir.join(name);
        std::fs::write(&p, src).expect("write the fixture");
        p
    };
    let in_windows =
        |line: &str| line.contains(" window clips") && !line.contains(" 0 window clips");
    let clear = write("clear.datum", path_rail_clear());
    let (judged, line) = judge_counts(&clear, true);
    // BRepMesh's own figure for the track's walls is 0.024 mm, the limit 0.0125 mm. Meshed again,
    // the track alone has 27 000 triangles.
    assert!(judged.triangles < 15_000, "{line}");
    assert!(judged.apart > 300 && in_windows(&line), "{line}");
    let (code, out, err) = assemble(&clear, true);
    assert_eq!(code, Some(0), "{out}{err}");
    for want in [
        "PASS: motion of rail_along #0 from 5.600mm to 8.400mm",
        "along its path run-off — stopped by part #0",
        "along its path run-off — stopped by part #1",
    ] {
        assert!(out.contains(want), "missing {want:?} in\n{out}");
    }

    let barred = write("barred.datum", path_rail_barred());
    let (_, line) = judge_counts(&barred, true);
    assert!(in_windows(&line), "{line}");
    let (code, out, err) = assemble(&barred, true);
    assert_eq!(code, Some(1), "{out}{err}");
    // The front runs 2.5 mm ahead of the carriage's s, the bar's face 2.74 mm ahead of 8.5 mm.
    for (part, s, overlap) in [("pinion", 6.46, 0.0326), ("carriage", 8.80, 0.1002)] {
        let (at, v) = collision_of(&out, part).unwrap_or_else(|| panic!("no {part} in\n{out}"));
        assert!((at - s).abs() < 0.1, "{part} at s = {at}\n{out}");
        assert!(
            (v - overlap).abs() < 0.1 * overlap,
            "{part}: {v} mm³\n{out}"
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}
