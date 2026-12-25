// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The bench itself: that it has its files in the repository, and that it sees a result that got worse.

use std::os::unix::fs::PermissionsExt;
use std::path::PathBuf;
use std::process::{Command, Output};
use std::sync::atomic::{AtomicUsize, Ordering};

fn bench() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../bench")
}

/// Runs a case of the bench with a program in the place of occt-probe that does what the shell lines say, against a file
/// of expected verdicts of its own.
fn run_against(expected: &str, case: &str, does: &str) -> Output {
    static NUMBER: AtomicUsize = AtomicUsize::new(0);
    let number = NUMBER.fetch_add(1, Ordering::Relaxed);
    let folder = std::env::temp_dir().join(format!("bench-test-{}-{number}", std::process::id()));
    std::fs::create_dir(&folder).unwrap();
    let (program, verdicts) = (folder.join("probe.sh"), folder.join("expected.tsv"));
    std::fs::write(&program, format!("#!/bin/sh\n{does}\n")).unwrap();
    std::fs::set_permissions(&program, std::fs::Permissions::from_mode(0o755)).unwrap();
    std::fs::write(&verdicts, expected).unwrap();
    let mut bench_run = Command::new("python3");
    bench_run.arg("-B").arg(bench().join("run.py")).arg("--probe").arg(&program).arg("--expected").arg(&verdicts).arg(case);
    let out = bench_run.output();
    for file in [&program, &verdicts] {
        std::fs::remove_file(file).unwrap();
    }
    std::fs::remove_dir(&folder).unwrap();
    out.unwrap()
}

fn is_worse_than(expected: &str, case: &str, does: &str) -> bool {
    let out = run_against(expected, case, does);
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(text.contains("1 cases in"), "{text}{}", String::from_utf8_lossy(&out.stderr));
    assert_eq!(out.status.success(), text.contains(" 0 worse than expected"), "{text}");
    !out.status.success()
}

/// Whether the bench fails when occt-probe says `lines` in a case that is expected to be right.
fn fails(case: &str, lines: &str) -> bool {
    is_worse_than("", case, &says(lines))
}

fn says(lines: &str) -> String {
    format!("cat <<'END'\n{lines}\nEND")
}

/// What occt-probe says about a body with this volume.
fn body(prefix: &str, volume: f64) -> String {
    let lines = format!(
        "solids 1\nfaces 4\nopen_shells 0\nloose 0\nvalid 1\nvolume_plain {volume}\nvolume {volume}\narea_plain 1000\narea 1000\n\
         face_types 4x4\npoints_wrong 0 of 300"
    );
    lines.lines().map(|l| format!("{prefix}{l}\n")).collect()
}

/// The two rings of the case rings-000-fuse, with this volume.
fn rings(volume: f64) -> String {
    format!("faces_a 1\n{}end ok", body("", volume))
}

const RINGS: &str = "rings-000-fuse";
const RINGS_VOLUME: f64 = 630.642065;

fn without(lines: &str, name: &str) -> String {
    assert!(lines.lines().any(|l| l.starts_with(name)));
    lines.lines().filter(|l| !l.starts_with(name)).collect::<Vec<_>>().join("\n")
}

#[test]
fn a_wrong_volume_fails_the_bench() {
    assert!(!fails(RINGS, &rings(RINGS_VOLUME)));
    assert!(fails(RINGS, &rings(640.0)));
}

/// A volume that is 0.05 % off is worse than a body that could not be checked.
#[test]
fn a_slightly_wrong_volume_fails_the_bench() {
    let (unchecked, off) = ("pairs\trings-000-fuse\tunchecked\tvalid unknown\t{}\n", rings(630.957));
    assert!(is_worse_than(unchecked, RINGS, &says(&off)));
    assert!(is_worse_than(unchecked, RINGS, &says(&off.replace("valid 1", "valid unknown: not ported"))));
    assert!(!is_worse_than(unchecked, RINGS, &says(&rings(RINGS_VOLUME))));
}

/// Whatever occt-probe is asked for has to be said: a line that is lost would hide a fault.
#[test]
fn a_lost_line_fails_the_bench() {
    let written = format!("{}written 1\n{}end ok", body("", 874.336294), body("back_", 874.336294));
    let meshed = format!(
        "{}mesh_volume 523\nmesh_crossings 0\nfaces_without_mesh 0\nmesh_off_surface 0.01\nmesh_off_formula 0.01\nend ok",
        body("", 523.598776)
    );
    let of_every_body = ["solids", "open_shells", "loose", "valid", "volume ", "volume_plain", "area ", "area_plain", "points_wrong"];
    let lines = |case: &'static str, said: &str, more: &[&'static str]| {
        assert!(!fails(case, said), "{case}");
        let lost: Vec<&str> = of_every_body.iter().chain(more).copied().filter(|name| !fails(case, &without(said, name))).collect();
        assert!(lost.is_empty(), "{case}: nobody misses {lost:?}");
    };
    lines(RINGS, &rings(RINGS_VOLUME), &[]);
    lines("step-box-with-bore", &written, &["back_solids", "back_valid", "back_area ", "back_points_wrong", "back_"]);
    lines("mesh-ball", &meshed, &["mesh_volume", "mesh_crossings", "faces_without_mesh", "mesh_off_surface", "mesh_off_formula"]);
}

/// A program that dies after the box has not done what it was asked for.
#[test]
fn a_crash_after_the_box_fails_the_bench() {
    let boxes = format!("{}box_plain -11 -11 -7 11 11 7\nbox_tight -11 -11 -7 11 11 7", body("", 1421.0));
    assert!(!fails("box-ring-tilted", &format!("{boxes}\nend ok")));
    assert!(is_worse_than("", "box-ring-tilted", &format!("{}\nexit 101", says(&boxes))));
    assert!(fails("box-ring-tilted", &boxes));
}

/// In a case that is wrong already a new fault, or one that grew, is worse.
#[test]
fn a_new_or_larger_fault_fails_the_bench() {
    let wrong = "pairs\trings-000-fuse\tWRONG\tvolume 640 for 630.6421\t{\"volume\": 9.36}\n";
    assert!(!is_worse_than(wrong, RINGS, &says(&rings(640.0))));
    assert!(!is_worse_than(wrong, RINGS, &says(&rings(635.0))));
    assert!(is_worse_than(wrong, RINGS, &says(&rings(645.0))));
    assert!(is_worse_than(wrong, RINGS, &says(&rings(640.0).replace("points_wrong 0", "points_wrong 5"))));
    assert!(is_worse_than(wrong, RINGS, &says(&rings(f64::NAN))));
}

#[test]
fn the_files_of_the_cases_are_in_the_repository() {
    let mut missing = vec![];
    for kind in ["issues", "cones", "calls"] {
        let cases = std::fs::read_to_string(bench().join(format!("cases/{kind}.jsonl"))).unwrap();
        for name in cases.split("{fixtures}/").skip(1).filter_map(|s| s.split('"').next()) {
            let there = |file: String| {
                let git = Command::new("git").current_dir(bench()).args(["ls-files", "--error-unmatch", &file]).output().unwrap();
                git.status.success()
            };
            if !there(format!("fixtures/{name}")) && !there(format!("fixtures/{name}.gz")) {
                missing.push(name.to_string());
            }
        }
    }
    missing.sort();
    missing.dedup();
    assert!(missing.is_empty(), "{missing:?}");
}

/// The volume without a tolerance (`BRepGProp::VolumeProperties(s, props)`) is not exact, so it cannot be held to the
/// formula as the other one is; but it may not become anything at all without a word.
#[test]
fn a_lost_volume_fails_the_bench() {
    let right = rings(RINGS_VOLUME);
    let line = |name: &str| right.lines().find(|l| l.starts_with(name)).unwrap().to_string();
    for (name, wrong) in [("volume_plain", "0"), ("volume_plain", "unknown: failed"), ("volume ", "0"), ("volume ", "unknown: failed")] {
        assert!(fails(RINGS, &right.replace(&line(name), &format!("{} {wrong}", name.trim()))), "{name} {wrong}");
    }
}

/// How far off the plain volume of a right body is, is written down: farther off is worse, or an error.
#[test]
fn a_plain_volume_that_is_farther_off_fails_the_bench() {
    let known = "pairs\trings-000-fuse\tinexact\tplain volume 611 for 630.6421\t{\"plain volume\": 19.2}\n";
    let plain = |v: &str| says(&rings(RINGS_VOLUME).replace(&format!("volume_plain {RINGS_VOLUME}"), &format!("volume_plain {v}")));
    assert!(!is_worse_than(known, RINGS, &plain("611.4")));
    assert!(!is_worse_than(known, RINGS, &plain("630.6")));
    for wrong in ["600", "NaN", "unknown: failed"] {
        assert!(is_worse_than(known, RINGS, &plain(wrong)), "{wrong}");
    }
}

/// What has no formula is held to what every body has: an area that a ball of the volume has at least, and one solid.
#[test]
fn a_wrong_area_or_number_of_solids_fails_the_bench() {
    let said = format!("{}back_{}written 1\nend ok", body("", 874.336294), body("back_", 874.336294).trim_start_matches("back_"));
    assert!(!fails("step-box-with-bore", &said));
    for (right, wrong) in [("\narea 1000", "\narea 0"), ("\narea 1000", "\narea 1001"), ("back_solids 1", "back_solids 2")] {
        assert!(said.contains(right) && fails("step-box-with-bore", &said.replacen(right, wrong, 1)), "{wrong}");
    }
}

#[test]
fn a_box_without_numbers_fails_the_bench() {
    let tight = format!("box_tight -11 -11 -7 11 11 7\n{}end ok", body("", 1421.0));
    assert!(!fails("box-ring-tilted", &format!("box_plain -11 -11 -7 11 11 7\n{tight}")));
    for plain in ["NaN NaN NaN NaN NaN NaN", "-11 -11", ""] {
        assert!(fails("box-ring-tilted", &format!("box_plain {plain}\n{tight}")), "{plain:?}");
    }
}

/// The common part of two bodies that do not touch has no solid; that has to be said, too.
#[test]
fn an_empty_common_part_is_told_from_no_answer() {
    assert!(!fails("86-02-common", "solids 0\nend ok"));
    for wrong in ["solids 1", "solids unknown: failed", "faces 0"] {
        assert!(fails("86-02-common", &format!("{wrong}\nend ok")), "{wrong}");
    }
}

/// A kind that is written wrong, in a script or by hand, is no bench that passed.
#[test]
fn a_bench_without_cases_fails() {
    assert!(!run_against("", "pears", "exit 0").status.success());
}
