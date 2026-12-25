// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The bench itself: that it has its files in the repository, and that it sees a result that got worse.

use std::os::unix::fs::PermissionsExt;
use std::path::PathBuf;
use std::process::{Command, Output};

fn bench() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../bench")
}

/// Runs a case of the bench with a program in the place of occt-probe that prints `says`.
fn run(case: &str, says: &str) -> Output {
    let file = std::env::temp_dir().join(format!("probe-{}-{}.sh", std::process::id(), says.len()));
    std::fs::write(&file, format!("#!/bin/sh\ncat <<'END'\n{says}\nEND\n")).unwrap();
    std::fs::set_permissions(&file, std::fs::Permissions::from_mode(0o755)).unwrap();
    let out = Command::new("python3").arg("-B").arg(bench().join("run.py")).arg("--probe").arg(&file).arg(case).output();
    std::fs::remove_file(&file).unwrap();
    out.unwrap()
}

/// What occt-probe says about the two rings of the case rings-000-fuse, with this volume.
fn rings(volume: f64) -> String {
    format!(
        "faces_a 1\nsolids 1\nfaces 4\nopen_shells 0\nloose 0\nvalid unknown: not ported\nvolume_plain {volume}\n\
         volume {volume}\narea 1\nface_types 4x4\npoints_wrong 0 of 300\nend ok"
    )
}

#[test]
fn a_wrong_volume_fails_the_bench() {
    let right = run("rings-000-fuse", &rings(630.642065));
    assert!(right.status.success(), "{}", String::from_utf8_lossy(&right.stdout));
    let wrong = run("rings-000-fuse", &rings(640.0));
    assert!(!wrong.status.success(), "{}", String::from_utf8_lossy(&wrong.stdout));
}

/// The volume is 0.05 % off, and the case expects `unchecked`, which counts as much as `inexact`.
#[test]
#[ignore = "fault: a volume that gets up to 0.1 % wrong passes in the 306 cases that expect `unchecked`"]
fn a_slightly_wrong_volume_fails_the_bench() {
    let r = run("rings-000-fuse", &rings(630.957));
    assert!(!r.status.success(), "{}", String::from_utf8_lossy(&r.stdout));
}

#[test]
#[ignore = "fault: three STEP files of the bench are not in the repository, .gitignore leaves out *.step"]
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
