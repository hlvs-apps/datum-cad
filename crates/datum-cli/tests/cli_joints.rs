//! W5 / D13 — retained-joint proofs ENFORCED by the CLI before anything is written:
//! a failing proof writes nothing (exit 1), an indeterminate one writes nothing (exit 3)
//! unless `--allow-indeterminate`; `verify` runs the proofs directly; `assembly` prints
//! the per-joint proof table; `check` warns about a keyed joint's conditional retention.

use std::path::{Path, PathBuf};
use std::process::Command;

fn tmp(stem: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("cli_joints_{stem}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create the test dir");
    dir
}

fn run(args: &[&str], env: &[(&str, &str)]) -> (Option<i32>, String, String) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.args(args);
    for (k, v) in env {
        c.env(k, v);
    }
    let out = c.output().expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// The hanging-ball chain link (see `crates/datum-occt/tests/joints.rs`), with `cup`
/// replaceable (`cut_open` removes the hooks after placing the socket).
fn pair(joint: &str, cut_open: bool) -> String {
    let cup = if cut_open {
        "cut(fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock), \
         move(cylinder(11.5mm, 20mm, datum_z()), 10mm, 0mm, 4mm + j.receiver_bottom))"
    } else {
        "fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock)"
    };
    format!(
        "fn main() {{
            process fdm;
            let j = {joint};
            let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
            let cup = {cup};
            cup.material = pla;
            let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
            let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball);
            hanger.material = pla;
            joint(sock, ball);
            emit assembly(cup, hanger);
        }}"
    )
}

const SNAP: &str = "ball_joint(10mm, 20deg, 360deg, snap, pla)";
const KEYED: &str = "ball_joint(10mm, 20deg, 30deg, keyed)";

fn write(dir: &Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write the source");
    p.display().to_string()
}

#[test]
fn a_proven_joint_builds_exports_and_assembles() {
    let dir = tmp("ok");
    let src = write(&dir, "pair.datum", &pair(SNAP, false));
    let out = dir.join("pair.step");
    let (code, stdout, stderr) = run(&["build", &src, "-o", out.to_str().unwrap()], &[]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(out.exists());
    assert!(
        stdout.contains("joint #0 ball snap Ø10mm `cup` ⟵ `hanger`: PASS"),
        "{stdout}"
    );
    let (code, stdout, stderr) = run(&["assembly", &src], &[]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("Joint proofs (worst-case tolerances):"),
        "{stdout}"
    );
    assert!(
        stdout.contains("retention     UNCONDITIONAL (snap)"),
        "{stdout}"
    );
    assert!(stdout.contains("cross-check   PASS"), "{stdout}");
    let (code, stdout, stderr) = run(&["verify", &src], &[]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
}

#[test]
fn a_failing_joint_writes_nothing() {
    let dir = tmp("fail");
    let src = write(&dir, "open.datum", &pair(SNAP, true));
    let out = dir.join("open.stl");
    let (code, _, stderr) = run(&["build", &src, "-o", out.to_str().unwrap()], &[]);
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains("E0735"), "{stderr}");
    assert!(!out.exists(), "a failing joint must not be written");
    let parts = dir.join("parts");
    let (code, _, stderr) = run(&["export", &src, "-o", parts.to_str().unwrap()], &[]);
    assert_eq!(code, Some(1), "{stderr}");
    assert!(
        !parts.exists() || std::fs::read_dir(&parts).unwrap().next().is_none(),
        "a failing joint must not be exported"
    );
    let step = dir.join("open.step");
    let (code, _, _) = run(&["assembly", &src, "-o", step.to_str().unwrap()], &[]);
    assert_eq!(code, Some(1));
    assert!(!step.exists());
    let (code, _, stderr) = run(&["verify", &src], &[]);
    assert_eq!(code, Some(1), "{stderr}");
}

#[test]
fn an_indeterminate_joint_writes_nothing_unless_allowed() {
    let dir = tmp("indet");
    let src = write(&dir, "pair.datum", &pair(SNAP, false));
    let out = dir.join("pair.stl");
    let off = [("DATUM_JOINT_KERNEL", "off")];
    let (code, _, stderr) = run(&["build", &src, "-o", out.to_str().unwrap()], &off);
    assert_eq!(code, Some(3), "{stderr}");
    assert!(stderr.contains("W0721"), "{stderr}");
    assert!(!out.exists());
    let (code, _, stderr) = run(
        &[
            "build",
            &src,
            "-o",
            out.to_str().unwrap(),
            "--allow-indeterminate",
        ],
        &off,
    );
    // Review 8: allowed to WRITE, but still exit 3 — the design was not verified.
    assert_eq!(code, Some(3), "{stderr}");
    assert!(out.exists());
    let parts2 = dir.join("parts2");
    let (code, _, _) = run(
        &[
            "export",
            &src,
            "-o",
            parts2.to_str().unwrap(),
            "--allow-indeterminate",
        ],
        &off,
    );
    assert_eq!(code, Some(3));
    assert!(parts2.join("cup.stl").exists());
    let parts = dir.join("parts");
    let (code, _, _) = run(&["export", &src, "-o", parts.to_str().unwrap()], &off);
    assert_eq!(code, Some(3));
    assert!(!parts.join("cup.stl").exists());
    let (code, _, _) = run(&["verify", &src], &off);
    assert_eq!(code, Some(3));
}

#[test]
fn keyed_retention_is_conditional_even_when_a_proof_is_indeterminate() {
    let dir = tmp("keyed_indet");
    let src = write(&dir, "keyed.datum", &pair(KEYED, false));
    let out = dir.join("k.stl");
    let (code, _, stderr) = run(
        &[
            "build",
            &src,
            "-o",
            out.to_str().unwrap(),
            "--allow-indeterminate",
        ],
        &[("DATUM_JOINT_KERNEL", "off")],
    );
    assert_eq!(code, Some(3), "{stderr}");
    assert!(stderr.contains("W0720"), "{stderr}");
}

#[test]
fn check_warns_about_keyed_conditional_retention() {
    let dir = tmp("keyed");
    let src = write(&dir, "keyed.datum", &pair(KEYED, false));
    let (code, _, stderr) = run(&["check", &src], &[]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(stderr.contains("W0720"), "{stderr}");
    assert!(
        stderr.contains("comes apart if twisted 90° about the neck"),
        "{stderr}"
    );
    // A full twist is the escape inside the range: rejected at check.
    let src = write(
        &dir,
        "spin.datum",
        &pair("ball_joint(10mm, 20deg, 360deg, keyed)", false),
    );
    let (code, _, stderr) = run(&["check", &src], &[]);
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains("E0731"), "{stderr}");
}
