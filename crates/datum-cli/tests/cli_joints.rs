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

// Value: protects=small detail on a joint's moving body (engraved letters, a grid of holes) does not slow its free-motion proof, and the report is the kernel's; fails_when=a body whose surface is proven clear is cut into pieces in the kernel again, or the surface proves what the kernel does not; why_new=twelve engraved letters made that proof eight times as slow; seam=DATUM_JOINT_PROFILE, DATUM_MESH_COLLISION; no_claim=the time itself
#[test]
fn detail_far_from_a_joint_needs_no_cut_of_the_body() {
    let dir = tmp("detail");
    // Twelve pockets in the top of the moving part's plate.
    let pockets =
        "union(..[move(cylinder(1mm, 2mm, datum_z()), i * 1.6mm, 0mm, 0mm) for i in 0..12])";
    let ball = pair(SNAP, false);
    let plate = "4mm + j.receiver_bottom + j.mover_top), ball)";
    assert!(ball.contains(plate));
    let ball = ball
        .replace("let hanger = fuse(", "let hanger = cut(fuse(")
        .replace(
            plate,
            &format!(
                "{plate}, move({pockets}, 1.2mm, 3mm, 6mm + j.receiver_bottom + j.mover_top))"
            ),
        );
    let hinge = format!(
        "fn main() {{
            process fdm;
            let j = hinge_joint(8mm, 12mm, -30deg, 30deg, keyed);
            let barrel = move(j.barrel, 0mm, 0mm, j.receiver_bottom);
            let a = fuse(move(box(14mm, 30mm, 4mm), -7mm, -15mm, -4mm), barrel);
            let pin = move(j.pin, 0mm, 0mm, j.receiver_bottom);
            let plate = move(box(30mm, 14mm, 3mm), -15mm, -7mm, j.receiver_bottom + j.mover_top);
            let b = cut(fuse(plate, pin), move({pockets}, -9mm, 3mm, 2mm + j.receiver_bottom + j.mover_top));
            joint(barrel, pin);
            emit assembly(a, b);
        }}"
    );
    // What is left to the kernel: nothing, and the cheeks between the pin and the plate.
    for (name, src, left) in [
        ("ball", ball, "[false, false]"),
        ("hinge", hinge, "[true, false]"),
    ] {
        let src = write(&dir, &format!("{name}.datum"), &src);
        let assembly = |env: &[(&str, &str)]| {
            let env = [&[("DATUM_GATE_CACHE", "off")], env].concat();
            run(&["assembly", &src], &env)
        };
        let (code, report, profile) = assembly(&[("DATUM_JOINT_PROFILE", "1")]);
        assert_eq!(code, Some(0), "{name}: {report}\n{profile}");
        let line = format!("surface (below, above left: {left})");
        assert!(profile.contains(&line), "{name}: no `{line}` in\n{profile}");
        let by_kernel = assembly(&[("DATUM_MESH_COLLISION", "off")]);
        assert_eq!((code, report), (by_kernel.0, by_kernel.1), "{name}");
    }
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

#[test]
fn a_blocked_assembly_motion_writes_nothing() {
    // Review 2 (probe): a bridge on the cup over the hanger — the ball cannot come down
    // through it (it must rise ~6 mm to clear the hooks), so the snap joint cannot be put
    // together. `build -o` used to PASS and write; now E0737, exit 1, nothing written.
    let dir = tmp("bridge");
    let src = pair(SNAP, false).replace(
        "let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock);",
        "let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, \
         move(box(20mm, 2mm, 4mm + j.receiver_bottom + j.mover_top + 6.2mm), 0mm, 7mm, 0mm), \
         move(box(20mm, 15mm, 1mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top + 5.2mm));",
    );
    let src = write(&dir, "bridge.datum", &src);
    let out = dir.join("bridge.stl");
    let (code, _, stderr) = run(&["build", &src, "-o", out.to_str().unwrap()], &[]);
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains("E0737"), "{stderr}");
    assert!(
        !out.exists(),
        "a joint that cannot be assembled must not be written"
    );
}

#[test]
fn a_blocked_keyed_turn_writes_nothing() {
    // Review 2: a post next to the hanger's bar stops its 90° assembly turn.
    let dir = tmp("keyedpost");
    let src = pair(KEYED, false).replace(
        "let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock);",
        "let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, \
         move(box(4mm, 4mm, 4mm + j.receiver_bottom + j.mover_top + 2mm), 16mm, 7mm, 0mm));",
    );
    let src = write(&dir, "post.datum", &src);
    let out = dir.join("post.stl");
    let (code, _, stderr) = run(&["build", &src, "-o", out.to_str().unwrap()], &[]);
    assert_eq!(code, Some(1), "{stderr}");
    assert!(
        stderr.contains("E0737") || stderr.contains("E0734"),
        "{stderr}"
    );
    assert!(!out.exists());
}

#[test]
fn a_socket_floating_off_its_part_writes_nothing() {
    // Re-review probe `floatsock`: the socket 1 mm above the cup's plate used to pass
    // every proof and write a TWO-piece cup.stl; now E0740, exit 1, nothing written.
    let dir = tmp("floatsock");
    let src = pair(SNAP, false).replace("4mm + j.receiver_bottom", "5mm + j.receiver_bottom");
    let src = write(&dir, "floatsock.datum", &src);
    let out = dir.join("floatsock.stl");
    let (code, stdout, stderr) = run(&["build", &src, "-o", out.to_str().unwrap()], &[]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(stderr.contains("E0740"), "{stderr}");
    assert!(stdout.contains(": FAIL"), "{stdout}");
    assert!(
        !out.exists(),
        "a detached joint feature must not be written"
    );
    let parts = dir.join("parts");
    let (code, _, _) = run(&["export", &src, "-o", parts.to_str().unwrap()], &[]);
    assert_eq!(code, Some(1));
    assert!(!parts.join("cup.stl").exists());
    let (code, _, stderr) = run(&["verify", &src], &[]);
    assert_eq!(code, Some(1), "{stderr}");
}

#[test]
fn a_joint_that_cannot_be_put_together_never_reads_pass() {
    // Re-review probe `trapped2`: a roof on posts over the hanger (clear of its whole
    // operating range, but too low for the ~10 mm the ball needs to leave the socket).
    // Every joint proof passes and only the insertion order fails (E0737): the joint
    // line used to read PASS next to the refusal; now it carries the insertion verdict.
    let dir = tmp("trapped");
    let src = pair(SNAP, false).replace(
        "let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock);",
        "let top = 4mm + j.receiver_bottom + j.mover_top + 8.5mm;
         let cup = fuse(move(box(20mm, 40mm, 4mm), 0mm, -20mm, 0mm), sock,
             move(box(20mm, 3mm, top + 1mm), 0mm, 17mm, 0mm),
             move(box(20mm, 3mm, top + 1mm), 0mm, -20mm, 0mm),
             move(box(20mm, 40mm, 1mm), 0mm, -20mm, top));",
    );
    let src = write(&dir, "trapped.datum", &src);
    let out = dir.join("trapped.stl");
    let (code, stdout, stderr) = run(&["build", &src, "-o", out.to_str().unwrap()], &[]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(stderr.contains("E0737"), "{stderr}");
    assert!(
        stdout.contains("joint #0 ball snap Ø10mm `cup` ⟵ `hanger`: FAIL"),
        "{stdout}"
    );
    assert!(!stdout.contains(": PASS"), "{stdout}");
    assert!(!out.exists());
    let (code, stdout, _) = run(&["assembly", &src], &[]);
    assert_eq!(code, Some(1));
    assert!(stdout.contains("intact        PASS"), "{stdout}");
    assert!(stdout.contains("assembly      FAIL"), "{stdout}");
    assert!(!stdout.contains("UNCONDITIONAL"), "{stdout}");
}

#[test]
fn an_unjoined_joint_feature_is_indeterminate_and_writes_nothing() {
    // Decision (re-review): a chain link that emits ONE link — its socket and ball
    // built in, never joined — used to write with exit 0. Its joint is not proven in
    // this design: W0723 stays a warning but blocks like an INDETERMINATE proof.
    let dir = tmp("onelink");
    let src = write(
        &dir,
        "link.datum",
        "fn main() {
            process fdm;
            let j = ball_joint(10mm, 20deg, 360deg, snap, pla);
            let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
            let ball = move(j.ball, 30mm, 0mm, 4mm);
            let link = fuse(move(box(40mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, ball);
            link.material = pla;
            emit link;
        }",
    );
    let (code, _, stderr) = run(&["check", &src], &[]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(stderr.contains("W0723"), "{stderr}");
    let out = dir.join("link.stl");
    let (code, stdout, stderr) = run(&["build", &src, "-o", out.to_str().unwrap()], &[]);
    assert_eq!(code, Some(3), "{stdout}\n{stderr}");
    assert!(stderr.contains("W0723"), "{stderr}");
    assert!(
        stdout.contains("unjoined `socket` of a ball snap Ø10mm: INDETERMINATE"),
        "{stdout}"
    );
    assert!(
        stdout.contains("the joint is not proven in this design"),
        "{stdout}"
    );
    assert!(
        !out.exists(),
        "an unproven joint feature must not be written"
    );
    let parts = dir.join("parts");
    let (code, _, _) = run(&["export", &src, "-o", parts.to_str().unwrap()], &[]);
    assert_eq!(code, Some(3));
    assert!(!parts.join("link.stl").exists());
    let (code, _, _) = run(&["verify", &src], &[]);
    assert_eq!(code, Some(3));
    // Allowed to write, still exit 3.
    let (code, _, stderr) = run(
        &[
            "build",
            &src,
            "-o",
            out.to_str().unwrap(),
            "--allow-indeterminate",
        ],
        &[],
    );
    assert_eq!(code, Some(3), "{stderr}");
    assert!(out.exists());
}

/// The B4 repro (W7 contract §9): a jointed assembly `c` (the ball part modelled at the
/// origin, placed under the socket by its joint) plus `extra` deliverables.
fn jointed_plus(extra_before: &str, extra_after: &str) -> String {
    format!(
        "fn main() {{ process fdm;
            {extra_before}
            let j = ball_joint(14mm, 20deg, 90deg, snap, pla, 0.25N, 50N);
            let s = move(j.socket, 30mm, 20mm, 8mm + j.receiver_bottom);
            let plate = fuse(box(60mm, 40mm, 8mm), s);
            let ball = j.ball;
            let k = fuse(move(box(30mm, 12mm, 5mm), -15mm, -6mm, j.mover_top), ball);
            joint(s, ball);
            let c = assembly(plate, k); c.material = pla;
            emit c;
            {extra_after}
        }}"
    )
}

#[test]
fn a_second_emit_keeps_every_joint_proven_in_its_own_deliverable() {
    // B4: any second `emit` made every joint of the jointed assembly `E0723` (the only
    // graph was the design's LAST unconsumed shape). Each deliverable now proves its own
    // joints — at `check`, before every write, in `verify` and in `assembly`'s table —
    // exactly as the single-emit design does.
    let dir = tmp("two_emits");
    let single = write(&dir, "single.datum", &jointed_plus("", ""));
    let (code, single_verify, stderr) = run(&["verify", &single], &[]);
    assert_eq!(code, Some(0), "{single_verify}\n{stderr}");
    for (name, before, after) in [
        ("after.datum", "", "emit cylinder(10mm, 10mm, datum_z());"),
        (
            "around.datum",
            "let pin = cylinder(10mm, 10mm, datum_z()); emit pin;",
            "emit cylinder(12mm, 4mm, datum_z());",
        ),
    ] {
        let src = write(&dir, name, &jointed_plus(before, after));
        let (code, _, stderr) = run(&["check", &src], &[]);
        assert_eq!(code, Some(0), "{name}: {stderr}");
        assert!(!stderr.contains("E0723"), "{name}: {stderr}");
        let (code, stdout, stderr) = run(&["verify", &src], &[]);
        assert_eq!(code, Some(0), "{name}: {stdout}\n{stderr}");
        assert!(
            stdout.contains("joint proofs: 1 joint(s) — 1 passed, 0 failed, 0 indeterminate"),
            "{name}: {stdout}"
        );
        // The proof table is the single-emit design's, line for line.
        let table = |s: &str| -> String {
            s.lines()
                .skip_while(|l| !l.starts_with("Joint proofs"))
                .collect::<Vec<_>>()
                .join("\n")
        };
        assert_eq!(table(&stdout), table(&single_verify), "{name}");
        let (code, stdout, stderr) = run(&["assembly", &src], &[]);
        assert_eq!(code, Some(0), "{name}: {stdout}\n{stderr}");
        assert!(stdout.contains("assembly      PASS"), "{name}: {stdout}");
        let parts = dir.join(format!("{name}-parts"));
        let (code, stdout, stderr) = run(&["export", &src, "-o", parts.to_str().unwrap()], &[]);
        assert_eq!(code, Some(0), "{name}: {stdout}\n{stderr}");
        assert!(
            stdout.contains("joint #0 ball snap Ø14mm `plate` ⟵ `k`: PASS"),
            "{name}: {stdout}"
        );
        for part in ["plate", "k", "cylinder"] {
            assert!(parts.join(format!("{part}.stl")).exists(), "{name}: {part}");
        }
    }
}
