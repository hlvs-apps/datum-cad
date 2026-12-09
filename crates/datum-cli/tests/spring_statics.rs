#![cfg(feature = "occt")]

use std::path::Path;
use std::process::Command;

const PLUNGER: &str = include_str!("../../../examples/spring_plunger.datum");
const CROSSING: &str = include_str!("fixtures/spring-statics/crossing_drivers.datum");

fn review_fixture(name: &str) -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/spring-review-p2")
        .join(name)
}

fn run(file: &Path, command: &str, args: &[&str], code: i32) -> (String, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg(command)
        .arg(file)
        .args(args)
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .unwrap();
    let stdout = String::from_utf8(output.stdout).unwrap();
    let stderr = String::from_utf8(output.stderr).unwrap();
    assert_eq!(
        output.status.code(),
        Some(code),
        "{command}\n{stdout}\n{stderr}"
    );
    (stdout, stderr)
}

// Value: protects=a settled sweep whose equilibrium is the kinematic one at every sample (no stop, the only free direction an unloaded flap's neutral turn) certifies its moving pairs like any loop; fails_when=every pair of a settled sweep is "settled relative travel has no certified bound" and the rail gets the settled-branch W0830 though nothing but the driver moves a part; why_new=no test swept a settled mechanism whose spring decides nothing; seam=SweepContext::kinematic_branch reads the cached settles' Equilibrium::kinematic; no_claim=does not pin the flap's retention or the spring's own interval bound
#[test]
fn a_settled_sweep_on_its_kinematic_branch_certifies_its_pairs() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("flap.datum");
    let source = include_str!("../../../examples/compression_spring_travel.datum")
        .replace(
            "    let base = fuse(floor, pin, key);",
            "    let post = move(box(2mm, 2mm, 18mm), -11.5mm, -11.5mm, 4mm);\n    let base = fuse(floor, pin, key, post);",
        )
        .replace(
            "    return assembly(base, plunger, keeper);",
            r#"    let flap = move(box(2mm, 2mm, 18mm), -11.5mm, -11.5mm, 22mm);
    let hinge = move(cylinder(2mm, 1mm, datum_z()), -10.5mm, -10.5mm, 22mm);
    pivot(provide(base.hinge, Seat { d: 2mm }, hinge), provide(flap.hinge, Seat { d: 2.6mm }, hinge));
    return assembly(base, plunger, keeper, flap);"#,
        )
        .replace(
            "    let extended = plunger_fixture(32mm);\n    let pressed = plunger_fixture(28mm);\n    emit extended;\n    emit pressed;",
            "    emit plunger_fixture(32mm);",
        );
    std::fs::write(&file, source).unwrap();
    let (out, err) = run(&file, "assembly", &[], 3);
    assert!(
        out.contains("(17 samples, 1 joint(s) moving with it): 3 moving pair(s) certified clear"),
        "{out}"
    );
    assert!(
        !out.contains("settled relative travel has no certified bound"),
        "{out}"
    );
    assert!(!err.contains("settled branch travel"), "{err}");
}

#[test]
fn a_plunger_settles_against_a_finished_cap_or_opens_under_load() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("plunger.datum");
    std::fs::write(&file, PLUNGER).unwrap();
    run(&file, "check", &[], 0);
    let (closed, _) = run(&file, "assembly", &[], 0);
    assert!(
        closed.contains("spring #0: 13.264974 N at 36.000000 mm"),
        "{closed}"
    );
    assert!(
        closed.contains("stop #1: 3.264974 N | active, preload-held"),
        "{closed}"
    );

    let opened = PLUNGER
        .replace("plunger(10N)", "plunger(20N)")
        .replace("stop_reaction(stop) >= 3N", "stop_reaction(stop) == 0N");
    std::fs::write(&file, &opened).unwrap();
    run(&file, "check", &[], 0);
    let (out, _) = run(&file, "assembly", &[], 0);
    assert!(
        out.contains("spring #0: 20.000000 N at 34.984540 mm"),
        "{out}"
    );
    assert!(
        out.contains("stop #1: 0.000000 N | open, finished gap 1.015460 mm"),
        "{out}"
    );

    let loose = opened
        .replace("13mm, 42mm", "13mm, 35.5mm")
        .replace("13mm, 14mm", "13mm, 7.5mm");
    std::fs::write(&file, loose).unwrap();
    run(&file, "check", &[], 0);
    let (_, err) = run(&file, "assembly", &[], 1);
    assert!(
        err.contains("LOOSE: part #1") && err.contains("E0844"),
        "{err}"
    );
}

#[test]
fn a_stop_cannot_pull_a_part_out_of_its_nest_and_carry_a_reaction() {
    for name in ["f_nest_tab.datum", "d_nest_pullout.datum"] {
        let file = review_fixture(name);
        for (command, args) in [("assembly", &[][..]), ("simulate", &["--motion"][..])] {
            let (out, err) = run(&file, command, args, 1);
            assert!(
                err.contains("E0841") && err.contains("without tension"),
                "{out}\n{err}"
            );
            assert!(
                !out.contains("PASS: stop_reaction") && !out.contains("preload-held"),
                "{out}"
            );
        }
    }

    let (out, err) = run(&review_fixture("g_control.datum"), "assembly", &[], 1);
    assert!(
        err.contains("E0366") && err.contains("LOOSE: part #3"),
        "{out}\n{err}"
    );
    assert!(
        out.contains("NOT RETAINED: part #3 nest lift-out"),
        "{out}\n{err}"
    );
    assert!(
        out.contains("stop #1: 3.264974 N | active, preload-held"),
        "{out}\n{err}"
    );
}

#[test]
fn a_rest_cannot_carry_an_uncertified_tipping_moment() {
    let (out, err) = run(&review_fixture("i_rest_tip.datum"), "check", &[], 1);
    assert!(
        err.contains("E0841") && err.contains("tipping moment"),
        "{out}\n{err}"
    );
}

#[test]
fn a_stop_held_by_operating_load_gets_no_preload_credit() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("no_spring.datum");
    let source = PLUNGER
        .replace(
            "spring_stop(provide(base.stop",
            "let lower_stop = spring_stop(provide(base.stop",
        )
        .replace("stop_reaction(stop)", "stop_reaction(lower_stop)");
    let without_spring = source.replace("spring(a, b, coil, spring_rod(guide, 0.7mm));", "");
    let with_spring = source.replace("plunger(10N)", "plunger(80N)");
    for (source, reaction) in [(without_spring, "10.000000"), (with_spring, "13.675130")] {
        std::fs::write(&file, source).unwrap();
        let (out, err) = run(&file, "assembly", &[], 0);
        assert!(
            out.contains(&format!("stop #0: {reaction} N | active, finished gap")),
            "{out}\n{err}"
        );
        assert!(!out.contains("preload-held"), "{out}\n{err}");
        assert!(
            out.contains("PASS: stop_reaction(lower_stop) >= 3N"),
            "{out}\n{err}"
        );
    }
}

#[test]
fn bearing_and_effort_gate_a_write_independently() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("plunger.datum");
    let step = dir.path().join("plunger.step");
    let step_arg = step.to_str().unwrap();
    let bad_bearing = PLUNGER.replace("upper, 0mm, 24mm, 0mm", "upper, -5mm, 24mm, 0mm");
    std::fs::write(&file, bad_bearing).unwrap();
    run(&file, "check", &[], 0);
    let (_, err) = run(&file, "assembly", &["-o", step_arg], 1);
    assert!(err.contains("E0838"), "{err}");
    assert!(!step.exists());
    let (_, err) = run(
        &file,
        "build",
        &["-o", step_arg, "--no-check-obligations"],
        1,
    );
    assert!(err.contains("E0838"), "{err}");
    assert!(!step.exists());

    std::fs::write(&file, PLUNGER.replace(">= 3N", ">= 4N")).unwrap();
    let (_, err) = run(&file, "build", &["-o", step_arg], 1);
    assert!(err.contains("D0001"), "{err}");
    assert!(!step.exists());
}

#[test]
fn a_prescribed_rail_reports_signed_force_and_certified_extrema() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("driver.datum");
    let fixture = PLUNGER
        .replace("rail(g, c, 0mm, 8mm)", "rail(g, c, 1mm, 7mm, 4mm)")
        .replace("plunger(10N)", "plunger(20N)")
        .replace("stop_reaction(stop) >= 3N", "drive_force(g, c) < -19N");
    std::fs::write(&file, fixture).unwrap();
    let (out, _) = run(&file, "simulate", &["--motion"], 0);
    assert!(out.contains("drive #0: -19.794922 N | certified"), "{out}");
}

#[test]
fn two_independent_driver_slices_do_not_certify_the_cell_between_them() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("crossing.datum");
    std::fs::write(&file, CROSSING).unwrap();
    run(&file, "check", &[], 0);
    let (out, err) = run(&file, "simulate", &["--motion"], 3);
    assert!(err.contains("W0830"), "{out}\n{err}");
    assert!(!err.contains("E0842"), "{err}");

    // The independently swept lines keep the other driver at zero.
    // The two small footprints coincide only around the joint pose (5, 5).
    std::fs::write(
        &file,
        CROSSING.replace("emit crossed();", "emit crossed(5mm, 5mm);"),
    )
    .unwrap();
    let (out, _) = run(&file, "assembly", &[], 1);
    assert!(
        out.lines()
            .any(|line| line.starts_with("FAIL: parts #1 / #2")),
        "{out}"
    );
}
