#![cfg(feature = "occt")]

use std::path::{Path, PathBuf};
use std::process::Command;

const FIXED: &str = include_str!("../../../examples/compression_spring.datum");

fn example(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(name)
}

fn run(source: &Path, command: &str, args: &[&str], code: i32) -> (String, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg(command)
        .arg(source)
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

#[test]
fn spring_reports_are_scoped_and_certify_the_whole_rail_stroke() {
    let fixed = example("compression_spring.datum");
    let travel = example("compression_spring_travel.datum");
    run(&fixed, "check", &[], 0);
    run(&travel, "check", &[], 0);
    let (fixed_report, _) = run(&fixed, "assembly", &[], 0);
    let (travel_report, _) = run(&travel, "assembly", &[], 0);
    let closing: Vec<_> = travel_report
        .lines()
        .filter(|l| l.contains("contacts spring"))
        .collect();
    assert_eq!(closing.len(), 2, "{travel_report}");
    for line in closing {
        let guide = line.find("Slide `plunger` onto its guide").unwrap();
        let contact = line.find("contacts spring").unwrap();
        let compress = line.find("Compress the spring").unwrap();
        assert!(guide < contact && contact < compress, "{line}");
    }
    let (motion, _) = run(&travel, "simulate", &["--motion"], 0);
    let rows = |report: &str| {
        report
            .lines()
            .filter(|l| {
                l.starts_with("spring #")
                    || l.starts_with("== assembly")
                    || l.contains("verified rail end stop")
            })
            .collect::<Vec<_>>()
            .join("\n")
    };
    insta::assert_snapshot!("compression_spring_assembly", rows(&fixed_report));
    insta::assert_snapshot!("compression_spring_travel_assembly", rows(&travel_report));
    assert!(!motion.contains("no rides to simulate"), "{motion}");
    assert!(
        motion.contains("39.794922 N at 32.000000 mm to 66.324870 N at 28.000000 mm"),
        "{motion}"
    );
    assert_eq!(
        motion.lines().filter(|l| l.starts_with("spring #")).count(),
        2
    );
}

#[test]
fn rail_engagement_during_compression_is_reported_at_that_stage() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("late-guide.datum");
    let fixture = include_str!("../../../examples/compression_spring_travel.datum")
        .replace("13mm, 42mm", "13mm, 36mm")
        .replace("4mm, 4mm, 43mm", "4mm, 4mm, 36mm");
    std::fs::write(&source, fixture).unwrap();
    let (out, _) = run(&source, "assembly", &[], 0);
    for line in out.lines().filter(|l| l.contains("contacts spring")) {
        let contact = line.find("contacts spring").unwrap();
        let guide = line.find("Slide `plunger` onto its guide").unwrap();
        let compressed = line.find("Continue to a total spring compression").unwrap();
        assert!(contact < guide && guide < compressed, "{line}");
    }
}

#[test]
fn spring_review_repros_reject_finished_bind_slack_and_stock_interference() {
    let fixtures = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/spring-review");
    for (name, command, args, code, measurement) in [
        ("slack_static", "assembly", &[][..], "E0834", "32.000000 mm"),
        (
            "slack_travel",
            "simulate",
            &["--motion"][..],
            "E0834",
            "32.000000 mm",
        ),
        (
            "bind_hidden",
            "simulate",
            &["--motion"][..],
            "E0833",
            "18.522000 mm",
        ),
        (
            "dmax_wall_unguided",
            "simulate",
            &["--motion"][..],
            "E0839",
            "32.000000 mm",
        ),
        (
            "dmax_wall_unguided",
            "assembly",
            &[][..],
            "E0839",
            "32.000000 mm",
        ),
    ] {
        let source = fixtures.join(format!("{name}.datum"));
        run(&source, "check", &[], 0);
        let (out, err) = run(&source, command, args, 1);
        assert!(
            err.lines()
                .any(|l| l.contains(code) && l.contains(measurement)),
            "{out}\n{err}"
        );
        assert!(!out.contains(" | certified force range"), "{out}");
    }
}

#[test]
fn acceptable_seat_offsets_use_the_finished_gap_for_mounting_and_force() {
    let mut source = include_str!("fixtures/spring-review/slack_static.datum")
        .replace("31.996mm, 6", "38mm, 6")
        .replace(">= 0.2N", "<= 39.9N");
    source = source.replace(
        "    // Finished seat faces are 32.000 mm apart: longer than L0 = 31.996 mm.\n",
        "",
    );
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("offset-seats.datum");
    std::fs::write(&path, source).unwrap();
    let (out, _) = run(&path, "assembly", &[], 0);
    assert!(out.contains("39.794922 N at 32.000000 mm"), "{out}");
    assert!(
        out.contains("Compress the spring by 6 mm with ≈ 39.79 N"),
        "{out}"
    );
}

#[test]
fn force_failure_blocks_every_writer_and_only_author_obligation_can_be_skipped() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("spring.datum");
    std::fs::write(&source, FIXED.replace("= 39N", "= 40N")).unwrap();
    let (_, err) = run(&source, "verify", &[], 1);
    assert!(err.contains("D0001"), "{err}");

    for (command, extra) in [
        ("build", &[][..]),
        ("assembly", &[][..]),
        ("export", &[][..]),
        ("export", &["--target", "fusion"][..]),
    ] {
        let artifact = if command == "export" {
            "parts"
        } else {
            "coil.step"
        };
        let path = dir.path().join(artifact);
        let mut args = vec!["-o", path.to_str().unwrap(), "--allow-indeterminate"];
        args.extend(extra);
        let (out, err) = run(&source, command, &args, 1);
        assert!(err.contains("D0001"), "{out}\n{err}");
        assert!(!path.exists());
    }
    let path = dir.path().join("skipped.step");
    let args = ["-o", path.to_str().unwrap(), "--no-check-obligations"];
    run(&source, "build", &args, 0);
    assert!(path.exists());

    // A guide can pass all static checks yet lack clearance in finished geometry.
    let bad_guide = FIXED
        .replace("13mm, 34mm", "14mm, 34mm")
        .replace("d: 13mm", "d: 14mm")
        .replace("13.6mm", "14.6mm");
    std::fs::write(&source, bad_guide).unwrap();
    run(&source, "check", &[], 0);
    let path = dir.path().join("blocked.step");
    let (_, err) = run(
        &source,
        "build",
        &["-o", path.to_str().unwrap(), "--no-check-obligations"],
        1,
    );
    assert!(err.contains("E0837"), "{err}");
    assert!(!path.exists());
}

#[test]
fn spring_force_near_the_threshold_needs_the_explicit_override() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("boundary.datum");
    std::fs::write(&source, FIXED.replace("= 39N", "= 39.794922N")).unwrap();
    let path = dir.path().join("boundary.step");
    let path_arg = path.to_str().unwrap();
    let (_, err) = run(&source, "build", &["-o", path_arg], 3);
    assert!(err.contains("D0002"), "{err}");
    assert!(!path.exists());
    run(
        &source,
        "build",
        &["-o", path_arg, "--allow-indeterminate"],
        3,
    );
    assert!(path.exists());
}

#[test]
fn documented_spring_examples_compile() {
    let language = include_str!("../../../LANGUAGE.md");
    let authoring = include_str!("../../../docs/AUTHORING.md");
    let dir = tempfile::tempdir().unwrap();
    for (name, doc, section) in [
        ("language", language, "### 9.6 Springs"),
        ("authoring", authoring, "### 6.14 A spring-loaded part"),
    ] {
        let (_, section) = doc.split_once(section).unwrap();
        let (_, start) = section.split_once("```datum\n").unwrap();
        let (snippet, _) = start.split_once("```").unwrap();
        let path = dir.path().join(format!("{name}.datum"));
        std::fs::write(&path, snippet).unwrap();
        run(&path, "check", &[], 0);
    }
}

#[test]
fn failure_inside_the_stroke_refuses_export_even_without_author_obligations() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("midstroke.datum");
    let travel = include_str!("../../../examples/compression_spring_travel.datum");
    let with_bind = travel
        .replace("28mm, 32mm, at", "17mm, 32mm, at")
        .replace("    let pressed = plunger_fixture(28mm);\n", "")
        .replace("    emit pressed;\n", "");
    std::fs::write(&source, with_bind).unwrap();
    run(&source, "check", &[], 0);
    let (_, err) = run(&source, "simulate", &["--motion"], 1);
    assert!(err.contains("E0833"), "{err}");
    let out = dir.path().join("parts");
    let (_, err) = run(
        &source,
        "export",
        &[
            "-o",
            out.to_str().unwrap(),
            "--no-check-obligations",
            "--allow-indeterminate",
        ],
        1,
    );
    assert!(err.contains("E0833"), "{err}");
    assert!(!out.exists());
}

#[test]
fn the_bom_buys_one_spring_per_machine_not_per_pose() {
    // Two poses of one machine (the same prints): one spring to buy.
    let (bom, _) = run(&example("compression_spring_travel.datum"), "bom", &[], 0);
    assert!(bom.contains("total: 1 line item, 1 part"), "{bom}");

    // A genuinely different second machine (a wider floor) buys its own spring.
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("two_machines.datum");
    let travel = include_str!("../../../examples/compression_spring_travel.datum");
    let two = travel
        .replace(
            "fn plunger_fixture(at: Length = 32mm) -> Part {",
            "fn plunger_fixture(at: Length = 32mm, w: Length = 36mm) -> Part {",
        )
        .replace("box(36mm, 24mm, 4mm)", "box(w, 24mm, 4mm)")
        .replace("plunger_fixture(28mm)", "plunger_fixture(28mm, 40mm)");
    assert_ne!(two, travel);
    std::fs::write(&source, two).unwrap();
    let (bom, _) = run(&source, "bom", &[], 0);
    assert!(bom.contains("total: 1 line item, 2 parts"), "{bom}");
}

// Value: protects=a second machine with the SAME prints but another purchased spring still
// buys its spring; fails_when=the BOM treats every root the print plan calls a repeated pose
// as buying nothing (the prints decide `same_machine`, not the springs); why_new=round-2
// review regression of the per-machine BOM count; seam=none; no_claim=spring force proofs.
#[test]
fn the_bom_buys_a_different_spring_on_the_same_prints() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("two_springs.datum");
    let travel = include_str!("../../../examples/compression_spring_travel.datum");
    let two = travel
        .replace(
            "fn plunger_fixture(at: Length = 32mm) -> Part {",
            "fn plunger_fixture(at: Length = 32mm, wire: Length = 2mm) -> Part {",
        )
        .replace(
            "compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh)",
            "compression_spring(wire, 16mm, 38mm, 6, spring_wire_dh)",
        )
        .replace("plunger_fixture(28mm)", "plunger_fixture(28mm, 2.2mm)");
    assert_ne!(two, travel);
    std::fs::write(&source, two).unwrap();
    let (bom, _) = run(&source, "bom", &[], 0);
    assert!(bom.contains("total: 2 line items, 2 parts"), "{bom}");
}

#[test]
fn a_printed_screw_in_another_deliverable_does_not_block_the_spring_assembly() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("spring_and_screw.datum");
    let travel = include_str!("../../../examples/compression_spring_travel.datum");
    let mixed = travel
        .replace("    let pressed = plunger_fixture(28mm);\n", "")
        .replace(
            "    emit pressed;\n",
            r#"    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 12mm), 1, 0, 0, 180deg), 110mm, 10mm, 10mm);
    let block = cut(move(box(20mm, 20mm, 10mm), 100mm, 0mm, 0mm), hole);
    let thread = move(printed_thread(6mm, 1mm, 5mm), 110mm, 10mm, 0mm);
    screw(hole, thread);
    emit assembly(block, thread);
"#,
        );
    assert!(mixed.contains("screw(hole, thread)"));
    std::fs::write(&source, mixed).unwrap();
    let (out, err) = run(&source, "assembly", &[], 0);
    assert!(
        !out.contains("W0832") && !err.contains("W0832"),
        "{out}\n{err}"
    );
}
