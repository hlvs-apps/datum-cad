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
