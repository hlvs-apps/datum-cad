#![cfg(feature = "occt")]

use std::path::Path;
use std::process::Command;

const CLIP: &str = include_str!("../../../examples/printed_living_hinge.datum");

fn run(source: &Path, command: &str, args: &[&str], code: i32) -> String {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([command])
        .arg(source)
        .args(args)
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .unwrap();
    let combined = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    assert_eq!(output.status.code(), Some(code), "{command}: {combined}");
    combined
}

fn design(dir: &tempfile::TempDir, source: &str) -> std::path::PathBuf {
    let path = dir.path().join("clip.datum");
    std::fs::write(&path, source).unwrap();
    path
}

fn without_obligation(source: &str) -> String {
    source.replace(
        "    obligation(spring_torque(hinge) >= 14N * 1mm, fdm);\n",
        "",
    )
}

#[test]
fn hinge_torque_and_prejoined_mounting() {
    let dir = tempfile::tempdir().unwrap();
    let input = design(&dir, CLIP);
    run(&input, "check", &[], 0);
    let output = run(&input, "assembly", &[], 0);
    assert!(
        output.contains("14.544410 N·mm at 0.174533 rad"),
        "{output}"
    );
    assert!(
        output.contains("roots PASS, clearance PASS, strength PASS"),
        "{output}"
    );
    assert!(output.contains("0.007272/0.021420 strain"), "{output}");
    assert!(output.contains("certified torque range"), "{output}");
    assert!(
        output.contains("Place the single relaxed print containing"),
        "{output}"
    );
    assert!(
        output.contains("measured spring torque 14.544410N·mm satisfies"),
        "{output}"
    );
}

#[test]
fn excessive_strain_and_incompatible_print_are_static_errors() {
    let dir = tempfile::tempdir().unwrap();
    let across = CLIP.replace(
        "lid.material = petg;",
        "lid.material = petg;\n    base.print_up = (1, 0, 0);\n    lid.print_up = (1, 0, 0);",
    );
    let path = design(&dir, &across);
    for command in ["check", "assembly"] {
        let output = run(&path, command, &[], 1);
        assert!(output.contains("[E0835]"), "{output}");
    }

    let mismatch = CLIP.replace(
        "lid.material = petg;",
        "lid.material = petg; lid.process = fdm { infill: 1.0 };",
    );
    let path = design(&dir, &mismatch);
    for command in ["check", "assembly"] {
        let output = run(&path, command, &[], 1);
        assert!(output.contains("[E0831]"), "{output}");
        assert!(output.contains("identical FDM settings"), "{output}");
    }

    let body = CLIP
        .split_once("-> Part {")
        .unwrap()
        .1
        .split_once("    return assembly(base, lid);")
        .unwrap()
        .0;
    let partial = format!(
        "struct WebEnd {{ w: Length }}\nfn main() {{ process fdm; let angle = 10deg; {body}\n    emit base;\n    emit assembly(base, lid);\n}}"
    );
    let path = design(&dir, &partial);
    let output = run(&path, "check", &[], 1);
    assert!(output.contains("[E0831]"), "{output}");
}

#[test]
fn finished_root_and_closed_loop_drift_are_rejected() {
    let dir = tempfile::tempdir().unwrap();
    let weak = CLIP.replace(
        "provide(lid.web, WebEnd { w: 8mm }, root)",
        "provide(lid.web, WebEnd { w: 8mm }, move(root, -0.5mm, 0mm, 0mm))",
    );
    let path = design(&dir, &weak);
    run(&path, "check", &[], 0);
    let output = run(&path, "assembly", &[], 1);
    assert!(output.contains("[E0741]"), "{output}");

    let looped = CLIP.replace(
        "    let hinge = flexure_joint",
        "    let locator = rotate(move(root, 12mm, 0mm, 0mm), 0, 0, 1, 10deg);\n    glue(provide(base.closure, WebEnd { w: 8mm }, locator), provide(lid.closure, WebEnd { w: 8mm }, root));\n    let hinge = flexure_joint",
    );
    let path = design(&dir, &looped);
    for command in ["check", "assembly"] {
        let output = run(&path, command, &[], 1);
        assert!(output.contains("[E0776]"), "{output}");
    }
}

#[test]
fn an_end_face_bond_alone_does_not_embed_either_hinge_root() {
    let dir = tempfile::tempdir().unwrap();
    let cases = [
        (
            "A",
            "let base = move(box(24mm, 7mm, 8mm), -24mm, -3.5mm, 0mm);",
            "let backing = move(box(23.9mm, 7mm, 8mm), -24mm, -3.5mm, 0mm);
             let neck = move(box(0.1mm, 1mm, 8mm), -0.1mm, -0.5mm, 0mm);
             let base = fuse(backing, neck);",
        ),
        (
            "B",
            "let jaw = move(box(22mm, 7mm, 8mm), 0mm, -3.5mm, 0mm);",
            "let backing = move(box(21.9mm, 7mm, 8mm), 0.1mm, -3.5mm, 0mm);
             let neck = move(box(0.1mm, 1mm, 8mm), 0mm, -0.5mm, 0mm);
             let jaw = fuse(backing, neck);",
        ),
    ];
    for (root, original, replacement) in cases {
        let path = design(&dir, &CLIP.replace(original, replacement));
        run(&path, "check", &[], 0);
        let output = run(&path, "assembly", &[], 1);
        assert!(output.contains("[E0741]"), "{output}");
        assert!(
            output.contains(&format!("living hinge root {root} failed embedment"))
                && output.contains("on each broad face"),
            "{output}"
        );
    }
}

#[test]
fn passive_hinge_settles_under_couple_and_unbounded_load_is_indeterminate() {
    let dir = tempfile::tempdir().unwrap();
    let passive = CLIP.replace("20deg, angle", "20deg").replace(
        "    let web = ",
        "    load(b, (0N, 0N, 0N), (0N * 1mm, 0N * 1mm, 14.544410N * 1mm));\n    let web = ",
    );
    let path = design(&dir, &passive);
    run(&path, "check", &[], 0);
    let output = run(&path, "assembly", &[], 0);
    assert!(
        output.contains("14.544410 N·mm at 0.174533 rad"),
        "{output}"
    );

    let off_plane = without_obligation(&CLIP.replace(
        "    let web = ",
        "    load(b, (0N, 0N, 1N));\n    let web = ",
    ));
    let path = design(&dir, &off_plane);
    run(&path, "check", &[], 0);
    let output = run(&path, "assembly", &[], 3);
    assert!(output.contains("[W0833]"), "{output}");
}

#[test]
fn a_connected_relaxed_print_is_shared_across_two_distinct_working_poses() {
    let dir = tempfile::tempdir().unwrap();
    let two = without_obligation(&CLIP.replace("    emit clip();", "    let closed = clip(0deg);\n    let open = clip(10deg);\n    emit closed;\n    emit open;"));
    let input = design(&dir, &two);
    let bom = run(&input, "bom", &[], 0);
    assert!(bom.contains("total: 1 line item, 1 part"), "{bom}");
    assert!(bom.contains("living hinge print"), "{bom}");
    let out = dir.path().join("prints");
    let output = run(&input, "export", &["-o", out.to_str().unwrap()], 0);
    assert!(output.contains("wrote 1 part"), "{output}");
    for name in ["base-lid-living-hinge.step", "base-lid-living-hinge.stl"] {
        let report = run(&out.join(name), "inspect", &[], 0);
        assert!(!report.contains("#2"), "{report}");
        assert!(report.contains("1 bod"), "{report}");
    }
    let closed = run(&out.join("closed.step"), "inspect", &[], 0);
    let open = run(&out.join("open.step"), "inspect", &[], 0);
    assert!(open.contains("living-hinge-web"), "{open}");
    assert!(open.contains("cylinder"), "{open}");
    assert_ne!(open, closed);

    let negative = without_obligation(&CLIP.replace("0deg, 20deg, angle", "-20deg, 0deg, -angle"));
    let other = design(&dir, &negative);
    let other_out = dir.path().join("negative");
    run(&other, "assembly", &[], 0);
    run(&other, "export", &["-o", other_out.to_str().unwrap()], 0);
    for name in ["base-lid-living-hinge.step", "base-lid-living-hinge.stl"] {
        assert_eq!(
            std::fs::read(out.join(name)).unwrap(),
            std::fs::read(other_out.join(name)).unwrap()
        );
    }
}

#[test]
fn fusion_freezes_the_web_and_connector_at_the_working_pose() {
    let dir = tempfile::tempdir().unwrap();
    let input = design(&dir, CLIP);
    let out = dir.path().join("fusion");
    let args = ["--target", "fusion", "-o", out.to_str().unwrap()];
    let output = run(&input, "export", &args, 0);
    assert!(
        output.contains("living-hinge-web") && output.contains("exact frozen spring body"),
        "{output}"
    );
    assert!(
        output.contains("frozen at its solved angle and curved translation"),
        "{output}"
    );
    let strict = run(
        &input,
        "export",
        &[args.as_slice(), &["--strict"]].concat(),
        1,
    );
    assert!(strict.contains("[E0920]"), "{strict}");
}

#[test]
fn the_two_halves_translate_together_when_the_print_bonds_to_a_fixture() {
    let dir = tempfile::tempdir().unwrap();
    let input = CLIP.replace("    return assembly(base, lid);", r#"
    let support = move(box(5mm, 12mm, 8mm), -29mm, -6mm, 0mm);
    support.material = petg;
    let bond = move(rotate(root, 0, 1, 0, 90deg), -28mm, 0mm, 4mm);
    glue(provide(support.bond, WebEnd { w: 8mm }, bond), provide(base.bond, WebEnd { w: 8mm }, bond));
    return assembly(support, base, lid);
"#);
    let path = design(&dir, &input);
    let result = run(&path, "assembly", &[], 0);
    assert!(result.contains("Insert the held print"), "{result}");
    assert!(result.contains("bond it to `support`"), "{result}");
}

#[test]
fn documentation_snippets_compile() {
    let dir = tempfile::tempdir().unwrap();
    let snippet = |md: &'static str, heading| {
        md.split_once(heading)
            .unwrap()
            .1
            .split_once("```datum\n")
            .unwrap()
            .1
            .split_once("```")
            .unwrap()
            .0
    };
    let language = snippet(
        include_str!("../../../LANGUAGE.md"),
        "#### Printed living hinges",
    );
    run(&design(&dir, language), "check", &[], 0);
    let authoring = snippet(
        include_str!("../../../docs/AUTHORING.md"),
        "#### A box with a printed living hinge",
    );
    let (top, rest) = language.split_once("    let web =").unwrap();
    let (_, end) = rest.split_once("    return assembly").unwrap();
    let integrated = format!("{top}{authoring}    return assembly{end}");
    run(&design(&dir, &integrated), "check", &[], 0);
}

#[test]
fn the_frozen_web_replays_against_datum_at_two_angles() {
    use datum_core::pipeline::CompileInput;
    use datum_core::units::{Dimension, Quantity};
    use datum_param::export::{lower, prepare, LowerOptions};
    use datum_param::lower::assembly::Placed;
    use datum_param::replay::{compare_with_datum, DatumMapping, DatumSource};
    use std::collections::BTreeMap;

    let source = without_obligation(CLIP);
    let input = CompileInput::Source(&source);
    for angle in [0.0_f64, 10.0] {
        let pins = BTreeMap::from([(
            "angle".into(),
            Quantity::new(angle.to_radians(), Dimension::Angle),
        )]);
        let prepared = prepare(input, None, &pins).unwrap();
        let mut backend = datum_occt::OcctBackend::new();
        let lowered = lower(&prepared, &mut backend, &LowerOptions::default()).unwrap();
        let web = lowered
            .plan
            .occurrences
            .iter()
            .position(|o| matches!(o.placed, Placed::Spring(_)))
            .unwrap();
        let mapping = DatumMapping {
            hardware: vec![(
                lowered.deliverable.paths[web].clone(),
                "living-hinge-web-1".into(),
            )],
            ..DatumMapping::default()
        };
        let deviations = compare_with_datum(
            &lowered.model,
            DatumSource {
                input,
                function: None,
            },
            &mapping,
            std::slice::from_ref(&pins),
            &mut backend,
        );
        assert!(deviations.is_empty(), "{deviations:?}");
    }
}
