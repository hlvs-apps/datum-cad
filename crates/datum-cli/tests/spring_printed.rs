#![cfg(feature = "occt")]

use std::fs;
use std::path::Path;
use std::process::Command;

const LEAF: &str = include_str!("../../../examples/printed_leaf_spring.datum");
const STEM: &str = include_str!("../../../examples/printed_leaf_stem.datum");
const COIL: &str = include_str!("../../../examples/printed_coil_spring.datum");
const EXPOSED_ROOT: &str = include_str!("fixtures/spring-review-p3e/leaf_exposedroot_fem.datum");
const COIL_FEM: &str = include_str!("fixtures/spring-review-p3e/coil_fem.datum");

fn run(source: &Path, command: &str, args: &[&str], code: i32) -> (String, String) {
    run_with(source, command, args, &[("DATUM_FEM_CACHE", "off")], code)
}

fn run_with(
    source: &Path,
    command: &str,
    args: &[&str],
    env: &[(&str, &str)],
    code: i32,
) -> (String, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg(command)
        .arg(source)
        .args(args)
        .env("DATUM_GATE_CACHE", "off")
        .envs(env.iter().copied())
        .output()
        .unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    assert_eq!(
        output.status.code(),
        Some(code),
        "{command}\n{stdout}\n{stderr}"
    );
    (stdout, stderr)
}

#[test]
fn printed_examples_check_assemble_and_count_only_the_separate_coil() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    for (source, kind, effort) in [
        (LEAF, "printed leaf", "0.192220 N"),
        (COIL, "printed coil", "0.066466 N"),
    ] {
        fs::write(&path, source).unwrap();
        run(&path, "check", &[], 0);
        let (report, _) = run(&path, "assembly", &[], 0);
        let row = report
            .lines()
            .find(|line| line.starts_with("spring #0 ("))
            .unwrap();
        assert!(row.contains(kind) && row.contains(effort), "{row}");
        assert!(row.contains("bearing PASS, clearance PASS"), "{row}");
        let (bom, _) = run(&path, "bom", &[], 0);
        assert_eq!(
            bom.contains("printed coil"),
            kind == "printed coil",
            "{bom}"
        );
    }
    let export = dir.path().join("prints");
    run(&path, "export", &["-o", export.to_str().unwrap()], 0);
    for extension in ["step", "stl"] {
        assert!(export.join(format!("printed-coil-1.{extension}")).is_file());
    }
    let (report, _) = run(&export.join("printed-coil-1.step"), "inspect", &[], 0);
    assert!(report.contains("z 0.0000..14.0000"), "{report}");
}

// Value: protects=the batched printed-coil measurements (`CoilBearings`, the kernel's
// concurrent `measure_chains`): several coils measured at once keep each coil's own verdict
// and diagnostic, in the coils' order, and the whole report is the same text on one kernel
// thread (every batch answered on the caller's thread) and on many; fails_when=a batch answer
// lands at another coil, a failing coil's verdict leaks into its neighbour, or a result depends
// on the thread count or schedule; why_new=the bearings of all coils became one batch (#28
// speed round 2); seam=the OCCT backend's worker pool; no_claim=the speed-up.
#[test]
fn printed_coils_measured_together_keep_their_own_verdicts_on_any_thread_count() {
    let source = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/spring-batch/three_printed_coils.datum");
    let report = |threads: Option<&str>| {
        let mut command = Command::new(env!("CARGO_BIN_EXE_datum"));
        command
            .arg("assembly")
            .arg(&source)
            .env("DATUM_GATE_CACHE", "off")
            .env("DATUM_FEM_CACHE", "off")
            .env("DATUM_GEOM_CACHE", "off")
            .env("NO_COLOR", "1");
        if let Some(threads) = threads {
            command.env("RAYON_NUM_THREADS", threads);
        }
        let output = command.output().unwrap();
        assert_eq!(output.status.code(), Some(1), "{output:?}");
        (
            String::from_utf8_lossy(&output.stdout).into_owned(),
            String::from_utf8_lossy(&output.stderr).into_owned(),
        )
    };
    let (stdout, stderr) = report(Some("1"));
    let rows: Vec<&str> = stdout
        .lines()
        .filter(|line| line.starts_with("spring #"))
        .collect();
    assert_eq!(rows.len(), 2, "{stdout}");
    assert!(rows[0].starts_with("spring #0 (printed coil)"), "{stdout}");
    assert!(rows[0].contains("bearing PASS, clearance PASS"), "{stdout}");
    assert!(rows[1].starts_with("spring #1 (printed coil)"), "{stdout}");
    assert!(rows[1].contains("bearing FAIL, clearance PASS"), "{stdout}");
    assert!(stderr.contains("[E0837]"), "{stderr}");
    assert!(stderr.contains("[E0838]"), "{stderr}");
    assert_eq!(report(None), (stdout, stderr));
}

#[test]
fn detached_thin_and_obstructed_leaves_fail_on_the_finished_geometry() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("bad_leaf.datum");
    let detached = LEAF.replace("8mm, 16mm, 4mm);", "13mm, 16mm, 4mm);");
    let thinned = LEAF.replace(
        "let base = fuse(foot, floor, pin, shoulder, deck, key, leaf);",
        "let blank = fuse(foot, floor, pin, shoulder, deck, key, leaf);
         let notch = move(box(1mm, 8mm, 0.6mm), 7mm, 12mm, 3.4mm);
         let base = cut(blank, notch);",
    );
    let obstructed = LEAF.replace(
        "emit assembly(base, pad, keeper);",
        "let block = move(box(2mm, 2mm, 4mm), 22mm, 15mm, 0mm);
         let anchor = move(cylinder(1mm, 1mm, datum_z()), 22mm, 15mm, 0mm);
         glue(provide(base.block, Seat { d: 1mm }, anchor),
              provide(block.mount, Seat { d: 1mm }, anchor));
         emit assembly(base, pad, keeper, block);",
    );
    for (source, code) in [
        (detached, "E0740"),
        (thinned, "E0741"),
        (obstructed, "E0839"),
    ] {
        fs::write(&path, source).unwrap();
        run(&path, "check", &[], 0);
        let (_, diagnostics) = run(&path, "assembly", &[], 1);
        assert!(diagnostics.contains(code), "{diagnostics}");
    }
}

// Value: protects=a printed leaf in a part of two solids that overlap elsewhere fails for what is wrong
// with it, that it is no one solid; fails_when=the part's volume is added up and the leaf is said to
// have lost material (E0736, issue #69); why_new=every other host is one solid; seam=leaf_views,
// body_volume; no_claim=none
#[test]
fn a_leaf_host_of_two_solids_is_told_to_be_no_one_solid() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("ribbed.datum");
    let base = "let base = fuse(foot, floor, pin, shoulder, key, leaf);";
    let ribbed = "let welded = fuse(foot, floor, pin, shoulder, key, leaf);
    let rib = move(box(6mm, 6mm, 6mm), -3mm, -3mm, 2mm);
    let base = move(union(welded, rib), 0mm, 0mm, 0mm);";
    assert!(STEM.contains(base));
    fs::write(&source, STEM.replace(base, ribbed)).unwrap();
    let (_, diagnostics) = run(&source, "assembly", &[], 1);
    assert!(diagnostics.contains("E0845"), "{diagnostics}");
    assert!(!diagnostics.contains("E0736"), "{diagnostics}");
}

#[test]
fn end_face_bond_leaves_the_root_free_to_bend() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("exposed_root.datum");
    let step = dir.path().join("assembly.step");
    let plain = EXPOSED_ROOT.replace("    spring_fem(bias);\n", "");
    for (source, args) in [
        (plain.as_str(), vec![]),
        (EXPOSED_ROOT, vec!["--fem", "-o", step.to_str().unwrap()]),
    ] {
        fs::write(&path, source).unwrap();
        run(&path, "check", &[], 0);
        let (report, diagnostics) = run(&path, "assembly", &args, 1);
        assert!(diagnostics.contains("E0741"), "{diagnostics}");
        assert!(
            diagnostics.contains("host backs 0.000000 mm² and requires 32.000000 mm²"),
            "{diagnostics}"
        );
        assert!(!report.contains("PASS: spring_force(bias)"), "{report}");
    }
    assert!(!step.exists());
}

#[test]
fn spring_design_doc_leaf_example_assembles() {
    let doc = include_str!("../../../docs/design/flexible-parts-springs.md");
    let (_, section) = doc
        .split_once("### Phase 3: an integral printed leaf under a sliding contact pad")
        .unwrap();
    let (_, snippet) = section.split_once("```datum\n").unwrap();
    let (source, _) = snippet.split_once("```").unwrap();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("doc_leaf.datum");
    fs::write(&path, source).unwrap();
    run(&path, "check", &[], 0);
    let (report, _) = run(&path, "assembly", &[], 0);
    // The elastica: 0.11% above the linear 0.192000 N at 3.3% of the span.
    assert!(report.contains("0.192220 N"), "{report}");
}

#[test]
fn layer_direction_and_material_change_the_repeated_strain_verdict() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("strain.datum");
    let along = LEAF.replace("1.2mm, 4mm, 1.5mm", "2.4mm, 4mm, 2.5mm");
    fs::write(&path, &along).unwrap();
    run(&path, "check", &[], 0);
    let across = along.replace("base.print_up = (0, 0, 1)", "base.print_up = (1, 0, 0)");
    fs::write(&path, across).unwrap();
    let (_, diagnostics) = run(&path, "check", &[], 1);
    assert!(diagnostics.contains("E0835") && diagnostics.contains("across layers"));
    let overloaded = along
        .replace("base.material = petg", "base.material = abs")
        .replace("2.4mm, 4mm, 2.5mm", "2.4mm, 4mm, 2.8mm");
    fs::write(&path, overloaded).unwrap();
    let (_, diagnostics) = run(&path, "check", &[], 1);
    assert!(diagnostics.contains("E0835") && diagnostics.contains("along layers"));
}

#[test]
fn working_clearance_and_step_change_with_the_pose_but_the_print_does_not() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("leaf.datum");
    let fixture = LEAF.replace(
        "emit assembly(base, pad, keeper);",
        "let witness = move(box(1mm, 1mm, 0.1mm), 37.5mm, 15.5mm, 0.7mm);
         obligation(clearance(base, witness) >= 0.15mm, fdm);
         emit assembly(base, pad, keeper);",
    );
    let mut measurements = Vec::new();
    let mut working = Vec::new();
    // The bent tip draws the crown 0.020 / 0.045 mm toward the root, so the
    // vertical ray at the relaxed crown centre cuts a slightly shorter chord.
    for (at, crown) in [("4.5mm", "1.5001..4.4999"), ("4mm", "1.0007..3.9993")] {
        fs::write(
            &source,
            fixture.replace("4mm, 4.5mm, 4.5mm", &format!("4mm, 4.5mm, {at}")),
        )
        .unwrap();
        let (verify, _) = run(&source, "verify", &[], 0);
        let line = verify
            .lines()
            .find(|l| l.contains("PASS: clearance(base, witness)"))
            .unwrap();
        measurements.push(line.to_string());
        let target = dir.path().join(at);
        run(&source, "export", &["-o", target.to_str().unwrap()], 0);
        let assembly = target.join("assembly.step");
        let (ray, _) = run(&assembly, "inspect", &["--ray", "38,16,0:0,0,1"], 0);
        let host = ray.split("body 2:").next().unwrap();
        assert!(
            host.contains("assembly/base") && host.contains(crown),
            "{host}"
        );
        let (relaxed, _) = run(
            &target.join("base.step"),
            "inspect",
            &["--ray", "38,16,0:0,0,1"],
            0,
        );
        assert!(relaxed.contains("2.5000..5.5000"), "{relaxed}");
        working.push(fs::read(assembly).unwrap());
        assert!(!target.join("printed-coil-1.step").exists());
    }
    for extension in ["step", "stl"] {
        let print =
            |name| fs::read(dir.path().join(name).join(format!("base.{extension}"))).unwrap();
        assert_eq!(print("4.5mm"), print("4mm"));
    }
    assert!(measurements[0].contains("0.7mm"), "{measurements:?}");
    assert!(measurements[1].contains("0.2mm"), "{measurements:?}");
    assert_ne!(working[0], working[1]);
}

#[test]
fn a_requested_fem_check_requires_a_result_before_assembled_export() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("leaf.datum");
    let step = dir.path().join("leaf.step");
    fs::write(
        &source,
        LEAF.replace(
            "    emit assembly",
            "    spring_fem(bias);\n    emit assembly",
        ),
    )
    .unwrap();
    run(&source, "check", &[], 0);
    let (_, diagnostics) = run(&source, "assembly", &["-o", step.to_str().unwrap()], 3);
    assert!(diagnostics.contains("W0833"), "{diagnostics}");
    assert!(!step.exists());
    let missing = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("simulate")
        .arg(&source)
        .env("DATUM_GMSH", "/missing-datum-printed-spring-gmsh")
        .output()
        .unwrap();
    assert_eq!(missing.status.code(), Some(3), "{missing:?}");
    assert!(String::from_utf8_lossy(&missing.stderr).contains("W0833"));
}

#[test]
fn leaf_fem_corroborates_the_worst_rail_pose_before_assembled_export() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("leaf.datum");
    let step = dir.path().join("leaf.step");
    fs::write(
        &source,
        LEAF.replace(
            "    emit assembly",
            "    spring_fem(bias);\n    emit assembly",
        ),
    )
    .unwrap();

    let (report, diagnostics) = run(
        &source,
        "assembly",
        &["--fem", "-o", step.to_str().unwrap()],
        0,
    );
    let line = report
        .lines()
        .find(|line| line.starts_with("PASS: spring #0 FEM | root strain "))
        .unwrap();
    let measured: f64 = line
        .split("root strain ")
        .nth(1)
        .unwrap()
        .split_whitespace()
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!(line.contains("(analytic 0.003000)"), "{line}");
    assert!((0.0024..=0.0036).contains(&measured), "{line}");
    assert!(!diagnostics.contains("W0833"), "{diagnostics}");
    assert!(step.is_file());
}

// Value: protects=the per-part print plan of a design with NAMED parts (LANGUAGE.md §7.5) and a
// printed coil: each named part's file stem is exactly its name with its member beside it, the
// coil keeps its own counted print, and every stem is distinct — a named part claims its stem
// before the coil does (`printed-coil-1` taken by a part's name moves the coil, never the part);
// fails_when=the merge of named parts and spring prints drops the coil, loses `member`, renames
// a named part (`printed-coil-1-2`), or plans two prints onto one file; why_new=the hand merge of
// origin/main's named parts with the springs branch's printed-coil / living-hinge prints in
// `plan_named_parts` (d829923); no_claim=living-hinge prints (their members are fused into the
// hinge print), the assembled STEP's names.
#[test]
fn named_parts_claim_their_stems_before_the_printed_coil_print() {
    let named = COIL.replace(
        "    let a = provide(base.spring_seat,",
        "    base.name = \"grundplatte\";\n    lid.name = \"printed-coil-1\";\n    \
         let a = provide(base.spring_seat,",
    );
    assert_ne!(named, COIL, "the example's anchor line moved");
    let compiled = datum_core::pipeline::compile(&named);
    assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
    let plan =
        datum_core::part_plan::plan_parts(compiled.design.as_ref().unwrap(), &compiled.emits);
    let rows: Vec<(&str, Option<&str>, bool, usize)> = plan
        .parts
        .iter()
        .map(|p| {
            (
                p.stem.as_str(),
                p.member.as_deref(),
                p.coil.is_some(),
                p.count,
            )
        })
        .collect();
    assert_eq!(
        rows,
        [
            ("grundplatte", Some("base"), false, 1),
            ("printed-coil-1", Some("lid"), false, 1),
            ("printed-coil-1-2", None, true, 1),
        ],
        "{:?}",
        plan.parts
    );
    let mut stems: Vec<String> = plan
        .parts
        .iter()
        .map(|p| p.stem.to_ascii_lowercase())
        .chain(plan.assemblies.iter().map(|a| a.stem.to_ascii_lowercase()))
        .collect();
    let total = stems.len();
    stems.sort();
    stems.dedup();
    assert_eq!(stems.len(), total, "{plan:?}");

    // The export writes exactly these files.
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    fs::write(&path, &named).unwrap();
    let export = dir.path().join("prints");
    let (report, _) = run(&path, "export", &["-o", export.to_str().unwrap()], 0);
    assert!(
        report.contains("part `grundplatte` (member `base`)"),
        "{report}"
    );
    for stem in ["grundplatte", "printed-coil-1", "printed-coil-1-2"] {
        for extension in ["step", "stl"] {
            assert!(
                export.join(format!("{stem}.{extension}")).is_file(),
                "{stem}.{extension}: {report}"
            );
        }
    }
    let (coil, _) = run(&export.join("printed-coil-1-2.step"), "inspect", &[], 0);
    assert!(coil.contains("z 0.0000..14.0000"), "{coil}");
}

// Value: protects=a printed coil whose FEM disagrees with its model by more than 20 % is
// INDETERMINATE: `datum simulate -o` still writes and names the field of the solve, and
// `datum assembly --fem` writes no STEP; fails_when=the disagreement passes or is an error,
// the field is dropped with the verdict, the export goes ahead, `assembly --fem` does not run
// the check, or the two commands ask for different analyses (the result cache then holds
// two); no_claim=the size of the disagreement. One solve serves both commands: they share
// the FEM result cache, which returns the numbers it stored.
#[test]
fn a_disagreeing_coil_fem_writes_its_field_and_blocks_the_export() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("coil.datum");
    let out = dir.path().join("fields");
    let step = dir.path().join("assembly.step");
    let cache = dir.path().join("cache");
    fs::write(&source, COIL_FEM).unwrap();
    let env = [
        ("DATUM_FEM_CACHE", cache.to_str().unwrap()),
        ("DATUM_FEM_CACHE_MAX_MB", "2048"),
    ];
    let entries = || fs::read_dir(&cache).unwrap().count();
    let disagrees = |diagnostics: &str| {
        assert!(diagnostics.contains("W0833"), "{diagnostics}");
        assert!(
            diagnostics.contains("printed coil FEM does not corroborate the model")
                && diagnostics.contains("analytic 0.900000 mm, tolerance 20%"),
            "{diagnostics}"
        );
    };

    let args = ["-o", out.to_str().unwrap()];
    let (report, diagnostics) = run_with(&source, "simulate", &args, &env, 3);
    disagrees(&diagnostics);
    assert!(!diagnostics.contains("E0811"), "{diagnostics}");
    let vtu = out.join("spring-1-pose-1.vtu");
    assert!(
        report.contains(&format!("wrote {}", vtu.display())),
        "{report}"
    );
    assert!(vtu.is_file());
    assert_eq!(entries(), 1);

    let args = ["--fem", "-o", step.to_str().unwrap()];
    let (report, diagnostics) = run_with(&source, "assembly", &args, &env, 3);
    disagrees(&diagnostics);
    assert!(!report.contains("PASS: spring #0 FEM"), "{report}");
    assert!(!step.exists());
    assert_eq!(entries(), 1, "both commands analyse the same coil");
}

#[test]
fn an_error_found_before_spring_fem_keeps_its_code_and_fails() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("exposed_root.datum");
    fs::write(&source, EXPOSED_ROOT).unwrap();
    let (_, diagnostics) = run(&source, "simulate", &[], 1);
    assert!(diagnostics.contains("[E0741] Error"), "{diagnostics}");
    assert!(
        diagnostics.contains("host backs 0.000000 mm² and requires 32.000000 mm²"),
        "{diagnostics}"
    );
}

/// The Hochhaus-Verschalung leaf (PLA, 45 mm span, 6 × 1.5 mm, Ø6 crown on a 21 mm
/// stem) over its 1.0 … 10.28 mm travel: the elastica force and strain, the
/// certified rail range, and the bent leaf with its tilted stem in the assembled STEP.
#[test]
fn a_stemmed_leaf_certifies_its_large_deflection_range() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("stem.datum");
    fs::write(&path, STEM).unwrap();
    run(&path, "check", &[], 0);
    let (report, _) = run(&path, "assembly", &[], 0);
    let row = report
        .lines()
        .find(|line| line.starts_with("spring #0 ("))
        .unwrap();
    for expected in [
        "printed leaf): 0.118122 N at 1.000000 mm deflection",
        "bearing PASS, clearance PASS, strength PASS (0.001090/0.012180 strain)",
        "certified force range for rail #0: 0.118122 N at 35.000000 mm to 0.950219 N at 25.720000 mm",
    ] {
        assert!(row.contains(expected), "{row}");
    }

    // At full travel the crown has slid 5.6 mm out along the pad and still
    // touches its underside. The leaf has bent down under the stem.
    let pressed = STEM.replace("25.72mm, 35mm, 35mm", "25.72mm, 35mm, 25.72mm");
    fs::write(&path, pressed).unwrap();
    let step = dir.path().join("pressed.step");
    let (report, _) = run(&path, "assembly", &["-o", step.to_str().unwrap()], 0);
    assert!(
        report.contains("0.950219 N at 10.280000 mm deflection"),
        "{report}"
    );
    assert!(report.contains("(0.009714/0.012180 strain)"), "{report}");
    let (ray, _) = run(&step, "inspect", &["--ray", "62.6037,12,40:0,0,-1"], 0);
    let base = ray.split("body 2:").next().unwrap();
    assert!(base.contains("at (62.6037, 12.0000, 25.7200)"), "{base}");
}

#[test]
fn leaf_stem_and_travel_limits_are_reported() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("limits.datum");
    // A stem shorter than the leaf thickness is outside the builder domain.
    fs::write(&path, STEM.replace("3mm, 21mm), 12mm", "3mm, 1mm), 12mm")).unwrap();
    let (_, diagnostics) = run(&path, "check", &[], 1);
    assert!(
        diagnostics.contains("E0848") && diagnostics.contains("stem of 0 or t ≤ stem ≤ len"),
        "{diagnostics}"
    );
    // A pad pressed 14 mm (31% of the 45 mm span) is beyond the travel limit.
    fs::write(
        &path,
        STEM.replace("25.72mm, 35mm, 35mm", "22mm, 35mm, 22mm")
            .replace("cylinder(9mm, 25.72mm", "cylinder(9mm, 22mm"),
    )
    .unwrap();
    let (_, diagnostics) = run(&path, "assembly", &[], 1);
    assert!(
        diagnostics.contains("E0848") && diagnostics.contains("exceeds 0.3 times its span"),
        "{diagnostics}"
    );
}

#[test]
fn parallel_slides_and_a_clamped_dovetail_carry_two_loaded_leaves() {
    let source =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/spring_parallel_slides.datum");
    let (report, _) = run(&source, "assembly", &[], 0);
    assert!(report.contains("PASS: drive_force"), "{report}");
    assert!(
        report.contains("certified -1.900439..-0.236245 N over driver #0"),
        "{report}"
    );
    assert!(
        report.contains("Mounting instructions (verified order)"),
        "{report}"
    );
    for site in [0, 1] {
        let row = report
            .lines()
            .find(|row| row.starts_with(&format!("spring #{site} (")))
            .unwrap();
        assert!(
            row.contains("| certified force range for slide #0:"),
            "{row}"
        );
        assert!(row.contains("0.950219 N at 25.720000 mm"), "{row}");
    }
}

#[test]
fn an_unloaded_pivot_must_clear_the_leaf_over_its_entire_turn() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("pivot.datum");
    let model = STEM.replace("box(92mm, 24mm, 2mm)", "box(112mm, 24mm, 2mm)")
        .replace("let base = fuse(foot,", "let axle = move(cylinder(4mm, 16mm, datum_z()), 105mm, 12mm, 0mm);\n    let base = fuse(axle, foot,")
        .replace("emit assembly(base, pad, keeper);", r#"
    let bore3 = move(cylinder(4.6mm, 16mm, datum_z()), 105mm, 12mm, 0mm);
    let boom = cut(move(box(10mm, 8mm, 2mm), 101mm, 8mm, 11mm), bore3);
    pivot(provide(base.pin3, Seat { d: 4mm }, axle),
          provide(boom.axle, Seat { d: 4.6mm }, bore3));
    emit assembly(base, pad, keeper, boom);"#);
    fs::write(&source, &model).unwrap();
    let (report, _) = run(&source, "simulate", &["--motion"], 0);
    assert!(
        report.contains("certified -0.950219..-0.118122 N over driver #0"),
        "{report}"
    );

    // The longer arm still points away from the beam at every sampled rail
    // pose, but its free rotation can now carry it into the spring.
    fs::write(
        &source,
        model.replace("box(10mm, 8mm, 2mm)", "box(80mm, 8mm, 2mm)"),
    )
    .unwrap();
    let (report, diagnostics) = run(&source, "simulate", &["--motion"], 3);
    assert!(
        diagnostics.contains("W0830") && report.contains("uncertified force range"),
        "{report}\n{diagnostics}"
    );
}

// Value: protects=a fastener on a passive member (a panel nut under a rocker a loop turns) is not cleared from the printed coil by its OWNER's sampled travel: the nut hangs outside the rocker's box, so the coil's interval bound reads uncertified (W0830) when the nut's own reach meets the coil; fails_when=the hardware loop of `printed_interval` clears a fastener with its owner's travelled enclosure, and the nut case certifies its force range like the plain linkage; why_new=no test had hardware on a passive member near a printed coil; seam=motion_check::springs::SweepProbe::printed_interval (the coil branch's hardware loop); no_claim=does not model the nut crossing the coil, and does not pin a bound a fastener of its own would certify
#[test]
fn a_nut_on_a_passive_rocker_is_not_cleared_by_the_rockers_travel() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("rocker.datum");
    let nut = include_str!("fixtures/spring_passive_nut.datum");
    let plain = nut
        .replace("    panel_mount(rocker.hole, socket.flange, nut);\n", "")
        .replace(", lid, socket);", ", lid);");
    assert_ne!(plain, nut);
    fs::write(&source, &plain).unwrap();
    let (report, diagnostics) = run(&source, "assembly", &[], 1);
    assert!(
        report.contains("certified force range for rail #0") && !report.contains("uncertified"),
        "{report}"
    );
    assert!(
        !diagnostics.contains("general spring capture"),
        "{diagnostics}"
    );
    fs::write(&source, nut).unwrap();
    let (report, diagnostics) = run(&source, "assembly", &[], 1);
    assert!(
        report.contains("uncertified force range for rail #0"),
        "{report}"
    );
    assert!(
        diagnostics.contains(
            "general spring capture or clearance between these poses has no certified travel bound"
        ),
        "{diagnostics}"
    );
}
