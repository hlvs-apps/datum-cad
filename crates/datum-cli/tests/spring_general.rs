#![cfg(feature = "occt")]

use std::collections::BTreeMap;
use std::path::Path;
use std::process::Command;

use datum_core::assembly;
use datum_core::geom::GeometryBackend;
use datum_core::pipeline::{compile, CompileInput};
use datum_core::spring_pose::Effort;
use datum_occt::OcctBackend;
use datum_param::export::{lower, prepare, LowerOptions};
use datum_param::lower::assembly::Placed;
use datum_param::model::{ComponentRole, FeatureKind};
use datum_param::replay::{compare_with_datum, DatumMapping, DatumSource};

const EXTENSION: &str = include_str!("../../../examples/extension_spring.datum");
const TORSION: &str = include_str!("../../../examples/torsion_spring.datum");
const DISC: &str = include_str!("../../../examples/disc_spring.datum");
const WAVE: &str = include_str!("../../../examples/wave_spring.datum");
const RING: &str = include_str!("../../../examples/spring_o_ring.datum");

const EXAMPLES: [(&str, &str, i32, &str); 5] = [
    ("extension", EXTENSION, 0, "28.666612 N"),
    ("torsion", TORSION, 0, "54.193748 N·mm"),
    ("disc", DISC, 0, "1079.975197 N"),
    ("wave", WAVE, 0, "117.821475 N"),
    ("O-ring", RING, 0, "geometry only"),
];

fn run(source: &Path, command: &str, args: &[&str], code: i32) -> (String, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg(command)
        .arg(source)
        .args(args)
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    assert_eq!(
        output.status.code(),
        Some(code),
        "{command}
{stdout}
{stderr}"
    );
    (stdout, stderr)
}

#[test]
fn general_kinds_report_operating_pose_and_mounting_evidence() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    for (name, source, assembly_code, value) in EXAMPLES {
        std::fs::write(&path, source).unwrap();
        let (_, static_diagnostics) = run(&path, "check", &[], 0);
        let (report, diagnostics) = run(&path, "assembly", &[], assembly_code);
        let row = report
            .lines()
            .find(|line| line.starts_with("spring #0 ("))
            .unwrap();
        assert!(row.contains(name) && row.contains(value), "{row}");
        assert!(row.contains("bearing PASS, clearance PASS"), "{row}");
        if name == "torsion" {
            assert!(
                !static_diagnostics.contains("[W") && !diagnostics.contains("[W"),
                "{static_diagnostics}\n{diagnostics}"
            );
            assert!(row.contains("certified torque range for pivot #0"), "{row}");
            assert!(row.contains("189.678116 N·mm at 1.047198 rad"), "{row}");
            assert!(
                report.contains("Wind leg B by 24° with about 54.19 N·mm"),
                "{report}"
            );
            assert!(report.contains("measured spring torque 54.193748N·mm"));
        }
        let (bom, _) = run(&path, "bom", &[], 0);
        assert!(bom.contains(name), "{bom}");
        if name == "torsion" {
            assert!(
                bom.contains("right-hand") && bom.contains("free leg angle 156.458° A→B"),
                "{bom}"
            );
        }
    }
}

#[test]
fn capture_travel_and_finished_gland_fail_with_their_own_codes() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    for (src, args, check, code) in [
        (EXTENSION, "26mm", 0, "E0847"),
        (DISC, "1.25mm", 1, "E0833"),
        (WAVE, "0.9mm", 1, "E0833"),
        (RING, "0.15mm", 0, "E0839"),
    ] {
        std::fs::write(
            &path,
            src.replace(
                "emit spring_fixture();",
                &format!("emit spring_fixture({args});"),
            ),
        )
        .unwrap();
        run(&path, "check", &[], check);
        let (_, diagnostics) = run(&path, "assembly", &[], 1);
        assert!(diagnostics.contains(code), "{diagnostics}");
    }
}

/// The torsion example with `change` passes `check` and fails `assembly` with `code` and
/// `message` at a pose of its driver, its legs still bearing.
fn torsion_fails_during_motion(change: [&str; 2], code: &str, message: &str) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    std::fs::write(&path, TORSION.replace(change[0], change[1])).unwrap();
    run(&path, "check", &[], 0);
    let (report, diagnostics) = run(&path, "assembly", &[], 1);
    assert!(
        diagnostics.contains(code)
            && diagnostics.contains(message)
            && diagnostics.contains("at driver #0"),
        "{diagnostics}"
    );
    let row = report
        .lines()
        .find(|line| line.starts_with("spring #0 ("))
        .unwrap();
    assert!(row.contains("bearing PASS"), "{row}");
}

#[test]
fn torsion_rejects_leg_escape_during_motion() {
    torsion_fails_during_motion(
        ["roof_b: Length = 1.25mm", "roof_b: Length = 0.70mm"],
        "E0847",
        "slot upper axial capacity",
    );
}

#[test]
fn torsion_rejects_mandrel_interference_during_motion() {
    torsion_fails_during_motion(
        ["axle_d: Length = 3.2mm", "axle_d: Length = 4.10mm"],
        "E0837",
        "require at least 0.300000",
    );
}

#[test]
fn torsion_on_a_passive_loop_reports_uncertified_motion() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    let coupled = TORSION.replace(
        "pivot(a, b, 0deg, 60deg, 0deg);",
        "pivot(a, b, 0deg, 60deg, 0deg);
    pivot(provide(base.loop_axis, Seat { d: axle_d }, pin),
          provide(flap.loop_bore, Seat { d: bearing_d }, hub_origin));",
    );
    std::fs::write(&path, coupled).unwrap();
    run(&path, "check", &[], 0);
    let (_, diagnostics) = run(&path, "assembly", &[], 3);
    assert!(diagnostics.contains("W0830"), "{diagnostics}");
}

#[test]
fn phase_three_review_repro_verdicts() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    let case = |source, command, check, code, message: &str| {
        std::fs::write(&path, source).unwrap();
        if command != "check" {
            run(&path, "check", &[], check);
        }
        let (report, diagnostics) = run(&path, command, &[], 1);
        assert!(
            diagnostics.contains(code) && diagnostics.contains(message),
            "{diagnostics}"
        );
        report
    };
    case(
        include_str!("fixtures/spring_review/tor_sleeve18.datum"),
        "assembly",
        0,
        "E0837",
        "finished torsion guide diameter 1.800000 mm differs from its locator diameter 1.000000 mm",
    );
    case(
        include_str!("fixtures/spring_review/ring_stretch.datum"),
        "check",
        1,
        "E0849",
        "gland stretch",
    );
    case(
        include_str!("fixtures/spring_review/disc_zero.datum"),
        "assembly",
        0,
        "E0834",
        "maximum 1.725000 mm",
    );
    let wall = case(
        include_str!("fixtures/spring_review/ext_wall_9000.datum"),
        "assembly",
        0,
        "E0839",
        "largest-stock wire overlaps `base`",
    );
    assert!(wall.contains("bearing PASS, clearance FAIL"), "{wall}");
}

#[test]
fn wave_and_torsion_need_operating_preload() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    let wave = WAVE.replace("gap: Length = 1.55mm", "gap: Length = 1.799mm");
    std::fs::write(&path, wave).unwrap();
    run(&path, "check", &[], 0);
    let (_, diagnostics) = run(&path, "assembly", &[], 1);
    assert!(
        diagnostics.contains("E0834") && diagnostics.contains("maximum 1.775000 mm"),
        "{diagnostics}"
    );

    let torsion = TORSION.replace("stock, 24deg", "stock, 0.01deg");
    std::fs::write(&path, torsion).unwrap();
    let (_, diagnostics) = run(&path, "check", &[], 1);
    assert!(
        diagnostics.contains("E0834") && diagnostics.contains("operating closing wind"),
        "{diagnostics}"
    );
}

#[test]
fn torsion_slot_requires_its_finished_fourth_wall() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    // The marker ray still hits the roof. Its patch is too narrow to retain the leg.
    let missing = TORSION.replace(
        "box(4.6mm, 0.65mm, 0.8mm), -2.8mm, -0.30mm, 0.90mm",
        "box(4.6mm, 0.06mm, 0.8mm), -2.8mm, -0.03mm, 0.90mm",
    );
    std::fs::write(&path, missing).unwrap();
    run(&path, "check", &[], 0);
    let (_, diagnostics) = run(&path, "assembly", &[], 1);
    assert!(
        diagnostics.contains("E0847")
            && diagnostics.contains("interrupted retaining or bearing wall"),
        "{diagnostics}"
    );
}

#[test]
fn concrete_field_checks_and_effort_mismatches_are_local() {
    let known = "fn main() { let s = o_ring(20mm, 2mm); emit cylinder(s.rate, 1mm, datum_z()); }";
    let abstract_getter = "fn rate(s: Spring) -> Stiffness { return s.rate; }
fn main() { let r = rate(o_ring(20mm, 2mm)); emit box(1mm, 1mm, 1mm); }";
    let wrong_torque = DISC.replace(
        "spring_force(bias) >= 1000N",
        "spring_torque(bias) >= 1000N * 1mm",
    );
    let wrong_ring = RING
        .replace("    o_ring_gland(", "    let seal = o_ring_gland(")
        .replace(
            "    return assembly(floor, lid);",
            "    obligation(spring_force(seal) >= 0N, fdm);
    return assembly(floor, lid);",
        );
    for (source, code) in [
        (known, "E0121"),
        (abstract_getter, "E0831"),
        (&wrong_torque, "E0846"),
        (&wrong_ring, "E0846"),
    ] {
        assert!(
            compile(source)
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some(code)),
            "{source}"
        );
    }
}

#[test]
fn applying_springs_keeps_rigid_dof_and_the_ring_supplies_no_effort() {
    for (_, source, _, _) in EXAMPLES {
        let design = compile(source).design.unwrap();
        let graph = assembly::build_graph(&design);
        let solved = assembly::solve(&design, &graph);
        let with_spring = assembly::loose_parts(&design, &graph, &solved);
        let mut rigid = design.clone();
        rigid.spring_sites.clear();
        let without_spring = assembly::loose_parts(&rigid, &graph, &solved);
        assert_eq!(with_spring, without_spring);
        let poses = datum_core::spring_pose::resolve_poses(&design, &graph, &solved);
        let [pose] = poses.general.as_slice() else {
            panic!("{poses:?}");
        };
        if source == RING {
            assert_eq!(pose.effort, Effort::GeometryOnly);
            for wrench in pose.local_wrenches {
                assert_eq!(wrench.force, [0.0; 3]);
                assert_eq!(wrench.moment, [0.0; 3]);
            }
        }
    }
}

#[test]
fn assembled_step_and_fusion_replay_share_each_scoped_working_body() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    let step = dir.path().join("spring.step");
    for (name, source, assembly_code, _) in EXAMPLES {
        std::fs::write(&path, source).unwrap();
        let mut options = vec!["-o", step.to_str().unwrap()];
        if assembly_code == 3 {
            options.push("--allow-indeterminate");
        }
        run(&path, "assembly", &options, assembly_code);
        let mut backend = OcctBackend::new();
        let step_bodies = backend.import_step_bodies(&step).unwrap();
        assert_eq!(
            step_bodies
                .iter()
                .filter(|(_, name)| name.ends_with("spring-1"))
                .count(),
            1
        );
        let input = CompileInput::Source(source);
        let pins = BTreeMap::new();
        let prepared = prepare(input, None, &pins).unwrap();
        let lowered = lower(&prepared, &mut backend, &LowerOptions::default())
            .unwrap_or_else(|e| panic!("{name} {e:?}"));
        let deformed = lowered
            .model
            .components
            .iter()
            .find(|c| matches!(c.role, ComponentRole::DeformedElement { .. }))
            .unwrap();
        let [feature] = deformed.features.as_slice() else {
            panic!("{name} {deformed:?}");
        };
        assert!(
            matches!(&feature.kind, FeatureKind::Frozen(f) if f.geometry.brep.is_some()),
            "{name}"
        );
        let occurrence = lowered
            .plan
            .occurrences
            .iter()
            .position(|o| matches!(o.placed, Placed::Spring(_)))
            .unwrap();
        let mapping = DatumMapping {
            hardware: vec![(
                lowered.deliverable.paths[occurrence].clone(),
                "spring-1".into(),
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
        assert!(deviations.is_empty(), "{name} {deviations:?}");
    }
}

#[test]
fn documented_general_builders_compile() {
    let docs = include_str!("../../../LANGUAGE.md");
    let (_, examples) = docs
        .split_once("#### General spring kinds and seals")
        .unwrap();
    let (examples, _) = examples
        .split_once("#### Settled poses, stops and loads")
        .unwrap();
    let snippets: Vec<_> = examples
        .split("```datum\n")
        .skip(1)
        .map(|s| s.split_once("```").unwrap().0)
        .collect();
    assert_eq!(snippets.len(), 5);
    for source in snippets {
        let result = compile(source);
        assert!(result.design.is_some(), "{:?}", result.diagnostics);
    }
}

#[test]
fn direct_coaxial_disc_rail_has_a_certified_force_range() {
    let source = DISC
        .replace("let post = move(box(8mm, 30mm, gap), 19mm, -15mm, 0mm);",
                 "let post = cylinder(6mm, 6mm, datum_z());")
        .replace("let lid = move(box(42mm, 30mm, 3mm), -15mm, -15mm, 0mm);",
                 "let hole = cylinder(6.8mm, 4mm, datum_z());
    let lid = cut(move(box(42mm, 30mm, 3mm), -15mm, -15mm, 0mm), hole);")
        .replace("move(origin, 23mm, 0mm, gap)", "move(post, 0mm, 0mm, gap)")
        .replace("let underside = move(origin, 23mm, 0mm, 0mm);", "let underside = hole;")
        .replace("glue(provide(base.post, Seat { d: 1mm }, support), provide(lid.mount, Seat { d: 1mm }, underside));",
                 "rail(provide(base.post, Seat { d: 6mm }, support), provide(lid.mount, Seat { d: 6.8mm }, underside), 0mm, 0.15mm, 0mm);");
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("rail.datum");
    std::fs::write(&path, source).unwrap();
    let (report, _) = run(&path, "simulate", &["--motion"], 0);
    assert!(
        report.contains("certified force range for rail #0"),
        "{report}"
    );
    assert!(report.contains("1079.975197 N at 0.000000 mm"), "{report}");
}
