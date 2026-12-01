#![cfg(feature = "occt")]

use std::collections::BTreeMap;
use std::path::Path;
use std::process::Command;

use datum_core::geom::GeometryBackend;
use datum_core::pipeline::CompileInput;
use datum_core::units::Quantity;
use datum_occt::OcctBackend;
use datum_param::export::{lower, prepare, LowerOptions};
use datum_param::lower::assembly::Placed;
use datum_param::model::{ComponentRole, FeatureKind, GuardStatus};
use datum_param::replay::{compare_with_datum, DatumMapping, DatumSource};
use datum_param::target::Scope;
use datum_param::targets::fusion::set_parameters_script;

const TWO_VIEWS: &str = r#"
struct Seat { d: Length }
fn main() {
    let base = box(24mm, 24mm, 4mm);
    let cap = box(24mm, 24mm, 4mm);
    let short = move(box(2mm, 2mm, 28mm), 26mm, 0mm, 4mm);
    let tall = move(box(2mm, 2mm, 32mm), 26mm, 0mm, 4mm);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck_short = move(marker, 0mm, 0mm, 32mm);
    let deck_tall = move(marker, 0mm, 0mm, 36mm);
    glue(provide(base.short, Seat { d: 1mm }, marker), provide(short.base, Seat { d: 1mm }, marker));
    glue(provide(base.tall, Seat { d: 1mm }, marker), provide(tall.base, Seat { d: 1mm }, marker));
    glue(provide(short.deck, Seat { d: 1mm }, deck_short), provide(cap.short, Seat { d: 1mm }, marker));
    glue(provide(tall.deck, Seat { d: 1mm }, deck_tall), provide(cap.tall, Seat { d: 1mm }, marker));
    let a = provide(base.spring_seat, Seat { d: 18mm }, move(marker, 12mm, 12mm, 4mm));
    let b = provide(cap.spring_seat, Seat { d: 18mm }, move(marker, 12mm, 12mm, 0mm));
    spring(a, b, compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh));
    let open = assembly(base, tall, cap);
    let closed = assembly(base, short, cap);
    emit open;
    emit closed;
}
"#;

const PARAMETRIC: &str = r#"
struct Seat { d: Length }
fn rig(gap: Length = 32mm, wire: Length = 2mm, seat_gap: Length = hypot(gap, 0mm)) -> Part {
    let base = box(24mm, 24mm, 4mm);
    let cap = box(24mm, 24mm, 4mm);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 0mm, 0mm, seat_gap + 4mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, marker));
    let a = provide(base.spring_seat, Seat { d: 18mm }, move(marker, 12mm, 12mm, 4.02mm));
    let b = provide(cap.spring_seat, Seat { d: 18mm }, move(marker, 12mm, 12mm, -0.02mm));
    spring(a, b, compression_spring(wire, 16mm, 38mm, 6, spring_wire_dh));
    return assembly(base, cap);
}
fn main() { emit rig(); }
"#;

fn run(source: &Path, command: &str, args: &[&str], code: i32) -> (String, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg(command)
        .arg(source)
        .args(args)
        .output()
        .unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(
        output.status.code(),
        Some(code),
        "{command}\n{stdout}\n{stderr}"
    );
    (stdout.into_owned(), stderr.into_owned())
}

fn coil_in_step(path: &Path, length: f64) {
    let mut backend = OcctBackend::new();
    let bodies = backend.import_step_bodies(path).unwrap();
    let coils: Vec<_> = bodies
        .iter()
        .filter(|(_, name)| name.ends_with("spring-1"))
        .collect();
    let [(coil, _)] = coils.as_slice() else {
        panic!("expected one coil in {bodies:?}")
    };
    assert!(backend.valid_single_solid(*coil).unwrap());
    let bbox = backend.measure_bbox_tight(*coil).unwrap();
    assert!((bbox.min[2] - 4.0).abs() < 0.001, "{bbox:?}");
    assert!((bbox.max[2] - (4.0 + length)).abs() < 0.001, "{bbox:?}");
}

#[test]
fn assembled_exports_use_one_coil_at_each_length_and_bom_counts_one_application() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("spring.datum");
    std::fs::write(&source, TWO_VIEWS).unwrap();
    let (bom, _) = run(&source, "bom", &[], 0);
    assert!(bom.contains("total: 1 line item, 1 part"), "{bom}");
    for spec in [
        "EN 10270-1 DH",
        "wire Ø2 mm",
        "mean Ø16 mm",
        "free L 38 mm",
        "6 active turns",
        "closed and ground",
        "axial rating",
    ] {
        assert!(bom.contains(spec), "{bom}");
    }

    let parts = dir.path().join("parts");
    let export = ["-o", parts.to_str().unwrap()];
    run(&source, "export", &export, 0);
    coil_in_step(&parts.join("open.step"), 32.0);
    coil_in_step(&parts.join("closed.step"), 28.0);
    assert_eq!(
        std::fs::read_dir(&parts)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter(|e| e.file_name().to_string_lossy().ends_with(".stl"))
            .count(),
        4
    );
    let initial = std::fs::read(parts.join("open.step")).unwrap();
    run(&source, "export", &export, 0);
    assert_eq!(initial, std::fs::read(parts.join("open.step")).unwrap());
}

#[test]
fn same_site_obligation_reports_its_worst_complete_root() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("spring.datum");
    let with_obligation = TWO_VIEWS.replace(
        "spring(a, b, compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh));",
        "let bias = spring(a, b, compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh));\n    obligation(60N <= spring_force(bias), fdm);",
    ).replace("emit closed;", "emit closed;\n    emit base;");
    std::fs::write(&source, &with_obligation).unwrap();
    run(&source, "check", &[], 0);
    let (out, err) = run(&source, "verify", &[], 1);
    assert!(err.contains("D0001"), "{err}");
    assert!(out.contains("measured spring force 39.794922N violates required >= 60N (spring #0 in emitted pose #1)"), "{out}");
    assert_eq!(
        out.lines().filter(|l| l.starts_with("spring #0:")).count(),
        2
    );

    std::fs::write(&source, with_obligation.replace("60N", "39N")).unwrap();
    let (out, err) = run(&source, "verify", &[], 0);
    assert!(err.contains("D0003"), "{err}");
    assert!(out.contains("measured spring force 39.794922N satisfies required >= 39N (spring #0 in emitted pose #1)"), "{out}");
}

#[test]
fn build_assembly_and_draw_include_the_operating_coil() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("spring.datum");
    std::fs::write(&source, PARAMETRIC).unwrap();
    for command in ["build", "assembly"] {
        let out = dir.path().join(format!("{command}.step"));
        run(&source, command, &["-o", out.to_str().unwrap()], 0);
        coil_in_step(&out, 32.0);
    }
    let svg = dir.path().join("open.svg");
    run(
        &source,
        "draw",
        &["-o", svg.to_str().unwrap(), "--section", "z=20mm"],
        0,
    );
    assert!(std::fs::read_to_string(svg).unwrap().contains("SECTION"));
}

#[test]
fn frozen_coil_replays_exactly_at_both_exports_and_guards_fusion_updates() {
    let input = CompileInput::Source(PARAMETRIC);
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("spring.datum");
    std::fs::write(&source, PARAMETRIC).unwrap();
    for gap in [32.0, 28.0] {
        let pins = BTreeMap::from([("gap".to_string(), Quantity::mm(gap))]);
        let prepared = prepare(input, None, &pins).unwrap();
        let mut backend = OcctBackend::new();
        let lowered = lower(&prepared, &mut backend, &LowerOptions::default()).unwrap();
        for code in ["W0910", "W0911"] {
            assert!(
                lowered
                    .diagnostics
                    .iter()
                    .any(|d| d.code.as_deref() == Some(code)),
                "{:?}",
                lowered.diagnostics
            );
        }
        let coil = lowered
            .model
            .components
            .iter()
            .find(|c| matches!(c.role, ComponentRole::DeformedElement { .. }))
            .unwrap();
        let [feature] = coil.features.as_slice() else {
            panic!("{coil:?}")
        };
        assert!(matches!(&feature.kind, FeatureKind::Frozen(f) if f.geometry.brep.is_some()));
        let occurrence = lowered
            .plan
            .occurrences
            .iter()
            .position(|o| matches!(o.placed, Placed::Spring(_)))
            .unwrap();
        assert_eq!(
            lowered.plan.occurrences[occurrence].pose.trans,
            [12.0, 12.0, 4.0]
        );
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
        assert!(deviations.is_empty(), "{deviations:?}");

        for (name, value) in [("gap", gap + 1.0), ("wire", 2.001)] {
            let moved = BTreeMap::from([(name.to_string(), Quantity::mm(value))]);
            assert!(lowered
                .model
                .evaluate(&moved)
                .guards
                .contains(&GuardStatus::Violated));
        }
        let script =
            set_parameters_script(&lowered.model, &pins, &Scope::Assembly, "spring").unwrap();
        assert!(script.contains("frozen spring pose requires"));
        let before = script.find("checkPinnedGuards(GUARDS, AT").unwrap();
        let assignment = script.find(".expression = NEW").unwrap();
        let recompute = script.find("DESIGN.computeAll()").unwrap();
        let seats = script.find("POSE(occAt(").unwrap();
        assert!(before < assignment && recompute < seats);
    }
    let output = dir.path().join("fusion");
    let args = ["--target", "fusion", "-o", output.to_str().unwrap()];
    let (_, strict) = run(
        &source,
        "export",
        &[args.as_slice(), &["--strict"]].concat(),
        1,
    );
    assert!(
        strict.contains("E0920") && strict.contains("W0910"),
        "{strict}"
    );
    assert!(!output.exists());
    let (_, warnings) = run(&source, "export", &args, 0);
    assert!(warnings.contains("W0910"), "{warnings}");
    assert!(std::fs::read_dir(output).unwrap().any(|e| {
        e.unwrap()
            .file_name()
            .to_string_lossy()
            .contains(".fusion.data-")
    }));
}
