#![cfg(feature = "occt")]

use std::collections::BTreeMap;
use std::path::Path;
use std::process::Command;

use datum_core::geom::GeometryBackend;
use datum_core::pipeline::CompileInput;
use datum_core::units::Quantity;
use datum_occt::OcctBackend;
use datum_param::export::{lower, prepare, LowerOptions};
use datum_param::lower::assembly::{plan_deliverable, Placed, Source};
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

// Value: protects=the spring checks of a machine emitted in two poses report the same — every
// stdout and stderr byte of `verify` and `export`, every exported file — whether the roots
// are measured in turn (`DATUM_SPRING_ROOT_THREADS=1`: each reported before the next) or at
// once by the pool (each on its own thread and kernel backend, reported after all were
// measured); fails_when=the pool changes a verdict, a line or its order, or a written file;
// why_new=the bounded root pool (`spring_report::measure_roots`); seam=the CLI;
// no_claim=which schedule `auto` picks (`memory::concurrent_jobs`).
#[test]
fn two_poses_report_the_same_measured_in_turn_or_at_once() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("spring.datum");
    std::fs::write(&source, TWO_VIEWS).unwrap();
    let run_with = |threads: &str, command: &str, args: &[&str]| {
        let output = Command::new(env!("CARGO_BIN_EXE_datum"))
            .env("DATUM_SPRING_ROOT_THREADS", threads)
            .env("DATUM_GATE_CACHE", "off")
            .arg(command)
            .arg(&source)
            .args(args)
            .output()
            .unwrap();
        let text = |b: &[u8]| String::from_utf8_lossy(b).into_owned();
        (
            output.status.code(),
            text(&output.stdout),
            text(&output.stderr),
        )
    };
    let mut seen = Vec::new();
    for threads in ["1", "2"] {
        let verify = run_with(threads, "verify", &[]);
        let parts = dir.path().join(format!("parts-{threads}"));
        let export = run_with(threads, "export", &["-o", parts.to_str().unwrap()]);
        let normalize = |s: &str| s.replace(parts.to_str().unwrap(), "<out>");
        let export = (export.0, normalize(&export.1), normalize(&export.2));
        let files: BTreeMap<String, Vec<u8>> = std::fs::read_dir(&parts)
            .unwrap()
            .map(|e| {
                let e = e.unwrap();
                let name = e.file_name().to_string_lossy().into_owned();
                (name, std::fs::read(e.path()).unwrap())
            })
            .collect();
        seen.push((verify, export, files));
    }
    let (verify, export, files) = &seen[0];
    assert_eq!(verify.0, Some(0), "{verify:?}");
    assert_eq!(export.0, Some(0), "{export:?}");
    assert!(
        verify.1.contains("Springs in emitted pose #2"),
        "both roots report: {verify:?}"
    );
    assert!(files.contains_key("open.step") && files.contains_key("closed.step"));
    assert!(
        seen[0] == seen[1],
        "in turn: {:?}\nat once: {:?}",
        seen[0].0,
        seen[1].0
    );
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

/// The `field`-th (0-based) leading string argument of every `<entity>('…','…'` record in a
/// STEP file, in file order (`PRODUCT` 0 = the product name, `NEXT_ASSEMBLY_USAGE_OCCURRENCE`
/// 1 = the instance name).
fn step_names(step: &str, entity: &str, field: usize) -> Vec<String> {
    step.split(&format!("{entity}('"))
        .skip(1)
        .filter_map(|rest| rest.split('\'').nth(2 * field))
        .map(str::to_string)
        .collect()
}

// Value: protects=the assembled STEP of a spring in an assembly whose member is a NAMED part
// (LANGUAGE.md §7.5): the coil is the plain product `spring-1` (no tab, no part-name prefix)
// and its instance name differs from every member's, while the named member's product is its
// part name and its instance keeps the member name; fails_when=`plan_springs` reserves the raw
// `<product>\t<member>` item names (the coil renamed or prefixed), or `write_named_plan` splits
// the `/` groups before the product tab (a tab or the part name leaks into a product or an
// instance); why_new=the hand merge of origin/main's named parts (`member_step_names`) with
// the springs branch's spring bodies in the assembled STEP (d829923); no_claim=the per-part
// export (a part NAMED like a spring body is the next test's case).
#[test]
fn a_spring_beside_a_named_member_is_a_plain_product_in_the_assembled_step() {
    let named = PARAMETRIC.replace(
        "    let cap = box(24mm, 24mm, 4mm);",
        "    let cap = box(24mm, 24mm, 4mm);\n    base.name = \"grundplatte\";",
    );
    assert_ne!(named, PARAMETRIC, "the fixture's anchor line moved");
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("spring.datum");
    std::fs::write(&source, &named).unwrap();
    let out = dir.path().join("assembly.step");
    run(&source, "assembly", &["-o", out.to_str().unwrap()], 0);
    coil_in_step(&out, 32.0);
    let step = std::fs::read_to_string(&out).unwrap();
    assert!(!step.contains('\t'), "a tab leaked into the STEP");
    // The named member's product is its part name, the coil's is plain `spring-1`.
    assert_eq!(
        step_names(&step, "PRODUCT", 0),
        ["rig", "grundplatte", "cap", "spring-1"]
    );
    // Every instance name is distinct: the members keep theirs, the coil does not take one.
    assert_eq!(
        step_names(&step, "NEXT_ASSEMBLY_USAGE_OCCURRENCE", 1),
        ["base", "cap", "spring-1"]
    );
}

#[test]
fn a_part_named_like_a_spring_keeps_the_step_products_distinct() {
    // A named part's product is its name (LANGUAGE.md §7.5); the spring's STEP
    // name is its product too, so it must step aside from `spring-1`.
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("spring.datum");
    std::fs::write(
        &source,
        PARAMETRIC.replace(
            "    return assembly(base, cap);",
            "    base.name = \"spring-1\";\n    return assembly(base, cap);",
        ),
    )
    .unwrap();
    let out = dir.path().join("a.step");
    run(&source, "assembly", &["-o", out.to_str().unwrap()], 0);
    let step = std::fs::read_to_string(&out).unwrap();
    assert_eq!(
        step.matches("PRODUCT('spring-1'").count(),
        1,
        "one product named spring-1:\n{step}"
    );
    assert!(step.contains("PRODUCT('spring-1-2'"), "{step}");
}

#[test]
fn a_named_leaf_host_names_its_parametric_component() {
    // The parametric export configures a part function: the example's `main` body
    // becomes `rig()`, with the design-level process kept in `main`.
    let src = include_str!("../../../examples/printed_leaf_spring.datum")
        .replace(
            "    base.print_up = (0, 0, 1);",
            "    base.print_up = (0, 0, 1);\n    base.name = \"Federbasis\";",
        )
        .replace("fn main() {\n    process fdm;\n", "fn rig() -> Part {\n")
        .replace(
            "    emit assembly(base, pad, keeper);\n}",
            "    return assembly(base, pad, keeper);\n}\nfn main() { process fdm; emit rig(); }",
        );
    assert!(src.contains("emit rig()") && src.contains("Federbasis"));
    let prepared = prepare(CompileInput::Source(&src), None, &BTreeMap::new()).unwrap();
    let mut backend = OcctBackend::new();
    let plan = plan_deliverable(
        prepared.design(),
        Some(&prepared.report),
        prepared.root(),
        &prepared.model_name(),
        &mut backend,
    )
    .unwrap();
    let hosts: Vec<&str> = plan
        .components
        .iter()
        .filter(|c| matches!(c.source, Source::LeafHost(_)))
        .map(|c| c.name.as_str())
        .collect();
    assert_eq!(hosts, ["Federbasis"]);
}

// Value: protects=springs of one spec at the same gap are ONE component of the exported
// assembly (one Fusion document, one name), placed at each seat, and a spring at another gap
// stays its own; fails_when=every spring site is its own component (three identical
// documents `Druckfeder`, `Druckfeder_2`, `Druckfeder_3` — the Verschalung, 2026-12-15) or
// unequal coils are merged; why_new=springs were never merged like a part's copies;
// seam=datum_param::lower::assembly::plan_deliverable; no_claim=the Fusion run itself.
#[test]
fn equal_springs_are_one_component_placed_at_each_seat() {
    let src = r#"
struct Seat { d: Length }
fn rig() -> Part {
    let base = box(90mm, 24mm, 4mm);
    let cap = box(60mm, 24mm, 4mm);
    let cap2 = box(24mm, 24mm, 4mm);
    let marker = cylinder(1mm, 1mm, datum_z());
    glue(provide(base.deck, Seat { d: 1mm }, move(marker, 0mm, 0mm, 36mm)), provide(cap.deck, Seat { d: 1mm }, marker));
    glue(provide(base.deck2, Seat { d: 1mm }, move(marker, 64mm, 0mm, 32mm)), provide(cap2.deck, Seat { d: 1mm }, marker));
    let spec = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(provide(base.s1, Seat { d: 18mm }, move(marker, 12mm, 12mm, 4mm)), provide(cap.s1, Seat { d: 18mm }, move(marker, 12mm, 12mm, 0mm)), spec);
    spring(provide(base.s2, Seat { d: 18mm }, move(marker, 40mm, 12mm, 4mm)), provide(cap.s2, Seat { d: 18mm }, move(marker, 40mm, 12mm, 0mm)), spec);
    spring(provide(base.s3, Seat { d: 18mm }, move(marker, 76mm, 12mm, 4mm)), provide(cap2.s3, Seat { d: 18mm }, move(marker, 12mm, 12mm, 0mm)), spec);
    return assembly(base, cap, cap2);
}
fn main() { emit rig(); }
"#;
    let prepared = prepare(CompileInput::Source(src), None, &BTreeMap::new()).unwrap();
    let mut backend = OcctBackend::new();
    let plan = plan_deliverable(
        prepared.design(),
        Some(&prepared.report),
        prepared.root(),
        &prepared.model_name(),
        &mut backend,
    )
    .unwrap();
    let springs: Vec<usize> = (0..plan.components.len())
        .filter(|&c| matches!(plan.components[c].source, Source::DeformedElement(_)))
        .collect();
    let placed: Vec<usize> = springs
        .iter()
        .map(|&c| plan.occurrences.iter().filter(|o| o.component == c).count())
        .collect();
    // the two coils at 32 mm share one component, the one at 28 mm is its own
    assert_eq!(placed, [2, 1], "{:?}", plan.components);
    let poses: Vec<_> = plan
        .occurrences
        .iter()
        .filter(|o| o.component == springs[0])
        .map(|o| o.pose.trans)
        .collect();
    assert_ne!(poses[0], poses[1], "each placed at its own seat");
}
