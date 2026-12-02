//! Phase 1 front-end and kernel-free round-wire acceptance cases.

use datum_core::assembly::{build_graph_for, loose_parts, solve};
use datum_core::ir::{CompareOp, Metric};
use datum_core::material::WireMaterialId::{Dh, Ns14310};
use datum_core::pipeline::compile;
use datum_core::spring::{Compression, SpringBindings, SpringSiteId, Wire};
use datum_core::units::Dimension;

fn near(value: f64, expected: f64) {
    assert!(
        (value - expected).abs() <= (1e-5 * expected.abs()).max(0.5e-6),
        "{value} differs from {expected}"
    );
}

fn coil(active: f64, free: f64) -> Compression {
    Compression::new(
        Wire {
            d: 2.0,
            mean_d: 16.0,
            material: Dh,
        },
        free,
        active,
    )
    .unwrap()
}

#[test]
fn compression_law_matches_design_goldens() {
    let spring = coil(6.0, 38.0);
    near(spring.rate(), 6.632487);
    near(spring.solid_length(), 16.2);
    near(spring.gap_allowance(), 2.352);
    near(spring.min_length(), 18.552);
    near(spring.solid_diameter_growth(), 0.137007);
    near(spring.buckling_radicand(), -0.180716);
    assert_eq!(spring.critical_deflection(), None);
    near(spring.force(32.0), 39.794922);
    near(spring.corrected_stress(32.0), 237.617644);
    near(spring.force(28.0), 66.324870);
    near(spring.corrected_stress(28.0), 396.029407);
    near(spring.nominal_stress(spring.solid_length()), 736.381738);
    near(coil(20.0, 110.0).critical_deflection().unwrap(), 6.654795);

    let bore_d = 18.1;
    assert!(spring.outer_d_bounds()[0] < bore_d);
    assert!(spring.wire().mean_d + spring.stock().diameter_max < bore_d);
    assert!(spring.outer_d_bounds()[1] > bore_d);
    near(spring.loaded_mean_d(spring.solid_length()), 16.137007);
    near(spring.loaded_mean_d(spring.free_length()), 16.0);
    let i = spring.inner_d_bounds();
    near(i[0], 13.975);
    near(i[1], 14.162007);
}

#[test]
fn wire_tables_use_closed_upper_bounds_and_independent_tolerance_bands() {
    for (id, rm, next_rm, maximum, last_rm, last_tolerance) in [
        (Dh, 1980.0, 1970.0, 20.0, 1160.0, 0.100),
        (Ns14310, 1700.0, 1650.0, 10.0, 1250.0, 0.045),
    ] {
        let wire = id.material();
        let at = wire.stock(2.0).unwrap();
        assert_eq!((at.tensile_min, at.diameter_max), (rm, 2.025));
        assert_eq!(wire.stock(2.0_f64.next_up()).unwrap().tensile_min, next_rm);
        let last = wire.stock(maximum).unwrap();
        assert_eq!(
            (last.tensile_min, last.diameter_max),
            (last_rm, maximum + last_tolerance)
        );
        assert!(wire.stock(maximum.next_up()).is_none());
        assert!(wire.stock(f64::NAN).is_none());
        assert!(wire.stock(0.0).is_none());
    }
    let dh = Dh.material();
    assert_eq!(dh.stock(0.05).unwrap().tensile_min, 2800.0);
    assert!(dh.stock(0.05_f64.next_down()).is_none());
    assert_eq!(dh.stock(1.7).unwrap().diameter_max, 1.7 + 0.020);
    let d = 1.7_f64.next_up();
    assert_eq!(dh.stock(d).unwrap().diameter_max, d + 0.025);
    let ns = Ns14310.material();
    assert_eq!(ns.stock(2.25).unwrap().diameter_max, 2.25 + 0.025);
    let d = 2.25_f64.next_up();
    assert_eq!(ns.stock(d).unwrap().diameter_max, d + 0.030);
    assert_eq!(ns.stock(d).unwrap().tensile_min, 1650.0);
}

const FIXTURE: &str = r#"
struct Seat { d: Length }
fn check_spec(coil: Spring, wire: Material) {
    require(wire.shear_modulus == 81500MPa);
    require(wire_tensile_strength(wire, 2mm) == 1980MPa);
    require(wire_tensile_strength(spring_wire_14310, 2mm) == 1700MPa);
    require(coil.free_length == 38mm);
    require(coil.solid_length == 16.2mm);
    require(coil.min_length == 18.552mm);
    require(coil.outer_d == 18mm);
    require(coil.inner_d == 14mm);
    require(coil.active_coils == 6);
    require(coil.rate * 6mm > 39N);
}
fn main() {
    let base = box(24mm, 24mm, 4mm);
    let cap = box(24mm, 24mm, 4mm);
    let zero = cylinder(1mm, 1mm, datum_z());
    let deck = move(zero, 0mm, 0mm, 36mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, zero));
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let lid = move(zero, 12mm, 12mm, 0mm);
    let a = provide(base.spring_seat, Seat { d: 18mm }, pin);
    let b = provide(cap.spring_seat, Seat { d: 18mm }, lid);
    let rod = provide(base.spring_guide, Seat { d: 13mm }, pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    check_spec(coil, spring_wire_dh);
    let guide: SpringGuide = spring_rod(rod, 0.7mm);
    let bias: SpringSite = spring(a, b, coil, guide);
    obligation(39N <= spring_force([bias][0]), fdm);
    emit assembly(base, cap);
}
"#;

fn expect_code(source: &str, code: &str) {
    let result = compile(source);
    assert!(result.has_errors(), "{source}");
    assert!(
        result
            .diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some(code)),
        "{code}: {:?}",
        result.diagnostics
    );
}

#[test]
fn spring_application_and_force_metric_keep_the_rigid_graph_identical() {
    let result = compile(FIXTURE);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let root = result.emits[0].shape.unwrap();
    let design = result.design.unwrap();
    assert_eq!(design.springs.len(), 1);
    assert_eq!(design.spring_sites.len(), 1);
    let metric = design.obligations[0].predicate.as_ref().unwrap();
    assert_eq!(metric.metric, Metric::SpringForce(SpringSiteId(0)));
    assert_eq!(metric.op, CompareOp::Ge);
    assert_eq!(metric.threshold.dim, Dimension::Force);
    assert_eq!(metric.threshold.value, 39.0);
    let graph = build_graph_for(&design, root);
    let solved = solve(&design, &graph);
    let scoped = design.scoped_to(root);
    let bindings = SpringBindings::new(&scoped, &graph);
    let members = bindings.resolve(&scoped.spring_sites[0]).unwrap().unwrap();
    assert_eq!((members.a, members.b, members.guide), (0, 1, Some(0)));

    let mut rigid = design.clone();
    rigid.springs.clear();
    rigid.spring_sites.clear();
    rigid.obligations.clear();
    let rigid_graph = build_graph_for(&rigid, root);
    let rigid_solved = solve(&rigid, &rigid_graph);
    assert_eq!(graph, rigid_graph);
    assert_eq!(solved, rigid_solved);
    assert_eq!(
        loose_parts(&design, &graph, &solved),
        loose_parts(&rigid, &rigid_graph, &rigid_solved)
    );
}

#[test]
fn spring_scoping_requires_a_complete_placed_root() {
    let complete_and_partial = FIXTURE.replace(
        "emit assembly(base, cap);",
        "emit assembly(base, cap); emit base; emit cap;",
    );
    let result = compile(&complete_and_partial);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let design = result.design.unwrap();
    let partial = build_graph_for(&design, result.emits[1].shape.unwrap());
    assert_eq!(
        SpringBindings::new(&design, &partial)
            .resolve(&design.spring_sites[0])
            .unwrap(),
        None
    );
    expect_code(
        &FIXTURE.replace("emit assembly(base, cap);", "emit base; emit cap;"),
        "E0831",
    );
    expect_code(
        &FIXTURE.replace("emit assembly(base, cap);", "emit box(1mm, 1mm, 1mm);"),
        "E0831",
    );
    expect_code(
        &FIXTURE.replace("glue(provide", "let temporary = (provide"),
        "E0831",
    );
    expect_code(
        &FIXTURE.replace("Seat { d: 18mm }, lid", "Seat { d: 18mm }"),
        "E0831",
    );
    expect_code(
        &FIXTURE.replace("provide(base.spring_guide", "provide(zero.spring_guide"),
        "E0831",
    );
    let repeated_owner = FIXTURE.replace(
        "emit assembly(base, cap);",
        "let copy = move(base, 100mm, 0mm, 0mm); emit assembly(base, cap, copy);",
    );
    expect_code(&repeated_owner, "E0831");
}

#[test]
fn spring_rejects_bad_dimensions_binding_metrics_and_operating_poses() {
    let fixture = FIXTURE.replace("check_spec(coil, spring_wire_dh);", "");
    for (needle, replacement, code) in [
        ("6, spring_wire_dh", "1, spring_wire_dh", "E0830"),
        ("6, spring_wire_dh", "6, mild_steel", "E0830"),
        ("6, spring_wire_dh", "6, 2mm", "E0100"),
        ("38mm, 6", "18mm, 6", "E0830"),
        ("38mm, 6", "80mm, 6", "E0835"),
        ("36mm", "22mm", "E0833"),
        ("36mm", "42.1mm", "E0834"),
        ("36mm", "2mm", "E0832"),
        (
            "let lid = move(zero, 12mm",
            "let lid = move(zero, 13mm",
            "E0832",
        ),
        (
            "let lid = move(zero,",
            "let lid = move(rotate(zero, 1, 0, 0, 0.2deg),",
            "E0832",
        ),
        ("spring(a, b, coil, guide)", "spring(a, rod, coil)", "E0831"),
        (
            "obligation(39N <= spring_force([bias][0]), fdm);",
            "let f = spring_force(bias);",
            "E0313",
        ),
        (
            "39N <= spring_force([bias][0])",
            "39N <= 2 * spring_force(bias)",
            "E0313",
        ),
        (
            "39N <= spring_force([bias][0])",
            "spring_force(bias) <= spring_force(bias)",
            "E0313",
        ),
    ] {
        expect_code(&fixture.replace(needle, replacement), code);
    }
    expect_code(
        &FIXTURE.replace("coil.active_coils", "coil.missing_property"),
        "E0121",
    );
    // An abstract Spring accepts fields shared with other kinds in the
    // checker. The evaluator still rejects the field on a compression coil.
    expect_code(
        &FIXTURE.replace(
            "coil.active_coils == 6",
            "coil.angular_rate == 1N * 1mm / 1deg",
        ),
        "E0831",
    );
    let stress = fixture
        .replace("38mm, 6", "48mm, 6")
        .replace("36mm", "24mm");
    expect_code(&stress, "E0835");
    let slender = fixture
        .replace("38mm, 6", "110mm, 20")
        .replace("36mm", "94mm");
    expect_code(
        &slender.replace("spring(a, b, coil, guide)", "spring(a, b, coil)"),
        "E0836",
    );
    expect_code(&slender.replace("0.7mm", "1.1mm"), "E0836");
    let candidate = compile(&slender.replace("spring_rod", "spring_bore"));
    assert!(candidate.accepted(), "{:?}", candidate.diagnostics);
}

#[test]
fn spring_pose_without_a_kernel_is_indeterminate_and_scope_stable() {
    use datum_core::assembly_collision::check_collisions;
    use datum_core::discharge::Status;
    use datum_core::geom::StubBackend;
    use datum_core::spring_pose::{resolve_poses, Effort};

    let fixture = FIXTURE.replace(
        "emit assembly(base, cap);",
        "emit assembly(base, cap); emit base; emit cap;",
    );
    let result = compile(&fixture);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let design = result.design.unwrap();
    let full = result.emits[0].shape.unwrap();
    let full_design = design.scoped_to(full);
    let graph = build_graph_for(&full_design, full);
    let poses = resolve_poses(&full_design, &graph, &solve(&full_design, &graph));
    let [pose] = poses.elements.as_slice() else {
        panic!("{poses:?}")
    };
    assert_eq!(pose.site, SpringSiteId(0));
    let Effort::Force(force) = pose.effort else {
        panic!("expected axial force")
    };
    near(force, 39.794922);
    assert!(poses.diagnostics.is_empty());
    let report = check_collisions(&full_design, &graph, &mut StubBackend::new());
    assert_eq!(report.springs.status(), Status::Indeterminate, "{report:?}");
    assert!(report
        .springs
        .diagnostics
        .iter()
        .any(|d| d.code.as_deref() == Some("W0831")));
    for emit in &result.emits[1..] {
        let partial = emit.shape.unwrap();
        let scoped = design.scoped_to(partial);
        let graph = build_graph_for(&scoped, partial);
        let report = check_collisions(&scoped, &graph, &mut StubBackend::new());
        assert_eq!(report.springs, Default::default(), "{report:?}");
    }
}

#[test]
fn spring_travel_without_a_kernel_keeps_the_analytic_range_and_warns() {
    use datum_core::discharge::Status;
    use datum_core::geom::StubBackend;
    use datum_core::motion_check::check_motion;

    let fixture = FIXTURE.replace(
        "glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, zero));",
        "rail(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, zero), -4mm, 0mm, 0mm);",
    );
    let result = compile(&fixture);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let root = result.emits[0].shape.unwrap();
    let design = result.design.unwrap().scoped_to(root);
    let graph = build_graph_for(&design, root);
    let report = check_motion(&design, &graph, &mut StubBackend::new());
    assert_eq!(report.status(), Status::Indeterminate, "{report:?}");
    let sweep = &report.sweeps[0];
    assert!(
        sweep
            .spring_diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("W0830")),
        "{report:?}"
    );
    assert!(
        sweep
            .spring_diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("W0831")),
        "{report:?}"
    );
    assert_eq!(sweep.springs[0].length, [28.0, 32.0]);
    assert!(!sweep.springs[0].certified);
}
