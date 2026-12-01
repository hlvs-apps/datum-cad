use datum_core::assembly::{build_graph_for, solve};
use datum_core::assembly_collision::{check_collisions, SpringObstacle};
use datum_core::discharge::Status;
use datum_core::geom::{lower_shape_to, placement_of, GeometryBackend};
use datum_core::pipeline::compile;
use datum_core::spring_pose::{measure_pose, pose_geometry, resolve_finished_poses};
use datum_occt::OcctBackend;

const SEATS: &str = r#"
struct Seat { d: Length }
fn main() {
    let base = box(24mm, 24mm, 4mm);
    let cap = box(24mm, 24mm, 4mm);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 0mm, 0mm, 36mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, marker));
    let lower = move(marker, 12mm, 12mm, 4mm);
    let upper = move(marker, 12mm, 12mm, 0mm);
    let a = provide(base.spring_seat, Seat { d: 18mm }, lower);
    let b = provide(cap.spring_seat, Seat { d: 18mm }, upper);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil);
    emit assembly(base, cap);
    emit base;
}
"#;

fn inspect(source: &str, test: impl FnOnce(datum_core::ir::Design, datum_core::ir::ShapeId)) {
    let result = compile(source);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    test(result.design.unwrap(), result.emits[0].shape.unwrap());
}

#[test]
fn spring_pose_builds_one_ground_solid_with_real_bearings_at_two_lengths() {
    for length in [32, 28] {
        let source = SEATS.replace("36mm", &format!("{}mm", length + 4));
        inspect(&source, |design, root| {
            let design = design.scoped_to(root);
            let graph = build_graph_for(&design, root);
            let solved = solve(&design, &graph);
            let mut kernel = OcctBackend::new();
            let (_, placements) = lower_shape_to(&design, &mut kernel, root).unwrap();
            let members: Vec<_> = graph
                .parts
                .iter()
                .map(|p| placement_of(&placements, p.shape))
                .collect();
            let poses = resolve_finished_poses(&design, &graph, &solved, &members, &mut kernel);
            let [pose] = poses.elements.as_slice() else {
                panic!("{poses:?}")
            };
            assert_eq!(pose.length(), f64::from(length));
            let measured = measure_pose(&design, pose, &members, &mut kernel);
            assert_eq!(measured.status(), Status::Pass, "{measured:?}");
            let body = measured.body.unwrap();
            assert!(kernel.valid_single_solid(body).unwrap());
            assert!(measured.bearings.iter().flatten().all(|p| p.area > 1.0));
            let mut scratch = datum_core::ir::Design::default();
            let shape = pose_geometry(&mut scratch, pose).unwrap();
            assert_eq!(scratch.paths.len(), 3);
            let (coil, _) = lower_shape_to(&scratch, &mut kernel, shape).unwrap();
            assert!(kernel.section_curves(coil, 2, -0.001).unwrap().is_empty());
            assert!(kernel
                .section_curves(coil, 2, f64::from(length) + 0.001)
                .unwrap()
                .is_empty());
            assert!(!kernel.section_curves(coil, 2, 0.001).unwrap().is_empty());
            assert!(!kernel
                .section_curves(coil, 2, f64::from(length) - 0.001)
                .unwrap()
                .is_empty());
        });
    }
}

#[test]
fn spring_bore_that_fits_free_od_fails_loaded_clearance() {
    let source = SEATS
        .replace(
            "let base = box(24mm, 24mm, 4mm);",
            r#"
            let blank = box(24mm, 24mm, 36mm);
            let bore = move(cylinder(18.10mm, 32mm, datum_z()), 12mm, 12mm, 4mm);
            let base = cut(blank, bore);
        "#,
        )
        .replace(
            "spring(a, b, coil);",
            r#"
            let guide = provide(base.spring_guide, Seat { d: 18.1mm }, bore);
            spring(a, b, coil, spring_bore(guide, 0.5mm));
        "#,
        );
    inspect(&source, |design, root| {
        let design = design.scoped_to(root);
        let graph = build_graph_for(&design, root);
        let report = check_collisions(&design, &graph, &mut OcctBackend::new());
        assert_eq!(report.springs.status(), Status::Fail, "{report:?}");
        assert!(
            report
                .springs
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0837")
                    && d.message.contains("radial clearance")),
            "{report:?}"
        );
    });
}

#[test]
fn spring_seat_member_can_obstruct_its_own_coil_outside_patch() {
    let source = SEATS.replace(
        "let base = box(24mm, 24mm, 4mm);",
        r#"
        let floor = box(24mm, 24mm, 4mm);
        let spigot = move(box(2mm, 2mm, 2mm), 19mm, 11mm, 3.5mm);
        let base = fuse(floor, spigot);
    "#,
    );
    inspect(&source, |design, root| {
        let design = design.scoped_to(root);
        let graph = build_graph_for(&design, root);
        let report = check_collisions(&design, &graph, &mut OcctBackend::new());
        assert!(
            report
                .springs
                .pairs
                .iter()
                .any(|p| p.obstacle == SpringObstacle::Member(0) && p.status == Status::Fail),
            "{report:?}"
        );
        assert!(report
            .springs
            .diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0839")));
    });
}

#[test]
fn colocated_spring_sites_collide_as_distinct_bodies() {
    let source = SEATS.replace(
        "spring(a, b, coil);",
        "spring(a, b, coil); spring(a, b, coil);",
    );
    inspect(&source, |design, root| {
        let graph = build_graph_for(&design, root);
        let report = check_collisions(&design.scoped_to(root), &graph, &mut OcctBackend::new());
        assert!(
            report.springs.pairs.iter().any(
                |p| matches!(p.obstacle, SpringObstacle::Spring(_)) && p.status == Status::Fail
            ),
            "{report:?}"
        );
    });
}

#[test]
fn direct_axial_spring_travel_certifies_length_force_strength_and_clearance() {
    let source = SEATS
        .replace("glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, marker));",
                 "rail(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, marker), -4mm, 0mm, 0mm);");
    inspect(&source, |design, root| {
        let design = design.scoped_to(root);
        let graph = build_graph_for(&design, root);
        let report =
            datum_core::motion_check::check_motion(&design, &graph, &mut OcctBackend::new());
        assert_eq!(report.status(), Status::Pass, "{report:#?}");
        let range = &report.sweeps[0].springs[0];
        assert!(range.certified);
        assert_eq!(range.length, [28.0, 32.0]);
        assert!((range.force[0] - 39.794922).abs() < 1e-5);
        assert!((range.force[1] - 66.324870).abs() < 1e-5);
        assert!((range.corrected_stress[1] - 396.029407).abs() < 1e-5);
    });
}

fn round_slide() -> String {
    SEATS.replace(
        "glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, marker));",
        "slide(provide(base.deck, Seat { d: 4mm }, move(deck, 12mm, 12mm, 0mm)), provide(cap.deck, Seat { d: 4.4mm }, move(marker, 12mm, 12mm, 0mm)), -4mm, 0mm, 0mm);",
    )
}

fn check_round_slide(source: &str, certified: bool) {
    inspect(source, |design, root| {
        let design = design.scoped_to(root);
        let graph = build_graph_for(&design, root);
        let report =
            datum_core::motion_check::check_motion(&design, &graph, &mut OcctBackend::new());
        let sweep = &report.sweeps[0];
        assert_eq!(sweep.springs[0].certified, certified, "{report:#?}");
        assert_eq!(
            sweep
                .spring_diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("W0830")),
            !certified,
            "{report:#?}"
        );
        assert_eq!(sweep.springs[0].length, [28.0, 32.0]);
        assert!((sweep.springs[0].force[0] - 39.794922).abs() < 1e-5);
        assert!((sweep.springs[0].force[1] - 66.324870).abs() < 1e-5);
    });
}

#[test]
fn coaxial_spring_certifies_on_a_round_slide() {
    let source = round_slide();
    check_round_slide(&source, true);
    // Both seats are slightly eccentric, but the complete roll still keeps
    // them within the lateral tolerance and the bearing on solid material.
    check_round_slide(
        &source
            .replace(
                "let lower = move(marker, 12mm",
                "let lower = move(marker, 12.01mm",
            )
            .replace(
                "let upper = move(marker, 12mm",
                "let upper = move(marker, 12.01mm",
            ),
        true,
    );
}

#[test]
fn offset_spring_needs_a_spin_restraint_on_a_round_slide() {
    let source = round_slide()
        .replace(
            "let lower = move(marker, 12mm",
            "let lower = move(marker, 14mm",
        )
        .replace(
            "let upper = move(marker, 12mm",
            "let upper = move(marker, 14mm",
        );
    check_round_slide(&source, false);
    let restrained = source.replace(
        "let lower =",
        "rail(provide(base.rail, Seat { d: 1mm }, deck), provide(cap.rail, Seat { d: 1mm }, marker), -4mm, 0mm);
         let lower =",
    );
    check_round_slide(&restrained, true);
}

#[test]
fn round_slide_spring_certifies_with_a_screwed_cap() {
    let source = round_slide()
        .replace(
            "let cap = box(24mm, 24mm, 4mm);",
            r#"
            process fdm;
            let hole = move(printed_thread_hole(6mm, 1mm, 8mm), 4mm, 4mm, 4mm);
            let carriage = cut(move(box(24mm, 24mm, 10mm), 0mm, 0mm, 4mm), hole);
            let thread = move(printed_thread(6mm, 1mm, 5mm), 4mm, 4mm, 4mm);
            let head = move(cylinder(7mm, 1mm, datum_z()), 4mm, 4mm, 3.9mm);
            let cap = fuse(box(24mm, 24mm, 4mm), head, thread);
            screw(hole, thread);
            "#,
        )
        .replace("provide(cap.deck", "provide(carriage.deck")
        .replace("assembly(base, cap)", "assembly(base, carriage, cap)");
    check_round_slide(&source, true);
}

#[test]
fn round_slide_spring_needs_two_separated_bolts_to_hold_the_cap() {
    let source = round_slide()
        .replace(
            "let cap = box(24mm, 24mm, 4mm);",
            r#"
            let carriage = move(box(24mm, 24mm, 8mm), 0mm, 0mm, 4mm);
            let cap = box(24mm, 24mm, 4mm);
            let bolt_a = move(cylinder(3mm, 1mm, datum_z()), 2.5mm, 2.5mm, 4mm);
            let bolt_b = move(bolt_a, 19mm, 0mm, 0mm);
            bolt(provide(carriage.a, Seat { d: 3mm }, bolt_a), provide(cap.a, Seat { d: 3mm }, bolt_a), cap_screw(M3, 10));
            BOLT_B
            "#,
        )
        .replace("provide(cap.deck", "provide(carriage.deck")
        .replace("assembly(base, cap)", "assembly(base, carriage, cap)");
    check_round_slide(&source.replace("BOLT_B", ""), false);
    check_round_slide(
        &source.replace("BOLT_B", "bolt(provide(carriage.b, Seat { d: 3mm }, bolt_b), provide(cap.b, Seat { d: 3mm }, bolt_b), cap_screw(M3, 10));"),
        true,
    );
}

// A crank turns around Y. Its link moves the carriage along Z with
// z(q) = -5 cos(q) + sqrt(30² - (5 sin(q))²).
const CRANK: &str = r#"
struct Seat { d: Length }
fn main() {
    let base = move(box(30mm, 30mm, 4mm), 25mm, -15mm, FLOOR - 4mm);
    let crank = move(box(2mm, 2mm, 2mm), -10mm, 45mm, 0mm);
    let rod = move(box(2mm, 2mm, 2mm), 10mm, 55mm, 0mm);
    let cap = move(box(30mm, 30mm, 3mm), 25mm, -15mm, 25mm);
    let shaft = rotate(cylinder(4mm, 2mm, datum_z()), 1, 0, 0, -90deg);
    let cross = move(shaft, 0mm, 0mm, -5mm);
    let end = move(shaft, 0mm, 0mm, 25mm);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 0mm, 0mm, 25mm);
    pivot(provide(base.axle, Seat { d: 4mm }, shaft), provide(crank.hub, Seat { d: 4.4mm }, shaft), LO, HI, LO);
    pivot(provide(crank.pin, Seat { d: 4mm }, cross), provide(rod.eye, Seat { d: 4.4mm }, cross));
    pivot(provide(rod.end, Seat { d: 4mm }, end), provide(cap.pin, Seat { d: 4.4mm }, end));
    rail(provide(base.rail, Seat { d: 1mm }, deck), provide(cap.rail, Seat { d: 1mm }, deck), -1mm, 11mm);
    let a = provide(base.spring_seat, Seat { d: 18mm }, move(marker, 40mm, 0mm, FLOOR));
    let b = provide(cap.spring_seat, Seat { d: 18mm }, move(marker, 40mm, 0mm, 25mm));
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil);
    emit assembly(base, crank, rod, cap);
}
"#;

#[test]
fn spring_reports_midrange_bind_in_a_passive_linkage() {
    let source = CRANK
        .replace("FLOOR", "7mm")
        .replace("LO", "-60deg")
        .replace("HI", "60deg");
    inspect(&source, |design, root| {
        let graph = build_graph_for(&design, root);
        let report =
            datum_core::motion_check::check_motion(&design, &graph, &mut OcctBackend::new());
        assert!(
            report
                .sweeps
                .iter()
                .flat_map(|s| &s.spring_diagnostics)
                .any(|d| d.code.as_deref() == Some("E0833") && d.message.contains("driver #0")),
            "{report:#?}"
        );
    });
}

#[test]
fn spring_does_not_certify_double_reversal_from_end_and_midpoint_poses() {
    let source = CRANK
        .replace("FLOOR", "0mm")
        .replace("LO", "-90deg")
        .replace("HI", "270deg");
    inspect(&source, |design, root| {
        let graph = build_graph_for(&design, root);
        let report =
            datum_core::motion_check::check_motion(&design, &graph, &mut OcctBackend::new());
        let sweep = &report.sweeps[0];
        assert!(sweep.unsolved.is_empty(), "{sweep:#?}");
        assert!(
            sweep
                .spring_diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("W0830")),
            "{report:#?}"
        );
        assert!(
            sweep
                .spring_diagnostics
                .iter()
                .all(|d| d.severity == datum_core::diag::Severity::Warning),
            "{sweep:#?}"
        );
        let range = &sweep.springs[0];
        assert!(!range.certified);
        assert!(
            (range.length[0] - 25.0).abs() < 0.01 && (range.length[1] - 35.0).abs() < 0.01,
            "{range:?}"
        );
    });
}

#[test]
fn spring_guide_uses_finished_circumference_on_the_active_span() {
    let source = SEATS
        .replace(
            "let base = box(24mm, 24mm, 4mm);",
            r#"
            let floor = box(24mm, 24mm, 4mm);
            let rod = move(cylinder(13mm, 32.5mm, datum_z()), 12mm, 12mm, 3.5mm);
            let slot = move(box(5mm, 3mm, 1mm), 16mm, 10.5mm, NOTCH);
            let base = cut(fuse(floor, rod), slot);
        "#,
        )
        .replace(
            "spring(a, b, coil);",
            r#"
            let guide = provide(base.spring_guide, Seat { d: 13mm }, rod);
            spring(a, b, coil, spring_rod(guide, 0.7mm));
        "#,
        );
    for (notch, expected) in [("4.5mm", Status::Pass), ("16mm", Status::Fail)] {
        inspect(&source.replace("NOTCH", notch), |design, root| {
            let graph = build_graph_for(&design, root);
            let report = check_collisions(&design.scoped_to(root), &graph, &mut OcctBackend::new());
            assert_eq!(report.springs.status(), expected, "{report:#?}");
            if expected == Status::Fail {
                assert!(report
                    .springs
                    .diagnostics
                    .iter()
                    .any(|d| d.code.as_deref() == Some("E0837")
                        && d.message.contains("active coils")));
            }
        });
    }
}

#[test]
fn spring_checks_clearance_on_the_free_side_of_a_verified_rod_guide() {
    let source = SEATS
        .replace(
            "let base = box(24mm, 24mm, 4mm);",
            r#"
            let floor = box(24mm, 24mm, 4mm);
            let rod = move(cylinder(13mm, 32.5mm, datum_z()), 12mm, 12mm, 3.5mm);
            let stop = move(cylinder(0.2mm, 8mm, datum_z()), 21.5mm, 12mm, 3.5mm);
            let base = fuse(floor, rod, stop);
        "#,
        )
        .replace(
            "spring(a, b, coil);",
            r#"
            let guide = provide(base.spring_guide, Seat { d: 13mm }, rod);
            spring(a, b, coil, spring_rod(guide, 0.7mm));
        "#,
        );
    inspect(&source, |design, root| {
        let graph = build_graph_for(&design, root);
        let report = check_collisions(&design.scoped_to(root), &graph, &mut OcctBackend::new());
        assert!(
            report
                .springs
                .pairs
                .iter()
                .any(|p| p.obstacle == SpringObstacle::Member(0)
                    && p.overlap.is_some_and(|v| v < 1e-6)
                    && p.bow_overlap.is_some_and(|v| v > 1e-6)
                    && p.status == Status::Fail),
            "{report:#?}"
        );
    });
}
