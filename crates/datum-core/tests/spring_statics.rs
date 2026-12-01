//! Kernel-free Phase 2 statics acceptance. Finished contact area and assembly
//! retention are separate checks on these same settled placements.

use datum_core::assembly::{build_graph_for, solve};
use datum_core::ir::Metric;
use datum_core::pipeline::compile;
use datum_core::spring_statics::{self, Effort, Equilibrium, Stability, StopSiteId};

const PLUNGER: &str = include_str!("fixtures/spring_statics_plunger.datum");

fn near(value: f64, expected: f64) {
    assert!((value - expected).abs() < 7e-7, "{value} != {expected}");
}

fn accepted(source: &str) -> Equilibrium {
    let report = compile(source);
    assert!(!report.has_errors(), "{:?}", report.diagnostics);
    let design = report.design.unwrap();
    let graph = build_graph_for(&design, report.emits[0].shape.unwrap());
    let result = spring_statics::solve(&design, &graph, &[])
        .unwrap()
        .unwrap();
    assert_eq!(solve(&design, &graph), result.solved);
    assert!(result.residuals.force_balance <= result.residuals.balance_tolerance);
    assert_eq!(
        result,
        spring_statics::solve(&design, &graph, &[])
            .unwrap()
            .unwrap()
    );
    result
}

fn rejects(source: &str, code: &str) {
    let report = compile(source);
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some(code)),
        "{:?}",
        report.diagnostics
    );
}

#[test]
fn spring_statics_plunger_contacts_and_interior() {
    let closed = accepted(PLUNGER);
    near(closed.pose.coords[0][0], 8.0);
    assert_eq!(closed.stability, Stability::StrictMinimum);
    assert_eq!(closed.active_set().collect::<Vec<_>>(), [StopSiteId(1)]);
    near(closed.stops[1].reaction.value().unwrap(), 3.264974);
    let bounds = closed.stops[1].bounds;
    assert!(bounds.lower > 3.2649 && bounds.upper.unwrap() < 3.2651);

    let interior = accepted(&PLUNGER.replace("plunger(10N)", "plunger(20N)"));
    near(interior.pose.coords[0][0], 6.984540);
    assert!(interior.active_set().next().is_none());
    for stop in &interior.stops {
        assert_eq!(stop.reaction, Effort::Unique(0.0));
        assert_eq!(stop.bounds.upper, Some(0.0));
    }
}

#[test]
fn spring_statics_exact_driver_and_override() {
    let source = PLUNGER
        .replace("rail(g, c, 0mm, 8mm)", "rail(g, c, 0mm, 8mm, 4mm)")
        .replace("stop_reaction(stop) >= 3N", "drive_force(c, g) >= -20N")
        .replace("plunger(10N)", "plunger(20N)");
    let result = accepted(&source);
    assert_eq!(result.pose.coords[0][0], 4.0);
    near(result.drivers[0].effort.value().unwrap(), -19.794922);

    let report = compile(&source);
    let design = report.design.unwrap();
    let graph = build_graph_for(&design, report.emits[0].shape.unwrap());
    let predicate = design.obligations[0].predicate.as_ref().unwrap();
    assert!(matches!(predicate.metric, Metric::DriveForce(..)));
    assert_eq!(
        spring_statics::drive_joint(&design, &graph, predicate.metric, predicate.span).unwrap(),
        Some(0)
    );
    let override_pose = spring_statics::solve(&design, &graph, &[(0, 0, 6.0)])
        .unwrap()
        .unwrap();
    assert_eq!(override_pose.pose.coords[0][0], 6.0);
    near(override_pose.drivers[0].effort.value().unwrap(), -6.529948);
}

#[test]
fn spring_statics_redundant_stop_reactions() {
    let source = PLUNGER.replace(
        "let stop = spring_stop(provide(cap.stop, Seat { d: 1mm }, upper_face), provide(moving.top, Seat { d: 1mm }, upper_hit));",
        "let support = provide(cap.stop, Seat { d: 1mm }, upper_face);
         let hit = provide(moving.top, Seat { d: 1mm }, upper_hit);
         let stop: StopSite = spring_stop(support, hit);
         spring_stop(support, hit);",
    );
    let result = accepted(&source);
    assert_eq!(result.stability, Stability::StrictMinimum);
    near(result.pose.coords[0][0], 8.0);
    assert_eq!(
        result.active_set().collect::<Vec<_>>(),
        [StopSiteId(1), StopSiteId(2)]
    );
    for stop in &result.stops[1..] {
        assert_eq!(stop.reaction, Effort::Indeterminate);
        assert_eq!(stop.bounds.lower, 0.0);
        assert!(stop.bounds.upper.unwrap() < 3.2651);
    }
}

#[test]
fn spring_statics_range_ends_supply_no_reaction() {
    rejects(&PLUNGER.replace("let stop = spring_stop", "let stop = assemble_dummy")
        .replace("assemble_dummy(provide(cap.stop, Seat { d: 1mm }, upper_face), provide(moving.top, Seat { d: 1mm }, upper_hit));", "0;")
        .replace("obligation(stop_reaction(stop) >= 3N, fdm);", ""), "E0842");
    rejects(&PLUNGER.replace("plunger(10N)", "plunger(100N)")
        .replace("spring_stop(provide(base.stop, Seat { d: 1mm }, lower), provide(moving.bottom, Seat { d: 1mm }, lower_hit));", ""), "E0842");
}

#[test]
fn spring_statics_invalid_metric_and_disconnected_site() {
    rejects(
        &PLUNGER
            .replace("rail(g, c, 0mm, 8mm)", "rail(g, c, 0mm, 8mm, 4mm)")
            .replace(
                "stop_reaction(stop) >= 3N",
                "drive_torque(g, c) >= 0N * 1mm",
            ),
        "E0846",
    );
    rejects(
        &PLUNGER.replace("stop_reaction(stop)", "drive_force(g, c)"),
        "E0841",
    );
    rejects(&PLUNGER.replace("rail(g, c, 0mm, 8mm);", ""), "E0841");
}

const PIVOT_SPRING: &str = r#"
struct Seat { d: Length }
fn main() {
    let base = box(24mm, 24mm, 4mm);
    let moving = box(12mm, 12mm, 4mm);
    let lo = cylinder(1mm, 1mm, datum_z());
    let key = box(1mm, 1mm, 1mm);
    let tip = move(key, 0mm, 0mm, 32mm);
    let pivot_frame = ROTATION;
    let a = provide(base.hinge, Seat { d: 1mm }, pivot_frame);
    let b = provide(moving.hinge, Seat { d: 1.4mm }, pivot_frame);
    pivot(a, bDRIVER);
    let hit = move(lo, 0mm, 0mm, 28mm);
    let sa = provide(base.spring, Seat { d: 1mm }, lo);
    let sb = provide(moving.spring, Seat { d: 1mm }, hit);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(sa, sb, coil);
    LOAD
    emit assembly(base, moving);
}
"#;

#[test]
fn spring_statics_unstable_and_decoupled_modes() {
    let unstable = PIVOT_SPRING
        .replace(
            "ROTATION",
            "move(rotate(key, 0, 1, 0, 90deg), 0mm, 0mm, 32mm)",
        )
        .replace("DRIVER", "")
        .replace("LOAD", "");
    rejects(&unstable, "E0843");

    let spin = PIVOT_SPRING
        .replace("ROTATION", "tip")
        .replace("DRIVER", "")
        .replace("LOAD", "");
    let result = accepted(&spin);
    assert_eq!(result.pose.coords[0][0], 0.0);
    assert_eq!(result.stability, Stability::DecoupledNeutral { modes: 1 });
}

#[test]
fn spring_statics_coaxial_couple_uses_torque_units_and_direction() {
    let source = PIVOT_SPRING
        .replace("ROTATION", "tip")
        .replace("DRIVER", ", -20deg, 20deg, 10deg")
        .replace(
            "LOAD",
            "load(b, (0N, 0N, 0N), (0N * 1mm, 0N * 1mm, 20N * 1mm));
                          obligation(drive_torque(a, b) <= 0N * 1mm, fdm);",
        );
    let result = accepted(&source);
    assert!(result.drivers[0].rotational);
    near(result.drivers[0].effort.value().unwrap(), -20.0);
}

#[test]
fn spring_statics_legacy_rest_normal_and_misaligned_active_stop() {
    let rest = r#"
        struct Seat { d: Length }
        fn main() {
            let base = box(10mm, 10mm, 4mm);
            let block = box(10mm, 10mm, 4mm);
            let top = move(base, 0mm, 0mm, 4mm);
            let a = provide(base.top, Seat { d: 1mm }, top);
            let b = provide(block.bottom, Seat { d: 1mm }, block);
            rest(a, b);
            load(b, (0N, 0N, -10N));
            emit assembly(base, block);
        }
    "#;
    rejects(rest, "E0841");
    rejects(
        &PLUNGER.replace(
            "let upper_hit = move(upper_face, 0mm, 0mm, 4mm);",
            "let upper_hit = rotate(move(upper_face, 0mm, 0mm, 4mm), 1, 0, 0, 1deg);",
        ),
        "E0841",
    );
}

#[test]
fn spring_statics_cut_driver_and_redundant_holding_effort() {
    let driven = PLUNGER
        .replace(
            "rail(g, c, 0mm, 8mm);",
            "rail(g, c, 0mm, 8mm);
                  let other_g = provide(base.other_way, Seat { d: 6mm }, key_span);
                  let other_c = provide(moving.other_way, Seat { d: 7mm }, way_span);
                  rail(other_g, other_c, 0mm, 8mm, 4mm);",
        )
        .replace(
            "stop_reaction(stop) >= 3N",
            "drive_force(other_g, other_c) >= -20N",
        )
        .replace("plunger(10N)", "plunger(20N)");
    let result = accepted(&driven);
    near(result.pose.coords[0][0], 4.0);
    assert_eq!(result.drivers[0].joint, 1);
    near(result.drivers[0].effort.value().unwrap(), -19.794922);

    let redundant = accepted(&driven.replace("rail(g, c, 0mm, 8mm)", "rail(g, c, 0mm, 8mm, 4mm)"));
    assert_eq!(redundant.drivers.len(), 2);
    assert!(redundant
        .drivers
        .iter()
        .all(|d| d.effort == Effort::Indeterminate));
}

#[test]
fn spring_statics_dead_force_at_an_offset_delivers_a_holding_torque() {
    let source = PIVOT_SPRING
        .replace("ROTATION", "tip")
        .replace("DRIVER", ", -20deg, 20deg, 0deg")
        .replace(
            "LOAD",
            "let arm = move(lo, 5mm, 0mm, 32mm);
                          let handle = provide(moving.handle, Seat { d: 1mm }, arm);
                          load(handle, (0N, 10N, 0N));",
        );
    near(accepted(&source).drivers[0].effort.value().unwrap(), -50.0);
}

#[test]
fn spring_statics_scopes_load_cases_without_renumbering_contacts() {
    let report = compile(&PLUNGER.replace(
        "emit plunger(10N);",
        "emit plunger(10N); emit plunger(20N);",
    ));
    assert!(!report.has_errors(), "{:?}", report.diagnostics);
    let design = report.design.unwrap();
    for (i, emit) in report.emits.iter().enumerate() {
        let root = emit.shape.unwrap();
        let scoped = design.scoped_to(root);
        let graph = build_graph_for(&scoped, root);
        let result = spring_statics::solve(&scoped, &graph, &[])
            .unwrap()
            .unwrap();
        assert_eq!(
            result.stops.iter().map(|s| s.site).collect::<Vec<_>>(),
            [StopSiteId(2 * i), StopSiteId(2 * i + 1)]
        );
        near(
            result.pose.coords[i][0],
            if i == 0 { 8.0 } else { 6.984540 },
        );
    }
}

#[test]
fn a_seated_nest_can_push_in_either_walk_direction() {
    let source = r#"
        struct Seat { d: Length }
        fn main() {
            let base = box(10mm, 10mm, 4mm);
            let block = box(8mm, 8mm, 2mm);
            let floor = move(box(8mm, 8mm, 1mm), 0mm, 0mm, 4mm);
            let a = provide(base.pocket, Seat { d: 1mm }, floor);
            let b = provide(block.seat, Seat { d: 1mm }, block);
            nest(a, b);
            load(b, (0N, 0N, -10N));
            emit assembly(base, block);
        }
    "#;
    accepted(source);
    rejects(&source.replace("-10N", "10N"), "E0841");
    let reversed = source
        .replace("load(b,", "load(a,")
        .replace("assembly(base, block)", "assembly(block, base)");
    rejects(&reversed, "E0841");
    accepted(&reversed.replace("-10N", "10N"));
}

#[test]
fn statics_rejects_torque_about_an_unmodeled_hinge_or_bolt_axis() {
    let hinge = r#"
        struct Seat { d: Length }
        fn main() {
            process fdm;
            let j = hinge_joint(8mm, 12mm, -30deg, 30deg, keyed);
            let barrel = move(j.barrel, 0mm, 0mm, j.receiver_bottom);
            let pin = move(j.pin, 0mm, 0mm, j.receiver_bottom);
            let base = fuse(move(box(14mm, 30mm, 4mm), -7mm, -15mm, -4mm), barrel);
            let arm = fuse(move(box(30mm, 14mm, 3mm), -15mm, -7mm, j.receiver_bottom + j.mover_top), pin);
            joint(barrel, pin);
            let tip = provide(arm.tip, Seat { d: 1mm }, box(1mm, 1mm, 1mm));
            load(tip, (0N, 0N, 0N), (5N * 1mm, 0N * 1mm, 0N * 1mm));
            emit assembly(base, arm);
        }
    "#;
    let bolt = r#"
        struct Hole { d: Length }
        fn main() {
            let base = box(10mm, 10mm, 4mm);
            let block = box(8mm, 8mm, 2mm);
            let atop = move(cylinder(2mm, 1mm, datum_z()), 4mm, 4mm, 4mm);
            let bore = move(cylinder(2mm, 1mm, datum_z()), 4mm, 4mm, 0mm);
            let a = provide(base.hole, Hole { d: 2mm }, atop);
            let b = provide(block.hole, Hole { d: 2mm }, bore);
            bolt(a, b, cap_screw(M2, 6));
            let arm = provide(block.arm, Hole { d: 2mm }, box(1mm, 1mm, 1mm));
            load(arm, (0N, 5N, 0N));
            emit assembly(base, block);
        }
    "#;
    for (source, kind) in [(hinge, "hinge"), (bolt, "bolted")] {
        let report = compile(source);
        assert!(
            report.diagnostics.iter().any(|d| {
                d.code.as_deref() == Some("E0841")
                    && d.message.contains(&format!("free motion of a {kind}"))
            }),
            "{:?}",
            report.diagnostics
        );
    }
}
