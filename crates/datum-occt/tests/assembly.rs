//! End-to-end M4 ASSEMBLY tests against the REAL OCCT kernel.
//!
//! The connector-derived positioning solver, the no-loose-parts (DOF) check, and
//! the assembly-instruction generator are kernel-agnostic and unit-tested in
//! `datum-core` with the dependency-free stub. These tests close the loop with the
//! actual b-rep kernel: the pairwise ASSEMBLY-COLLISION check measures real common
//! volume in the SOLVED positions, so a genuinely interfering assembly is caught
//! and a clear one passes — against geometry OCCT actually built.
//!
//! Per the design doc's determinism caveat, every measured-value assertion uses a
//! TOLERANCE BAND, never bit-exact equality.

use datum_core::assembly::{build_graph, solve, Transform};
use datum_core::assembly_collision::check_collisions;
use datum_core::discharge::Status;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// Compile `src` (asserting a clean front end) and return its IR design.
fn design_of(src: &str) -> datum_core::ir::Design {
    let result = compile(src);
    assert!(
        result.accepted(),
        "front end rejected the program: {:?}",
        result.diagnostics
    );
    result.design.expect("a compiled program yields an IR")
}

const GEAR_PAIR: &str = include_str!("../../../examples/gear_pair.datum");
const COLLIDING_GEARS: &str = include_str!("../../../examples/colliding_gears.datum");
const BOLTED_ASSEMBLY: &str = include_str!("../../../examples/bolted_assembly.datum");

#[test]
fn gear_pair_center_distance_is_preserved_through_the_solver() {
    // The solver derives the second gear's frame from the gear-mesh connector:
    // module 2mm, z1 17 -> 34, z2 31 -> 62 => center distance 48mm. This is the
    // SAME value the geometry lowering applies, so the exported assembly places the
    // two gears 48mm apart. (The solve is kernel-agnostic; we assert it here next to
    // the OCCT collision tests so the placement and the kernel measurement agree.)
    let design = design_of(GEAR_PAIR);
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let t = solved.placement(1).expect("gear 2 is positioned");
    assert!(
        (t.trans[0] - 48.0).abs() < 1e-9,
        "center distance 48mm, got {}",
        t.trans[0]
    );
    assert_eq!(solved.placement(0), Some(Transform::IDENTITY), "gear 1 is the ground");
}

#[test]
fn tangent_gear_pair_does_not_collide_against_built_geometry() {
    // gear_pair: the blanks ARE the pitch cylinders, meshed at 48mm => tangent
    // (touching, not overlapping) => common volume ~0 => the collision check is
    // CLEAR against real OCCT geometry.
    let design = design_of(GEAR_PAIR);
    let graph = build_graph(&design);
    let mut backend = OcctBackend::new();
    let report = check_collisions(&design, &graph, &mut backend);
    assert_eq!(report.pairs.len(), 1, "one pair for two gears");
    let p = &report.pairs[0];
    assert_ne!(p.status, Status::Fail, "tangent blanks must not collide: {}", p.detail);
    // The measured common volume is ~0 (tolerance band of zero, never bit-exact).
    let measured = p.measured.expect("a measured common volume");
    assert!(
        measured.abs() < 1.0,
        "tangent blanks should have ~0 common volume, got {measured}"
    );
    assert!(!report.has_collision());
}

#[test]
fn colliding_gears_are_caught_against_built_geometry() {
    // colliding_gears: oversized blanks overlap at the derived center distance =>
    // positive common volume => the collision check FAILS against real geometry.
    let design = design_of(COLLIDING_GEARS);
    let graph = build_graph(&design);
    let mut backend = OcctBackend::new();
    let report = check_collisions(&design, &graph, &mut backend);
    let p = &report.pairs[0];
    assert_eq!(
        p.status,
        Status::Fail,
        "overlapping blanks must collide, got: {}",
        p.detail
    );
    let measured = p.measured.expect("a measured common volume");
    assert!(
        measured > 1.0,
        "overlapping solids must have a positive common volume, got {measured}"
    );
    assert!(report.has_collision());
}

#[test]
fn bolted_assembly_solved_positions_do_not_collide() {
    // The two plates are stacked flush along the bolt axis (+Z by the ground plate's
    // thickness), so they touch but do not overlap => the collision check is clear
    // against real OCCT geometry. Confirms the solver's bolted +Z stack places the
    // plates without interpenetration.
    let design = design_of(BOLTED_ASSEMBLY);
    let graph = build_graph(&design);
    // The second plate is placed at +Z by the ground plate's 6mm thickness.
    let solved = solve(&design, &graph);
    let t = solved.placement(1).expect("plate 2 positioned");
    assert!(
        (t.trans[2] - 6.0).abs() < 1e-9,
        "plate stacked by 6mm, got {}",
        t.trans[2]
    );
    let mut backend = OcctBackend::new();
    let report = check_collisions(&design, &graph, &mut backend);
    assert!(
        !report.has_collision(),
        "flush-stacked plates must not collide: {:?}",
        report.pairs
    );
}
