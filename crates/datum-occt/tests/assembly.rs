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

use datum_core::accessibility::{check_accessibility, Reach};
use datum_core::assembly::{build_graph, solve, Transform};
use datum_core::assembly_collision::check_collisions;
use datum_core::discharge::Status;
use datum_core::insertion::{solve_order, OrderOutcome};
use datum_core::pipeline::compile_path;
use datum_occt::OcctBackend;
use std::path::PathBuf;

/// Compile a shipped example ENTRY (a single `.datum` FILE or a v2 module DIRECTORY)
/// through the module-aware pipeline and return its IR design. `gear_pair/` and
/// `bolted_assembly/` are multi-file modules in v2, so we load by PATH (not
/// `include_str!`, which cannot embed a directory).
fn design_of(name: &str) -> datum_core::ir::Design {
    let path = PathBuf::from(format!(
        "{}/../../examples/{}",
        env!("CARGO_MANIFEST_DIR"),
        name
    ));
    let result = compile_path(&path);
    assert!(
        result.accepted(),
        "front end rejected `{name}`: {:?}",
        result.diagnostics
    );
    result.design.expect("a compiled program yields an IR")
}

// The example entries: a bare name resolves to a file or a module directory under
// `examples/`. `gear_pair` and `bolted_assembly` are multi-file modules (directories).
const GEAR_PAIR: &str = "gear_pair";
const COLLIDING_GEARS: &str = "colliding_gears.datum";
const BOLTED_ASSEMBLY: &str = "bolted_assembly";
const BLOCKED_SCREW: &str = "blocked_screw.datum";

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
    assert_eq!(
        solved.placement(0),
        Some(Transform::IDENTITY),
        "gear 1 is the ground"
    );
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
    assert_ne!(
        p.status,
        Status::Fail,
        "tangent blanks must not collide: {}",
        p.detail
    );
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

// ---------------------------------------------------------------------------
// M4-CHECKS — fastener / tool ACCESSIBILITY against the REAL OCCT kernel
// ---------------------------------------------------------------------------

#[test]
fn bolted_assembly_fasteners_are_reachable_against_built_geometry() {
    // Two flush-stacked plates, two separated bolts, NOTHING above the heads: a tool
    // can reach each fastener head along its axis. The conservative tool-clearance
    // cylinder, swept from the head face outward, finds NO other part in its path =>
    // every fastener is REACHABLE against real OCCT geometry.
    let design = design_of(BOLTED_ASSEMBLY);
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let mut backend = OcctBackend::new();
    let report = check_accessibility(&design, &graph, &solved, &mut backend);
    assert_eq!(report.fasteners.len(), 2, "two bolted fasteners");
    for f in &report.fasteners {
        assert_eq!(
            f.status,
            Status::Pass,
            "a clear fastener is reachable against real geometry: {}",
            f.detail
        );
        assert_eq!(f.reach, Reach::Reachable);
    }
    assert!(!report.has_obstruction());
    assert_eq!(report.reachable(), 2);
}

#[test]
fn a_part_over_the_head_obstructs_the_fastener_against_built_geometry() {
    // The three-plate stack of `blocked_screw.datum`: the a–b screws' heads (on the
    // middle plate's top face) are covered by the top plate, which sits squarely in
    // the tool's straight-axis path. Against real OCCT geometry the tool-clearance
    // cylinder overlaps the top plate (#2) with a POSITIVE common volume => those two
    // fasteners are OBSTRUCTED, naming the blocker; the b–c screws (nothing above)
    // stay REACHABLE.
    let design = design_of(BLOCKED_SCREW);
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let mut backend = OcctBackend::new();
    let report = check_accessibility(&design, &graph, &solved, &mut backend);
    assert_eq!(
        report.fasteners.len(),
        4,
        "four bolted fasteners (two joints x two)"
    );
    assert!(
        report.has_obstruction(),
        "the top plate must block the inner screws against real geometry"
    );
    // Exactly two fasteners (the a–b joint) are OBSTRUCTED, blocked by member #2 (the
    // top plate); the other two (the b–c joint) are REACHABLE.
    assert_eq!(report.obstructed(), 2, "the two a-b screws are blocked");
    assert_eq!(report.reachable(), 2, "the two b-c screws are reachable");
    for f in &report.fasteners {
        match f.reach {
            Reach::Obstructed { blocker } => {
                assert_eq!(blocker, 2, "the top plate (member #2) is the blocker");
                assert_ne!(blocker, f.joined.0);
                assert_ne!(blocker, f.joined.1);
            }
            Reach::Reachable => {
                assert_eq!(
                    f.status,
                    Status::Pass,
                    "a reachable fastener passes: {}",
                    f.detail
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// M4-CHECKS — collision-free INSERTION ORDER against the REAL OCCT kernel
// ---------------------------------------------------------------------------

#[test]
fn bolted_assembly_has_a_collision_free_insertion_order_against_built_geometry() {
    // The two plates stack flush along +Z; plate `b` slides straight down onto the
    // ground plate `a` without crossing it (every insertion sample is clear against
    // real OCCT geometry). A full order exists: ground first, then plate `b`.
    let design = design_of(BOLTED_ASSEMBLY);
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let mut backend = OcctBackend::new();
    let report = solve_order(&design, &graph, &solved, &mut backend);
    assert_eq!(
        report.outcome,
        OrderOutcome::Ordered,
        "a flush stack has a collision-free order: {}",
        report.detail
    );
    assert_eq!(
        report.order,
        vec![0, 1],
        "ground first, then the stacked plate"
    );
    assert!(report.blocked.is_empty());
}

#[test]
fn a_three_plate_stack_has_no_order_with_its_bolts_against_built_geometry() {
    // The three-plate stack of `blocked_screw.datum`: the plates alone would go down one
    // after the other, but the top plate's 8 mm bore does not pass the 13 mm heads of the
    // bolts under it, and with it on, no tool reaches them. So the plates and their bolts
    // have no order: neither first works.
    let design = design_of(BLOCKED_SCREW);
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let mut backend = OcctBackend::new();
    let report = solve_order(&design, &graph, &solved, &mut backend);
    assert_eq!(
        report.outcome,
        OrderOutcome::Blocked,
        "the top plate and the lower bolts keep each other out: {}",
        report.detail
    );
    let stuck: Vec<_> = report
        .stuck_hardware
        .iter()
        .map(|s| (s.connector, s.blocker))
        .collect();
    assert_eq!(stuck, vec![(0, Some(2)), (1, Some(2))], "{report:?}");
}

#[test]
fn colliding_gears_have_no_collision_free_insertion_order_against_built_geometry() {
    // The oversized gear blanks interpenetrate at the derived mesh center distance
    // (a real static collision). The greedy insertion search cannot slide the second
    // gear into a position it already overlaps the first in => NO collision-free
    // order exists, naming the blocked part — confirmed against real OCCT geometry.
    let design = design_of(COLLIDING_GEARS);
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let mut backend = OcctBackend::new();
    let report = solve_order(&design, &graph, &solved, &mut backend);
    assert_eq!(
        report.outcome,
        OrderOutcome::Blocked,
        "interpenetrating gears cannot be inserted in any order: {}",
        report.detail
    );
    assert!(report.has_no_order());
    assert_eq!(report.order, vec![0], "only the ground gear is placeable");
    assert_eq!(
        report.blocked,
        vec![1],
        "the overlapping second gear is blocked"
    );
}
