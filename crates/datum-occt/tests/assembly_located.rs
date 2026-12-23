//! LOCATED connectors against the REAL OCCT kernel: frame-mated placement, the
//! `nest` retention proof (lift + spin), `glue` / `panel_mount`, the generalized
//! insertion order (independent of a connector's operand order and of which connector is
//! declared first) and located-bolt accessibility.
//!
//! Measured values are asserted with tolerance bands (OCCT geometry is not promised
//! bit-reproducible across platforms).

use datum_core::accessibility::check_accessibility;
use datum_core::assembly::{
    build_graph, loose_parts, member_display_names, solve, ClaimKind, LooseReason,
};
use datum_core::assembly_collision::check_collisions;
use datum_core::discharge::Status;
use datum_core::geom::GeometryBackend;
use datum_core::insertion::{
    solve_order, solve_order_with_search, HardwareStep, InsertionOrder, OrderOutcome, OrderSearch,
};
use datum_core::ir::Design;
use datum_core::mounting::instructions;
use datum_core::pipeline::{compile, compile_path};
use datum_core::retention::{apply_retention, prove_retention, retention_diagnostics};
use datum_core::ride_motion::check_rides;
use datum_occt::OcctBackend;
use std::path::PathBuf;

fn example_source() -> String {
    let path = PathBuf::from(format!(
        "{}/../../examples/glued_assembly.datum",
        env!("CARGO_MANIFEST_DIR")
    ));
    std::fs::read_to_string(path).expect("the glued_assembly example exists")
}

fn design_of(src: &str) -> Design {
    let r = compile(src);
    assert!(r.accepted(), "front end rejected: {:?}", r.diagnostics);
    r.design.expect("an IR")
}

#[test]
fn the_glued_assembly_example_is_fully_constrained_clear_ordered_and_reachable() {
    let path = PathBuf::from(format!(
        "{}/../../examples/glued_assembly.datum",
        env!("CARGO_MANIFEST_DIR")
    ));
    let r = compile_path(&path);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.unwrap();
    let g = build_graph(&d);
    let s = solve(&d, &g);
    // The disc sits on the round pocket floor, the board in its pocket corner, the
    // lid on the tray top, the pad on the lid top — all derived from the frames.
    assert_eq!(s.placement(1).unwrap().trans, [18.0, 20.0, 9.0]);
    assert_eq!(s.placement(2).unwrap().trans, [36.0, 13.8, 10.0]);
    assert_eq!(s.placement(3).unwrap().trans, [0.0, 0.0, 12.0]);
    assert_eq!(s.placement(4).unwrap().trans, [40.0, 26.0, 14.0]);

    let mut b = OcctBackend::new();
    let mut loose = loose_parts(&d, &g, &s);
    assert!(!loose.has_definite_loose());
    let report = prove_retention(&d, &g, &s, &loose, &mut b);
    assert_eq!(report.results.len(), 4, "disc + board, lift + spin each");
    for r in &report.results {
        assert_eq!(r.status, Status::Pass, "{r:?}");
    }
    let disc_spin = report
        .results
        .iter()
        .find(|r| r.member == 1 && r.claim.kind == ClaimKind::Spin)
        .unwrap();
    assert!(
        disc_spin.detail.contains("axisymmetric"),
        "{}",
        disc_spin.detail
    );
    let board_spin = report
        .results
        .iter()
        .find(|r| r.member == 2 && r.claim.kind == ClaimKind::Spin)
        .unwrap();
    assert_eq!(
        board_spin.blockers,
        vec![0],
        "the square pocket form-locks the board"
    );
    apply_retention(&mut loose, &report);
    assert!(!loose.has_loose(), "{loose:?}");

    let collisions = check_collisions(&d, &g, &mut b);
    assert!(!collisions.has_collision());
    assert_eq!(collisions.indeterminate(), 0);

    let access = check_accessibility(&d, &g, &s, &mut b);
    assert_eq!(access.reachable(), 3, "{:?}", access.fasteners);

    let order = solve_order(&d, &g, &s, &mut b);
    assert_eq!(order.outcome, OrderOutcome::Ordered, "{}", order.detail);
    let pos = |m: usize| order.order.iter().position(|&x| x == m).unwrap();
    assert!(
        pos(1) < pos(3) && pos(2) < pos(3),
        "seat disc + board before the lid"
    );
    assert!(pos(3) < pos(4), "the pad goes on the lid");
}

#[test]
fn insertion_order_is_found_whatever_order_the_members_are_written_in() {
    // Lid listed FIRST: an insertion-greedy would place it and strand the nested
    // parts; the disassembly search still finds "nest first, then close the lid".
    let src = example_source().replace(
        "assembly(base, disc, board, cover, pad)",
        "assembly(base, cover, pad, disc, board)",
    );
    let d = design_of(&src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let order = solve_order(&d, &g, &s, &mut OcctBackend::new());
    assert_eq!(order.outcome, OrderOutcome::Ordered, "{}", order.detail);
    let pos = |m: usize| order.order.iter().position(|&x| x == m).unwrap();
    // members: 0 base, 1 cover, 2 pad, 3 disc, 4 board
    assert!(pos(3) < pos(1) && pos(4) < pos(1), "{:?}", order.order);
}

#[test]
fn without_the_lid_the_nested_parts_are_not_retained_e0366() {
    let src = example_source()
        .replace("    bolt(base.h1, cover.h1, cap_screw(M2, 6));\n", "")
        .replace("    bolt(base.h2, cover.h2, cap_screw(M2, 6));\n", "")
        .replace("    bolt(base.h3, cover.h3, cap_screw(M2, 6));\n", "")
        .replace(
            "    glue(cover.pad_spot, pad.bottom);       // adhesive bond\n",
            "",
        )
        .replace(
            "assembly(base, disc, board, cover, pad)",
            "assembly(base, disc, board)",
        );
    let d = design_of(&src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let mut loose = loose_parts(&d, &g, &s);
    let report = prove_retention(&d, &g, &s, &loose, &mut OcctBackend::new());
    let disc_lift = report
        .results
        .iter()
        .find(|r| r.member == 1 && r.claim.kind == ClaimKind::Lift)
        .unwrap();
    assert_eq!(disc_lift.status, Status::Fail);
    assert!(
        disc_lift.detail.contains("nothing blocks"),
        "{}",
        disc_lift.detail
    );
    apply_retention(&mut loose, &report);
    assert!(loose.has_definite_loose());
    assert!(loose
        .loose
        .iter()
        .all(|l| l.reason == LooseReason::Unretained));
    let diags = retention_diagnostics(&d, &report);
    assert!(diags.iter().all(|d| d.code.as_deref() == Some("E0366")));
    assert!(
        diags[0]
            .message
            .contains("lifting out along (0.000, 0.000, 1.000)"),
        "{}",
        diags[0].message
    );
}

#[test]
fn a_cover_fastened_only_to_the_nested_part_does_not_retain_it() {
    // The lid is bolted to the DISC, not the tray: it would lift out with the disc,
    // so it cannot count as the disc's retainer.
    let src = example_source()
        .replace("bolt(base.h1, cover.h1, cap_screw(M2, 6));", "glue(disc.top, cover.under);")
        .replace("    bolt(base.h2, cover.h2, cap_screw(M2, 6));\n", "")
        .replace("    bolt(base.h3, cover.h3, cap_screw(M2, 6));\n", "")
        .replace(
            "provide(disc.seat,   Disc  { d: 20.0mm }, disc);",
            "provide(disc.seat,   Disc  { d: 20.0mm }, disc);
             provide(disc.top, Disc { d: 20.0mm }, move(disc, 0.0mm, 0.0mm, 2.5mm));
             provide(cover.under, Disc { d: 20.0mm }, move(cylinder(2.0mm, 1.0mm, datum_z()), 18.0mm, 20.0mm, 0.0mm));",
        );
    let d = design_of(&src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let loose = loose_parts(&d, &g, &s);
    let report = prove_retention(&d, &g, &s, &loose, &mut OcctBackend::new());
    let disc_lift = report
        .results
        .iter()
        .find(|r| r.member == 1 && r.claim.kind == ClaimKind::Lift)
        .unwrap();
    assert_eq!(disc_lift.status, Status::Fail, "{disc_lift:?}");
    assert!(
        disc_lift.blockers.contains(&3),
        "the lid IS in the way: {disc_lift:?}"
    );
}

#[test]
fn a_square_board_in_a_round_pocket_is_free_to_spin() {
    let src = r#"
        struct Seat { d: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let z: Axis = datum_z();
            let pocket = move(cylinder(30.0mm, 5.0mm, z), 25.0mm, 25.0mm, 8.0mm);
            let tray = cut(box(50.0mm, 50.0mm, 10.0mm), pocket);
            provide(tray.seat, Seat { d: 30.0mm }, pocket);
            let board = move(box(12.0mm, 12.0mm, 1.6mm), -6.0mm, -6.0mm, 0.0mm);
            provide(board.seat, Seat { d: 30.0mm }, cylinder(1.0mm, 1.0mm, z));
            nest(tray.seat, board.seat);
            return assembly(tray, board);
        }
    "#;
    let d = design_of(src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let loose = loose_parts(&d, &g, &s);
    let report = prove_retention(&d, &g, &s, &loose, &mut OcctBackend::new());
    let spin = report
        .results
        .iter()
        .find(|r| r.claim.kind == ClaimKind::Spin)
        .unwrap();
    assert_eq!(spin.status, Status::Fail, "{spin:?}");
    assert!(spin.detail.contains("free to spin"));
}

#[test]
fn a_panel_mounted_socket_passes_through_its_hole_and_is_fully_constrained() {
    let src = r#"
        struct Panel { d: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let z: Axis = datum_z();
            let plate = cut(box(40.0mm, 40.0mm, 2.0mm), move(cylinder(10.0mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
            provide(plate.hole, Panel { d: 10.0mm }, move(cylinder(10.0mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
            // flange (above the contact plane) + body (below it, through the hole)
            let socket = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(9.6mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
            provide(socket.flange, Panel { d: 10.0mm }, cylinder(14.0mm, 1.5mm, z));
            panel_mount(plate.hole, socket.flange);
            return assembly(plate, socket);
        }
    "#;
    let d = design_of(src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    assert_eq!(s.placement(1).unwrap().trans, [20.0, 20.0, 2.0]);
    assert!(!loose_parts(&d, &g, &s).has_loose());
    let mut b = OcctBackend::new();
    let col = check_collisions(&d, &g, &mut b);
    assert!(
        !col.has_collision() && col.indeterminate() == 0,
        "{:?}",
        col.pairs
    );
    let order = solve_order(&d, &g, &s, &mut b);
    assert_eq!(order.outcome, OrderOutcome::Ordered, "{}", order.detail);
}

#[test]
fn a_located_bayonet_is_not_ordered_by_a_straight_withdrawal_alone() {
    // The plug sits on the plate top (a straight +Z withdrawal is clear), but its
    // bayonet twist is not swept: Indeterminate, never Ordered.
    let src = r#"
        struct Lug { d: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let z: Axis = datum_z();
            let plate = box(40.0mm, 40.0mm, 2.0mm);
            provide(plate.mouth, Lug { d: 10.0mm }, move(cylinder(10.0mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
            let plug = cylinder(14.0mm, 3.0mm, z);
            provide(plug.seat, Lug { d: 10.0mm }, cylinder(10.0mm, 1.0mm, z));
            bayonet(plate.mouth, plug.seat, 30deg);
            return assembly(plate, plug);
        }
    "#;
    let d = design_of(src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let mut b = OcctBackend::new();
    let order = solve_order(&d, &g, &s, &mut b);
    assert_eq!(
        order.outcome,
        OrderOutcome::Indeterminate,
        "{}",
        order.detail
    );
    assert!(order.detail.contains("bayonet"), "{}", order.detail);
}

#[test]
fn a_part_nested_in_a_tilted_pocket_is_placed_and_collision_free() {
    // A 30°-tilted round pocket (the cutter is the locator) in a thick block.
    let src = r#"
        struct Seat { d: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let z: Axis = datum_z();
            let cutter = move(rotate(cylinder(20.4mm, 30.0mm, z), 1, 0, 0, 30deg), 30.0mm, 30.0mm, 10.0mm);
            let block = cut(box(60.0mm, 60.0mm, 30.0mm), cutter);
            provide(block.seat, Seat { d: 20.0mm }, cutter);
            let disc = cylinder(20.0mm, 3.0mm, z);
            provide(disc.seat, Seat { d: 20.0mm }, disc);
            nest(block.seat, disc.seat);
            return assembly(block, disc);
        }
    "#;
    let d = design_of(src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let mut b = OcctBackend::new();
    let col = check_collisions(&d, &g, &mut b);
    assert!(!col.has_collision(), "{:?}", col.pairs);
    assert_eq!(col.indeterminate(), 0);
    let order = solve_order(&d, &g, &s, &mut b);
    assert_eq!(order.outcome, OrderOutcome::Ordered, "{}", order.detail);
    // Nothing closes over it: lifting out along the tilted axis is free.
    let loose = loose_parts(&d, &g, &s);
    let report = prove_retention(&d, &g, &s, &loose, &mut b);
    let lift = report
        .results
        .iter()
        .find(|r| r.claim.kind == ClaimKind::Lift)
        .unwrap();
    assert_eq!(lift.status, Status::Fail);
    let [_, y, zz] = lift.claim.axis;
    assert!((y + 0.5).abs() < 1e-9 && (zz - 0.75f64.sqrt()).abs() < 1e-9);
}

/// A LONG beam withdrawn past a post whose arm reaches over its far end: the sweep measures
/// only the beam's end near the post (the moving body CLIPPED to where it can meet the
/// static one) and still finds it blocked — the beam goes in before the post. Without the
/// arm over it, the beam is free and comes out first (goes in last).
#[test]
fn a_long_beam_under_a_post_arm_goes_in_before_the_post() {
    let src = |arm_y: &str| {
        r#"
        struct Spot { w: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let plate = box(400.0mm, 60.0mm, 5.0mm);
            provide(plate.beam_spot, Spot { w: 20.0mm }, move(box(300.0mm, 20.0mm, 1.0mm), 20.0mm, 20.0mm, 5.0mm));
            provide(plate.post_spot, Spot { w: 10.0mm }, move(box(10.0mm, 10.0mm, 1.0mm), 300.0mm, 45.0mm, 5.0mm));
            let beam = box(300.0mm, 20.0mm, 20.0mm);
            provide(beam.bottom, Spot { w: 20.0mm }, box(300.0mm, 20.0mm, 1.0mm));
            let post = fuse(box(10.0mm, 10.0mm, 30.0mm), move(box(10.0mm, 30.0mm, 5.0mm), 0.0mm, ARM_Y, 25.0mm));
            provide(post.bottom, Spot { w: 10.0mm }, box(10.0mm, 10.0mm, 1.0mm));
            glue(plate.beam_spot, beam.bottom);
            glue(plate.post_spot, post.bottom);
            return assembly(plate, beam, post);
        }
    "#
        .replace("ARM_Y", arm_y)
    };
    for (arm_y, want) in [("-25.0mm", vec![0, 1, 2]), ("0.0mm", vec![0, 2, 1])] {
        let d = design_of(&src(arm_y));
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let mut b = OcctBackend::new();
        let order = solve_order(&d, &g, &s, &mut b);
        assert_eq!(order.outcome, OrderOutcome::Ordered, "{}", order.detail);
        assert_eq!(order.order, want, "arm at y {arm_y}: {}", order.detail);
    }
}

/// A committed fixture under `tests/fixtures/`.
fn fixture(name: &str) -> String {
    let path = PathBuf::from(format!(
        "{}/tests/fixtures/{name}",
        env!("CARGO_MANIFEST_DIR")
    ));
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

/// `src` with every `(from, to)` replaced — each must occur (a fixture edit that drops one
/// would silently test the unswapped design).
fn swapped(src: &str, pairs: &[(&str, &str)]) -> String {
    let mut out = src.to_string();
    for (from, to) in pairs {
        assert!(
            out.contains(from),
            "the fixture no longer contains `{from}`"
        );
        out = out.replace(from, to);
    }
    out
}

/// The insertion order of `src` under the pruned search, asserted equal to the exhaustive
/// reference's.
fn order_both_searches(src: &str) -> InsertionOrder {
    let d = design_of(src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let pruned = solve_order_with_search(
        &d,
        &g,
        &s,
        &mut OcctBackend::new(),
        &[],
        OrderSearch::Pruned,
    );
    let exhaustive = solve_order_with_search(
        &d,
        &g,
        &s,
        &mut OcctBackend::new(),
        &[],
        OrderSearch::Exhaustive,
    );
    assert_eq!(
        pruned, exhaustive,
        "the pruned search diverged from the reference"
    );
    pruned
}

const BEAM_SWAP: &[(&str, &str)] = &[
    ("glue(left.top, beam.l);", "glue(beam.l, left.top);"),
    ("glue(right.top, beam.r);", "glue(beam.r, right.top);"),
];
const POST_SWAP: &[(&str, &str)] = &[
    ("glue(base.p1, left.bottom);", "glue(left.bottom, base.p1);"),
    (
        "glue(base.p2, right.bottom);",
        "glue(right.bottom, base.p2);",
    ),
];

/// A user's frame: `glue(post.top, beam.l)` and `glue(beam.l, post.top)` place the beam
/// identically, so they must order identically. Before, each part withdrew along its
/// first connector's axis with the SIGN taken from the operand order: with the beam
/// written first it "withdrew" down into the posts and the frame was reported trapped.
#[test]
fn glue_operand_order_never_changes_the_insertion_verdict_or_order() {
    let fwd = fixture("glue_frame.datum");
    let variants = [
        ("as written", fwd.clone()),
        ("beam glue swapped", swapped(&fwd, BEAM_SWAP)),
        ("post glue swapped", swapped(&fwd, POST_SWAP)),
        (
            "every glue swapped",
            swapped(&swapped(&fwd, BEAM_SWAP), POST_SWAP),
        ),
    ];
    for (what, src) in &variants {
        let order = order_both_searches(src);
        assert_eq!(
            order.outcome,
            OrderOutcome::Ordered,
            "{what}: {}",
            order.detail
        );
        // The beam lifts off first, then the posts: it goes in last.
        assert_eq!(order.order, vec![0, 2, 1, 3], "{what}: {}", order.detail);
    }
}

const FLOOR_FIRST: &str =
    "    glue(ground.floor_spot, bracket.bottom);\n    glue(ground.wall_spot, bracket.side);\n";
const WALL_FIRST: &str =
    "    glue(ground.wall_spot, bracket.side);\n    glue(ground.floor_spot, bracket.bottom);\n";

/// A bracket glued to a floor (lifting off hits the arm above it) AND to a wall (sliding
/// off it is clear): it leaves along whichever connector's axis is clear, so the order
/// does not depend on which glue line is written first (before: floor first = trapped).
#[test]
fn a_part_leaves_along_whichever_of_its_connectors_axes_is_clear() {
    let src = fixture("glue_corner.datum");
    let variants = [
        ("floor glue first", src.clone()),
        (
            "wall glue first",
            swapped(&src, &[(FLOOR_FIRST, WALL_FIRST)]),
        ),
        (
            "wall glue first, operands swapped",
            swapped(
                &src,
                &[
                    (FLOOR_FIRST, WALL_FIRST),
                    (
                        "glue(ground.wall_spot, bracket.side);",
                        "glue(bracket.side, ground.wall_spot);",
                    ),
                ],
            ),
        ),
    ];
    for (what, src) in &variants {
        let order = order_both_searches(src);
        assert_eq!(
            order.outcome,
            OrderOutcome::Ordered,
            "{what}: {}",
            order.detail
        );
        assert_eq!(order.order, vec![0, 1], "{what}");
    }
}

/// A second wall closes both mate axes. The bracket can still slide sideways
/// to the open end of the channel. The fallback must record that path.
#[test]
fn a_bracket_with_blocked_mate_axes_can_leave_through_an_open_end() {
    let src = swapped(
        &fixture("glue_corner.datum"),
        &[(
            "let ground = fuse(floor, wall, arm);",
            "let ground = fuse(floor, wall, arm, move(box(5.0mm, 40.0mm, 45.0mm), 25.0mm, 0.0mm, 0.0mm));",
        )],
    );
    let order = order_both_searches(&src);
    assert_eq!(order.outcome, OrderOutcome::Ordered, "{}", order.detail);
    let path = &order.rigid_paths[&1];
    assert!(path.poses.last().unwrap().offset[1].abs() > 20.0);
}

/// A 0.5 mm shim glued on a 1 mm sheet, under a roof, can only be placed sideways. Down passes through the
/// sheet within 1.5 mm of travel — under the 2 mm sample step, caught by the near-seat
/// resampling. Under a THICK roof every sample that reaches it holds the shim wholly
/// INSIDE the roof — caught by the boolean because the kernel separation of a nested pair is
/// 0 (before, the pruned search took the positive BOUNDARY distance as proof of clearance
/// and ordered the trapped shim; the exhaustive reference did not).
#[test]
fn a_thin_part_never_passes_through_material_between_two_samples() {
    let src = fixture("glue_shim.datum");
    let thick = swapped(
        &src,
        &[(
            "roof_z: Length = 2.0mm, roof_h: Length = 2.0mm",
            "roof_z: Length = 6.0mm, roof_h: Length = 10.0mm",
        )],
    );
    for (what, src) in [("thin roof", src), ("thick roof", thick)] {
        let order = order_both_searches(&src);
        assert_eq!(
            order.outcome,
            OrderOutcome::Ordered,
            "{what}: {}",
            order.detail
        );
        let path = &order.rigid_paths[&1];
        assert!(
            path.poses.iter().all(|p| p.offset[2].abs() < 1e-8),
            "{what}: {path:?}"
        );
    }
}

/// The kernel SEPARATION is `0` for touching, overlapping AND nested solids — also when
/// the container is a COMPOUND (a boolean result), where OCCT's boundary distance (and its
/// own "inner solution") reads the nested body as apart; a body in a VOID of a hollow solid
/// is apart.
#[test]
fn the_kernel_separation_of_a_solid_nested_in_a_boolean_result_is_zero() {
    let mut b = OcctBackend::new();
    let slab = b.box3(40.0, 40.0, 10.0).unwrap();
    let post = b.box3(5.0, 40.0, 30.0).unwrap();
    let holder = b.fuse(slab, post).unwrap();
    let chip = b.box3(10.0, 10.0, 0.5).unwrap();
    let inside = b.translate(chip, 15.0, 15.0, 4.0).unwrap();
    assert_eq!(
        b.separation(inside, holder).unwrap(),
        0.0,
        "nested in the fused slab"
    );
    assert_eq!(
        b.separation(holder, inside).unwrap(),
        0.0,
        "either argument order"
    );
    let above = b.translate(chip, 15.0, 15.0, 12.0).unwrap();
    let d = b.separation(above, holder).unwrap();
    assert!((d - 2.0).abs() < 1e-6, "2 mm above the slab: {d}");
    // A hollow block (an inner void) with the chip inside the void: apart, no overlap.
    let block = b.box3(30.0, 30.0, 30.0).unwrap();
    let void = b.box3(20.0, 20.0, 20.0).unwrap();
    let void = b.translate(void, 5.0, 5.0, 5.0).unwrap();
    let hollow = b.cut(block, void).unwrap();
    let in_void = b.translate(chip, 10.0, 10.0, 10.0).unwrap();
    let d = b.separation(in_void, hollow).unwrap();
    assert!((d - 5.0).abs() < 1e-6, "5 mm from the void's floor: {d}");
    assert!(b.common_volume(in_void, hollow).unwrap().abs() < 1e-6);
}

/// `separation` measures the BOUNDARY gap without BRepExtrema's per-vertex inner solution
/// (minutes on a swept B-spline body against a big compound) and decides nesting with one
/// probe per piece instead: a bare solid inside a bare solid, and a loose FACE (no solid
/// holds it) inside a solid, still read 0 — in either argument order — and a piece that
/// is outside stays apart.
#[test]
fn the_kernel_separation_of_bare_nested_solids_and_loose_faces_is_zero() {
    let mut b = OcctBackend::new();
    let outer = b.box3(40.0, 40.0, 10.0).unwrap();
    let chip = b.box3(10.0, 10.0, 0.5).unwrap();
    let inside = b.translate(chip, 15.0, 15.0, 4.0).unwrap();
    assert_eq!(
        b.separation(inside, outer).unwrap(),
        0.0,
        "bare solid in bare solid"
    );
    assert_eq!(
        b.separation(outer, inside).unwrap(),
        0.0,
        "either argument order"
    );
    // A compound of a far solid and a loose square face lifted into the box.
    let face = b
        .profile(&[(5.0, 5.0), (8.0, 5.0), (8.0, 8.0), (5.0, 8.0)])
        .unwrap();
    let face_in = b.translate(face, 0.0, 0.0, 5.0).unwrap();
    let far = b.translate(chip, 100.0, 0.0, 0.0).unwrap();
    let mixed = b.compound(&[far, face_in]).unwrap();
    assert_eq!(
        b.separation(mixed, outer).unwrap(),
        0.0,
        "a loose face inside the box"
    );
    assert_eq!(
        b.separation(outer, mixed).unwrap(),
        0.0,
        "either argument order"
    );
    let face_out = b.translate(face, 0.0, 0.0, 13.0).unwrap();
    let apart = b.compound(&[far, face_out]).unwrap();
    let d = b.separation(apart, outer).unwrap();
    assert!((d - 3.0).abs() < 1e-6, "the face 3 mm above the box: {d}");
}

// Value: protects=the pruned search and its exhaustive reference agree on every order with
// hardware in it: the members, the bolts' and nuts' places, their ways, and what is stuck; a bolt
// waits for a part its head would stop, also where it has no position;
// fails_when=a box gate, a memo or the mesh judgement treats an item of hardware otherwise than
// the reference sweeps it, or the order does not ask whether a part passes a bolt's head; why_new=hardware is swept by the same tables as the parts now;
// seam=none; no_claim=a design with a mechanism or springs.
#[test]
fn both_searches_agree_on_the_hardware() {
    let bolted = |name: &str| {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../datum-cli/tests/fixtures/hardware/"
        );
        std::fs::read_to_string(format!("{path}{name}.datum")).expect("read the fixture")
    };
    let nut = include_str!("../../../examples/panel_mount_nut.datum");
    let washer = include_str!("../../../examples/glued_assembly.datum");
    // The ring lies round the post, under the bolt's head: that is wider than its bore.
    let ring = r#"
        struct Bore { d: Length, fit: FitClass }
        fn main() { process cnc_mill; emit posted(); }
        fn drilled(d: Length) -> Solid {
            let body = bore_hole(cylinder(d, 6mm, datum_z()), 8mm, datum_z());
            provide(body.bore, Bore { d: 8mm, fit: H12 });
            return body;
        }
        fn posted() -> Part {
            let base = drilled(40mm);
            let post = drilled(12mm);
            let ring = move(bore_hole(cylinder(30mm, 4mm, datum_z()), 12.5mm, datum_z()), 0mm, 0mm, 6mm);
            bolt(base.bore, post.bore, cap_screw(M8, 20));
            return assembly(base, post, ring);
        }
    "#;
    // How many parts are in when each piece goes in, and how many cannot.
    let cases: [(String, &[usize], usize); 10] = [
        (bolted("recessed_bolt_under_cover"), &[2, 2], 0),
        (bolted("bolt_in_the_way"), &[3], 0),
        (bolted("one_bolt_waits"), &[2, 3], 0),
        (bolted("mixed_bolts"), &[2, 2, 2, 2, 2], 0),
        (bolted("bolt_under_roof"), &[], 1),
        (bolted("roof_of_the_clamped"), &[], 1),
        (nut.to_string(), &[1], 0),
        (washer.to_string(), &[4, 4, 4], 0),
        (
            include_str!("../../../examples/blocked_screw.datum").to_string(),
            &[],
            2,
        ),
        (ring.to_string(), &[3], 0),
    ];
    for (src, after, stuck) in cases {
        let order = order_both_searches(&src);
        let found: Vec<usize> = order.hardware.iter().map(|h| h.after).collect();
        assert_eq!(
            (&found[..], order.stuck_hardware.len()),
            (after, stuck),
            "{order:#?}"
        );
        assert_eq!(order.is_ordered(), stuck == 0, "{}", order.detail);
    }
}

// Value: protects=the bolts of a design with a ride: what a link carries is bolted on the bench,
// before the cap over the bolt; a bolt in the way of the chain goes in after it; and there is no
// order when a bolt has no room of its own, hits another link of the closed chain, or is all that
// tells its link from one that fits through (by its washer, by the part it clamps, by going in
// before the chain); one into a `reference(…)` on a link waits for the chain; fails_when=bolts are judged past their own link
// alone, or with everything a link ever carries already on it, or links alike but for their bolts
// share one verdict, or the circulation moves the chain without its bolts; why_new=no design had
// both a ride and a bolt; seam=none; no_claim=how a carried part without a bolt gets onto its
// link.
#[test]
fn bolts_on_and_beside_a_rides_chain() {
    let good = include_str!("../../datum-cli/tests/fixtures/mounting/bolted_chain.datum");
    let edit = |src: &str, edits: &[(&str, &str)]| {
        edits.iter().fold(src.to_string(), |src, (from, to)| {
            assert!(src.contains(from), "the fixture changed: {from}");
            src.replace(from, to)
        })
    };
    let edited = |edits: &[(&str, &str)]| edit(good, edits);
    // Two links alike, a roof just over their bolts, and a washer under one of these.
    let one_washer = edited(&[
        ("b1, arm1, pad1, a2", "b1, a2"),
        ("tag5, cap5, a6", "tag5, a6"),
        ("    glue(b1.pin, arm1.pin);\n", ""),
        ("    glue(arm1.end, pad1.end);\n", ""),
        ("    bolt(arm1.hole, pad1.hole, cap_screw(M3, 6));\n", ""),
        ("    glue(tag5.rim, cap5.rim);\n", ""),
        ("roof(top + 11mm", "roof(top + 6.2mm"),
        (
            "bolt(b5.hole, tag5.hole, cap_screw(M3, 8)",
            "bolt(b5.hole, tag5.hole, cap_screw(M3, 8), plain_washer(M3)",
        ),
    ]);
    // A washer under both, but one of the tags is bought: its bolt is not in yet when the chain is
    // pulled in.
    let one_waits = edit(
        &one_washer,
        &[
            ("let tag7 = tag(top)", "let tag7 = reference(tag(top))"),
            (
                "bolt(b7.hole, tag7.hole, cap_screw(M3, 8)",
                "bolt(b7.hole, tag7.hole, cap_screw(M3, 8), plain_washer(M3)",
            ),
        ],
    );
    // Every ball link with the same tag, cap and bolt. That of `b1` holds the cap and stands on
    // it, the others hold the tag and are under the cap: were they one kind, two pitches would
    // stand for the whole way round, and `b1` is not under the roof in these.
    let one_over_its_cap = {
        let src = edited(&[
            (
                "b1, arm1, pad1, a2, b3,",
                "b1, tag1, cap1, a2, b3, tag3, cap3,",
            ),
            ("b7, tag7", "b7, tag7, cap7"),
            ("roof(top + 11mm", "roof(top + 9.5mm"),
            (
                "    let body = cut(hood, move(box(8mm, 8mm, 4mm), 9mm, -4mm, top + 3mm));\n",
                "    let shank = move(cylinder(3.4mm, 9mm, datum_z()), 13mm, 0mm, top);
    let body = cut(cut(hood, move(box(8mm, 8mm, 4mm), 9mm, -4mm, top + 3mm)), shank);
    provide(body.hole, Hole { d: 3mm }, move(cylinder(3mm, 1mm, datum_z()), 13mm, 0mm, top));
    provide(body.pin, Hole { d: 1mm }, move(pin(), 10mm, 0mm, top));\n",
            ),
        ]);
        let (before, rest) = src.split_once("    let arm1 =").expect("the carried parts");
        let (_, after) = rest.split_once("    let floor =").expect("the structure");
        let carried = [(1, "cap"), (3, "tag"), (5, "tag"), (7, "tag")].map(|(k, held)| {
            format!(
                "    let tag{k} = tag(top);
    let cap{k} = cap(top);
    glue(b{k}.pin, tag{k}.pin);
    glue(b{k}.pin, cap{k}.pin);
    bolt(b{k}.hole, {held}{k}.hole, cap_screw(M3, 12));\n"
            )
        });
        format!("{before}{}    let floor ={after}", carried.concat())
    };
    let no_order = [
        (
            edited(&[("cylinder(2.5mm, 4mm", "cylinder(2.5mm, 1mm")]),
            "`b7` (part #15) has no hole for its shank there",
        ),
        (
            edited(&[(
                "pad1.hole, cap_screw(M3, 6)",
                "pad1.hole, cap_screw(M3, 10)",
            )]),
            "`ISO 4762 M3x10` runs into `b3` (part #9) in the closed chain",
        ),
        (
            one_washer.clone(),
            "link 5's tag5 collides with cover while threaded along the path",
        ),
        (
            one_waits,
            "link 5's tag5 collides with cover while threaded along the path",
        ),
        // (Under the roof there is no room for its tool then.)
        (
            edited(&[("let tag5 = tag(top)", "let tag5 = reference(tag(top))")]),
            "`cover` (part #2) is in the way of its tool",
        ),
    ];
    std::thread::scope(|s| {
        s.spawn(|| {
            let order = order_both_searches(good);
            assert!(order.is_ordered(), "{}", order.detail);
            let design = design_of(good);
            let names = member_display_names(&design, &build_graph(&design));
            let after = |h: &HardwareStep| names[order.order[h.after - 1]].as_str();
            let bolts = order.hardware.iter().map(|h| (after(h), h.bench));
            let wanted = [
                ("pad1", true),
                ("tag5", true),
                ("tag7", true),
                ("tag7", false),
            ];
            assert_eq!(bolts.collect::<Vec<_>>(), wanted);
            // And so it is told: the cap has a step of its own after the bolt it covers.
            let solved = solve(&design, &build_graph(&design));
            let steps = instructions(&design, &build_graph(&design), &solved, &order).steps;
            let at = |what: &str| {
                let step = steps.iter().position(|s| s.text.contains(what));
                step.unwrap_or_else(|| panic!("no {what:?}: {steps:#?}"))
            };
            let sequence = [
                "Snap the 8 links",
                "Bond `tag5` to `b5`",
                "holds `tag5` to `b5`",
                "Bond `cap5` to `tag5`",
                "Put the open chain into its track",
                "holds `guard1` to `track`",
            ];
            for pair in sequence.windows(2) {
                assert!(at(pair[0]) < at(pair[1]), "{pair:?}: {steps:#?}");
            }
        });
        for (src, why) in &no_order {
            s.spawn(move || {
                let design = design_of(src);
                let graph = build_graph(&design);
                let solved = solve(&design, &graph);
                let order = solve_order(&design, &graph, &solved, &mut OcctBackend::new());
                assert_eq!(order.outcome, OrderOutcome::Blocked, "{}", order.detail);
                assert!(order.detail.contains(why), "{}", order.detail);
            });
        }
        // A bought tag: its bolt goes in when the chain is where it stays.
        s.spawn(|| {
            let design = design_of(&edited(&[(
                "let tag7 = tag(top)",
                "let tag7 = reference(tag(top))",
            )]));
            let graph = build_graph(&design);
            let solved = solve(&design, &graph);
            let order = solve_order(&design, &graph, &solved, &mut OcctBackend::new());
            assert!(order.is_ordered(), "{}", order.detail);
            let steps = instructions(&design, &graph, &solved, &order).steps;
            let at = |what: &str| steps.iter().position(|s| s.text.contains(what));
            let (closed, bolt) = (at("that closes the chain"), at("holds `tag7` to `b7`"));
            assert!(closed.is_some() && closed < bolt, "{steps:#?}");
        });
        // Round and round, only the higher bolt meets the roof.
        for (src, higher) in [(&one_washer, "tag5"), (&one_over_its_cap, "cap1")] {
            s.spawn(move || {
                let design = design_of(src);
                let graph = build_graph(&design);
                let names = member_display_names(&design, &graph);
                let motion = check_rides(&design, &graph, &mut OcctBackend::new()).remove(0);
                let pairs = motion.expect("a ride").clearance.expect("measured").pairs;
                let hit: Vec<_> = pairs
                    .iter()
                    .filter(|p| p.status != Status::Pass)
                    .map(|p| (names[p.a].as_str(), names[p.b].as_str()))
                    .collect();
                assert_eq!(hit, [(higher, "cover")]);
            });
        }
    });
}
