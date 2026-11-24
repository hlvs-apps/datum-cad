//! W5 RETAINED JOINTS against the REAL OCCT kernel: the kernel cross-check (A6), the
//! certified free motion of the bodies, and the deformation-aware snap insertion (OV3)
//! plus the keyed assembly turn — and the user's story in miniature: a hanging-ball
//! chain link that is PROVEN retained, next to the open-cup original that is not.

use datum_core::assembly::{build_graph, loose_parts, solve};
use datum_core::discharge::Status;
use datum_core::insertion::{solve_order, OrderOutcome};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

fn design(src: &str) -> datum_core::ir::Design {
    let r = compile(src);
    assert!(
        r.accepted(),
        "front end rejected:\n{src}\n{:?}",
        r.diagnostics
    );
    r.design.expect("design")
}

/// A two-link hanging-ball chain section: `cup` (a bar with the socket on top) and
/// `hanger` (a bar above it with the ball hanging DOWN on a vertical neck into the
/// socket) — the user's chain topology. `process` / `joint` / `extra` vary per test.
fn pair(process: &str, joint: &str, cup_extra: &str, hanger_extra: &str) -> String {
    format!(
        "fn main() {{
            {process}
            let j = {joint};
            let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
            let cup = {cup};
            cup.material = pla;
            let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
            let hanger = {hanger};
            hanger.material = pla;
            joint(sock, ball);
            emit assembly(cup, hanger);
        }}",
        cup = if cup_extra.is_empty() {
            "fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock)".to_string()
        } else {
            cup_extra.to_string()
        },
        hanger = if hanger_extra.is_empty() {
            "fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball)"
                .to_string()
        } else {
            hanger_extra.to_string()
        },
    )
}

const SNAP: &str = "ball_joint(10mm, 20deg, 360deg, snap, pla)";
const KEYED: &str = "ball_joint(10mm, 20deg, 30deg, keyed)";

fn report(d: &datum_core::ir::Design) -> datum_core::joint::JointReport {
    let mut backend = OcctBackend::new();
    datum_core::joint::report(d, &mut backend)
}

fn order(d: &datum_core::ir::Design) -> datum_core::insertion::InsertionOrder {
    let graph = build_graph(d);
    let solved = solve(d, &graph);
    let mut backend = OcctBackend::new();
    solve_order(d, &graph, &solved, &mut backend)
}

#[test]
fn the_hanging_ball_chain_link_is_proven_retained_and_assembles_by_snapping() {
    let d = design(&pair("process fdm;", SNAP, "", ""));
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    assert!(!loose_parts(&d, &graph, &solved).has_loose());
    let r = report(&d);
    assert_eq!(r.rows.len(), 1);
    let row = &r.rows[0];
    assert_eq!(row.analytic.status(), Status::Pass, "{:#?}", row.analytic);
    assert_eq!(
        row.kernel.cross_check.status,
        Status::Pass,
        "{:#?}",
        row.kernel
    );
    assert_eq!(
        row.kernel.free_bodies.status,
        Status::Pass,
        "{:#?}",
        row.kernel
    );
    assert!(
        r.render_table().contains("UNCONDITIONAL (snap)"),
        "{}",
        r.render_table()
    );
    // OV3: the snap pair inserts — through the certified hook interference only.
    let o = order(&d);
    assert_eq!(o.outcome, OrderOutcome::Ordered, "{}", o.detail);
}

#[test]
fn the_open_cup_original_is_not_retained() {
    // The user's printed chain: the ball sits in an OPEN cup (no lip) — joined the only
    // way datum allows without a retained joint, a form-fit nest. Nothing holds it
    // down, so the retention proof disproves it (E0366): it would slide out.
    let src = "
        struct Seat { d: Length }
        fn main() {
            process fdm;
            let cutter = move(cylinder(8.6mm, 10mm, datum_z()), 10mm, 6mm, 4mm);
            let cup = cut(fuse(box(20mm, 12mm, 4mm), move(cylinder(12mm, 8.5mm, datum_z()), 10mm, 6mm, 0mm)), cutter);
            provide(cup.seat, Seat { d: 8mm }, cutter);
            let head = fuse(move(sphere(8mm), 0mm, 0mm, 4mm), cylinder(5.2mm, 10mm, datum_z()));
            let hanger = fuse(head, move(box(20mm, 12mm, 3mm), -10mm, -6mm, 10mm));
            provide(hanger.seat, Seat { d: 8mm }, cylinder(5.2mm, 1mm, datum_z()));
            nest(cup.seat, hanger.seat);
            emit assembly(cup, hanger);
        }";
    let d = design(src);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let mut loose = loose_parts(&d, &graph, &solved);
    let mut backend = OcctBackend::new();
    let rep = datum_core::retention::prove_retention(&d, &graph, &solved, &loose, &mut backend);
    datum_core::retention::apply_retention(&mut loose, &rep);
    let diags = datum_core::retention::retention_diagnostics(&d, &rep);
    assert!(
        diags.iter().any(|x| x.code.as_deref() == Some("E0366")),
        "the open cup must be E0366 (not retained): {rep:#?}"
    );
    assert!(loose.has_definite_loose());
}

#[test]
fn a_keyed_ball_assembles_by_turning_to_its_assembly_pose() {
    let d = design(&pair("process fdm;", KEYED, "", ""));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.status(), Status::Pass, "{:#?}", row);
    assert!(
        r.render_table()
            .contains("CONDITIONAL — comes apart if twisted 90°"),
        "{}",
        r.render_table()
    );
    let o = order(&d);
    assert_eq!(o.outcome, OrderOutcome::Ordered, "{}", o.detail);
}

#[test]
fn an_obstacle_on_the_snap_path_still_blocks_the_insertion() {
    // A bridge over the socket (part of the cup) with a hole narrower than the ball:
    // the neck runs through it at rest, but the ball cannot come down through it —
    // the certified hook interference must not excuse a different obstacle.
    let cup = "fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, \
               move(box(20mm, 2mm, 4mm + j.receiver_bottom + j.mover_top - 1mm), 0mm, 7mm, 0mm), \
               cut(move(box(20mm, 15mm, 1mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top - 2mm), \
                   move(cylinder(8mm, 4mm, datum_z()), 10mm, 0mm, 4mm + j.receiver_bottom + j.mover_top - 3mm)))";
    let d = design(&pair("process fdm;", SNAP, cup, ""));
    let o = order(&d);
    assert_eq!(o.outcome, OrderOutcome::Blocked, "{}", o.detail);
}

#[test]
fn an_over_depth_interference_still_collides() {
    // A ball made 0.5mm larger in radius than the joint's (it still clears the 0.6mm
    // cavity at rest): passing the hooks it interferes 0.3mm deeper than the proven
    // finger deflection, so the insertion is blocked.
    let hanger =
        "fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball, \
                  move(sphere(11mm), 10mm, 0mm, 4mm + j.receiver_bottom))";
    let d = design(&pair(
        "process fdm { running_clearance: 0.6mm };",
        SNAP,
        "",
        hanger,
    ));
    let o = order(&d);
    assert_eq!(o.outcome, OrderOutcome::Blocked, "{}", o.detail);
    // Without the oversize ball the same joint inserts.
    let d = design(&pair(
        "process fdm { running_clearance: 0.6mm };",
        SNAP,
        "",
        "",
    ));
    assert_eq!(order(&d).outcome, OrderOutcome::Ordered);
}

#[test]
fn a_socket_cut_open_later_is_caught_by_the_kernel_cross_check() {
    // The hooks are cut away after the socket was placed: the analytic proof (which
    // trusts the builder's geometry) says retained, the real geometry lets the ball
    // out — E0735, never silently trusted.
    let cup = "cut(fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock), \
               move(cylinder(11.5mm, 20mm, datum_z()), 10mm, 0mm, 4mm + j.receiver_bottom))";
    let d = design(&pair("process fdm;", SNAP, cup, ""));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.analytic.retained.status, Status::Pass);
    assert_eq!(
        row.kernel.cross_check.status,
        Status::Fail,
        "{:#?}",
        row.kernel
    );
    assert_eq!(row.kernel.cross_check.code, "E0735");
}

#[test]
fn bodies_that_collide_inside_the_range_are_e0734() {
    // The hanger's bar sits just 0.5mm above the socket top: tilting it 20° drives the
    // bar into the socket's rim.
    let hanger = "fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + 5mm), ball)";
    let src = pair("process fdm;", SNAP, "", hanger);
    let d = design(&src);
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(
        row.kernel.free_bodies.status,
        Status::Fail,
        "{:#?}",
        row.kernel
    );
    assert_eq!(row.kernel.free_bodies.code, "E0734");
}

#[test]
fn a_keyed_hinge_proves_and_assembles() {
    let src = "fn main() {
        process fdm;
        let j = hinge_joint(8mm, 12mm, -30deg, 30deg, keyed);
        let barrel = move(j.barrel, 0mm, 0mm, j.receiver_bottom);
        let a = fuse(move(box(14mm, 30mm, 4mm), -7mm, -15mm, -4mm), barrel);
        let pin = move(j.pin, 0mm, 0mm, j.receiver_bottom);
        let b = fuse(move(box(30mm, 14mm, 3mm), -15mm, -7mm, j.receiver_bottom + j.mover_top), pin);
        joint(barrel, pin);
        emit assembly(a, b);
    }";
    let d = design(src);
    let r = report(&d);
    assert_eq!(r.status(), Status::Pass, "{}", r.render_table());
}

#[test]
fn a_socket_wall_cut_away_later_is_caught_on_every_side() {
    // Review 1 (probe): the socket's +X wall is cut away after placing it. The hanger
    // could slide out along +X with zero overlap — the feature-integrity check and the
    // sideways cross-check both catch it (never a PASS on stale builder dims).
    let cup = "cut(fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock), \
               move(box(20mm, 30mm, 60mm), 10mm, -15mm, 4mm))";
    let d = design(&pair("process fdm;", SNAP, cup, ""));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.intact.status, Status::Fail, "{:#?}", row.kernel);
    assert_eq!(row.kernel.intact.code, "E0736");
    assert!(
        row.kernel.intact.detail.contains("socket"),
        "{}",
        row.kernel.intact.detail
    );
    assert_eq!(
        row.kernel.cross_check.status,
        Status::Fail,
        "{:#?}",
        row.kernel.cross_check
    );
    assert_eq!(row.status(), Status::Fail);
}

#[test]
fn a_socket_trimmed_to_thin_fingers_is_not_intact() {
    // Review 1 variant: trimming the socket to |y| > 6 mm thins half the fingers — the
    // analytic pull-out figure no longer describes the part.
    let cup = "cut(fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock), \
               cut(move(box(40mm, 40mm, 60mm), -10mm, -20mm, 4mm), move(box(40mm, 12mm, 60mm), -10mm, -6mm, 4mm)))";
    let d = design(&pair("process fdm;", SNAP, cup, ""));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.intact.code, "E0736", "{:#?}", row.kernel.intact);
}
