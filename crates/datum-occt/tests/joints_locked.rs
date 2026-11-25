//! W5c LOCKED SNAP JOINTS against the REAL OCCT kernel: a `snap_locked` ball joint and a
//! `peg_joint` built, every kernel proof run (integrity, the collar's travel path, the
//! attachment, the cross-check, the free motion with the collar in place), and the
//! insertion order — the ball snaps in FIRST, the collar slides up AFTER it.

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

/// The conveyor's chain joint in miniature: `cup` (a plate with the socket on top),
/// `hanger` (a plate above with the ball hanging into it) and the collar `lk`.
fn locked(joint: &str, join: &str, cup_extra: &str, extra: &str) -> String {
    format!(
        "fn main() {{
            process fdm;
            let j = {joint};
            let sock = move(j.socket, 0mm, 0mm, 4mm + j.receiver_bottom);
            let cup = fuse(move(box(30mm, 30mm, 4mm), -15mm, -15mm, 0mm), sock{cup_extra});
            cup.material = pla;
            let ball = move(j.ball, 0mm, 0mm, 4mm + j.receiver_bottom);
            let hanger = fuse(move(box(30mm, 30mm, 3mm), -15mm, -15mm, 4mm + j.receiver_bottom + j.mover_top), ball);
            hanger.material = pla;
            let lk = move(j.lock, 0mm, 0mm, 4mm + j.receiver_bottom);
            lk.material = pla;
            {join}
            {extra}
            emit assembly(cup, hanger, lk);
        }}"
    )
}

const BALL: &str = "ball_joint(14mm, 20deg, 90deg, snap_locked, pla, 23.8N, 50N)";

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
fn the_locked_chain_joint_is_proven_and_locks_after_the_snap() {
    let d = design(&locked(BALL, "joint(sock, ball, lk);", "", ""));
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    assert!(!loose_parts(&d, &graph, &solved).has_loose());
    let r = report(&d);
    assert_eq!(r.rows.len(), 1);
    let row = &r.rows[0];
    let table = r.render_table();
    eprintln!("{table}");
    assert_eq!(row.analytic.status(), Status::Pass, "{:#?}", row.analytic);
    for l in [
        &row.kernel.intact,
        &row.kernel.attached,
        &row.kernel.cross_check,
        &row.kernel.free_bodies,
    ] {
        assert_eq!(l.status, Status::Pass, "{table}\n{:#?}", row.kernel);
    }
    assert!(table.contains("LOCKED by its collar"), "{table}");
    // The ball goes in first, the collar after it.
    let o = order(&d);
    assert_eq!(o.outcome, OrderOutcome::Ordered, "{}", o.detail);
    let pos = |m: usize| o.order.iter().position(|&x| x == m).expect("ordered");
    assert!(pos(1) < pos(2), "{:?}", o.order);
}

#[test]
fn material_in_the_collars_path_is_e0742() {
    // A boss fused round the socket base, inside the ring the collar slides in (but out of
    // the fingers' own flex room): the collar can be neither parked nor locked.
    let boss = ", move(cut(cylinder(26mm, 6mm, datum_z()), move(cylinder(23.6mm, 8mm, datum_z()), \
                0mm, 0mm, -1mm)), 0mm, 0mm, 4mm)";
    let d = design(&locked(BALL, "joint(sock, ball, lk);", boss, ""));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.intact.status, Status::Fail, "{:#?}", row.kernel);
    assert_eq!(row.kernel.intact.code, "E0742", "{:#?}", row.kernel.intact);
    assert!(
        row.kernel.intact.detail.contains("LOCK BLOCKED"),
        "{}",
        row.kernel.intact.detail
    );
}

#[test]
fn a_rigid_snap_peg_proves_assembles_and_holds_every_dof() {
    let src = "fn main() {
            process fdm;
            let j = peg_joint(14mm, snap_locked, pla, 10N, 50N);
            let sock = move(j.socket, 0mm, 0mm, 4mm + j.receiver_bottom);
            let link = fuse(move(box(30mm, 30mm, 4mm), -15mm, -15mm, 0mm), sock);
            link.material = pla;
            let peg = move(j.peg, 0mm, 0mm, 4mm + j.receiver_bottom);
            let paddle = fuse(move(box(20mm, 6mm, 30mm), -10mm, -3mm, 4mm + j.receiver_bottom + j.mover_top), peg);
            paddle.material = pla;
            let lk = move(j.lock, 0mm, 0mm, 4mm + j.receiver_bottom);
            lk.material = pla;
            joint(sock, peg, lk);
            emit assembly(link, paddle, lk);
        }";
    let d = design(src);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    assert!(!loose_parts(&d, &graph, &solved).has_loose());
    let r = report(&d);
    let table = r.render_table();
    eprintln!("{table}");
    let row = &r.rows[0];
    assert_eq!(row.status(), Status::Pass, "{table}");
    assert!(table.contains("RIGID"), "{table}");
    let o = order(&d);
    assert_eq!(o.outcome, OrderOutcome::Ordered, "{}", o.detail);
    let pos = |m: usize| o.order.iter().position(|&x| x == m).expect("ordered");
    assert!(pos(1) < pos(2), "{:?}", o.order);
}

#[test]
fn one_builder_two_sockets_and_a_figure_eight_lock_like_the_conveyors_a_link() {
    // The chain's A link: TWO sockets of one builder on one part, a ball on each of two
    // hangers, and ONE lock part — two collars joined by a bridge — sliding up both.
    let src = "fn main() {
            process fdm;
            let j = ball_joint(14mm, 20deg, 90deg, snap_locked, pla, 23.8N, 50N);
            let z = 4mm + j.receiver_bottom;
            let s1 = move(j.socket, -18mm, 0mm, z);
            let s2 = move(j.socket, 18mm, 0mm, z);
            let link = fuse(move(box(72mm, 26mm, 4mm), -36mm, -13mm, 0mm), s1, s2);
            link.material = pla;
            let b1 = move(j.ball, -18mm, 0mm, z);
            let h1 = fuse(move(box(24mm, 10mm, 3mm), -30mm, -5mm, z + j.mover_top), b1);
            h1.material = pla;
            let b2 = move(j.ball, 18mm, 0mm, z);
            let h2 = fuse(move(box(24mm, 10mm, 3mm), 6mm, -5mm, z + j.mover_top), b2);
            h2.material = pla;
            let l1 = move(j.lock, -18mm, 0mm, z);
            let l2 = move(j.lock, 18mm, 0mm, z);
            let bridge = move(box(14mm, 4mm, 1.5mm), -7mm, -2mm, z + 2.7mm);
            let lk = fuse(l1, l2, bridge);
            lk.material = pla;
            joint(s1, b1, l1);
            joint(s2, b2, l2);
            emit assembly(link, h1, h2, lk);
        }";
    let d = design(src);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    assert!(!loose_parts(&d, &graph, &solved).has_loose());
    let sites = datum_core::joint::joint_sites(&d, &graph);
    assert_eq!(sites.len(), 2);
    // Each joint is paired with ITS collar connector (the builder is shared).
    let lc: Vec<usize> = sites
        .iter()
        .map(|s| s.lock.as_ref().expect("collar").connector)
        .collect();
    assert_ne!(lc[0], lc[1]);
    let r = report(&d);
    let table = r.render_table();
    eprintln!("{table}");
    assert_eq!(r.status(), Status::Pass, "{table}");
    let o = order(&d);
    assert_eq!(o.outcome, OrderOutcome::Ordered, "{}", o.detail);
    // Both hangers before the lock part.
    let pos = |m: usize| o.order.iter().position(|&x| x == m).expect("ordered");
    assert!(pos(1) < pos(3) && pos(2) < pos(3), "{:?}", o.order);
}

#[test]
fn a_locked_closed_ride_snaps_open_then_locks_each_collar_at_50n() {
    // The W5c twin of the stand-in chain: 8 locked joints, 8 collars, one snap at a time
    // (max_insert 50 N). The open-chain assembly parks every collar, snaps joint k, locks
    // its collar, and closes the loop with one snap whose collar locks last.
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/stand_in_locked_chain.datum"
    );
    let src = std::fs::read_to_string(path).expect("read the example");
    let d = design(&src);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let mut backend = OcctBackend::new();
    let (_, placements) =
        datum_core::geom::lower_with_placements(&d, &mut backend).expect("lowered");
    let ca = datum_core::ride_assembly::check(&d, &graph, &solved, &placements, &mut backend);
    assert_eq!(ca.len(), 1);
    let c = &ca[0];
    for s in c.snaps.iter().chain(&c.closing).chain(&c.locks) {
        eprintln!(
            "link {} member {} {:?}: {}",
            s.link, s.member, s.status, s.detail
        );
    }
    assert_eq!(c.status(), Status::Pass, "{c:#?}");
    // 7 open-chain snaps, each followed by its collar's lock; the closing snap (E0767's
    // sweep, its collar still parked), then the closing collar's lock LAST.
    assert_eq!(c.snaps.len(), 7, "{c:#?}");
    assert_eq!(c.locks.len(), 8, "{c:#?}");
    assert!(
        c.closing.as_ref().is_some_and(|s| s.status == Status::Pass),
        "{c:#?}"
    );
    let last = c.locks.last().expect("the closing lock");
    assert_eq!(last.link, 0);
    assert!(
        last.detail.contains("after the closing snap"),
        "{}",
        last.detail
    );
}
