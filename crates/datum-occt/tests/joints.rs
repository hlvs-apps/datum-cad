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
    assert_eq!(
        row.kernel.attached.status,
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
    // The hooks are cut away after the socket was placed: the real geometry lets the
    // ball out — E0735, never silently trusted — and the analytic proof (which describes
    // the builder's geometry) is voided by the integrity failure (review 9).
    let cup = "cut(fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock), \
               move(cylinder(11.5mm, 20mm, datum_z()), 10mm, 0mm, 4mm + j.receiver_bottom))";
    let d = design(&pair("process fdm;", SNAP, cup, ""));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.intact.code, "E0736", "{:#?}", row.kernel.intact);
    assert_eq!(row.analytic.retained.status, Status::Fail);
    assert_eq!(row.analytic.retained.code, "E0736");
    assert_eq!(
        row.kernel.cross_check.status,
        Status::Fail,
        "{:#?}",
        row.kernel
    );
    assert_eq!(row.kernel.cross_check.code, "E0735");
    let detail = &row.kernel.cross_check.detail;
    assert!(
        detail.contains("at the neutral pose the real ball pulls straight out"),
        "along the opening axis: {detail}"
    );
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
    assert_eq!(row.kernel.cross_check.code, "E0735");
    // (The half of the hooks that is left still holds it along the opening axis.)
    let detail = &row.kernel.cross_check.detail;
    assert!(
        detail.contains("at the neutral pose, pulled toward (1, "),
        "sideways: {detail}"
    );
    assert_eq!(row.status(), Status::Fail);
}

// Value: protects=the cross-check's PASS never rests on an overlap that is there before the pull; fails_when=a probe the meshes prove blocked at its lift skips the look at the pose itself, or an overlap thinner than the meshes' deviation is read as apart; why_new=the collision meshes now answer the cross-check's probes; seam=none; no_claim=overlaps away from the neutral pose (free_bodies: E0734)
#[test]
fn parts_that_overlap_at_the_neutral_pose_are_no_block() {
    let lip_top = design(&pair("process fdm;", SNAP, "", "")).joints[0]
        .dims
        .lip_top;
    // The hanger's bar sunk into the socket's rim, by 1 mm and by 5 µm.
    for sunk in [1.0, 0.005] {
        let hanger = format!(
            "fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + {}mm), ball)",
            lip_top - sunk
        );
        let r = report(&design(&pair("process fdm;", SNAP, "", &hanger)));
        let line = &r.rows[0].kernel.cross_check;
        assert_eq!(line.status, Status::Indeterminate, "{sunk}: {line:#?}");
        assert!(
            line.detail
                .contains("the parts already overlap at the neutral pose"),
            "{sunk}: {line:#?}"
        );
    }
}

// Value: protects=joints whose probes the meshes prove blocked are decided although the kernel's boolean fails on them; fails_when=the cross-check asks the kernel again for a probe that is proven; why_new=four joints of this chain (cli_ride.rs's chain with a bump in its track) read INDETERMINATE, "cross-check unmeasured: common_volume: the boolean intersection is inconsistent with the point classifier", before the meshes answered the probes: OCCT fails on one of the lifted balls; seam=none; no_claim=other booleans the kernel may fail on
#[test]
fn a_probe_the_kernel_cannot_measure_is_decided_by_the_meshes() {
    let src = include_str!("../../../examples/stand_in_chain.datum").replace(
        "closed_point_path(concat(right, left), (0, 0, 1))",
        "closed_point_path(concat(concat(right, [(5mm, r, 0mm), (0mm, r, 5mm), (-5mm, r, 0mm)]), left), (0, 0, 1))",
    );
    assert!(src.contains("(0mm, r, 5mm)"));
    let r = report(&design(&src));
    assert_eq!(r.rows.len(), 8);
    for row in &r.rows {
        let line = &row.kernel.cross_check;
        assert_eq!(line.status, Status::Pass, "{line:#?}");
        assert!(line.detail.contains("at all 13 probed"), "{line:#?}");
    }
}

// Value: protects=each joint of a chain gets its OWN verdict when another one is broken; fails_when=the overlaps of all joints, measured in one batch, are handed out to the wrong joint, or equal joints share the broken one's proof; why_new=the kernel proofs of all distinct joints now run as one batch; seam=none; no_claim=a mover's mesh turned about its ball's axis (a ball looks the same)
#[test]
fn a_broken_joint_of_a_chain_fails_alone() {
    // Half of the front socket of the third link is cut away: joint 2 (a2 to b3).
    let src = include_str!("../../../examples/stand_in_chain.datum");
    let whole = "let (a2, a2r, a2f) = cup_link(j, pitch);";
    assert!(src.contains(whole));
    let src = src.replace(
        whole,
        "let (a2w, a2r, a2f) = cup_link(j, pitch);
    let a2 = cut(a2w, move(box(20mm, 30mm, 60mm), pitch, -15mm, 4mm));",
    );
    let r = report(&design(&src));
    assert_eq!(r.rows.len(), 8);
    for (k, row) in r.rows.iter().enumerate() {
        let kernel = &row.kernel;
        let found = (kernel.intact.code, kernel.cross_check.code);
        if k == 2 {
            assert_eq!(found, ("E0736", "E0735"), "joint {k}: {kernel:#?}");
        } else {
            for line in [&kernel.intact, &kernel.attached, &kernel.cross_check] {
                assert_eq!(line.status, Status::Pass, "joint {k}: {kernel:#?}");
            }
        }
    }
}

// Value: protects=the joints of a design with an imported file, whose placed solids are meshed themselves, are proven as those of the same design without one; fails_when=such a mesh is moved by its part's pose a second time, or the links of a ride are not meshed where their neutral pose puts them; why_new=an imported file is read once for the proofs and their meshes; seam=none; no_claim=a file that changes while datum reads it
#[test]
fn an_imported_file_in_the_design_changes_no_joint_proof() {
    let src = include_str!("../../../examples/stand_in_chain.datum");
    let import = concat!(
        "import_geometry plug \"",
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/vendor/plug.step\";\n"
    );
    let with = design(&format!("{import}{src}"));
    assert!(!with.imported_assets.is_empty());
    let (with, without) = (report(&with), report(&design(src)));
    assert_eq!(with.rows.len(), 8);
    for (a, b) in with.rows.iter().zip(&without.rows) {
        assert_eq!(a.kernel, b.kernel);
    }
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

#[test]
fn a_collar_fused_around_the_fingers_is_added_material_e0739() {
    // Review 9 (probe): a collar fused into the socket fills the slits and the room the
    // fingers flex into. Nothing of the feature is REMOVED, but the beam model no longer
    // describes the part: E0739, every analytic verdict voided, and no certified
    // insertion interference (the uncarved snap push collides).
    let collar = "move(cut(cylinder(j.receiver_width + 4mm, j.receiver_bottom + 3mm, datum_z()), \
                  cylinder(12mm, j.receiver_bottom + 3mm, datum_z())), 10mm, 0mm, 4mm)";
    let cup = format!("fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, {collar})");
    let d = design(&pair("process fdm;", SNAP, &cup, ""));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.intact.status, Status::Fail, "{:#?}", row.kernel);
    assert_eq!(row.kernel.intact.code, "E0739", "{:#?}", row.kernel.intact);
    assert!(
        row.kernel.intact.detail.contains("socket"),
        "{}",
        row.kernel.intact.detail
    );
    assert!(row.altered());
    for l in [
        &row.analytic.assembleable,
        &row.analytic.retained,
        &row.analytic.free,
    ] {
        assert_eq!(l.status, Status::Fail, "{l:#?}");
        assert_eq!(l.code, "E0739");
    }
    assert!(
        r.render_table().contains("NOT PROVEN"),
        "{}",
        r.render_table()
    );
    assert_eq!(row.status(), Status::Fail);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let o = datum_core::insertion::solve_order_with(
        &d,
        &graph,
        &solved,
        &mut OcctBackend::new(),
        &[row.site.connector],
    );
    assert!(o.has_no_order(), "{o:#?}");
    // The intact original (no collar) passes the keep-out check on both sides.
    let d = design(&pair("process fdm;", SNAP, "", ""));
    let r = report(&d);
    assert_eq!(
        r.rows[0].kernel.intact.status,
        Status::Pass,
        "{:#?}",
        r.rows[0].kernel
    );
}

/// The review-10 probe: a full-twist snap ball whose mover is the ball + neck + an 18×1×1 mm
/// flag along joint `+X` at `z = j.mover_top`, and a receiver post at joint `x 10..11,
/// y 10..11` rising through the flag's height from the base plate — the flag jams on the post
/// about 45° into the twist. (The review's post at `x, y 6..7` lies inside this socket's finger
/// flex room — `E0739` — so it is moved out, past the flex room of the insertion-margin-sized
/// fingers, to isolate the twist.) `cut_hemisphere` also cuts away the ball's lower half.
fn flag_and_post(cut_hemisphere: bool) -> String {
    // The cut is made AFTER placing (a `joint` operand is the placed feature itself).
    let body = if cut_hemisphere {
        "cut(ball, move(box(20mm, 20mm, 10mm), 0mm, -10mm, j.receiver_bottom - 6mm))"
    } else {
        "ball"
    };
    format!(
        "fn main() {{
            process fdm;
            let j = ball_joint(10mm, 0deg, 360deg, snap, pla);
            let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
            let post = move(box(1mm, 1mm, j.receiver_bottom + j.mover_top + 2mm), 20mm, 10mm, 4mm);
            let cup = fuse(move(box(30mm, 30mm, 4mm), -5mm, -15mm, 0mm), sock, post);
            cup.material = pla;
            let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
            let flag = move(box(18mm, 1mm, 1mm), 10mm, -0.5mm, 4mm + j.receiver_bottom + j.mover_top);
            let hanger = fuse({body}, flag);
            hanger.material = pla;
            joint(sock, ball);
            emit assembly(cup, hanger);
        }}"
    )
}

#[test]
fn a_flag_that_jams_on_a_post_mid_twist_is_caught() {
    // Review 10 (probe): the free motion is CERTIFIED over the whole twist range (not a
    // few fixed angles) — the flag meets the post ~45° in: E0734.
    let d = design(&flag_and_post(false));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(
        row.kernel.intact.status,
        Status::Pass,
        "{:#?}",
        row.kernel.intact
    );
    assert_eq!(
        row.kernel.free_bodies.status,
        Status::Fail,
        "{:#?}",
        row.kernel.free_bodies
    );
    assert_eq!(row.kernel.free_bodies.code, "E0734");
    assert_eq!(row.status(), Status::Fail);
    // With the ball's lower hemisphere cut away too, the BOOLEAN difference (not a volume
    // comparison) shows the ball is not intact: E0736.
    let d = design(&flag_and_post(true));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.intact.code, "E0736", "{:#?}", row.kernel.intact);
    assert!(
        row.kernel.intact.detail.contains("ball"),
        "{}",
        row.kernel.intact.detail
    );
    assert_eq!(row.status(), Status::Fail);
}

/// A short open hanging-ball chain of `pairs` cups + `pairs` hangers (2·pairs − 1 joints).
fn chain(pairs: usize) -> String {
    format!(
        "fn cup(j: Joint) -> (Solid, Solid, Solid) {{
            let s0 = move(j.socket, 0mm, 0mm, 4mm + j.receiver_bottom);
            let s1 = move(j.socket, 20mm, 0mm, 4mm + j.receiver_bottom);
            return (fuse(move(box(20mm, 8mm, 4mm), 0mm, -4mm, 0mm), s0, s1), s0, s1);
        }}
        fn hanger(j: Joint) -> (Solid, Solid, Solid) {{
            let b0 = move(j.ball, 0mm, 0mm, 4mm + j.receiver_bottom);
            let b1 = move(j.ball, 20mm, 0mm, 4mm + j.receiver_bottom);
            return (fuse(move(box(20mm, 8mm, 3mm), 0mm, -4mm, 4mm + j.receiver_bottom + j.mover_top), b0, b1), b0, b1);
        }}
        fn body_of(t: (Solid, Solid, Solid)) -> Solid {{ let (b, x, y) = t; return b; }}
        fn main() {{
            process fdm;
            let j = ball_joint(10mm, 20deg, 30deg, keyed);
            let cups = [cup(j) for i in 0..{pairs}];
            let hangers = [hanger(j) for i in 0..{pairs}];
            for i in 0..{pairs} {{
                let (a, a0, a1) = cups[i];
                let (b, b0, b1) = hangers[i];
                joint(a1, b0);
            }}
            for i in 0..{last} {{
                let (a, a0, a1) = cups[i + 1];
                let (b, b0, b1) = hangers[i];
                joint(a0, b1);
            }}
            emit assembly(..concat([body_of(cups[i]) for i in 0..{pairs}], [body_of(hangers[i]) for i in 0..{pairs}]));
        }}",
        last = pairs - 1
    )
}

#[test]
fn the_joint_memo_gives_the_same_verdicts_as_proving_every_joint() {
    // Identical links: the 3 joints of a 4-link chain fall into 2 geometric configurations
    // (cup→hanger, hanger→cup). Memo on or off, every verdict is identical.
    let d = design(&chain(2));
    assert_eq!(
        d.connectors
            .iter()
            .filter(|c| c.kind.joint().is_some())
            .count(),
        3
    );
    let mut backend = OcctBackend::new();
    let on = datum_core::joint::report_with(
        &d,
        &mut backend,
        datum_core::joint::KernelOptions { memo: true },
    );
    let mut backend = OcctBackend::new();
    let off = datum_core::joint::report_with(
        &d,
        &mut backend,
        datum_core::joint::KernelOptions { memo: false },
    );
    assert_eq!(on.rows.len(), 3);
    for (a, b) in on.rows.iter().zip(&off.rows) {
        assert_eq!(a.kernel, b.kernel, "memo changed a verdict");
        assert_eq!(a.analytic, b.analytic);
    }
    assert_eq!(on.render_table(), off.render_table());
    // Distinct geometry is never shared: the canonical ids of a cup and a hanger differ,
    // while every cup (resp. hanger) shares one.
    let canon = datum_core::joint::Canon::new(&d);
    let graph = datum_core::assembly::build_graph(&d);
    let ids: Vec<usize> = graph
        .parts
        .iter()
        .map(|p| canon.id(p.shape).unwrap())
        .collect();
    assert_eq!(ids[0], ids[1], "two cups");
    assert_eq!(ids[2], ids[3], "two hangers");
    assert_ne!(ids[0], ids[2]);
}

/// The hanging-ball chain link with the joint centre at `z` and the hanger's plate at
/// `plate` above it (`extra` fused into the cup) — the re-review's attachment probes.
fn link_at(z: &str, plate: &str, cup_extra: &str) -> String {
    format!(
        "fn main() {{
            process fdm;
            let j = ball_joint(10mm, 20deg, 360deg, snap, pla);
            let c = {z};
            let sock = move(j.socket, 10mm, 0mm, c);
            let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock{cup_extra});
            cup.material = pla;
            let ball = move(j.ball, 10mm, 0mm, c);
            let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, c + {plate}), ball);
            hanger.material = pla;
            joint(sock, ball);
            emit assembly(cup, hanger);
        }}"
    )
}

#[test]
fn a_socket_floating_above_its_plate_is_not_attached_e0740() {
    // Re-review probe `floatsock`: the socket sits 1 mm above the cup's plate. Every other
    // proof passes — the feature PAIR is retained — but printed, the socket and the
    // hanger come off the cup with zero force: E0740, never "UNCONDITIONAL".
    let d = design(&link_at("5mm + j.receiver_bottom", "j.mover_top", ""));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.intact.status, Status::Pass, "{:#?}", row.kernel);
    assert_eq!(
        row.kernel.attached.status,
        Status::Fail,
        "{:#?}",
        row.kernel
    );
    assert_eq!(row.kernel.attached.code, "E0740");
    assert!(
        row.kernel.attached.detail.contains("the socket's part")
            && row.kernel.attached.detail.contains("2 separate pieces"),
        "{}",
        row.kernel.attached.detail
    );
    assert_eq!(row.status(), Status::Fail);
    assert!(row.detached());
    let table = r.render_table();
    assert!(!table.contains("UNCONDITIONAL"), "{table}");
    assert!(table.contains("not attached to its part"), "{table}");
    // The diagnostic names the joint and its parts.
    assert!(r
        .kernel_diagnostics()
        .iter()
        .any(|x| x.code.as_deref() == Some("E0740") && x.message.contains("`cup` ⟵ `hanger`")));
}

#[test]
fn a_hanger_plate_floating_above_the_neck_is_not_attached_e0740() {
    // Re-review probe `floatball`: the hanger's plate 1 mm above the neck top.
    let d = design(&link_at("4mm + j.receiver_bottom", "j.mover_top + 1mm", ""));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.attached.code, "E0740", "{:#?}", row.kernel);
    assert!(
        row.kernel.attached.detail.contains("the ball's part"),
        "{}",
        row.kernel.attached.detail
    );
    assert_eq!(row.status(), Status::Fail);
}

#[test]
fn a_hairline_stem_is_not_an_attachment_e0741() {
    // One piece, but the floating socket hangs on a 0.5 × 0.5 mm stem: 0.25 mm² of
    // contact against the 3.24 mm² print floor (two 0.9 mm shells each way).
    let stem = ", move(box(0.5mm, 0.5mm, 1.2mm), 9.75mm, -0.25mm, 3.9mm)";
    let d = design(&link_at("5mm + j.receiver_bottom", "j.mover_top", stem));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.attached.code, "E0741", "{:#?}", row.kernel);
    assert!(
        row.kernel.attached.detail.contains("0.25mm²")
            && row.kernel.attached.detail.contains("3.24mm²"),
        "{}",
        row.kernel.attached.detail
    );
    assert_eq!(row.status(), Status::Fail);
    // The intact original is fused over the socket's whole base.
    let d = design(&link_at("4mm + j.receiver_bottom", "j.mover_top", ""));
    let r = report(&d);
    assert_eq!(
        r.rows[0].kernel.attached.status,
        Status::Pass,
        "{:#?}",
        r.rows[0].kernel
    );
}

#[test]
fn a_layer_thick_slice_is_caught_at_any_scale() {
    // Re-review: the old allowance (1e-4 × the feature's volume) grew with d³ — a
    // 0.2 mm (one layer) slice 1 mm deep into a Ø60 mm keyed socket's wall (0.2 mm³)
    // passed as "intact". The allowance is now a quarter of one extrusion voxel.
    let src = |cut: bool| {
        format!(
            "fn main() {{
                process fdm;
                let j = ball_joint(60mm, 20deg, 30deg, keyed);
                let c = 4mm + j.receiver_bottom;
                let sock = move(j.socket, 0mm, 0mm, c);
                let body = fuse(move(box(j.receiver_width + 4mm, j.receiver_width + 4mm, 4mm), -j.receiver_width / 2.0 - 2mm, -j.receiver_width / 2.0 - 2mm, 0mm), sock);
                let cup = {};
                let ball = move(j.ball, 0mm, 0mm, c);
                let hanger = fuse(move(box(j.receiver_width + 4mm, j.receiver_width + 4mm, 3mm), -j.receiver_width / 2.0 - 2mm, -j.receiver_width / 2.0 - 2mm, c + j.mover_top), ball);
                joint(sock, ball);
                emit assembly(cup, hanger);
            }}",
            if cut {
                "cut(body, move(box(2mm, 1mm, 0.2mm), j.receiver_width / 2.0 - 1mm, -0.5mm, c - 1mm))"
            } else {
                "body"
            }
        )
    };
    let d = design(&src(true));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.intact.code, "E0736", "{:#?}", row.kernel.intact);
    assert!(
        row.kernel.intact.detail.contains("0.2mm³"),
        "{}",
        row.kernel.intact.detail
    );
    // Uncut, the same Ø60 mm joint is intact (the boolean round-off stays far below).
    let d = design(&src(false));
    let r = report(&d);
    assert_eq!(
        r.rows[0].kernel.intact.status,
        Status::Pass,
        "{:#?}",
        r.rows[0].kernel.intact
    );
    assert_eq!(
        r.rows[0].kernel.attached.status,
        Status::Pass,
        "{:#?}",
        r.rows[0].kernel.attached
    );
}

/// The re-review's free-motion probes: the chain link sized like the reviewed one
/// (`max_insert` 62.5 N keeps 50 N of sizing head-room — the dims the review measured),
/// a hanger plate over the socket at the builder's designed clearance, and `extra`
/// fused into the hanger / `post` into a wide cup plate.
fn free_motion_probe(extra: &str, post: &str) -> String {
    format!(
        "fn main() {{
            process fdm;
            let j = ball_joint(10mm, 20deg, 360deg, snap, pla, 0.5N, 62.5N);
            let c = 4mm + j.receiver_bottom;
            let sock = move(j.socket, 10mm, 0mm, c);
            let cup = fuse(move(box(60mm, 30mm, 4mm), 0mm, -15mm, 0mm), sock{post});
            cup.material = pla;
            let ball = move(j.ball, 10mm, 0mm, c);
            let hanger = fuse(move(box(22mm, 12mm, 3mm), -1mm, -6mm, c + j.mover_top), ball{extra});
            hanger.material = pla;
            joint(sock, ball);
            emit assembly(cup, hanger);
        }}"
    )
}

#[test]
fn the_designed_plate_clearance_no_longer_makes_free_motion_indeterminate() {
    // Re-review: a small post hanging 1.5 mm below the hanger plate just outside the
    // socket put the plate's part over the rim into a piece no envelope could clear, and
    // the certified sampling ran out of poses on the builder's own designed clearance
    // (closest approach 0.77 mm) — INDETERMINATE (exit 3) for a clear layout. The mover's
    // material above the receiver's analytic clear height now meets only the receiver's
    // rest: PASS.
    let extra = ", move(box(1mm, 1mm, 3.5mm), 19.5mm, -0.5mm, c + j.mover_top - 1.5mm)";
    let d = design(&free_motion_probe(extra, ""));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(
        row.kernel.free_bodies.status,
        Status::Pass,
        "{:#?}",
        row.kernel.free_bodies
    );
    assert_eq!(row.status(), Status::Pass, "{}", r.render_table());
    // The clear height is the builder's: 2 × running clearance below its attach plane.
    let spec = &d.joints[0];
    let gap = spec.dims.mover_top - datum_core::joint::receiver_clear_height(spec);
    assert!(
        (gap - 2.0 * spec.sizing.running_clearance.value).abs() < 1e-9,
        "{gap}"
    );
}

#[test]
fn a_far_flag_that_hits_a_post_mid_twist_is_found_not_indeterminate() {
    // Re-review: a 30 mm flag on the hanger sweeps into a post on the cup ~25° into the
    // twist. The depth-first certification spent its 400 poses elsewhere and reported
    // INDETERMINATE; the per-piece best-first search reaches the collision: E0734.
    let flag = ", move(box(30mm, 2mm, 2mm), 10mm, -1mm, c + j.mover_top + 1mm)";
    let post = ", move(box(3mm, 3mm, c + j.mover_top + 6mm), 36mm, 10mm, 0mm)";
    let d = design(&free_motion_probe(flag, post));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(
        row.kernel.free_bodies.status,
        Status::Fail,
        "{:#?}",
        row.kernel.free_bodies
    );
    assert_eq!(row.kernel.free_bodies.code, "E0734");
    // The clear control (the post moved out of the flag's reach) passes.
    let post = ", move(box(3mm, 3mm, c + j.mover_top + 6mm), 41mm, 10mm, 0mm)";
    let d = design(&free_motion_probe(flag, post));
    let r = report(&d);
    assert_eq!(
        r.rows[0].kernel.free_bodies.status,
        Status::Pass,
        "{:#?}",
        r.rows[0].kernel.free_bodies
    );
}

/// A free-motion probe whose obstacle is a FLOATING pellet of the cup (`post`): a piece
/// lying wholly INSIDE a swept envelope, touching none of its faces, so the envelope's
/// boundary DISTANCE to the cup is positive although the pellet is in it. The envelopes
/// clear a piece only by the kernel SEPARATION (0 when one solid holds the other).
#[test]
fn a_pellet_wholly_inside_the_swept_envelope_is_never_cleared_by_it() {
    // (1) Beside the NECK, just above the socket's lip: the neck tilting 20° toward it
    // sweeps through it. It lies inside the feature's coarse swept region (its reach ball
    // above `z = −R`), which used to clear it: not cleared now — the feature's pieces go
    // to the certified poses, which find the overlap.
    // (The socket's lip top is 3.7 mm below `mover_top` here, the neck Ø4.2 mm.)
    let pellet = ", move(box(1mm, 1mm, 0.8mm), 12.5mm, -0.5mm, c + j.mover_top - 3mm)";
    let d = design(&free_motion_probe("", pellet));
    let r = report(&d);
    let fb = &r.rows[0].kernel.free_bodies;
    assert_ne!(fb.status, Status::Pass, "{fb:#?}");
    assert_eq!(fb.code, "E0734", "{fb:#?}");
    // (2) In the far FLAG's path (the flag sweeps the full twist), inside one radial
    // shell of the flag's swept envelope: E0734, as for a post standing on the plate.
    let flag = ", move(box(30mm, 2mm, 2mm), 10mm, -1mm, c + j.mover_top + 1mm)";
    let pellet = ", move(box(1mm, 1mm, 1mm), 9.5mm, 17.5mm, c + j.mover_top + 1.5mm)";
    let d = design(&free_motion_probe(flag, pellet));
    let r = report(&d);
    let fb = &r.rows[0].kernel.free_bodies;
    assert_ne!(fb.status, Status::Pass, "{fb:#?}");
    assert_eq!(fb.code, "E0734", "{fb:#?}");
}

#[test]
fn a_pellet_inside_the_features_reach_but_off_its_path_is_proven_clear() {
    // Beside the socket's wall, level with the joint centre: within the feature's reach
    // (its coarse swept region holds it), but the ball stays in its own sphere and the
    // neck never comes down to it. The finer check — the feature in pieces, each through
    // its own swept envelopes — proves it clear: PASS, by a sound argument.
    let pellet = ", move(box(0.5mm, 1mm, 1mm), 20mm, -0.5mm, c - 1mm)";
    let d = design(&free_motion_probe("", pellet));
    let r = report(&d);
    let fb = &r.rows[0].kernel.free_bodies;
    assert_eq!(fb.status, Status::Pass, "{fb:#?}");
}
