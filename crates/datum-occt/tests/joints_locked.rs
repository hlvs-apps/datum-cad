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
    // A boss fused round the socket base, inside the ring the collar slides in (but below
    // the fingers' own flex room): the collar can be neither parked nor locked.
    let boss = ", move(cut(cylinder(26mm, 3.5mm, datum_z()), move(cylinder(23.6mm, 5.5mm, \
                datum_z()), 0mm, 0mm, -1mm)), 0mm, 0mm, 4mm)";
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

// Value: protects=a hanger that hits the part of its lock collar when it tilts is E0734; fails_when=the collar part's mesh declares the hanger's sweep clear of it, or only the collar's feature is looked at and not its whole part; why_new=the mesh of a collar's part can now prove the way free without the kernel; seam=none; no_claim=how close to the collar's part a hanger may pass
#[test]
fn a_hanger_that_tilts_into_the_collars_part_is_e0734() {
    // A post on the collar ends 0.5 mm below the hanger's plate, 11 mm beside the axis.
    let collar = "let lk = move(j.lock, 0mm, 0mm, 4mm + j.receiver_bottom);";
    let src = locked(BALL, "joint(sock, ball, collar);", "", "");
    assert!(src.contains(collar));
    let src = src.replace(
        collar,
        "let collar = move(j.lock, 0mm, 0mm, 4mm + j.receiver_bottom);
            let post = move(box(6mm, 4mm, j.mover_top - 0.5mm), 11mm, -2mm, 4mm + j.receiver_bottom);
            let lk = fuse(collar, post);",
    );
    let free = &report(&design(&src)).rows[0].kernel.free_bodies;
    assert_eq!(
        (free.status, free.code),
        (Status::Fail, "E0734"),
        "{free:#?}"
    );
    assert!(
        free.detail.contains("against the lock collar's part"),
        "{free:#?}"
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

/// The placed handles of the design's members `names` (in that order), by part name.
fn placed(
    d: &datum_core::ir::Design,
    backend: &mut OcctBackend,
    n: usize,
) -> Vec<datum_core::geom::Handle> {
    let graph = build_graph(d);
    let (_, placements) = datum_core::geom::lower_with_placements(d, backend).expect("lowered");
    (0..n)
        .map(|m| datum_core::geom::placement_of(&placements, graph.parts[m].shape).expect("placed"))
        .collect()
}

/// `h` tilted by `tilt` about the horizontal axis at azimuth `az` through `(0, 0, zc)`.
fn tilted(
    backend: &mut OcctBackend,
    h: datum_core::geom::Handle,
    zc: f64,
    az: f64,
    tilt: f64,
) -> datum_core::geom::Handle {
    use datum_core::geom::GeometryBackend;
    let h = backend.translate(h, 0.0, 0.0, -zc).expect("translate");
    let h = backend
        .rotate(h, az.cos(), az.sin(), 0.0, tilt)
        .expect("rotate");
    backend.translate(h, 0.0, 0.0, zc).expect("translate")
}

#[test]
fn the_hanger_clears_the_collar_up_to_the_necks_stop_and_the_paddle_over_its_play() {
    use datum_core::geom::GeometryBackend;
    // Review W5c-1, the probe itself: the hanger tilted about the ball centre met the
    // collar at 24.5° (0.025 mm³) and 25.5° (0.27 mm³), before the neck met the rim at
    // 25.6°. Now the hanger clears it at every azimuth up to the neck's stop.
    let d = design(&locked(BALL, "joint(sock, ball, lk);", "", ""));
    let spec = &d.joints[0];
    let zc = 4.0 + spec.dims.receiver_bottom;
    let mut backend = OcctBackend::new();
    let h = placed(&d, &mut backend, 3);
    let (hanger, lk) = (h[1], h[2]);
    for deg in [20.0f64, 23.5, 24.5, 25.5] {
        for k in 0..8 {
            let az = k as f64 * std::f64::consts::FRAC_PI_4;
            let t = tilted(&mut backend, hanger, zc, az, deg.to_radians());
            let v = backend.common_volume(t, lk).expect("common");
            let gap = backend.distance(t, lk).expect("distance");
            assert!(
                v < 1e-6 && gap > 0.05,
                "hanger at {deg}° (azimuth {k}×45°): {v} mm³ common, {gap} mm apart"
            );
        }
    }
    // Review W5c-4: the peg's paddle over its fit play (the probe: 0.067 mm at 3°, 3.2 mm³
    // at 8°) — and the fins block a twist beyond the stated play.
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
    let spec = &d.joints[0];
    let zc = 4.0 + spec.dims.receiver_bottom;
    let play = spec.lock().expect("lock").dims.play;
    let h = placed(&d, &mut backend, 3);
    let (link, paddle, lk) = (h[0], h[1], h[2]);
    for tilt in [3f64.to_radians(), play[0]] {
        for k in 0..8 {
            let az = k as f64 * std::f64::consts::FRAC_PI_4;
            let t = tilted(&mut backend, paddle, zc, az, tilt);
            let v = backend.common_volume(t, lk).expect("common");
            assert!(
                v < 1e-6,
                "paddle at {}° (azimuth {k}×45°): {v} mm³ into the collar",
                tilt.to_degrees()
            );
        }
    }
    let twisted = backend
        .rotate(paddle, 0.0, 0.0, 1.0, play[1] + 1f64.to_radians())
        .expect("twist");
    let v = backend.common_volume(twisted, link).expect("common");
    assert!(
        v > 1e-3,
        "the fins do not block a twist past the stated ±{}° play ({v} mm³)",
        play[1].to_degrees()
    );
}

#[test]
fn the_collar_is_the_same_part_either_way_up() {
    use datum_core::geom::GeometryBackend;
    // Review W5c-5, the probe: a FLIPPED collar clicked in but covered only z 0–4 mm, below
    // the hook edge. The collar is now mirror-symmetric about its mid-height: flipped, it is
    // the same solid (so every lock proof holds either way up).
    let d = design(&locked(BALL, "joint(sock, ball, lk);", "", ""));
    let ld = d.joints[0].lock().expect("lock").dims;
    let mut backend = OcctBackend::new();
    let lk = placed(&d, &mut backend, 3)[2];
    let mid = 4.0 + d.joints[0].dims.receiver_bottom + (ld.z_collar_bottom + ld.z_collar[2]) / 2.0;
    let m = backend.translate(lk, 0.0, 0.0, -mid).expect("translate");
    let m = backend.mirror(m, 0.0, 0.0, 1.0).expect("mirror");
    let flipped = backend.translate(m, 0.0, 0.0, mid).expect("translate");
    let v = backend.volume(lk).expect("volume");
    let common = backend.common_volume(lk, flipped).expect("common");
    assert!(
        v > 100.0 && (v - common) < 1e-4 * v,
        "{v} vs {common} in common"
    );
}

#[test]
fn a_filleted_neck_root_is_certified_free_against_the_collar() {
    // B17: the conveyor's ball link has a fillet at its neck root (its strength); at Ø18 the
    // free motion against the lock collar came out INDETERMINATE ("could not be certified
    // within 400 poses", closest 4.55 mm): the body near the neck was bounded by its full
    // reach over three pose angles. The collar's tube hull (two angles) and the twist bound
    // by the distance from the neck's axis certify it.
    let src = "fn main() {
            process fdm;
            let j = ball_joint(18mm, 25deg, 75deg, snap_locked, pla, 20N, 65N);
            let sock = move(j.socket, 0mm, 0mm, 0mm);
            let cup = fuse(move(cylinder(16mm, 5mm, datum_z()), 0mm, 0mm, 0mm - j.receiver_bottom - 5mm), sock);
            cup.material = pla;
            let ball = move(j.ball, 0mm, 0mm, 0mm);
            let bar = move(box(40mm, 18mm, 7mm), -20mm, -9mm, j.mover_top);
            let raw = fuse(bar, ball);
            let ring = move(cylinder(17mm, 1mm, datum_z()), 0mm, 0mm, j.mover_top - 0.5mm);
            let hanger = fillet_in(raw, 4mm, ring);
            hanger.material = pla;
            let lk = move(j.lock, 0mm, 0mm, 0mm);
            lk.material = pla;
            joint(sock, ball, lk);
            emit assembly(cup, hanger, lk);
        }";
    let d = design(src);
    let r = report(&d);
    let table = r.render_table();
    eprintln!("{table}");
    let row = &r.rows[0];
    assert_eq!(row.kernel.free_bodies.status, Status::Pass, "{table}");
    assert_eq!(row.status(), Status::Pass, "{table}");
}

/// A ring `[r0, r1] × [z0, z1]` about `+Z` (a region / probe solid).
fn ring(b: &mut OcctBackend, r: (f64, f64), z: (f64, f64)) -> datum_core::geom::Handle {
    use datum_core::geom::{GeometryBackend, ProfileAxis};
    let f = b
        .profile(&[(r.0, z.0), (r.1, z.0), (r.1, z.1), (r.0, z.1)])
        .expect("ring section");
    b.revolve_profile(f, ProfileAxis::Y, std::f64::consts::TAU)
        .expect("ring")
}

/// The locked socket's rounds are EXACT (the socket link's FEM met a +13% coarse-to-fine
/// growth on the foot: a 64-gon torus left 0.14 mm cone bands, badly shaped tets at the
/// coarse mesh). The foot and the flange fillet are each ONE toroidal face of the Pappus
/// area of a quarter circle, every hook finger's root round one toroidal sector, and the
/// flange + foot ring holds exactly the analytic volume of its outline.
#[test]
fn the_locked_sockets_rounds_are_exact_toroidal_faces_of_the_analytic_size() {
    use datum_core::geom::{lower_shape_to, GeometryBackend};
    use datum_occt::SurfaceType;
    use std::f64::consts::PI;
    let d = design(
        "fn main() { process fdm; let j = ball_joint(18mm, 25deg, 75deg, snap_locked, pla, \
         20N, 65N); emit j.socket; }",
    );
    let spec = &d.joints[0];
    let (dm, ld) = (spec.dims, spec.lock().expect("locked").dims);
    let eps = 0.1 * datum_core::joint::shell(&spec.sizing);
    let mut b = OcctBackend::new();
    let (sock, _) = lower_shape_to(&d, &mut b, spec.receiver).expect("socket lowers");
    let kinds = b.face_surface_types(sock).expect("kinds");
    let z_bb = -dm.receiver_bottom;
    let r_o = dm.finger_ri + dm.finger_t;
    let r_flange = ld.r_outer - ld.foot;
    // The faces wholly inside a ring: (kind, area) each.
    let faces_in = |b: &mut OcctBackend, r: (f64, f64), z: (f64, f64)| {
        let region = ring(b, r, z);
        b.faces_in_region(sock, region)
            .expect("faces")
            .into_iter()
            .map(|f| (kinds[f.index], f.area))
            .collect::<Vec<_>>()
    };
    // A concave quarter round of radius f centred `rc` off the axis, from the horizontal
    // face to the vertical one: 2π·f·(rc·π/2 − f).
    let quarter = |rc: f64, f: f64| 2.0 * PI * f * (rc * PI / 2.0 - f);
    let close = |got: f64, want: f64, what: &str| {
        assert!(
            (got - want).abs() <= 1e-6 * want,
            "{what}: got {got}, want {want}"
        );
    };
    // The foot: tangent to the plate (z_bb) and the base disc's side (r_flange).
    let foot = faces_in(
        &mut b,
        (r_flange - 0.02, ld.r_outer + 0.02),
        (z_bb - eps / 2.0, z_bb + ld.foot + 0.02),
    );
    assert_eq!(foot.len(), 1, "{foot:?}");
    assert_eq!(foot[0].0, SurfaceType::Torus, "{foot:?}");
    close(foot[0].1, quarter(ld.r_outer, ld.foot), "foot area");
    // The flange's corner with the core.
    let f = ld.fillet;
    let fillet = faces_in(
        &mut b,
        (r_o - 0.02, r_o + f + 0.02),
        (ld.z_flange - 0.02, ld.z_flange + f + 0.02),
    );
    assert_eq!(fillet.len(), 1, "{fillet:?}");
    assert_eq!(fillet[0].0, SurfaceType::Torus, "{fillet:?}");
    close(fillet[0].1, quarter(r_o + f, f), "flange fillet area");
    // Each hook finger's inner root round: a toroidal sector (2·half of a turn) from the
    // finger's face (r_i) round to the floor, centred (r_i − rf, root + rf).
    let (r_i, rf, root) = (dm.finger_ri, ld.root_radius, dm.finger_root);
    let roots = faces_in(
        &mut b,
        (r_i - rf - 0.02, r_i + 0.02),
        (root - 0.02, root + rf + 0.02),
    );
    let tori: Vec<f64> = roots
        .iter()
        .filter(|(k, _)| *k == SurfaceType::Torus)
        .map(|&(_, a)| a)
        .collect();
    assert!(
        roots.iter().all(|(k, _)| *k != SurfaceType::Cone),
        "a faceted root round: {roots:?}"
    );
    assert_eq!(tori.len(), ld.hook_fingers as usize, "{roots:?}");
    let sector = 2.0 * dm.finger_half_angle * rf * ((r_i - rf) * PI / 2.0 + rf);
    for a in tori {
        close(a, sector, "finger root round area");
    }
    // The flange + foot ring (outside the core's fillet, below the finger roots): its
    // outline's volume by Pappus — the flange, the foot's `eps` step into the plate and
    // the foot (its square less the quarter disc, ∫r dA = rc·πf²/4 − f³/3).
    let ra = r_o + f + 0.1;
    let probe = ring(
        &mut b,
        (ra, ld.r_outer + 1.0),
        (z_bb - 1.0, (ld.z_flange + root) / 2.0),
    );
    let v = b.common_volume(sock, probe).expect("common");
    let (ro, ft) = (ld.r_outer, ld.foot);
    let moment = (r_flange * r_flange - ra * ra) / 2.0 * (ld.z_flange - z_bb)
        + (ro * ro - (r_flange - eps).powi(2)) / 2.0 * eps
        + (ro * ro - r_flange * r_flange) / 2.0 * ft
        - (ro * PI * ft * ft / 4.0 - ft.powi(3) / 3.0);
    close(v, 2.0 * PI * moment, "flange + foot volume");
}
