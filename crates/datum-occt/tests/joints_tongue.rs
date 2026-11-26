//! W5d TONGUE SNAPS against the REAL OCCT kernel: a `tongue_joint` built (a link plate with
//! the seat, a paddle on the tongue), every kernel proof run (integrity, the keep-out, the
//! attachment, the cross-check, the free motion over the fit play) and the insertion order.

use datum_core::assembly::{build_graph, loose_parts, solve};
use datum_core::discharge::Status;
use datum_core::geom::GeometryBackend;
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

/// The conveyor's paddle on an A link in miniature: a 5 mm plate (its underside at z = 0)
/// carrying the seat, the slot cut through it, and a paddle — a stem, a pusher — on the
/// tongue, printed lying flat. `link_expr` builds the link from `plate`, `seat`, `j`.
fn paddle(link_expr: &str) -> String {
    format!(
        "fn main() {{
            process fdm;
            let j = tongue_joint(5mm, 5mm, snap_locked, pla, 26N, 50N);
            let plate = move(box(40mm, 14mm, 5mm), -20mm, -7mm, 0mm);
            let seat = j.seat;
            let link = {link_expr};
            link.material = pla;
            let t = j.tongue;
            let stem = move(box(5mm, 3mm, 4mm), -2.5mm, -1.5mm, -4mm);
            let pusher = move(box(5mm, 20mm, 16mm), -2.5mm, -10mm, -20mm);
            let paddle = fuse(pusher, stem, t);
            paddle.material = pla;
            paddle.print_up = (1, 0, 0);
            joint(seat, t);
            emit assembly(link, paddle);
        }}"
    )
}

fn report(d: &datum_core::ir::Design) -> datum_core::joint::JointReport {
    let mut backend = OcctBackend::new();
    datum_core::joint::report(d, &mut backend)
}

#[test]
fn the_paddle_tongue_is_proven_by_the_kernel_and_snaps_in_after_its_link() {
    let d = design(&paddle("fuse(cut(plate, j.slot), seat)"));
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    assert!(!loose_parts(&d, &graph, &solved).has_loose());
    let r = report(&d);
    let table = r.render_table();
    eprintln!("{table}");
    let row = &r.rows[0];
    assert_eq!(row.analytic.status(), Status::Pass, "{:#?}", row.analytic);
    for l in [
        &row.kernel.intact,
        &row.kernel.attached,
        &row.kernel.cross_check,
        &row.kernel.free_bodies,
    ] {
        assert_eq!(l.status, Status::Pass, "{table}\n{:#?}", row.kernel);
    }
    assert!(table.contains("LOCKED by its own geometry"), "{table}");
    let mut backend = OcctBackend::new();
    let o = solve_order(&d, &graph, &solved, &mut backend);
    assert_eq!(o.outcome, OrderOutcome::Ordered, "{}", o.detail);
    let pos = |m: usize| o.order.iter().position(|&x| x == m).expect("ordered");
    assert!(pos(0) < pos(1), "{:?}", o.order);
}

#[test]
fn a_plate_left_in_the_tongues_passage_is_e0739() {
    // The slot not cut from the plate: the plate fills the tongue's passage.
    let d = design(&paddle("fuse(plate, seat)"));
    let r = report(&d);
    let row = &r.rows[0];
    assert_eq!(row.kernel.intact.status, Status::Fail, "{:#?}", row.kernel);
    assert_eq!(row.kernel.intact.code, "E0739", "{:#?}", row.kernel.intact);
}

#[test]
fn the_seated_hooks_hold_the_hole_and_the_ceilings_stop_the_tongue() {
    // The probe: the built parts, seated, touch nowhere; pulled down by the axial play the
    // tongue lands on the hooks, and pushed up by it on the ceilings — never further.
    let d = design(&paddle("fuse(cut(plate, j.slot), seat)"));
    let td = d.joints[0].tongue().expect("tongue").dims;
    let graph = build_graph(&d);
    let mut backend = OcctBackend::new();
    let (_, placements) =
        datum_core::geom::lower_with_placements(&d, &mut backend).expect("lowered");
    let h: Vec<_> = (0..2)
        .map(|m| datum_core::geom::placement_of(&placements, graph.parts[m].shape).expect("placed"))
        .collect();
    let (link, paddle) = (h[0], h[1]);
    let at = |backend: &mut OcctBackend, dz: f64| {
        let m = backend.translate(paddle, 0.0, 0.0, dz).expect("move");
        backend.common_volume(m, link).expect("common")
    };
    assert!(at(&mut backend, 0.0) < 1e-6, "the seated parts overlap");
    // Pulled out (down) past the nominal seat: the hole's top meets the hooks.
    assert!(
        at(&mut backend, -(td.up_play + 0.5)) > 1e-3,
        "nothing holds the tongue"
    );
    // Pushed up past the ceilings' nominal gap: the tongue's top meets them.
    assert!(
        at(&mut backend, td.up_play + 0.5) > 1e-3,
        "nothing stops the tongue"
    );
}

/// The tongue snap's rounds are EXACT quarter cylinders, not 4-segment polylines: the
/// hole's two top corners in the tongue and each arm's outer root in the seat are ONE
/// cylindrical face of the analytic area, and the tongue holds exactly its plate less the
/// rounded hole.
#[test]
fn the_tongue_snaps_rounds_are_exact_cylinders_of_the_analytic_size() {
    use datum_core::geom::lower_shape_to;
    use datum_occt::SurfaceType;
    use std::f64::consts::PI;
    let d = design(
        "fn main() { process fdm; let j = tongue_joint(5mm, 5mm, snap_locked, pla, 26N, 50N); \
         emit union(j.seat, j.tongue); }",
    );
    let spec = &d.joints[0];
    let td = spec.tongue().expect("tongue").dims;
    let mut b = OcctBackend::new();
    let (seat, _) = lower_shape_to(&d, &mut b, spec.receiver).expect("seat lowers");
    let (tongue, _) = lower_shape_to(&d, &mut b, spec.mover).expect("tongue lowers");
    let close = |got: f64, want: f64, what: &str| {
        assert!(
            (got - want).abs() <= 1e-6 * want,
            "{what}: got {got}, want {want}"
        );
    };
    // The faces of `h` wholly inside the box `[x] × [y] × [z]`: (kind, area) each.
    let faces_in = |b: &mut OcctBackend, h, x: (f64, f64), y: (f64, f64), z: (f64, f64)| {
        let kinds = b.face_surface_types(h).expect("kinds");
        let bx = b.box3(x.1 - x.0, y.1 - y.0, z.1 - z.0).expect("box");
        let region = b.translate(bx, x.0, y.0, z.0).expect("region");
        b.faces_in_region(h, region)
            .expect("faces")
            .into_iter()
            .map(|f| (kinds[f.index], f.area))
            .collect::<Vec<_>>()
    };
    let g = 0.01;
    // The joint frame is the builder's turned half a turn about x: height u is z = −u.
    // Each arm's outer root (the +x arm; the −x one is its half-turn copy), centred
    // (arm_out + r, plate + r).
    let (xo, r) = (td.arm_out(), td.root_r);
    for side in [1.0, -1.0] {
        let x = if side > 0.0 {
            (xo - g, xo + r + g)
        } else {
            (-xo - r - g, -xo + g)
        };
        let root = faces_in(
            &mut b,
            seat,
            x,
            (-td.arm_w / 2.0 - g, td.arm_w / 2.0 + g),
            (-td.plate - r - g, -td.plate + g),
        );
        assert_eq!(root.len(), 1, "{root:?}");
        assert_eq!(root[0].0, SurfaceType::Cylinder, "{root:?}");
        close(root[0].1, PI / 2.0 * r * td.arm_w, "arm root area");
    }
    // The hole's top corners, centred (±(hole_w/2 − hole_r), hole_hi − hole_r).
    let (hw2, hr) = (td.hole_w / 2.0, td.hole_r);
    for y in [(hw2 - hr - g, hw2 + g), (-hw2 - g, -hw2 + hr + g)] {
        let corner = faces_in(
            &mut b,
            tongue,
            (-td.t / 2.0 - g, td.t / 2.0 + g),
            y,
            (-td.hole_hi - g, -(td.hole_hi - hr) + g),
        );
        assert_eq!(corner.len(), 1, "{corner:?}");
        assert_eq!(corner[0].0, SurfaceType::Cylinder, "{corner:?}");
        close(corner[0].1, PI / 2.0 * hr * td.t, "hole corner area");
    }
    // The tongue: its plate less the hole (each top corner short of its square by
    // (1 − π/4)·r²).
    let hole = td.hole_w * (td.hole_hi - td.hole_lo) - 2.0 * (1.0 - PI / 4.0) * hr * hr;
    close(
        b.volume(tongue).expect("volume"),
        td.t * (td.width * td.tongue_top - hole),
        "tongue volume",
    );
}
