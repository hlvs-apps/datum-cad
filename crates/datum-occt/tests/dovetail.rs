//! DOVETAILS against the REAL OCCT kernel: `examples/dovetail_split_block.datum` — a block
//! split in two, joined by two dovetails and one M3 screw — is fully constrained, assembles
//! as "slide the tails in, then screw", and every dovetail proof passes on the built halves;
//! each way of getting it wrong fails with its own code.

use datum_core::assembly::{build_graph, loose_parts, solve, LooseReason};
use datum_core::discharge::Status;
use datum_core::insertion::{solve_order, OrderOutcome};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

const SPLIT: &str = include_str!("../../../examples/dovetail_split_block.datum");

fn design(src: &str) -> datum_core::ir::Design {
    let r = compile(src);
    assert!(r.accepted(), "front end rejected:\n{:?}", r.diagnostics);
    r.design.expect("design")
}

/// The codes `datum check` reports (errors and warnings).
fn check_codes(src: &str) -> Vec<String> {
    compile(src)
        .diagnostics
        .iter()
        .filter_map(|d| d.code.clone())
        .collect()
}

/// The fixture with `from` replaced by `to` (exactly once).
fn variant(from: &str, to: &str) -> String {
    assert_eq!(SPLIT.matches(from).count(), 1, "{from}");
    SPLIT.replace(from, to)
}

fn report(d: &datum_core::ir::Design) -> datum_core::dovetail::DovetailReport {
    let graph = build_graph(d);
    let solved = solve(d, &graph);
    let mut backend = OcctBackend::new();
    datum_core::dovetail::report(d, &graph, &solved, &mut backend)
}

#[test]
fn two_dovetails_and_a_screw_join_the_halves_rigidly() {
    let d = design(SPLIT);
    assert!(check_codes(SPLIT).is_empty(), "{:?}", check_codes(SPLIT));
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    // Zero DOF: the dovetails hold five, the screw the slide back out.
    let loose = loose_parts(&d, &graph, &solved);
    assert!(loose.loose.is_empty(), "{loose:?}");

    // Every proof, analytic and measured, on both tails.
    let r = report(&d);
    let table = r.render_table();
    eprintln!("{table}");
    assert_eq!(r.rows.len(), 2, "{table}");
    assert_eq!(r.status(), Status::Pass, "{table}");
    for row in &r.rows {
        let n = &row.analytic.numbers;
        assert!(n.undercut >= n.margin, "{n:?}");
        assert!(
            n.gap_min >= datum_core::dovetail::MIN_GAP_MM - 1e-9,
            "{n:?}"
        );
        assert!(n.capacity >= 1.25 * 80.0, "{n:?}");
        assert!(
            row.kernel.pulled.detail.contains("meets `socket_half`"),
            "{table}"
        );
    }

    // The order: the socket half, then the tail half slid DOWN onto the ledges, then bolted.
    let mut backend = OcctBackend::new();
    let o = solve_order(&d, &graph, &solved, &mut backend);
    assert_eq!(o.outcome, OrderOutcome::Ordered, "{}", o.detail);
    assert_eq!(o.order, vec![0, 1], "{:?}", o.order);
    let w = o.withdrawals[1].expect("withdrawal");
    assert!((w[2] - 1.0).abs() < 1e-9, "withdrawn along +Z: {w:?}");
    let m = datum_core::mounting::instructions(&d, &graph, &solved, &o).render();
    assert!(
        m.contains("Slide the 2 dovetail tails of `tail_half` into their sockets"),
        "{m}"
    );
    assert!(m.contains("moving down (−Z)"), "{m}");
    assert!(m.contains("Then bolt `tail_half` to `socket_half`"), "{m}");
}

#[test]
fn without_the_screw_the_tail_half_slides_back_out_e0366() {
    let src = variant(
        "    bolt(tail_half.screw_hole, socket_half.screw_hole, cap_screw(M3, 20));\n",
        "",
    );
    let d = design(&src);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let loose = loose_parts(&d, &graph, &solved);
    let lp = loose.loose.iter().find(|l| l.member == 1).expect("pending");
    assert_eq!(lp.reason, LooseReason::PendingRetention, "{lp:?}");
    assert!(
        lp.detail.as_deref().unwrap_or("").contains("dovetail"),
        "{lp:?}"
    );
    let mut backend = OcctBackend::new();
    let ret = datum_core::retention::prove_retention(&d, &graph, &solved, &loose, &mut backend);
    assert!(
        ret.results.iter().all(|r| r.status == Status::Fail),
        "{ret:?}"
    );
    let diags = datum_core::retention::retention_diagnostics(&d, &ret);
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0366")
            && d.message.contains("not held in its dovetail")),
        "{diags:?}"
    );
}

#[test]
fn a_too_loose_fit_and_a_too_thin_neck_fail_with_their_codes() {
    let loose = variant(
        "dovetail_joint(10mm, 9mm, 10mm, 14deg, 80N)",
        "dovetail_joint(10mm, 9mm, 10mm, 14deg, 80N, 0.6mm)",
    );
    assert!(
        check_codes(&loose).iter().any(|c| c == "E0796"),
        "{:?}",
        check_codes(&loose)
    );
    let jam = variant(
        "dovetail_joint(10mm, 9mm, 10mm, 14deg, 80N)",
        "dovetail_joint(10mm, 9mm, 10mm, 14deg, 80N, 0.1mm)",
    );
    assert!(
        check_codes(&jam).iter().any(|c| c == "E0796"),
        "{:?}",
        check_codes(&jam)
    );
    let thin = variant(
        "dovetail_joint(10mm, 9mm, 10mm, 14deg, 80N)",
        "dovetail_joint(4mm, 9mm, 10mm, 14deg, 700N)",
    );
    assert!(
        check_codes(&thin).iter().any(|c| c == "E0797"),
        "{:?}",
        check_codes(&thin)
    );
}

#[test]
fn material_left_in_a_socket_is_e0799() {
    // A plug fused back into the second socket after it was cut.
    let src = variant(
        "    socket_half.material = pla;\n",
        "    let socket_half = fuse(socket_half, move(box(4mm, 6mm, 8mm), 2mm, 12mm, 1mm));\n    \
         socket_half.material = pla;\n",
    );
    let d = design(&src);
    let r = report(&d);
    let table = r.render_table();
    assert_eq!(r.rows[0].kernel.intact.status, Status::Pass, "{table}");
    assert_eq!(r.rows[1].kernel.intact.status, Status::Fail, "{table}");
    assert_eq!(r.rows[1].kernel.intact.code, "E0799", "{table}");
}

#[test]
fn a_tail_floating_above_the_bed_is_e0798() {
    // The tail half's plate reaches 2 mm below the dovetail's bottom: the tail's flat bottom
    // looks down in mid-air.
    let src = variant(
        "move(box(30mm, 60mm, 10mm), -30mm, -30mm, 0mm)",
        "move(box(30mm, 60mm, 12mm), -30mm, -30mm, -2mm)",
    );
    let d = design(&src);
    let r = report(&d);
    let table = r.render_table();
    assert_eq!(r.rows[0].kernel.bed.status, Status::Fail, "{table}");
    assert_eq!(r.rows[0].kernel.bed.code, "E0798", "{table}");
}

#[test]
fn a_threaded_hole_on_the_bed_face_keeps_the_tail_on_the_bed() {
    // A printed M6 thread cut UP into the tail half from its bed face (a leg screwed in from
    // below): its helical B-spline faces start on the bed plane, so OCCT's CONSERVATIVE box
    // (control poles) reaches below the part. The bed is the part's real lowest point — the
    // tail's flat bottom, flush with the plate's, still lies on it (the regression: a measured
    // E0798 "0.8 mm above the bed" on the split Verschalung head).
    let src = variant(
        "let tail_half = fuse(cut(move(box(30mm, 60mm, 10mm), -30mm, -30mm, 0mm), pilot), t1, t2);",
        "let thread = move(printed_thread_hole(6mm, 1mm, 6mm), -20mm, 0mm, 0mm);\n    \
         let tail_half = fuse(cut(cut(move(box(30mm, 60mm, 10mm), -30mm, -30mm, 0mm), pilot), thread), t1, t2);",
    );
    let d = design(&src);
    let r = report(&d);
    let table = r.render_table();
    for row in &r.rows {
        assert_eq!(row.kernel.bed.status, Status::Pass, "{table}");
    }
}

#[test]
fn the_stub_backend_never_passes_a_measured_proof() {
    let d = design(SPLIT);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let mut backend = datum_core::geom::StubBackend::new();
    let r = datum_core::dovetail::report(&d, &graph, &solved, &mut backend);
    assert_eq!(r.status(), Status::Indeterminate, "{}", r.render_table());
    let diags = r.kernel_diagnostics(&d);
    assert!(
        diags.iter().all(|d| d.code.as_deref() == Some("W0789")),
        "{diags:?}"
    );
}
