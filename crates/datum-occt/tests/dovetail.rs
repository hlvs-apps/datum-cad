//! DOVETAILS against the REAL OCCT kernel: `examples/dovetail_split_block.datum` — a block
//! split in two, joined by two dovetails and one M3 screw — is fully constrained, assembles
//! as "slide the tails in, then screw", and every dovetail proof passes on the built halves;
//! each way of getting it wrong fails with its own code.

use datum_core::assembly::{build_graph, loose_parts, solve, LooseReason};
use datum_core::discharge::Status;
use datum_core::geom::{
    ArenaMark, BBox, GeometryBackend, GeometryError, GeometryResult, Handle, OutlinePoint,
};
use datum_core::insertion::{solve_order, OrderOutcome};
use datum_core::joint::ProofLine;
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
fn a_tail_detached_from_its_half_is_e0799() {
    // The tail half's plate 2 mm back from the seam (x −32..−2) with both tails still in the
    // `fuse`: each tail's root ends at x = −1 mm, a 1 mm gap to the plate. Every tail is
    // still wholly material of `tail_half` (OCCT returns the three solids as one compound),
    // so containment alone passed it — but printed, the tails fall off their half.
    let src = variant(
        "move(box(30mm, 60mm, 10mm), -30mm, -30mm, 0mm)",
        "move(box(30mm, 60mm, 10mm), -32mm, -30mm, 0mm)",
    );
    let d = design(&src);
    let r = report(&d);
    let table = r.render_table();
    eprintln!("{table}");
    assert_eq!(r.rows.len(), 2, "{table}");
    for row in &r.rows {
        let l = &row.kernel.intact;
        assert_eq!(l.status, Status::Fail, "{table}");
        assert_eq!(l.code, "E0799", "{table}");
        assert!(l.detail.contains("NOT ATTACHED"), "{table}");
        assert!(l.detail.contains("shares no face"), "{table}");
    }
    assert_eq!(r.status(), Status::Fail, "{table}");
    let diags = r.kernel_diagnostics(&d);
    assert!(
        diags
            .iter()
            .filter(|d| d.code.as_deref() == Some("E0799"))
            .count()
            == 2,
        "{diags:?}"
    );
}

#[test]
fn a_tail_butted_on_its_half_is_attached_a_hairline_one_is_not() {
    // The plate's seam face moved back onto the tails' root face (x = −1): fused face to face
    // over the whole root — one piece, attached.
    let butted = variant(
        "move(box(30mm, 60mm, 10mm), -30mm, -30mm, 0mm)",
        "move(box(30mm, 60mm, 10mm), -31mm, -30mm, 0mm)",
    );
    let r = report(&design(&butted));
    let table = r.render_table();
    eprintln!("{table}");
    for row in &r.rows {
        assert_eq!(row.kernel.intact.status, Status::Pass, "{table}");
        assert!(
            row.kernel.intact.detail.contains("fused to the rest"),
            "{table}"
        );
    }
    // The same, but the plate only 3 mm tall (its pilot hole lowered with it): the tails touch
    // it over a strip of their root face, far less than the neck section the strength proof
    // loads.
    let hairline = variant(
        "move(box(30mm, 60mm, 10mm), -30mm, -30mm, 0mm)",
        "move(box(30mm, 60mm, 3mm), -31mm, -30mm, 0mm)",
    );
    assert_eq!(hairline.matches("-8mm, 0mm, 5mm)").count(), 1);
    let hairline = hairline.replace("-8mm, 0mm, 5mm)", "-8mm, 0mm, 1.5mm)");
    let r = report(&design(&hairline));
    let table = r.render_table();
    eprintln!("{table}");
    for row in &r.rows {
        let l = &row.kernel.intact;
        assert_eq!(l.status, Status::Fail, "{table}");
        assert_eq!(l.code, "E0799", "{table}");
        assert!(l.detail.contains("neck section"), "{table}");
    }
}

#[test]
fn a_tail_half_in_two_pieces_is_e0799() {
    // A stray block fused into the tail half, clear of the plate: the tails sit on the plate,
    // but the half prints as two pieces — the piece a tail sits on is not proven its body.
    let src = variant(
        "pilot), t1, t2);",
        "pilot), t1, t2, move(box(2mm, 2mm, 2mm), -50mm, 0mm, 0mm));",
    );
    let r = report(&design(&src));
    let table = r.render_table();
    eprintln!("{table}");
    for row in &r.rows {
        let l = &row.kernel.intact;
        assert_eq!(l.status, Status::Fail, "{table}");
        assert_eq!(l.code, "E0799", "{table}");
        assert!(l.detail.contains("2 separate pieces"), "{table}");
    }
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

// ---------------------------------------------------------------------------------------------
// The STACKED LAP (`lap_dovetail`): `examples/lap_dovetail_block.datum` — one dovetail per layer,
// opposed, and two printed M6 screws through both layers.
// ---------------------------------------------------------------------------------------------

const LAP: &str = include_str!("../../../examples/lap_dovetail_block.datum");

/// The lap fixture with `from` replaced by `to` (exactly once).
fn lap_variant(from: &str, to: &str) -> String {
    assert_eq!(LAP.matches(from).count(), 1, "{from}");
    LAP.replace(from, to)
}

/// The lap fixture without its two screws.
fn lap_without_screws() -> String {
    let src = lap_variant("    screw(loch1, s1.gewinde);\n", "");
    let src = src.replace("    screw(loch2, s2.gewinde);\n", "");
    src.replace(
        "emit assembly(lower_half, upper_half, schraube_1, schraube_2);",
        "emit assembly(lower_half, upper_half);",
    )
}

#[test]
fn a_stacked_lap_with_its_screws_is_rigid_and_lowered_on() {
    let d = design(LAP);
    assert!(check_codes(LAP).is_empty(), "{:?}", check_codes(LAP));
    // Two lap dovetails, no ledge, no fillet.
    assert_eq!(d.dovetails.len(), 1);
    let dims = d.dovetails[0].dims;
    assert!(
        dims.lap && dims.ledge == 0.0 && dims.root_r == 0.0,
        "{dims:?}"
    );
    assert!(d.dovetails[0].supported);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    // Zero DOF: the opposed dovetails hold five, the screws (their heads on the upper layer) the lift.
    let loose = loose_parts(&d, &graph, &solved);
    let mut backend = OcctBackend::new();
    let ret = datum_core::retention::prove_retention(&d, &graph, &solved, &loose, &mut backend);
    assert!(
        loose
            .loose
            .iter()
            .all(|l| l.reason == LooseReason::PendingRetention),
        "{loose:?}"
    );
    assert!(
        ret.results.iter().all(|r| r.status == Status::Pass),
        "{ret:?}"
    );

    // Every proof, analytic and measured, on both tails — one per layer, opposed.
    let r = report(&d);
    let table = r.render_table();
    eprintln!("{table}");
    assert_eq!(r.rows.len(), 2, "{table}");
    assert_eq!(r.status(), Status::Pass, "{table}");
    assert_eq!(
        r.rows[0].site.names,
        ("lower_half".into(), "upper_half".into())
    );
    assert_eq!(
        r.rows[1].site.names,
        ("upper_half".into(), "lower_half".into())
    );
    for row in &r.rows {
        let n = &row.analytic.numbers;
        assert!(n.undercut >= n.margin, "{n:?}");
        assert!(n.kt > 5.9, "a sharp corner: {n:?}");
        assert!(row.kernel.fit.detail.contains("its floor"), "{table}");
    }
    // The upper-layer half's down-facing faces are printed on support (`supported`).
    assert!(
        r.rows[0].kernel.bed.detail.contains("ON SUPPORT"),
        "{table}"
    );
    assert!(
        r.rows[1]
            .kernel
            .bed
            .detail
            .contains("of `lower_half` on the bed"),
        "{table}"
    );

    // The order: the lower half, the upper half lowered on (−Z), then the screws.
    let o = solve_order(&d, &graph, &solved, &mut backend);
    assert_eq!(o.outcome, OrderOutcome::Ordered, "{}", o.detail);
    assert_eq!(o.order[..2], [0, 1], "{:?}", o.order);
    let m = datum_core::mounting::instructions(&d, &graph, &solved, &o).render();
    assert!(
        m.contains(
            "Lower `upper_half` onto `lower_half` (its dovetail tail into its socket in \
             `lower_half` and its dovetail socket over the tail of `lower_half`) until it rests \
             on the lap, moving down (−Z)"
        ),
        "{m}"
    );
    assert!(m.contains("Screw `schraube_1` into `lower_half`"), "{m}");
}

#[test]
fn a_stacked_lap_without_its_screws_lifts_off_e0366() {
    let src = lap_without_screws();
    let d = design(&src);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let loose = loose_parts(&d, &graph, &solved);
    let lp = loose.loose.iter().find(|l| l.member == 1).expect("pending");
    assert_eq!(lp.reason, LooseReason::PendingRetention, "{lp:?}");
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
fn a_stacked_lap_printed_upright_without_support_is_e0798() {
    let src = lap_variant("60N, supported)", "60N)");
    let d = design(&src);
    assert!(!d.dovetails[0].supported);
    let r = report(&d);
    let table = r.render_table();
    // Both dovetails have a face of `upper_half` looking down 5 mm above its bed.
    for row in &r.rows {
        assert_eq!(row.kernel.bed.status, Status::Fail, "{table}");
        assert_eq!(row.kernel.bed.code, "E0798", "{table}");
        assert!(row.kernel.bed.fix.contains("supported"), "{table}");
    }
}

// ---------------------------------------------------------------------------------------------
// The BATCHED report (every site's kernel measurements at once, each half measured once)
// against the serial reference (every measurement one by one, where its proof reads it).
// ---------------------------------------------------------------------------------------------

/// The report in `measuring` on a fresh backend, the batches on `threads` threads.
fn report_measured(
    d: &datum_core::ir::Design,
    measuring: datum_core::dovetail::Measuring,
    threads: usize,
) -> datum_core::dovetail::DovetailReport {
    let graph = build_graph(d);
    let solved = solve(d, &graph);
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(threads)
        .build()
        .expect("thread pool");
    pool.install(|| {
        let mut backend = OcctBackend::new();
        datum_core::dovetail::report_with(d, &graph, &solved, &mut backend, measuring)
    })
}

#[test]
fn the_batched_report_is_the_serial_one_bit_for_bit() {
    use datum_core::dovetail::Measuring;
    // Passing and failing joints: every proof's measurements, including the attachment's
    // cut, the halves shared by two tails, and the beds.
    let fixtures = [
        SPLIT.to_string(),
        variant(
            "    socket_half.material = pla;\n",
            "    let socket_half = fuse(socket_half, move(box(4mm, 6mm, 8mm), 2mm, 12mm, 1mm));\n    \
             socket_half.material = pla;\n",
        ),
        variant(
            "move(box(30mm, 60mm, 10mm), -30mm, -30mm, 0mm)",
            "move(box(30mm, 60mm, 10mm), -32mm, -30mm, 0mm)",
        ),
        variant(
            "pilot), t1, t2);",
            "pilot), t1, t2, move(box(2mm, 2mm, 2mm), -50mm, 0mm, 0mm));",
        ),
        variant(
            "move(box(30mm, 60mm, 10mm), -30mm, -30mm, 0mm)",
            "move(box(30mm, 60mm, 12mm), -30mm, -30mm, -2mm)",
        ),
        LAP.to_string(),
        lap_variant("60N, supported)", "60N)"),
    ];
    for src in &fixtures {
        let d = design(src);
        let serial = report_measured(&d, Measuring::Serial, 1);
        let want = format!("{:?}", serial.rows);
        assert!(!serial.rows.is_empty());
        for threads in [1, 4] {
            let batched = report_measured(&d, Measuring::Batched, threads);
            assert_eq!(format!("{:?}", batched.rows), want, "{threads} threads");
            assert_eq!(batched.render_table(), serial.render_table());
        }
    }
}

#[test]
fn tilted_lap_measures_the_actual_rotated_print_bed() {
    // Rotate both parts and their print directions together. One half is
    // still flush, and the other still needs support 5 mm above the bed.
    let mut tilted = lap_without_screws();
    for half in ["lower_half", "upper_half"] {
        let start = format!("let {half} = ");
        let i = tilted.find(&start).unwrap() + start.len();
        let j = i + tilted[i..].find(';').unwrap();
        let solid = &tilted[i..j];
        tilted.replace_range(
            i..j,
            &format!(
            "rotate({solid}, 0, 1, 0, 36deg);\n    {half}.print_up = (sin(36deg), 0, cos(36deg))"
        ),
        );
    }
    for supported in [true, false] {
        let src = if supported {
            tilted.clone()
        } else {
            tilted.replace("60N, supported)", "60N)")
        };
        let r = report(&design(&src));
        let table = r.render_table();
        assert_eq!(r.rows.len(), 2);
        for row in &r.rows {
            if supported {
                assert_eq!(row.kernel.bed.status, Status::Pass, "{table}");
                assert!(
                    row.kernel.bed.detail.contains("5mm above the bed"),
                    "{table}"
                );
            } else {
                assert_eq!(row.kernel.bed.code, "E0798", "{table}");
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// A SMALL TAIL ON A LONG PART: measured on the whole part, or in a clip around the tail.
// ---------------------------------------------------------------------------------------------

/// One dovetail, its tail fused onto a RAIL: 1200 mm straight along +Y behind the seam (x −6..0,
/// z 0..10), upright for its first 40 mm (where the tail sits), then rolling ±15° about its
/// centre line four times, so each long wall is one twisted B-spline face.
const RAIL: &str = r"
fn smooth(t: Dimensionless) -> Dimensionless {
    if t < 0.0 {
        return 0.0;
    }
    return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
}

fn roll(i: Dimensionless) -> Angle {
    return 15deg * sin(4.0 * 360deg * smooth((10.0mm * i - 40.0mm) / 1130.0mm));
}

fn rail() -> Path {
    return point_path(
        [(0mm, -30.0mm + 10.0mm * i, 0mm) for i in 0..121],
        [(sin(roll(i)), 0.0, cos(roll(i))) for i in 0..121],
    );
}

fn main() {
    process fdm;
    let d = dovetail_joint(10mm, 9mm, 10mm, 14deg, 80N);
    let body = sweep(polygon_profile([(0mm, 0mm), (6mm, 0mm), (6mm, 10mm), (0mm, 10mm)]), rail());
    let tail_half = fuse(body, d.tail);
    tail_half.material = pla;
    let socket_half = cut(move(box(14mm, 60mm, 10mm), 0mm, -30mm, 0mm), d.socket);
    socket_half.material = pla;
    joint(d.socket, d.tail);
    emit assembly(socket_half, tail_half);
}
";

/// The rail fixture with `from` replaced by `to` (exactly once).
fn rail_variant(from: &str, to: &str) -> String {
    assert_eq!(RAIL.matches(from).count(), 1, "{from}");
    RAIL.replace(from, to)
}

/// The contact area an `intact` line reports (`… over [only ]Xmm² …`).
fn contact_of(detail: &str) -> f64 {
    let rest = &detail[detail.find(" over ").expect(detail) + 6..];
    let rest = rest.strip_prefix("only ").unwrap_or(rest);
    rest[..rest.find("mm²").expect(detail)]
        .parse()
        .expect(detail)
}

/// The rail's body, for a variant with another one.
const RAIL_BODY: &str =
    "sweep(polygon_profile([(0mm, 0mm), (6mm, 0mm), (6mm, 10mm), (0mm, 10mm)]), rail())";

/// The `intact` line of the one dovetail of `src`, measured by `backend`.
fn intact_on(src: &str, backend: &mut impl GeometryBackend) -> ProofLine {
    let d = design(src);
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let r = datum_core::dovetail::report(&d, &graph, &solved, backend);
    assert_eq!(r.rows.len(), 1, "{}", r.render_table());
    r.rows[0].kernel.intact.clone()
}

fn intact(src: &str) -> ProofLine {
    intact_on(src, &mut OcctBackend::new())
}

#[test]
// Value: protects=the attachment proof of a small tail on a long banked rail: the same verdict and contact as the same tail on a small block, on rails that roll once or seven times, and a tail on too little material is still E0799 (neck section); fails_when=the rail, or what cutting the tail leaves of it, is measured worse than the 1e-6 of the checks (22 of 48 such rails were INDETERMINATE: the fuse or the cut a spurious E0417, or "measured inconsistently"); why_new=no dovetail sat on a twisted sweep; seam=none; no_claim=a tail whose root the kernel itself loses in a wall that rolls away under it (INDETERMINATE, E0417).
fn a_small_tail_on_a_long_twisted_rail_is_attached_as_on_a_block() {
    let block = |z: &str| {
        let src = rail_variant(
            RAIL_BODY,
            &format!("move(box(6mm, 60mm, {z}), -6mm, -30mm, 0mm)"),
        );
        intact(&src)
    };
    let on_block = block("10mm");
    assert_eq!(on_block.status, Status::Pass, "{on_block:?}");
    for (roll, turns) in [("15deg", "4.0"), ("25deg", "2.0"), ("25deg", "7.0")] {
        let on_rail = intact(&rail_variant(
            "15deg * sin(4.0 *",
            &format!("{roll} * sin({turns} *"),
        ));
        assert_eq!(on_rail.status, Status::Pass, "{roll} {turns}: {on_rail:?}");
        assert!(on_rail.detail.contains("fused to the rest"), "{on_rail:?}");
        let (a, b) = (contact_of(&on_rail.detail), contact_of(&on_block.detail));
        assert!((a - b).abs() <= 2e-3, "rail {a}mm² vs block {b}mm²");
    }

    // Hairline: the rail only 3 mm tall — the tail's root meets it over a strip below its neck
    // section.
    let thin = intact(&rail_variant(
        "(6mm, 10mm), (0mm, 10mm)",
        "(6mm, 3mm), (0mm, 3mm)",
    ));
    assert_eq!(thin.status, Status::Fail, "{thin:?}");
    assert_eq!(thin.code, "E0799", "{thin:?}");
    assert!(thin.detail.contains("neck section"), "{thin:?}");
    let thin_block = block("3mm");
    assert_eq!(thin_block.code, "E0799", "{thin_block:?}");
    let (a, b) = (contact_of(&thin.detail), contact_of(&thin_block.detail));
    assert!((a - b).abs() <= 2e-3, "rail {a}mm² vs block {b}mm²");
}

/// What the kernel makes of removing the tail from a part larger than `LARGE` mm³ (`Local`: of
/// any part).
#[derive(Clone, Copy, PartialEq, Debug)]
enum Removal {
    /// It fails.
    Error,
    /// It hands the part back with its tail.
    Kept,
    /// The same wherever it is tried.
    KeptEverywhere,
}

/// The real kernel but for its cuts of the tail.
struct BadCut {
    inner: OcctBackend,
    removal: Removal,
    /// How often it was asked for one it does wrong.
    asked: usize,
}

const LARGE: f64 = 10_000.0;

impl GeometryBackend for BadCut {
    fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        let tail = (self.inner.volume(b)? - 1208.748).abs() < 1.0;
        let large = self.inner.volume(a)? > LARGE;
        if !tail || !(large || self.removal == Removal::KeptEverywhere) {
            return self.inner.cut(a, b);
        }
        self.asked += 1;
        match self.removal {
            Removal::Error => {
                Err(GeometryError::new("scripted: the cut failed").with_code("E0417"))
            }
            Removal::Kept | Removal::KeptEverywhere => self.inner.translate(a, 0.0, 0.0, 0.0),
        }
    }
    fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
        self.inner.cylinder(d, h)
    }
    fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
        self.inner.cone(base, top, h)
    }
    fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        self.inner.box3(dx, dy, dz)
    }
    fn profile(&mut self, polygon: &[(f64, f64)]) -> GeometryResult<Handle> {
        self.inner.profile(polygon)
    }
    fn profile_outline(&mut self, outline: &[OutlinePoint]) -> GeometryResult<Handle> {
        self.inner.profile_outline(outline)
    }
    fn extrude(&mut self, h: Handle, height: f64) -> GeometryResult<Handle> {
        self.inner.extrude(h, height)
    }
    fn loft(&mut self, sections: &[Handle]) -> GeometryResult<Handle> {
        self.inner.loft(sections)
    }
    fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.inner.fuse(a, b)
    }
    fn fuse_many(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        self.inner.fuse_many(parts)
    }
    fn intersect(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.inner.intersect(a, b)
    }
    fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        self.inner.translate(h, dx, dy, dz)
    }
    fn rotate(&mut self, h: Handle, ax: f64, ay: f64, az: f64, by: f64) -> GeometryResult<Handle> {
        self.inner.rotate(h, ax, ay, az, by)
    }
    fn locate(
        &mut self,
        h: Handle,
        axis: [f64; 3],
        angle: f64,
        trans: [f64; 3],
    ) -> GeometryResult<Handle> {
        self.inner.locate(h, axis, angle, trans)
    }
    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        self.inner.compound(parts)
    }
    fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.inner.distance(a, b)
    }
    fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.inner.common_volume(a, b)
    }
    fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
        self.inner.volume(h)
    }
    fn surface_area(&mut self, h: Handle) -> GeometryResult<f64> {
        self.inner.surface_area(h)
    }
    fn connected_pieces(&mut self, h: Handle) -> GeometryResult<usize> {
        self.inner.connected_pieces(h)
    }
    fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
        self.inner.bounding_extent(h, dx, dy, dz)
    }
    fn measure_bbox(&mut self, h: Handle) -> GeometryResult<BBox> {
        self.inner.measure_bbox(h)
    }
    fn arena_mark(&self) -> ArenaMark {
        self.inner.arena_mark()
    }
    fn arena_truncate(&mut self, mark: ArenaMark) -> GeometryResult<()> {
        self.inner.arena_truncate(mark)
    }
    fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
        self.inner.write_step(h, p)
    }
    fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
        self.inner.write_stl(h, p, d)
    }
}

#[test]
// Value: protects=a tail is measured in a clip of 1 mm around it when the kernel cannot remove it from the whole part, whether the cut fails or hands back a part that does not add up, with the contact of the whole part; and a cut that is wrong there too proves nothing; fails_when=a cut that measures too large is INDETERMINATE without trying the clip, the clip's faces do not cancel from the area difference, or an inconsistent local cut is believed; why_new=the kernel's own failures were measured volumes that are now right, so nothing reached the clip; seam=BadCut (the kernel but for that cut); no_claim=which parts OCCT fails on.
fn a_tail_the_kernel_cannot_remove_from_the_whole_part_is_measured_around_it() {
    let long = |z: &str| {
        rail_variant(
            RAIL_BODY,
            &format!("move(box(6mm, 1200mm, {z}), -6mm, -30mm, 0mm)"),
        )
    };
    let on = |src: &str, removal: Removal| {
        let mut b = BadCut {
            inner: OcctBackend::new(),
            removal,
            asked: 0,
        };
        let line = intact_on(src, &mut b);
        assert!(b.asked > 0, "{removal:?}: the bad cut was never asked for");
        line
    };
    let whole = intact(&long("10mm"));
    assert_eq!(whole.status, Status::Pass, "{whole:?}");
    // 3 mm tall: the tail's root meets it over less than its neck section.
    let thin = intact(&long("3mm"));
    assert_eq!(thin.code, "E0799", "{thin:?}");
    for removal in [Removal::Error, Removal::Kept] {
        for (src, want) in [(long("10mm"), &whole), (long("3mm"), &thin)] {
            let line = on(&src, removal);
            assert_eq!(
                (line.status, line.code, line.detail),
                (want.status, want.code, want.detail.clone()),
                "{removal:?}"
            );
        }
    }
    let line = on(&long("10mm"), Removal::KeptEverywhere);
    assert_eq!(line.status, Status::Indeterminate, "{line:?}");
    assert!(line.detail.contains("measured inconsistently"), "{line:?}");
}
