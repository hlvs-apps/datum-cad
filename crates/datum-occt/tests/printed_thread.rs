//! `printed_thread` / `printed_thread_hole` build real threads with the tested clearances.
//!
//! The rule (the ISO 68-1 external profile scaled radially: the hole cutter by a factor
//! falling with the size through the tested M5 / M6 / M10 / M12 cutters — M8 interpolated —,
//! the screw by 0.9 for M6 — the tested printed screw — and plain ISO from M8 on). Here, on the built B-reps: the diameters, that a screw at its
//! hole's origin sits inside the hole with no interference while the threads interleave, and
//! that untested sizes, a non-FDM design and impossible dimensions are E0499 at check time.

use datum_core::geom::{lower, GeometryBackend};
use datum_core::pipeline::compile;
use datum_core::printed_thread::{radii, Kind};
use datum_occt::OcctBackend;

fn build(expr: &str, b: &mut OcctBackend) -> datum_core::geom::Handle {
    let src =
        format!("fn main() {{ process fdm; emit t(); }}\nfn t() -> Solid {{ return {expr}; }}\n");
    let design = compile(&src);
    assert!(design.accepted(), "compile: {:?}", design.diagnostics);
    lower(design.design.as_ref().unwrap(), b).expect("lowers")
}

/// The material `h` has inside the ring `r0 < r < r1`, `z` in `[z0, z0 + len]`.
fn in_ring(
    b: &mut OcctBackend,
    h: datum_core::geom::Handle,
    r0: f64,
    r1: f64,
    z0: f64,
    len: f64,
) -> f64 {
    let ring = build(
        &format!(
            "move(cut(cylinder({o}mm, {len}mm, datum_z()), cylinder({i}mm, {len}mm, datum_z())), \
             0mm, 0mm, {z0}mm)",
            o = 2.0 * r1,
            i = 2.0 * r0
        ),
        b,
    );
    b.common_volume(h, ring).unwrap_or(0.0)
}

#[test]
fn screws_and_holes_have_the_tested_diameters() {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    // (d, pitch, screw major, hole major): the tested M6 printed screw is 5.4, from M8 on
    // the screw is plain ISO; the tested hole cutters are 6.498 and 12.84, M8 interpolates
    // (8 x 1.079 = 8.632)
    for (d, p, screw, hole) in [
        (6.0, 1.0, 5.4, 6.498),
        (8.0, 1.25, 8.0, 8.632),
        (12.0, 1.75, 12.0, 12.84),
    ] {
        let r = screw / 2.0;
        let s = build(&format!("printed_thread({d}mm, {p}mm, 12mm)"), &mut b);
        assert!(
            in_ring(&mut b, s, r + 0.01, r + 2.0, 0.0, 12.0) < 1e-6,
            "M{d} screw beyond its major diameter"
        );
        assert!(
            in_ring(&mut b, s, r - 0.02, r, 1.0, 6.0) > 1e-3,
            "M{d} screw crest below its major diameter"
        );
        // the hole cutter, measured below its entry countersink
        let rh = hole / 2.0;
        let h = build(&format!("printed_thread_hole({d}mm, {p}mm, 12mm)"), &mut b);
        assert!(
            in_ring(&mut b, h, rh + 0.01, rh + 2.0, 4.0, 6.0) < 1e-6,
            "M{d} hole beyond"
        );
        assert!(
            in_ring(&mut b, h, rh - 0.02, rh, 4.0, 6.0) > 1e-3,
            "M{d} hole root inside"
        );
    }
}

#[test]
fn a_screw_at_its_holes_origin_sits_inside_the_hole() {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    for (d, p) in [(6.0, 1.0), (8.0, 1.25), (12.0, 1.75)] {
        let nut = build(
            &format!(
                "cut(cylinder({w}mm, 10mm, datum_z()), printed_thread_hole({d}mm, {p}mm, 12mm))",
                w = 2.0 * d + 8.0
            ),
            &mut b,
        );
        let screw = build(&format!("printed_thread({d}mm, {p}mm, 10mm)"), &mut b);
        let overlap = b.common_volume(screw, nut).expect("a common");
        assert!(
            overlap < 1e-6,
            "M{d}: the screw overlaps its threaded hole by {overlap} mm³"
        );
        // and the threads really interleave: screw and nut both fill part of the ring
        // between the nut's minor bore and the screw's crest
        let (bore, crest) = (
            radii(Kind::Hole, d, p).bottom,
            radii(Kind::Screw, d, p).major,
        );
        assert!(
            crest > bore + 0.05,
            "M{d}: crest {crest} vs minor bore {bore}"
        );
        let (r0, r1) = (bore + 0.01, crest - 0.01);
        let a = in_ring(&mut b, screw, r0, r1, 2.0, 5.0);
        let c = in_ring(&mut b, nut, r0, r1, 2.0, 5.0);
        assert!(
            a > 1e-3 && c > 1e-3,
            "M{d}: no engagement (screw {a}, nut {c})"
        );
    }
}

// Value: protects=the clearance of a printed screw centred in its hole, as LANGUAGE.md gives it, wherever
// the two stand; fails_when=a place far outside a thread's face counts as on it, because the line that
// counts the edges past it runs between the ends of two of them: M8 read 0.03 mm; why_new=no test measured
// the gap; seam=Sheet::on; no_claim=screws that are not centred
#[test]
fn a_centred_screw_has_the_clearance_it_is_said_to_have() {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    for (d, p, gap) in [
        (6.0, 1.0, 0.2426),
        (8.0, 1.25, 0.1311),
        (10.0, 1.5, 0.1569),
        (12.0, 1.75, 0.1767),
    ] {
        let long = 4.0 * p;
        let nut = build(
            &format!(
                "cut(cylinder({w}mm, {long}mm, datum_z()), printed_thread_hole({d}mm, {p}mm, {long}mm))",
                w = 2.0 * d
            ),
            &mut b,
        );
        let screw = build(&format!("printed_thread({d}mm, {p}mm, {long}mm)"), &mut b);
        for (angle, at) in [(0.0, [0.0; 3]), (0.7, [13.0, -4.0, 0.1 * d])] {
            let [s, n] =
                [screw, nut].map(|h| b.locate(h, [0.4, 1.0, -0.2], angle, at).expect("placed"));
            let said = b.separation(s, n).expect("told");
            assert!((said - gap).abs() < 2e-3, "M{d}: {said}, and it is {gap}");
        }
    }
}

#[test]
fn impossible_threads_are_e0499_at_check() {
    for expr in [
        "printed_thread(6mm, 0mm, 10mm)",
        "printed_thread(6mm, 2mm, 10mm)",
        "printed_thread(6mm, 1mm, 1mm)",
        "printed_thread_hole(6mm, 1mm, -5mm)",
        "printed_thread(5mm, 0.8mm, 10mm)", // a printed M5 screw is not printable
        "printed_thread_hole(4mm, 0.7mm, 6mm)", // nothing tested below M5
        "printed_thread(6mm, 0.75mm, 10mm)", // fine pitch: the threads do not engage
        "printed_thread_hole(20mm, 1mm, 10mm)", // … nor at M20 x 1
        "printed_thread_hole(6mm, 1mm, 0.5mm)", // shallower than its entry chamfer
    ] {
        let src = format!(
            "fn main() {{ process fdm; emit t(); }}\nfn t() -> Solid {{ return {expr}; }}\n"
        );
        let design = compile(&src);
        assert!(!design.accepted(), "{expr} must be refused");
        assert!(
            design
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0499")),
            "{expr}: {:?}",
            design.diagnostics
        );
    }
}

#[test]
fn printed_threads_are_for_fdm_only() {
    let src = "fn main() { process cnc_mill; emit t(); }\n\
               fn t() -> Solid { return printed_thread_hole(6mm, 1mm, 5mm); }\n";
    let design = compile(src);
    assert!(!design.accepted());
    assert!(
        design
            .diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0499") && d.message.contains("FDM")),
        "{:?}",
        design.diagnostics
    );
}
