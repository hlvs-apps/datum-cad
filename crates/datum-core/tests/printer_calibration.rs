//! The printer calibration (LANGUAGE.md §11.4) in a compile: a printed thread call without a
//! clearance argument takes the calibrated clearance of its size, piece and print orientation.

use std::collections::BTreeMap;
use std::sync::Arc;

use datum_core::calibration::{parse, Calibration, ThreadCalibration};
use datum_core::pipeline::{compile, compile_calibrated, CompileResult};

/// A calibration read from its file text (as the owner's file would be).
fn calibration(text: &str) -> Calibration {
    let (cal, diags) = parse(text, 0, "datum-printer.toml");
    assert!(diags.is_empty(), "{diags:?}");
    Some(Arc::new(cal.expect("a calibration")))
}

/// The owner's M6 result (2026-12-08): screw -0.10 standing, nut -0.10 both ways.
const M6: &str = "[[thread]]\nsize = \"M6 x 1\"\nscrew = { standing = \"-0.1mm\" }\n\
                  hole = { standing = \"-0.1mm\", lying = \"-0.1mm\" }\n";

/// An M8 nut that prints differently lying (a made-up printer).
const M8_BY_ORIENTATION: &str = "[[thread]]\nsize = \"M8 x 1.25\"\n\
                                 hole = { standing = \"-0.05mm\", lying = \"0.05mm\" }\n";

fn codes(r: &CompileResult) -> Vec<&str> {
    r.diagnostics
        .iter()
        .filter_map(|d| d.code.as_deref())
        .collect()
}

/// Every printed thread's clearance, in call order.
fn clearances(r: &CompileResult) -> Vec<f64> {
    r.design
        .as_ref()
        .expect("a design")
        .threads
        .iter()
        .map(|t| t.clearance)
        .collect()
}

/// The design's shapes without their source spans.
fn shapes_of(r: &CompileResult) -> Vec<String> {
    r.design
        .as_ref()
        .expect("a design")
        .shapes
        .iter()
        .map(|s| format!("{:?} {:?}", s.kind, s.inputs))
        .collect()
}

/// A screw and a nut block, each its own part of one plate.
fn screw_and_nut(screw: &str, hole: &str) -> String {
    format!(
        "fn main() {{\n    process fdm;\n    let s = fuse(box(10mm, 10mm, 3mm), move({screw}, \
         5mm, 5mm, 3mm));\n    let n = cut(box(16mm, 16mm, 8mm), move({hole}, 8mm, 8mm, \
         -1mm));\n    emit union(s, move(n, 20mm, 0mm, 0mm));\n}}\n"
    )
}

// Value: protects=the owner's requirement that a design without a calibration compiles
// exactly as before: `None` is the plain compile bit for bit (IR, values, diagnostics);
// fails_when=the calibrated entry points run another evaluation path, add a re-run or a
// diagnostic without a calibration; why_new=the calibration is new; seam=pipeline →
// eval::evaluate_entry_calibrated; no_claim=the CLI (it does not load a calibration yet).
#[test]
fn without_a_calibration_the_compile_is_unchanged() {
    let src = screw_and_nut(
        "printed_thread(6mm, 1mm, 10mm)",
        "printed_thread_hole(6mm, 1mm, 10mm)",
    );
    let (a, b) = (compile(&src), compile_calibrated(&src, &None));
    assert!(a.accepted(), "{:?}", a.diagnostics);
    assert_eq!(format!("{:#?}", a.design), format!("{:#?}", b.design));
    assert_eq!(a.diagnostics, b.diagnostics);
    assert_eq!(clearances(&b), [0.0, 0.0]);
}

// Value: protects=a thread call without a clearance argument takes the calibrated clearance
// of its size and piece and builds exactly what the explicit 4th argument builds; an explicit
// argument keeps its own value (a coupon is never moved by the calibration); fails_when=the
// calibration is ignored, crosses screw and hole, or overrides a written clearance;
// why_new=new; seam=eval's printed_thread builtin → calibration::lookup; no_claim=the
// orientation (below).
#[test]
fn a_calibrated_thread_takes_the_measured_clearance() {
    let cal = calibration(M6);
    let r = compile_calibrated(
        &screw_and_nut(
            "printed_thread(6mm, 1mm, 10mm)",
            "printed_thread_hole(6mm, 1mm, 10mm)",
        ),
        &cal,
    );
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert!(codes(&r).is_empty(), "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [-0.1, -0.1]);
    let explicit = compile(&screw_and_nut(
        "printed_thread(6mm, 1mm, 10mm, -0.1mm)",
        "printed_thread_hole(6mm, 1mm, 10mm, -0.1mm)",
    ));
    assert_eq!(shapes_of(&r), shapes_of(&explicit));
    // a written clearance wins, also 0mm (the tested thread)
    let r = compile_calibrated(
        &screw_and_nut(
            "printed_thread(6mm, 1mm, 10mm, 0mm)",
            "printed_thread_hole(6mm, 1mm, 10mm, 0.05mm)",
        ),
        &cal,
    );
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [0.0, 0.05]);
}

// Value: protects=a size (or piece) the calibration never measured is datum's tested thread
// and says so once per size (W0711), naming the calibrated sizes and the coupon command;
// fails_when=an unmeasured size silently borrows another size's value or warns per call;
// why_new=new; seam=eval → calibration::lookup (Fit::Tested); no_claim=interpolation (there
// is none, by design).
#[test]
fn an_uncalibrated_size_is_the_tested_thread_with_a_warning() {
    let r = compile_calibrated(
        "fn main() {\n    process fdm;\n    let a = cut(box(20mm, 20mm, 10mm), \
         move(printed_thread_hole(10mm, 1.5mm, 12mm), 10mm, 10mm, -1mm));\n    let b = \
         cut(box(20mm, 20mm, 10mm), move(printed_thread_hole(10mm, 1.5mm, 12mm), 10mm, 10mm, \
         -1mm));\n    let c = fuse(box(10mm, 10mm, 3mm), move(printed_thread(8mm, 1.25mm, 10mm), \
         5mm, 5mm, 3mm));\n    emit union(a, move(b, 30mm, 0mm, 0mm), move(c, 60mm, 0mm, \
         0mm));\n}\n",
        &calibration(&format!("{M6}{M8_BY_ORIENTATION}")),
    );
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert_eq!(codes(&r), ["W0711", "W0711"], "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [0.0, 0.0, 0.0]);
    let m10 = &r.diagnostics[0].message;
    assert!(
        m10.contains("M10 x 1.5 hole is not in the printer calibration `datum-printer.toml`")
            && m10.contains("its holes: M6 x 1, M8 x 1.25")
            && m10.contains("datum calibrate coupon --size M10x1.5"),
        "{m10}"
    );
    assert!(
        r.diagnostics[1].message.contains("its screws: M6 x 1"),
        "{}",
        r.diagnostics[1].message
    );
}

/// An M8 nut block, its hole standing (axis +Z) or lying (turned onto +Y).
fn m8_nuts(standing: &str, lying: &str, extra: &str) -> String {
    format!(
        "fn main() {{\n    process fdm;\n    let up = cut(box(16mm, 16mm, 16mm), \
         move({standing}, 8mm, 8mm, -1mm));\n    let flat = move(cut(box(16mm, 16mm, 16mm), \
         move(rotate({lying}, 1, 0, 0, -90deg), 8mm, -1mm, 8mm)), 20mm, 0mm, 0mm);\n{extra}    \
         emit union(up, flat);\n}}\n"
    )
}

// Value: protects=the clearance follows the print orientation the thread ENDS UP in — its
// axis in the part against the part's print_up — although the builder cannot know it when
// it runs (the re-run); a part turned by print_up counts like a turned thread; fails_when=a
// lying nut keeps the standing value, the rotation or print_up is ignored, or the re-run
// changes anything else; why_new=new; seam=eval::settle_thread_orientations → settled;
// no_claim=threads placed through patterns (W0713 covers the untraceable).
#[test]
fn the_clearance_follows_the_print_orientation() {
    let cal = calibration(M8_BY_ORIENTATION);
    let hole = "printed_thread_hole(8mm, 1.25mm, 18mm)";
    let r = compile_calibrated(&m8_nuts(hole, hole, ""), &cal);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert!(codes(&r).is_empty(), "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [-0.05, 0.05]);
    // the same as writing the two clearances
    let explicit = compile(&m8_nuts(
        "printed_thread_hole(8mm, 1.25mm, 18mm, -0.05mm)",
        "printed_thread_hole(8mm, 1.25mm, 18mm, 0.05mm)",
        "",
    ));
    assert_eq!(shapes_of(&r), shapes_of(&explicit));
    // the standing nut printed on its side (`print_up`) is lying too; the lying one, printed
    // with +Y up, stands
    let r = compile_calibrated(
        &m8_nuts(
            hole,
            hole,
            "    up.print_up = (1, 0, 0);\n    flat.print_up = (0, 1, 0);\n",
        ),
        &cal,
    );
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [0.05, -0.05]);
    // deterministic, re-run and all
    let again = compile_calibrated(&m8_nuts(hole, hole, ""), &cal);
    assert_eq!(
        format!("{:#?}", again.design),
        format!(
            "{:#?}",
            compile_calibrated(&m8_nuts(hole, hole, ""), &cal).design
        )
    );
}

// Value: protects=a piece measured in one orientation only lends its value to the other
// one, with a W0712 that names the part (screws are measured standing only); a mirror
// keeps the axis' orientation; fails_when=a lying screw falls back to the tested thread or
// warns nothing; why_new=new; seam=eval::settle_thread_orientations; no_claim=—.
#[test]
fn a_screw_measured_standing_only_warns_when_it_prints_lying() {
    let cal = calibration(M6);
    let src = "fn main() {\n    process fdm;\n    let s = fuse(box(10mm, 10mm, 3mm), \
               move(printed_thread(6mm, 1mm, 10mm), 5mm, 5mm, 3mm));\n    let l = \
               mirror(rotate(fuse(box(10mm, 10mm, 3mm), move(printed_thread(6mm, 1mm, 10mm), \
               5mm, 5mm, 3mm)), 0, 1, 0, 90deg), 1, 0, 0);\n    emit union(s, move(l, 0mm, 20mm, \
               0mm));\n}\n";
    let r = compile_calibrated(src, &cal);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert_eq!(codes(&r), ["W0712"], "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [-0.1, -0.1]);
    let m = &r.diagnostics[0].message;
    assert!(
        m.contains("prints lying")
            && m.contains("measured M6 x 1 screws standing only")
            && m.contains("(-0.1 mm)"),
        "{m}"
    );
}

// Value: protects=ONE thread solid printed standing in one part and lying in another, with
// different calibrated clearances, is E0712 labelling both parts (it cannot have two);
// fails_when=one orientation silently wins; why_new=new;
// seam=eval::settle_thread_orientations; no_claim=—.
#[test]
fn one_thread_in_two_orientations_is_e0712() {
    let src = "fn main() {\n    process fdm;\n    let h = printed_thread_hole(8mm, 1.25mm, \
               18mm);\n    let up = cut(box(16mm, 16mm, 16mm), move(h, 8mm, 8mm, -1mm));\n    \
               let flat = move(cut(box(16mm, 16mm, 16mm), move(h, 8mm, 8mm, -1mm)), 20mm, \
               0mm, 0mm);\n    flat.print_up = (1, 0, 0);\n    emit union(up, flat);\n}\n";
    let r = compile_calibrated(src, &calibration(M8_BY_ORIENTATION));
    assert!(!r.accepted());
    assert_eq!(codes(&r), ["E0712"], "{:?}", r.diagnostics);
    assert_eq!(r.diagnostics[0].labels.len(), 2);
    // with equal clearances it is one solid in two parts, and fine
    let same = "[[thread]]\nsize = \"M8 x 1.25\"\nhole = { standing = \"0.05mm\", lying = \
                \"0.05mm\" }\n";
    let r = compile_calibrated(src, &calibration(same));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [0.05]);
}

/// A printed M6 x 1 bolt screwed into a block; `hole_place` places the hole cutter.
fn bolted_block(hole_place: &str) -> String {
    format!(
        "fn main() {{\n    process fdm;\n    let hole = {hole_place};\n    let block = \
         cut(box(20mm, 20mm, 12mm), hole);\n    let thread = printed_thread(6mm, 1mm, 5mm, \
         0mm);\n    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);\n    \
         let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, \
         -8.2mm), shoulder, thread);\n    screw(hole, thread);\n    let demo = assembly(block, \
         bolt);\n    emit demo;\n}}\n"
    )
}

// Value: protects=the pair check of a `screw(hole, thread)` with a calibrated clearance is
// judged with the clearance of the orientation the hole PRINTS in (after the orientation
// pass, not at the call where the first run builds it standing) and names the calibration;
// fails_when=a lying hole whose STANDING value would not engage is refused (the first run's
// provisional clearance), or a standing one that does not engage passes; why_new=the pair
// check moved after the orientation pass; seam=eval::check_calibrated_pairs;
// no_claim=the mechanism proofs.
#[test]
fn a_calibrated_pair_is_judged_in_the_orientation_it_prints() {
    // M6 holes: 0.1 mm looser standing (a printed M6 screw does not engage it), tighter lying
    let cal = calibration(
        "[[thread]]\nsize = \"M6 x 1\"\nhole = { standing = \"0.1mm\", lying = \"-0.05mm\" }\n",
    );
    let lying = bolted_block(
        "move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, -90deg), 10mm, 0mm, 6mm)",
    );
    let r = compile_calibrated(&lying, &cal);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [-0.05, 0.0]);
    let standing = bolted_block(
        "move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm)",
    );
    let r = compile_calibrated(&standing, &cal);
    assert!(!r.accepted());
    let e = r
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some("E0499"))
        .unwrap_or_else(|| panic!("{:?}", r.diagnostics));
    assert!(
        e.message.starts_with("`screw`:")
            && e.message.contains("clearance 0.1 mm")
            && e.message
                .contains("the printed clearances come from the printer calibration"),
        "{}",
        e.message
    );
    assert_eq!(e.labels.len(), 2);
}

// Value: protects=the pair check of `screw(hole, thread)` judges the CALIBRATED pair and says
// the clearances came from the calibration; fails_when=the pair is judged with the tested
// clearances, or the message hides where they came from; why_new=new; seam=eval's screw
// connector → validate_pair_with; no_claim=the mechanism proofs.
#[test]
fn a_calibrated_pair_that_does_not_engage_names_the_calibration() {
    // M6: the tested screw (no screw entry) in a hole calibrated 0.1 mm looser
    let cal = calibration(
        "[[thread]]\nsize = \"M6 x 1\"\nhole = { standing = \"0.1mm\", lying = \"0.1mm\" }\n",
    );
    let src = "fn main() {\n    process fdm;\n    let hole = move(rotate(printed_thread_hole(6mm, \
               1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);\n    let block = cut(box(20mm, \
               20mm, 12mm), hole);\n    let thread = printed_thread(6mm, 1mm, 5mm, 0mm);\n    \
               let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);\n    \
               let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, \
               0mm, -8.2mm), shoulder, thread);\n    screw(hole, thread);\n    let demo = \
               assembly(block, bolt);\n    emit demo;\n}\n";
    let r = compile_calibrated(src, &cal);
    assert!(!r.accepted());
    let e = r
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some("E0499"))
        .unwrap_or_else(|| panic!("{:?}", r.diagnostics));
    assert!(
        e.message.contains("does not engage")
            && e.message
                .contains("the printed clearances come from the printer calibration"),
        "{}",
        e.message
    );
}

// Value: protects=a parametric (Fusion) export of a calibrated design builds what datum's
// calibrated build builds — the reference build reads the same calibration, also through the
// orientation re-run; fails_when=the reference build is uncalibrated (E0924 on every
// calibrated design) or the export forgets the calibration; why_new=new;
// seam=param::compile_parametric_calibrated → reference_build; no_claim=the Fusion writer.
#[test]
fn a_parametric_export_builds_the_calibrated_threads() {
    use datum_core::param::{check_against_build, compile_parametric_calibrated};
    use datum_core::pipeline::CompileInput;
    let cal = calibration(M8_BY_ORIENTATION);
    let src = "fn main() {\n    process fdm;\n    emit nut(16mm);\n}\nfn nut(w: Length = 16mm) -> \
               Solid {\n    let h = printed_thread_hole(8mm, 1.25mm, w + 2mm);\n    let n = \
               cut(box(w, w, w), move(rotate(h, 1, 0, 0, -90deg), w / 2, -1mm, w / 2));\n    \
               return n;\n}\n";
    let c = compile_parametric_calibrated(
        CompileInput::Source(src),
        None,
        &BTreeMap::new(),
        None,
        &cal,
    );
    assert!(!c.has_errors(), "{:?}", c.diagnostics);
    let design = c.design.as_ref().expect("a design");
    assert_eq!(design.threads[0].clearance, 0.05, "lying");
    assert!(check_against_build(&c).is_ok());
    // moved parameters keep the calibration
    let moved = c.at_pins(
        &BTreeMap::from([("w".to_string(), datum_core::units::Quantity::mm(20.0))]),
        None,
    );
    assert_eq!(
        moved.design.as_ref().expect("a design").threads[0].clearance,
        0.05
    );
}

#[test]
fn the_calibration_type_is_shared_data() {
    // An in-memory calibration (no file) works the same: nothing reads a file here.
    let mut cal = ThreadCalibration::default();
    let mut fit = datum_core::calibration::ThreadFit::new(6.0, 1.0);
    fit.hole.standing = Some(-0.1);
    cal.record(&fit);
    let r = compile_calibrated(
        &screw_and_nut(
            "printed_thread(6mm, 1mm, 10mm, -0.1mm)",
            "printed_thread_hole(6mm, 1mm, 10mm)",
        ),
        &Some(Arc::new(cal)),
    );
    assert!(r.accepted(), "{:?}", r.diagnostics);
    // the hole is calibrated standing only — and prints standing: no warning
    assert!(codes(&r).is_empty(), "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [-0.1, -0.1]);
}

// Value: protects=the walk turns a thread through every copy of a circular pattern (a lying
// hole stays lying in each), and a placement it cannot trace (a zero rotation axis) keeps the
// standing clearance with W0713 when the two clearances differ; fails_when=a pattern hides the
// thread (no re-run, the standing value) or an untraceable one is silent; why_new=new;
// seam=eval::settle_thread_orientations; no_claim=the kernel's refusal of a zero axis (E0464,
// at build).
#[test]
fn patterns_are_followed_and_an_untraceable_thread_warns() {
    let cal = calibration(M8_BY_ORIENTATION);
    let src = "fn main() {\n    process fdm;\n    let nut = cut(box(16mm, 16mm, 16mm), \
               move(rotate(printed_thread_hole(8mm, 1.25mm, 18mm), 1, 0, 0, -90deg), 8mm, -1mm, \
               8mm));\n    emit circular_pattern(nut, 4, 30mm, datum_z());\n}\n";
    let r = compile_calibrated(src, &cal);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [0.05]);
    let src = "fn main() {\n    process fdm;\n    let nut = cut(box(16mm, 16mm, 16mm), \
               move(rotate(printed_thread_hole(8mm, 1.25mm, 18mm), 0, 0, 0, 90deg), 8mm, 8mm, \
               -1mm));\n    emit nut;\n}\n";
    let r = compile_calibrated(src, &cal);
    assert_eq!(codes(&r), ["W0713"], "{:?}", r.diagnostics);
    assert_eq!(clearances(&r), [-0.05]);
    assert!(
        r.diagnostics[0]
            .message
            .contains("it takes the standing clearance (-0.05 mm)"),
        "{}",
        r.diagnostics[0].message
    );
}

// Value: protects=the coupon datum writes is a design that compiles, holds every piece at its
// ladder clearance in plate order, and is NOT moved by a calibration (each clearance is
// written as the 4th argument — a coupon printed in a calibrated project still measures
// against datum's tested thread, as its legend says); fails_when=the generator writes a form
// datum refuses, drops the 4th argument at 0mm, or a piece's thread differs from the ladder;
// why_new=the coupon generator is new; seam=calibration::coupon → pipeline; no_claim=the
// kernel build of the plate (the CLI test builds one).
#[test]
fn the_coupon_compiles_and_no_calibration_moves_it() {
    use datum_core::calibration::coupon::{generate, DEFAULT_LADDER};
    let c = generate(&[(6.0, 1.0), (8.0, 1.25), (12.0, 1.75)], &DEFAULT_LADDER).unwrap();
    let plain = compile(&c.source);
    assert!(plain.accepted(), "{:?}", plain.diagnostics);
    let want: Vec<f64> = c.pieces.iter().map(|p| p.clearance).collect();
    assert_eq!(clearances(&plain), want);
    // M6: 3 screws (a looser printed M6 screw does not engage), 10 nuts; M8 and M12: 15 each
    assert_eq!(want.len(), 43);
    let cal = calibration(&format!("{M6}{M8_BY_ORIENTATION}"));
    let r = compile_calibrated(&c.source, &cal);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert_eq!(format!("{:#?}", r.design), format!("{:#?}", plain.design));
    assert_eq!(r.diagnostics, plain.diagnostics);
}
