//! End-to-end M2 discharge tests against the REAL OCCT kernel.
//!
//! The discharge engine itself ([`datum_core::discharge`]) is unit-tested in
//! `datum-core` with a scripted fake backend (no OCCT). These tests close the loop
//! with the actual b-rep kernel: compile a shipped `.datum` example, build the
//! geometry with [`OcctBackend`], MEASURE it, and assert the obligation
//! discharges to the expected lattice value with a sane measured value.
//!
//! Per the design doc's determinism caveat, every measured-value assertion uses a
//! TOLERANCE BAND, never bit-exact equality — OCCT geometry is not guaranteed
//! bit-reproducible across platforms.

use datum_core::discharge::{discharge, Status};
use datum_core::pipeline::{compile, compile_path};
use datum_occt::OcctBackend;
use std::path::PathBuf;

/// Compile a shipped example ENTRY (a single `.datum` FILE or a v2 module DIRECTORY)
/// through the module-aware pipeline and return its IR design. `gear_pair/` is a
/// multi-file module in v2, so we load by PATH (not `include_str!`).
fn design_of(name: &str) -> datum_core::ir::Design {
    let path = PathBuf::from(format!(
        "{}/../../examples/{}",
        env!("CARGO_MANIFEST_DIR"),
        name
    ));
    let result = compile_path(&path);
    assert!(
        result.accepted(),
        "front end rejected `{name}`: {:?}",
        result.diagnostics
    );
    result.design.expect("a compiled program yields an IR")
}

const SPACED_GEARS: &str = "spaced_gears.datum";
const GEAR_PAIR: &str = "gear_pair";
const INTERFERENCE_DEMO: &str = "interference_demo.datum";

#[test]
fn passing_clearance_obligation_discharges_to_pass_with_measured_value() {
    // spaced_gears: REAL involute gears (tip radii 19mm + 33mm) placed at an explicit
    // 56mm centre distance — 8mm beyond the nominal 48mm meshing distance — so their
    // tips clear with ~4.5mm of surface clearance, satisfying >= 0.2mm. Must PASS,
    // with a comfortably-positive measured value (tolerance band — never bit-exact).
    let design = design_of(SPACED_GEARS);
    let mut backend = OcctBackend::new();
    let report = discharge(&design, &mut backend);

    assert_eq!(report.results.len(), 1, "one clearance obligation");
    let r = &report.results[0];
    assert_eq!(
        r.status,
        Status::Pass,
        "spaced gears must pass: {}",
        r.detail
    );
    let measured = r.measured.expect("a measured clearance");
    assert!(
        measured > 3.0 && measured < 6.0,
        "expected ~4.5mm clearance (56mm centre distance, tips at 52mm), got {measured}"
    );
    assert!(report.is_all_pass());
    assert!(!report.has_hard_failure());
}

#[test]
fn real_gear_pair_meshes_without_interference() {
    // gear_pair now uses REAL involute teeth (Milestone 8). Meshed at the true centre
    // distance the conjugate flanks CONTACT along the line of action but do NOT
    // interpenetrate, so the deferred obligation `interference(g1, g2) <= 0` measures
    // ~0mm³ against the real toothed geometry => PASS. (The discretized involute
    // polygon leaves only kernel-float noise, far below any real interference.)
    let design = design_of(GEAR_PAIR);
    let mut backend = OcctBackend::new();
    let report = discharge(&design, &mut backend);

    let r = &report.results[0];
    assert_eq!(
        r.status,
        Status::Pass,
        "real meshing involute teeth must not interfere, got {}",
        r.detail
    );
    let measured = r.measured.expect("a measured interference volume");
    assert!(
        measured.abs() < 1.0,
        "meshing-teeth interference should be ~0mm³, got {measured}"
    );
    assert!(!report.has_hard_failure());
}

#[test]
fn an_even_tooth_count_pair_meshes_after_phasing() {
    // The gear-mesh placement phase-rotates the driven gear so a tooth seats into the
    // mate's GAP. Before phasing, an EVEN mated tooth count rammed teeth head-on
    // (~100mm³ interference — a false FAIL on a valid design); now ANY valid pair
    // meshes (interference ~0). Discharged against the real OCCT kernel.
    let src = r#"
        struct GearMesh { module: Length, pa: Angle, teeth: Count }
        fn gear(teeth: Count) -> Solid {
            let axis: Axis = datum_z();
            let body = bore_hole(spur_gear(2.0mm, teeth, 20deg, 6.0mm), 8.0mm, axis);
            provide(body.axis, GearMesh { module: 2.0mm, pa: 20deg, teeth: teeth });
            return body;
        }
        fn pair() -> Part {
            let g1 = gear(20);
            let g2 = gear(20);
            connect(mesh(g1), mesh(g2));
            obligation(interference(g1, g2) <= 0.0, fdm);
            return assembly(g1, g2);
        }
        fn main() { process fdm; emit pair(); }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "even pair compiles: {:?}",
        result.diagnostics
    );
    let design = result.design.expect("a compiled program yields an IR");
    let mut backend = OcctBackend::new();
    let report = discharge(&design, &mut backend);
    let r = &report.results[0];
    assert_eq!(
        r.status,
        Status::Pass,
        "an even (20,20) pair must mesh after phasing, got: {}",
        r.detail
    );
    let measured = r.measured.expect("a measured interference volume");
    assert!(
        measured.abs() < 1.0,
        "phased even pair interference ~0, got {measured}"
    );
}

#[test]
fn interference_obligation_is_caught_against_built_geometry() {
    // interference_demo: oversized blanks overlap at the mesh center distance =>
    // positive common volume => interference(g1,g2) <= 0 FAILS.
    let design = design_of(INTERFERENCE_DEMO);
    let mut backend = OcctBackend::new();
    let report = discharge(&design, &mut backend);

    let r = &report.results[0];
    assert_eq!(
        r.status,
        Status::Fail,
        "overlapping blanks must fail no-interference: {}",
        r.detail
    );
    let measured = r.measured.expect("a measured interference volume");
    assert!(
        measured > 1.0,
        "overlapping solids must have a positive common volume, got {measured}"
    );
    assert!(report.has_hard_failure());
}

#[test]
fn discharge_is_deterministic_within_a_tolerance_band() {
    // Two independent discharges of the same design must agree on the lattice
    // value and produce measured values within a tolerance band of each other —
    // NEVER asserted bit-exact (the determinism caveat).
    let design = design_of(SPACED_GEARS);

    let mut b1 = OcctBackend::new();
    let r1 = discharge(&design, &mut b1);
    let mut b2 = OcctBackend::new();
    let r2 = discharge(&design, &mut b2);

    assert_eq!(r1.results.len(), r2.results.len());
    let m1 = r1.results[0].measured.expect("measured 1");
    let m2 = r2.results[0].measured.expect("measured 2");
    assert_eq!(r1.results[0].status, r2.results[0].status);
    assert!(
        (m1 - m2).abs() < 1e-6,
        "two runs should agree within a band, got {m1} and {m2}"
    );
}

/// B14: compile an inline source (asserting it is accepted).
fn design_of_src(src: &str) -> datum_core::ir::Design {
    let result = compile(src);
    assert!(
        result.accepted(),
        "front end rejected: {:?}",
        result.diagnostics
    );
    result.design.expect("a compiled program yields an IR")
}

#[test]
fn volume_mass_and_weight_are_measured_on_the_exact_kernel_volume() {
    // A 10 × 20 × 30 mm PLA box (6000 mm³), a Ø10 × 20 mm cylinder bored out of a
    // 30 × 30 × 20 mm PETG block (18000 − 500π mm³), assembled. PLA 1.24 g/cm³,
    // PETG 1.27 g/cm³; g₀ = 9806.65 mm/s².
    let d = design_of_src(
        "fn main() {
            process fdm { infill: 1.0 };
            let a = box(10mm, 20mm, 30mm);
            a.material = pla;
            let b = cut(box(30mm, 30mm, 20mm), move(cylinder(10mm, 20mm, datum_z()), 15mm, 15mm, 0mm));
            b.material = petg;
            let pair = assembly(a, b);
            let hold = 26N;
            obligation(volume(a) >= 5999 * 1mm * 1mm * 1mm, fdm);
            obligation(mass(a) <= hold / standard_gravity(), fdm);
            obligation(weight(b) <= hold, fdm);
            obligation(2 * weight(pair) <= hold, fdm);
            emit pair;
        }",
    );
    let report = discharge(&d, &mut OcctBackend::new());
    let r = &report.results;
    assert_eq!(r.len(), 4);
    assert!(report.is_all_pass(), "{report:?}");
    let rel = |got: f64, want: f64| (got - want).abs() <= 1e-6 * want;
    let va = 6000.0;
    let vb = 18000.0 - 500.0 * std::f64::consts::PI;
    assert!(rel(r[0].measured.unwrap(), va), "{:?}", r[0]);
    let ma = va * 1.24e-9;
    assert!(rel(r[1].measured.unwrap(), ma), "{:?}", r[1]);
    assert!(
        r[1].detail.contains("measured mass 7.44g"),
        "{}",
        r[1].detail
    );
    let g = datum_core::units::STANDARD_GRAVITY;
    assert!(rel(r[2].measured.unwrap(), vb * 1.27e-9 * g), "{:?}", r[2]);
    // The assembly: Σ ρᵢ Vᵢ g over its members; `2 · weight <= 26N` is `weight <= 13N`.
    assert!(
        rel(r[3].measured.unwrap(), (ma + vb * 1.27e-9) * g),
        "{:?}",
        r[3]
    );
    assert_eq!(r[3].threshold, Some(13.0));
    // Deterministic: a second run reads the same numbers.
    let again = discharge(&d, &mut OcctBackend::new());
    let m: Vec<Option<f64>> = again.results.iter().map(|x| x.measured).collect();
    assert_eq!(m, r.iter().map(|x| x.measured).collect::<Vec<_>>());
}

// Value: protects=a volume, mass or weight obligation on an import with an open surface is INDETERMINATE; fails_when=the flux through a sheet or an open mesh, which changes with the point it is taken about, decides the obligation (8000 mm^3 and a sheet read 10998 or 12712: `>= 9000` passed); why_new=the test above measures solids; seam=none; no_claim=`volume` itself, which still returns that number.
#[test]
fn a_volume_obligation_on_an_open_surface_is_not_decided() {
    let verdict = |file: &str, at_least: &str| {
        let dir = tempfile::tempdir().expect("tempdir");
        std::fs::create_dir(dir.path().join(".git")).expect("mkdir");
        let from = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(file);
        std::fs::copy(from, dir.path().join("part.step")).expect("copy");
        let main = dir.path().join("main.datum");
        let src = format!(
            "import_geometry part \"part.step\";
            fn main() {{
                process fdm {{ infill: 1.0 }};
                obligation(volume(part) >= {at_least}, fdm);
                emit part;
            }}"
        );
        std::fs::write(&main, src).expect("write");
        let d = compile_path(&main).design.expect("design");
        discharge(&d, &mut OcctBackend::new()).results.remove(0)
    };
    let sheet = verdict("tests/fixtures/solid_and_sheet.step", "9mm * 10mm * 100mm");
    assert_eq!(sheet.status, Status::Indeterminate, "{sheet:?}");
    assert!(sheet.detail.contains("open surface"), "{sheet:?}");
    let solid = verdict(
        "tests/fixtures/periodic_bspline_cylinder.step",
        "600mm * 1mm * 1mm",
    );
    assert_eq!(solid.status, Status::Pass, "{solid:?}");
}

/// A body wholly INSIDE another has NO clearance: the `clearance` obligation measures the
/// kernel SEPARATION (0 for nested solids), never the boundary gap (here 4 mm — a pin
/// buried in a block's material would otherwise PASS `clearance >= 1mm`). The control,
/// the same pin 2 mm above the block, measures its 2 mm.
#[test]
fn a_pin_buried_in_a_block_has_no_clearance() {
    let src = |z: &str| {
        format!(
            "fn main() {{
                process fdm;
                let block = cut(box(40mm, 40mm, 20mm), move(cylinder(6mm, 30mm, datum_z()), 30mm, 30mm, -5mm));
                block.material = pla;
                let pin = move(cylinder(4mm, 8mm, datum_z()), 10mm, 10mm, {z});
                pin.material = pla;
                obligation(clearance(block, pin) >= 1mm, fdm);
                emit assembly(block, pin);
            }}"
        )
    };
    let report = discharge(&design_of_src(&src("6mm")), &mut OcctBackend::new());
    let r = &report.results[0];
    assert_eq!(r.status, Status::Fail, "{}", r.detail);
    assert_eq!(r.measured, Some(0.0), "{}", r.detail);
    let report = discharge(&design_of_src(&src("22mm")), &mut OcctBackend::new());
    let r = &report.results[0];
    assert_eq!(r.status, Status::Pass, "{}", r.detail);
    let m = r.measured.expect("measured");
    assert!((m - 2.0).abs() < 1e-6, "2 mm above the block: {m}");
}
