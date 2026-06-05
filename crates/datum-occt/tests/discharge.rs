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
    let path = PathBuf::from(format!("{}/../../examples/{}", env!("CARGO_MANIFEST_DIR"), name));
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
    assert_eq!(r.status, Status::Pass, "spaced gears must pass: {}", r.detail);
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
    assert!(result.accepted(), "even pair compiles: {:?}", result.diagnostics);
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
    assert!(measured.abs() < 1.0, "phased even pair interference ~0, got {measured}");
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
