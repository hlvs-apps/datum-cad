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
use datum_core::pipeline::compile_path;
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
    // spaced_gears: blanks 6mm under pitch, meshed at 48mm => ~6mm clearance,
    // which satisfies >= 0.2mm. Must PASS, with a measured value near 6mm
    // (tolerance band — never bit-exact).
    let design = design_of(SPACED_GEARS);
    let mut backend = OcctBackend::new();
    let report = discharge(&design, &mut backend);

    assert_eq!(report.results.len(), 1, "one clearance obligation");
    let r = &report.results[0];
    assert_eq!(r.status, Status::Pass, "spaced gears must pass: {}", r.detail);
    let measured = r.measured.expect("a measured clearance");
    assert!(
        (measured - 6.0).abs() < 1e-3,
        "expected ~6mm clearance, got {measured} (band, not exact)"
    );
    assert!(report.is_all_pass());
    assert!(!report.has_hard_failure());
}

#[test]
fn near_tangent_gear_pair_does_not_silently_pass() {
    // gear_pair: the blanks ARE the pitch cylinders => tangent => measured
    // clearance ~0, well below the 0.2mm floor. The verdict MUST NOT be a silent
    // pass — it is a hard FAIL (measured 0 is far below 0.2mm, outside the
    // near-boundary band). The instructive, correct demonstration.
    let design = design_of(GEAR_PAIR);
    let mut backend = OcctBackend::new();
    let report = discharge(&design, &mut backend);

    let r = &report.results[0];
    assert_ne!(
        r.status,
        Status::Pass,
        "tangent blanks must never silently pass a >= 0.2mm clearance"
    );
    assert_eq!(
        r.status,
        Status::Fail,
        "0mm clearance vs 0.2mm floor is a confident fail, got {}",
        r.detail
    );
    // The measured value is ~0 (within a tolerance band of zero, never asserted
    // bit-exact — kernel float-noise puts it at ~1e-15).
    let measured = r.measured.expect("a measured clearance");
    assert!(
        measured.abs() < 1e-6,
        "tangent clearance should measure ~0, got {measured}"
    );
    assert!(report.has_hard_failure());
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
