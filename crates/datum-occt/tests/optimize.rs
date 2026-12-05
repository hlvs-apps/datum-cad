//! End-to-end Milestone-5 OPTIMIZER tests against the REAL OCCT kernel.
//!
//! The optimizer engine ([`datum_core::optimize`]) is unit-tested in `datum-core`
//! with scripted fake backends (no OCCT). These tests close the loop with the
//! actual b-rep kernel: the param-override compile + the discharge engine as the
//! feasibility oracle, and the `volume` measurement for the mass objective, all
//! measured on real geometry built by [`OcctBackend`].
//!
//! Per the design doc's determinism caveat, every measured-value assertion uses a
//! TOLERANCE BAND, never bit-exact equality — OCCT geometry is not guaranteed
//! bit-reproducible across platforms.

use datum_core::material::material_by_name;
use datum_core::optimize::{
    feasibility_at, optimize, select_material, Direction, Feasibility, MaterialConstraint,
    MaterialObjective, MaterialOutcome, Objective, ObjectiveKind, OptimizeConfig, OptimizeOutcome,
};
use datum_core::pipeline::CompileInput;
use datum_occt::OcctBackend;

/// The shipped parametric-clearance example: a gear pair whose blanks are drawn
/// `2*blank_under` under their pitch diameters, meshed at the true center distance
/// (48mm). The surface clearance between the two blanks is `2*blank_under`, so
/// `clearance(g1, g2) >= 1.0mm` holds iff `blank_under >= 0.5mm`.
const OPTIMIZE_CLEARANCE: &str = include_str!("../../../examples/optimize_clearance.datum");

/// The shipped fixed-geometry bushing for material selection (a 20mm tube over a
/// 12mm bore, 15mm tall — volume ~3015 mm³).
const OPTIMIZE_MATERIAL: &str = include_str!("../../../examples/optimize_material.datum");

#[test]
fn optimizer_finds_the_clearance_boundary_against_real_geometry() {
    // Minimize `blank_under` over [0.1, 3.0]: the smallest feasible value is the one
    // where the measured clearance (2*blank_under) just meets the 1.0mm floor, i.e.
    // blank_under ~= 0.5mm. The determinism band nudges the confident-pass threshold
    // a hair above 0.5; assert a tolerance band, never bit-exact.
    let config = OptimizeConfig::new(
        OPTIMIZE_CLEARANCE,
        "blank_under",
        0.1,
        3.0,
        Objective::minimize_param(),
    );
    let outcome = optimize(&config, &mut OcctBackend::new);
    let p = outcome
        .point()
        .expect("a feasible optimum against real geometry");
    assert!(
        (p.value - 0.5).abs() < 0.05,
        "thinnest feasible blank_under should be ~0.5mm, got {}",
        p.value
    );
    assert_eq!(p.feasibility, Feasibility::Feasible);
}

#[test]
fn the_optimum_is_feasible_and_just_below_it_is_not() {
    // The milestone's core invariant: re-running with the optimized value PASSES,
    // and a value just below it FAILS — verified against the real kernel.
    let config = OptimizeConfig::new(
        OPTIMIZE_CLEARANCE,
        "blank_under",
        0.1,
        3.0,
        Objective::minimize_param(),
    );
    let mut make = OcctBackend::new;
    let outcome = optimize(&config, &mut make);
    let p = outcome.point().expect("a feasible optimum");

    // The optimum is FEASIBLE.
    assert_eq!(
        feasibility_at(&config, p.value, &mut make),
        Feasibility::Feasible,
        "the returned optimum must be feasible"
    );
    // A clearly-smaller value (0.3mm => 0.6mm clearance < 1.0mm) is INFEASIBLE.
    assert_eq!(
        feasibility_at(&config, 0.3, &mut make),
        Feasibility::Infeasible,
        "a value below the boundary must hard-fail the clearance obligation"
    );
}

#[test]
fn an_impossible_clearance_range_reports_no_feasible_value() {
    // A range entirely below the boundary (clearance < 1.0mm throughout) must
    // report NO feasible value — never a false feasible — against real geometry.
    let config = OptimizeConfig::new(
        OPTIMIZE_CLEARANCE,
        "blank_under",
        0.1,
        0.4,
        Objective::minimize_param(),
    );
    let outcome = optimize(&config, &mut OcctBackend::new);
    assert!(
        !outcome.is_found(),
        "an impossible range must yield no solution"
    );
    match outcome {
        OptimizeOutcome::NoFeasible(_) => {}
        other => panic!("expected NoFeasible, got {other:?}"),
    }
}

#[test]
fn mass_objective_minimizes_real_measured_material() {
    // Vary `outer_d` on the bushing and MINIMIZE PLA mass (volume * density). The
    // bushing has no OBLIGATION, but it IS a bored cylinder (12mm bore) printed on
    // `fdm`, so the design-for-manufacture min-wall rule applies: the wall
    // (outer_d - 12)/2 must be >= fdm's 1.2mm, i.e. outer_d >= 14.4mm — anything
    // thinner is rejected at COMPILE time as unmanufacturable. The least material is
    // therefore the thinnest MANUFACTURABLE wall, outer_d = 14.4mm. The optimizer
    // returns that buildability boundary with a real measured mass (a tolerance
    // band, never bit-exact).
    let pla = *material_by_name("PLA").expect("PLA is tabulated");
    let config = OptimizeConfig {
        input: CompileInput::Source(OPTIMIZE_MATERIAL),
        variable: "outer_d".to_string(),
        lo: 13.0,
        hi: 25.0,
        objective: Objective {
            direction: Direction::Minimize,
            kind: ObjectiveKind::Mass(pla),
        },
        dimension: datum_core::units::Dimension::Length,
    };
    let outcome = optimize(&config, &mut OcctBackend::new);
    let p = outcome.point().expect("a feasible mass optimum");
    assert!(
        (p.value - 14.4).abs() < 0.05,
        "min PLA mass should pick the thinnest MANUFACTURABLE outer_d (14.4mm, an \
         fdm-min 1.2mm wall over the 12mm bore), got {}",
        p.value
    );
    // The reported objective is a real, positive measured mass.
    let mass = p.objective.expect("a measured mass");
    assert!(mass > 0.0, "mass must be positive, got {mass}");
}

#[test]
fn material_selection_picks_a_real_material_for_the_measured_volume() {
    // The bushing's volume (~3015 mm³ ~ 3.0 cm³) measured by OCCT: with a 30 g
    // budget every tabulated material qualifies (steel ~24 g is the heaviest), and
    // the cheapest by relative cost is a polymer (ABS / PLA). The volume is REAL —
    // never fabricated.
    let outcome = select_material(
        CompileInput::Source(OPTIMIZE_MATERIAL),
        MaterialConstraint::MassBudgetGrams(30.0),
        MaterialObjective::MinCost,
        &mut OcctBackend::new(),
    );
    let choice = outcome.choice().expect("a material meets the 30g budget");
    // ABS (cost 1.0, density 1.04) is the cheapest by relative cost.
    assert_eq!(choice.material.name, "ABS");
    let mass = choice.mass_grams.expect("a measured mass");
    assert!(
        mass > 2.5 && mass < 4.0,
        "ABS mass for ~3 cm³ should be ~3.1 g, got {mass}"
    );
}

#[test]
fn material_selection_reports_no_material_when_the_budget_is_too_tight() {
    // A 1 g budget on a ~3 cm³ part: even the lightest material (ABS, ~3.1 g)
    // exceeds it. Report no material — never a fabricated qualifying choice.
    let outcome = select_material(
        CompileInput::Source(OPTIMIZE_MATERIAL),
        MaterialConstraint::MassBudgetGrams(1.0),
        MaterialObjective::MinCost,
        &mut OcctBackend::new(),
    );
    match outcome {
        MaterialOutcome::None(_) => {}
        MaterialOutcome::Chosen(c) => panic!("no material should meet a 1g budget, got {:?}", c),
    }
}

#[test]
fn the_occt_backed_search_is_deterministic_within_a_band() {
    // Two independent searches of the same config agree on the optimum within a
    // tolerance band — never asserted bit-exact (the determinism caveat).
    let config = OptimizeConfig::new(
        OPTIMIZE_CLEARANCE,
        "blank_under",
        0.1,
        3.0,
        Objective::minimize_param(),
    );
    let o1 = optimize(&config, &mut OcctBackend::new);
    let o2 = optimize(&config, &mut OcctBackend::new);
    let p1 = o1.point().expect("optimum 1");
    let p2 = o2.point().expect("optimum 2");
    assert_eq!(p1.feasibility, p2.feasibility);
    assert!(
        (p1.value - p2.value).abs() < 1e-6,
        "two searches should agree within a band, got {} and {}",
        p1.value,
        p2.value
    );
}
