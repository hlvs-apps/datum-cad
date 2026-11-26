//! Analytic benchmarks: end-to-end gmsh → ccx → parse correctness, load
//! scaling, boundary conditions, element order and units (mm, N, MPa).
//!
//! Tolerances (and why):
//! * Tension bar, mid-length σ_xx vs F/A: 1 %. The field is uniform away from
//!   the clamp; second-order tets reproduce it to solver round-off.
//! * Tension bar, tip displacement vs FL/EA: 2 %. The all-DOF clamp also
//!   suppresses the Poisson contraction at the root, which stiffens the bar
//!   slightly (measured −0.5 %).
//! * Tension bar, reported max von Mises vs F/A: 10 %. Outside the fixture
//!   exclusion zone (one mesh size) the clamp's local disturbance has not
//!   fully decayed (measured +4…8 %).
//! * Cantilever tip deflection vs PL³/3EI: 3 %. Euler–Bernoulli neglects shear
//!   deformation (+0.8 % at L/h = 10) and the clamp's Poisson constraint
//!   (−1 %); Tet10 with 2–3 elements through the depth is within ~1 %.
//! * Cantilever top-fibre σ_xx vs 6P(L−x)/(b·h²) for 20 ≤ x ≤ 80 mm: 5 %.
//! * Cantilever reported max stress vs the beam-theory bending stress at the
//!   reported location: 5 % (it sits just outside the exclusion zone at the
//!   root, so it is the root bending stress within one mesh size).

mod common;

use common::*;
use datum_fem::*;

const L: f64 = 100.0;
const B: f64 = 10.0;
const H: f64 = 10.0;

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

fn report(name: &str, a: &Analysis) {
    for (lvl, s) in [("h", &a.coarse), ("h*r", &a.refined)] {
        eprintln!(
            "[timing] {name} {lvl}={:.2} mm: {} nodes, {} tets, mesh {:.3} s, setup {:.3} s, solve {:.3} s, post {:.3} s",
            s.mesh_size,
            s.nodes,
            s.elements,
            s.timings.mesh.as_secs_f64(),
            s.timings.setup.as_secs_f64(),
            s.timings.solve.as_secs_f64(),
            s.timings.post.as_secs_f64()
        );
    }
    eprintln!(
        "[timing] {name} total {:.3} s, convergence {:?}",
        a.elapsed.as_secs_f64(),
        a.convergence
    );
}

fn solid_problem<'a>(
    geometry: &'a Geometry,
    case: &'a LoadCase,
    m: &'a Material,
    p: &'a PrintModel,
) -> Problem<'a> {
    Problem {
        geometry,
        case,
        material: m,
        print: p,
    }
}

fn tension(geometry: &Geometry) -> Analysis {
    let case = LoadCase::new("tension").fix("root", plane_x(0.0)).force(
        "end",
        plane_x(L),
        [1000.0, 0.0, 0.0],
    );
    let (m, print) = (pla(), PrintModel::solid());
    engine()
        .analyze(
            &solid_problem(geometry, &case, &m, &print),
            &Settings::with_mesh_size(5.0),
        )
        .unwrap()
}

fn check_tension(a: &Analysis) {
    let r = a.result().expect("a smooth tension bar converges");
    assert_eq!(r.bound, Bound::Settled);
    let sol = &a.refined;
    let sigma = 1000.0 / (B * H);
    let delta = 1000.0 * L / (pla().youngs_modulus * B * H);
    let f = &sol.field;
    let mut checked = 0;
    for (i, p) in f.mesh.nodes.iter().enumerate() {
        if p[0] >= 20.0 && p[0] <= 80.0 {
            assert!(
                rel(f.stress[i][0], sigma) < 0.01,
                "σxx {} at {p:?}",
                f.stress[i][0]
            );
            checked += 1;
        }
    }
    assert!(checked > 100, "only {checked} probe nodes");
    let tip: Vec<f64> = f
        .mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - L).abs() < 1e-9)
        .map(|(i, _)| f.displacement[i][0])
        .collect();
    let mean = tip.iter().sum::<f64>() / tip.len() as f64;
    assert!(rel(mean, delta) < 0.02, "tip u {mean} vs FL/EA {delta}");
    // Outside the clamp-rim zone the field is F/A (10 %: the clamp's
    // disturbance at one mesh size from the rim).
    assert!(
        rel(a.refined.max_von_mises.value, sigma) < 0.10,
        "gated max vM {}",
        a.refined.max_von_mises.value
    );
    // The reported whole-part value is never below F/A, and the safety factor
    // never above the nominal S_xy / (F/A); the clamp rim's Poisson
    // constraint raises them, flagged.
    assert!(
        r.max_von_mises.value >= 0.99 * sigma && r.max_von_mises.value <= 1.3 * sigma,
        "reported max vM {}",
        r.max_von_mises.value
    );
    assert!(r.safety_factor.value <= pla().tensile_strength_xy / sigma);
    if r.safety_factor.at_fixture_rim {
        assert!(r.fixture_rim_governs);
    }
    assert!(rel(r.max_deflection.value, delta) < 0.03);
    // Every requested newton reached free nodes.
    let applied = sol.forces[0].applied;
    assert!(
        (applied[0] - 1000.0).abs() < 1e-9 && applied[1].abs() < 1e-9 && applied[2].abs() < 1e-9
    );
    assert_eq!(sol.fixtures[0].facets, sol.forces[0].facets);
    assert!((sol.fixtures[0].area - B * H).abs() < 1e-9);
}

#[test]
fn tension_bar_matches_f_over_a_and_fl_over_ea() {
    let a = tension(&box_geo(L, B, H));
    report("tension bar (geo)", &a);
    check_tension(&a);
}

/// The production path feeds STEP bytes: export the same bar to STEP with
/// gmsh/OCC and run the identical case through `Geometry::Step`.
#[test]
fn tension_bar_from_step_bytes() {
    let dir = work_root().join("step-export");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        dir.join("bar.geo"),
        format!("SetFactory(\"OpenCASCADE\");\nBox(1) = {{0, 0, 0, {L}, {B}, {H}}};\nSave \"bar.step\";\n"),
    )
    .unwrap();
    let status = std::process::Command::new(&tools().gmsh.path)
        .current_dir(&dir)
        .args(["bar.geo", "-0", "-nt", "1"])
        .output()
        .unwrap();
    assert!(
        status.status.success(),
        "{}",
        String::from_utf8_lossy(&status.stdout)
    );
    let step = Geometry::step_file(dir.join("bar.step")).unwrap();
    assert!(step.content_bytes().starts_with(b"ISO-10303-21"));
    let a = tension(&step);
    report("tension bar (step)", &a);
    check_tension(&a);
}

#[test]
fn cantilever_matches_beam_theory() {
    let p = 10.0;
    let case = LoadCase::new("cantilever").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(L),
        [0.0, 0.0, -p],
    );
    let g = box_geo(L, B, H);
    let (m, print) = (pla(), PrintModel::solid());
    let a = engine()
        .analyze(
            &solid_problem(&g, &case, &m, &print),
            &Settings::with_mesh_size(5.0),
        )
        .unwrap();
    report("cantilever", &a);
    let r = a
        .result()
        .expect("a cantilever away from its clamp converges");
    assert_eq!(r.bound, Bound::Settled);
    let sol = &a.refined;
    let i = B * H * H * H / 12.0;
    let tip_analytic = p * L * L * L / (3.0 * m.youngs_modulus * i);
    let f = &sol.field;
    let tip: Vec<f64> = f
        .mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, q)| (q[0] - L).abs() < 1e-9)
        .map(|(k, _)| f.displacement[k][2])
        .collect();
    let tip_mean = tip.iter().sum::<f64>() / tip.len() as f64;
    assert!(tip_mean < 0.0);
    assert!(
        rel(-tip_mean, tip_analytic) < 0.03,
        "tip {tip_mean} vs PL³/3EI {tip_analytic}"
    );
    assert!(rel(r.max_deflection.value, tip_analytic) < 0.03);
    assert!((r.max_deflection.location[0] - L).abs() < 1e-9);

    // Top fibre (z = H) is in tension: σxx = 6P(L−x)/(b·h²).
    let bending = |x: f64| 6.0 * p * (L - x) / (B * H * H);
    let mut worst: f64 = 0.0;
    let mut probes = 0;
    for (k, q) in f.mesh.nodes.iter().enumerate() {
        if (q[2] - H).abs() < 1e-9 && q[0] >= 20.0 && q[0] <= 80.0 {
            worst = worst.max(rel(f.stress[k][0], bending(q[0])));
            probes += 1;
        }
    }
    assert!(probes > 20, "only {probes} top-fibre probes");
    assert!(worst < 0.05, "worst top-fibre σxx error {worst}");

    // Root bending stress: the reported max is the whole-part maximum
    // (fixture rim included), so it is never below the beam-theory root
    // stress (3 %: discretization); the clamp rim's Poisson constraint may
    // raise it (≤ 25 %).
    let mx = r.max_von_mises;
    assert!(
        mx.value >= 0.97 * bending(0.0) && mx.value <= 1.25 * bending(0.0),
        "reported max {} vs root stress {}",
        mx.value,
        bending(0.0)
    );
    assert!(
        mx.location[0] <= a.coarse.mesh_size,
        "max at {:?}",
        mx.location
    );
    // The safety factor never exceeds the beam-theory one (3 % slack).
    assert!(r.safety_factor.value <= m.tensile_strength_xy / (0.97 * bending(0.0)));
    assert!(r.safety_factor.value <= m.tensile_strength_xy / mx.value + 1e-12);
}

/// Reviewer probe (fixture exclusion): a 20 mm cantilever, 10×10, 100 N tip
/// load: beam-theory root stress 12.0 MPa, SF 50 / 12 = 4.17. Excluding the
/// whole clamp neighbourhood used to report 9.41 MPa / SF 5.31 at h = 4 and
/// 10.42 MPa / SF 4.80 at h = 2 (unsafe), and the gate agreed. The reported
/// stress must now never fall below the root stress, the safety factor
/// never above the beam-theory one, and a clamp-rim value must be flagged.
#[test]
fn short_cantilever_never_under_reports_the_root_stress() {
    let (l, p) = (20.0, 100.0);
    let root = 6.0 * p * l / (B * H * H);
    assert!((root - 12.0).abs() < 1e-12);
    let g = box_geo(l, B, H);
    let case = LoadCase::new("short cantilever")
        .fix("root", plane_x(0.0))
        .force("tip", plane_x(l), [0.0, 0.0, -p]);
    let (m, print) = (pla(), PrintModel::solid());
    for h in [4.0, 2.0] {
        let a = engine()
            .analyze(
                &solid_problem(&g, &case, &m, &print),
                &Settings::with_mesh_size(h),
            )
            .unwrap();
        report(&format!("short cantilever h={h}"), &a);
        let r = a.result().expect("accepted");
        assert!(
            r.max_von_mises.value >= 0.97 * root,
            "h = {h}: reported {} < root stress {root}",
            r.max_von_mises.value
        );
        assert!(
            r.safety_factor.value <= m.tensile_strength_xy / (0.97 * root),
            "h = {h}: SF {} above beam theory {}",
            r.safety_factor.value,
            m.tensile_strength_xy / root
        );
        // The governing value sits on the idealized clamp's rim: flagged.
        assert!(r.fixture_rim_governs, "h = {h}: {:?}", r.safety_factor);
        assert!(a.refined.excluded_nodes > 0);
        assert!(a.refined.rim_max_von_mises.is_some());
    }
}
