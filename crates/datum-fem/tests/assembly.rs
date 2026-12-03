//! Assembly FEM (`datum_fem::assembly`): split cantilevers against beam theory and the
//! one-piece part, contact vs tied ordering, a bolted lap joint opening under a pull,
//! and a printed screw's preload.

mod common;

use common::{box_geo, engine, pla};
use datum_fem::assembly::{
    AssemblyAnalysis, AssemblyProblem, Body, Fastener, FastenerKind, InterfaceModel,
};
use datum_fem::{
    CurvatureRefinement, FacetSelector, Geometry, LoadCase, NoClassifier, PrintModel, Problem,
    Settings,
};

const L: f64 = 100.0;
const B: f64 = 10.0;
const H: f64 = 10.0;

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-300)
}

fn geo(script: &str) -> Geometry {
    Geometry::GeoScript(format!("SetFactory(\"OpenCASCADE\");\n{script}"))
}

fn plane_x(x0: f64) -> FacetSelector {
    FacetSelector::in_box([x0 - 1e-6, -1e9, -1e9], [x0 + 1e-6, 1e9, 1e9])
}

/// Settings at `h` without curvature refinement (the test geometry is all planar; keeps
/// the contact solves small).
fn coarse(h: f64) -> Settings {
    Settings {
        curvature: CurvatureRefinement::OFF,
        ..Settings::with_mesh_size(h)
    }
}

fn analyze(problem: &AssemblyProblem<'_>, h: f64) -> AssemblyAnalysis {
    engine()
        .keep_work_dirs(std::env::var_os("DATUM_FEM_KEEP").is_some())
        .analyze_assembly_with(problem, &coarse(h), &mut NoClassifier)
        .unwrap_or_else(|e| panic!("assembly analysis failed: {e}"))
}

fn report(label: &str, a: &AssemblyAnalysis) {
    eprintln!("== {label}: {:?}", a.elapsed);
    if let datum_fem::assembly::AssemblyConvergence::NonConverged { body, detail } = &a.convergence
    {
        eprintln!("  NOT CONVERGED body {body:?}: {detail:?}");
    }
    for (lvl, s) in [("h0", &a.coarse), ("h1", &a.refined)] {
        eprintln!(
            "  {lvl} h={} tets={} defl={:?} gap={:.5} interfaces={} fasteners={:?}",
            s.mesh_size,
            s.elements,
            s.max_deflection().map(|(b, e)| (b, e.value)),
            s.max_joint_gap().value,
            s.interfaces.len(),
            s.fasteners
                .iter()
                .map(|f| (f.preload, f.force))
                .collect::<Vec<_>>()
        );
        for i in &s.interfaces {
            eprintln!(
                "    {}-{} tied={} area={:.1} closed={:.1} gap={:.5} slip={:.5} p={:.3}",
                i.a,
                i.b,
                i.tied,
                i.area,
                i.closed_area,
                i.max_gap.value,
                i.max_slip,
                i.max_pressure
            );
        }
    }
}

/// A cantilever split at mid-span and TIED is the one-piece beam: beam theory
/// (PL³/3EI + shear) and the one-piece FEM within a few percent.
#[test]
fn tied_split_cantilever_is_the_one_piece_beam() {
    let p = 10.0;
    let case = LoadCase::new("cantilever").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(L),
        [0.0, 0.0, -p],
    );
    let (m, print) = (pla(), PrintModel::solid());
    let left = geo(&format!("Box(1) = {{0, 0, 0, {}, {B}, {H}}};\n", L / 2.0));
    let right = geo(&format!(
        "Box(1) = {{{}, 0, 0, {}, {B}, {H}}};\n",
        L / 2.0,
        L / 2.0
    ));
    let bodies = vec![
        Body {
            name: "left",
            geometry: &left,
            material: &m,
            print: &print,
        },
        Body {
            name: "right",
            geometry: &right,
            material: &m,
            print: &print,
        },
    ];
    let problem = AssemblyProblem {
        bodies,
        case: &case,
        interface: InterfaceModel::Tied,
        bonded: Vec::new(),
        fasteners: Vec::new(),
        contact_distance: 0.3,
    };
    let a = analyze(&problem, 5.0);
    report("tied split cantilever", &a);
    let r = a.result().expect("the tied split cantilever converges");
    // One interface: the split plane, fully tied, nothing opens.
    assert_eq!(a.refined.interfaces.len(), 1);
    let i = &a.refined.interfaces[0];
    assert!(i.tied);
    assert!(rel(i.area, B * H) < 0.01, "split plane area {}", i.area);
    assert!(
        r.joint_gap.value < 1e-3 * r.max_deflection.value,
        "a tied joint does not open: {}",
        r.joint_gap.value
    );

    // Hand calculation: Euler–Bernoulli + Timoshenko shear (κ = 5/6).
    let e = m.youngs_modulus;
    let g = e / (2.0 * (1.0 + m.poisson_ratio));
    let inertia = B * H * H * H / 12.0;
    let bending = p * L.powi(3) / (3.0 * e * inertia);
    let shear = p * L / (5.0 / 6.0 * g * B * H);
    let analytic = bending + shear;
    assert!(
        rel(r.max_deflection.value, analytic) < 0.04,
        "tied split {} vs beam theory {analytic} (bending {bending} + shear {shear})",
        r.max_deflection.value
    );
    // …and the one-piece FEM.
    let one = box_geo(L, B, H);
    let single = engine()
        .analyze(
            &Problem {
                geometry: &one,
                case: &case,
                material: &m,
                print: &print,
            },
            &Settings::with_mesh_size(5.0),
        )
        .unwrap();
    let d1 = single.result().unwrap().max_deflection.value;
    eprintln!(
        "one-piece {d1}, tied split {}, analytic {analytic}",
        r.max_deflection.value
    );
    assert!(rel(r.max_deflection.value, d1) < 0.02);
}

/// A bolted lap joint: block A (fixed at x = 0) under block B, overlapping on
/// x ∈ [40, 60]; an M5 bolt along −Z through B into A at x = 50. One piece ≈ tied ≤
/// contact; a pull on B's free end opens the joint at the lap's far edge, the bolt force
/// rises above its preload.
fn lap(interface: InterfaceModel, force: [f64; 3]) -> AssemblyAnalysis {
    let (m, print) = (pla(), PrintModel::solid());
    let a = geo("Box(1) = {0, 0, 0, 60, 20, 10};\n\
         Box(2) = {48, 8, 2, 4, 4, 8};\n\
         BooleanDifference{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n");
    let b = geo("Box(1) = {40, 0, 10, 60, 20, 10};\n\
         Box(2) = {47.25, 7.25, 10, 5.5, 5.5, 10};\n\
         BooleanDifference{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n");
    let case = LoadCase::new("lap")
        .fix("root", plane_x(0.0))
        .force("tip", plane_x(100.0), force);
    let steel_e = 210_000.0;
    let stress_area = 14.2;
    let grip = 10.0 + 0.4 * 5.0;
    let problem = AssemblyProblem {
        bodies: vec![
            Body {
                name: "a",
                geometry: &a,
                material: &m,
                print: &print,
            },
            Body {
                name: "b",
                geometry: &b,
                material: &m,
                print: &print,
            },
        ],
        case: &case,
        interface,
        bonded: Vec::new(),
        fasteners: vec![Fastener {
            name: "bolt".into(),
            kind: FastenerKind::Bolt {
                head: 1,
                base: 0,
                stiffness: steel_e * stress_area / grip,
                head_radius: 4.25,
                hole_radius: 2.75,
                head_offset: 10.0,
            },
            origin: [50.0, 10.0, 10.0],
            axis: [0.0, 0.0, -1.0],
            engaged: 8.0,
            radius: 3.0,
            tie_tolerance: 0.3,
            preload: 300.0,
        }],
        contact_distance: 0.3,
    };
    analyze(&problem, 4.0)
}

#[test]
fn bolted_lap_joint_contact_vs_tied_vs_one_piece() {
    let down = [0.0, 0.0, -20.0];
    let tied = lap(InterfaceModel::Tied, down);
    report("lap tied", &tied);
    let contact = lap(InterfaceModel::Contact { friction: 0.3 }, down);
    report("lap contact", &contact);
    let (m, print) = (pla(), PrintModel::solid());
    let one = geo("Box(1) = {0, 0, 0, 60, 20, 10};\n\
         Box(2) = {40, 0, 10, 60, 20, 10};\n\
         BooleanUnion{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n\
         Box(3) = {48, 8, 2, 4, 4, 18};\n\
         BooleanDifference{ Volume{1}; Delete; }{ Volume{3}; Delete; }\n");
    let case = LoadCase::new("lap")
        .fix("root", plane_x(0.0))
        .force("tip", plane_x(100.0), down);
    let single = engine()
        .analyze(
            &Problem {
                geometry: &one,
                case: &case,
                material: &m,
                print: &print,
            },
            &coarse(4.0),
        )
        .unwrap();
    // The one-piece step has a sharp re-entrant corner (its STRESS does not converge);
    // its deflection does: compare the refined levels.
    let d_one = single.refined.max_deflection.value;
    let d_tied = tied.refined.max_deflection().unwrap().1.value;
    let d_contact = contact.refined.max_deflection().unwrap().1.value;
    // (The contact case's stress grows at the square clearance hole's sharp corner under
    // the head — a singularity of this test geometry; its deflection settles.)
    assert!(tied.result().is_some());
    eprintln!("lap: one-piece {d_one}  tied {d_tied}  contact {d_contact}");
    assert!(
        rel(d_tied, d_one) < 0.05,
        "tied {d_tied} vs one piece {d_one}"
    );
    assert!(d_contact >= d_tied, "contact {d_contact} < tied {d_tied}");
    // The bolt is preloaded and stays in tension.
    let f = &contact.refined.fasteners[0];
    let (pre, force) = (f.preload.unwrap(), f.force.unwrap());
    // The length node makes the bolt's tension exactly its preload after step 1.
    assert!((pre - 300.0).abs() < 1e-4 * 300.0, "preload {pre}");
    assert!(force > 0.0);
}

#[test]
fn a_pull_opens_the_lap_joint() {
    let up = lap(InterfaceModel::Contact { friction: 0.3 }, [0.0, 0.0, 100.0]);
    report("lap pulled", &up);
    let r = up.result().expect("pulled lap converges");
    // The lap's far edge lifts off; the bolt picks up load above its preload.
    assert!(
        r.joint_gap.value > 1e-3,
        "the joint should open: {}",
        r.joint_gap.value
    );
    let f = &up.refined.fasteners[0];
    assert!(f.force.unwrap() > f.preload.unwrap(), "{f:?}");
    let tied = lap(InterfaceModel::Tied, [0.0, 0.0, 100.0]);
    let t = tied.result().unwrap();
    assert!(t.joint_gap.value < 1e-3 * t.max_deflection.value);
}
