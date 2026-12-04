//! Assembly FEM (`datum_fem::assembly`): split cantilevers against beam theory and the
//! one-piece part, contact vs tied ordering, a bolted lap joint opening under a pull,
//! a printed screw's preload, and what is never reported as measured: a joint gap
//! where nothing touches, a preload the mesh cannot apply, a gap that grows under
//! refinement.

mod common;

use common::{box_geo, engine, pla};
use datum_fem::assembly::{
    assembly_convergence, AssemblyAnalysis, AssemblyConvergence, AssemblyProblem, Body, Fastener,
    FastenerKind, InterfaceModel, JOINT_GAP_FLOOR,
};
use datum_fem::{
    CurvatureRefinement, FacetSelector, FemError, Geometry, LoadCase, NoClassifier, PrintModel,
    Problem, Quantity, Settings,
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
            "  {lvl} h={} tets={} defl={:?} gap={:.5} (NaN: none measured) interfaces={} fasteners={:?}",
            s.mesh_size,
            s.elements,
            s.max_deflection().map(|(b, e)| (b, e.value)),
            s.max_joint_gap().map_or(f64::NAN, |g| g.value),
            s.interfaces.len(),
            s.fasteners
                .iter()
                .map(|f| (f.preload, f.force))
                .collect::<Vec<_>>()
        );
        for i in &s.interfaces {
            eprintln!(
                "    {}-{} tied={} area={:.1} closed={:.1} ({} points) gap={:.5} slip={:.5} p={:.3}",
                i.a,
                i.b,
                i.tied,
                i.area,
                i.closed_area,
                i.closed_points,
                i.max_gap.value,
                i.max_slip,
                i.max_pressure
            );
        }
    }
}

/// The cantilever split at mid-span, TIED (`L × B × H`, clamped at x = 0, 10 N down at
/// the tip), analysed at `h`.
fn tied_split_cantilever(h: f64) -> AssemblyAnalysis {
    let case = LoadCase::new("cantilever").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(L),
        [0.0, 0.0, -10.0],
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
    analyze(&problem, h)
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
    let a = tied_split_cantilever(5.0);
    report("tied split cantilever", &a);
    let r = a.result().expect("the tied split cantilever converges");
    // One interface: the split plane, fully tied.
    assert_eq!(a.refined.interfaces.len(), 1);
    let i = &a.refined.interfaces[0];
    assert!(i.tied);
    assert!(rel(i.area, B * H) < 0.01, "split plane area {}", i.area);
    // A tied joint never opens BY THE MODEL: its gap is no measurement, never a `0`.
    assert!(
        r.joint_gap.is_none(),
        "a tied joint measures no gap: {:?}",
        r.joint_gap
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
    let gap = r.joint_gap.expect("the contact lap measures its gap");
    assert!(gap.value > 1e-3, "the joint should open: {}", gap.value);
    let f = &up.refined.fasteners[0];
    assert!(f.force.unwrap() > f.preload.unwrap(), "{f:?}");
    let tied = lap(InterfaceModel::Tied, [0.0, 0.0, 100.0]);
    let t = tied.result().unwrap();
    assert!(t.joint_gap.is_none(), "a tied lap measures no gap");
}

/// Two side-by-side bars `[0, 60] × [0, 10] × [0, 10]` and `[0, 60] × [10 + play, 20 +
/// play] × [0, 10]`, both clamped at x = 0, the first pressed down at its tip: their
/// facing sides are a joint only through the modelled `play`.
fn side_by_side(play: f64, contact_distance: f64) -> AssemblyAnalysis {
    let (m, print) = (pla(), PrintModel::solid());
    let a = geo("Box(1) = {0, 0, 0, 60, 10, 10};\n");
    let b = geo(&format!(
        "Box(1) = {{0, {}, 0, 60, 10, 10}};\n",
        10.0 + play
    ));
    let tip_a = FacetSelector::in_box(
        [60.0 - 1e-6, -1e-6, -1e-6],
        [60.0 + 1e-6, 10.0, 10.0 + 1e-6],
    );
    let case =
        LoadCase::new("side")
            .fix("root", plane_x(0.0))
            .force("tip", tip_a, [0.0, 0.0, -20.0]);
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
        interface: InterfaceModel::Contact { friction: 0.3 },
        bonded: Vec::new(),
        fasteners: Vec::new(),
        contact_distance,
    };
    analyze(&problem, 5.0)
}

// Value: protects=a joint gap is reported only where faces that touch in the design were
// measured; fails_when=the gap starts at 0 mm and only grows, so a joint whose faces all
// have more play than the closed gap (or lie out of the contact distance) reports a
// measured 0 mm and `joint_gap <= x` passes on nothing; why_new=review finding 1;
// seam=assembly_convergence ↔ discharge (W0808); no_claim=the contact solve's numbers.
#[test]
fn a_joint_with_only_play_or_nothing_in_reach_measures_no_gap() {
    // 0.2 mm play inside the 0.3 mm contact distance: a contact joint, but nothing of it
    // touches in the design (the closed gap is 0.1 mm).
    let play = side_by_side(0.2, 0.3);
    report("side by side, 0.2 mm play", &play);
    for s in [&play.coarse, &play.refined] {
        assert_eq!(s.interfaces.len(), 1, "the played faces are a joint");
        let i = &s.interfaces[0];
        assert!(!i.tied && i.closed_points == 0, "{i:?}");
        assert!(s.max_joint_gap().is_none());
    }
    let r = play.result().expect("the played pair converges");
    assert!(r.joint_gap.is_none(), "nothing touches: {:?}", r.joint_gap);
    // Out of reach (0.2 mm apart, 0.15 mm contact distance): no joint at all.
    let apart = side_by_side(0.2, 0.15);
    report("side by side, out of reach", &apart);
    assert!(apart.refined.interfaces.is_empty());
    let r = apart.result().expect("the separate bars converge");
    assert!(r.joint_gap.is_none(), "no joint: {:?}", r.joint_gap);
}

/// A printed screw (r = 3 mm, its thread zone the base's bore) through a `plate` mm
/// plate's clearance hole into a base block, its head on the plate: base `[0, 40] × [0,
/// 20] × [0, 10]` clamped at x = 0, the plate on top, pressed down at its free end.
fn screwed_plate(plate: f64, h: f64) -> Result<AssemblyAnalysis, FemError> {
    let (m, print) = (pla(), PrintModel::solid());
    let top = 10.0 + plate;
    let base = geo("Box(1) = {0, 0, 0, 40, 20, 10};\n\
         Cylinder(2) = {20, 10, 2, 0, 0, 8, 3};\n\
         BooleanDifference{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n");
    let lid = geo(&format!(
        "Box(1) = {{0, 0, 10, 40, 20, {plate}}};\n\
         Cylinder(2) = {{20, 10, 10, 0, 0, {plate}, 3.3}};\n\
         BooleanDifference{{ Volume{{1}}; Delete; }}{{ Volume{{2}}; Delete; }}\n"
    ));
    let screw = geo(&format!(
        "Cylinder(1) = {{20, 10, 3, 0, 0, {}, 3}};\n\
         Cylinder(2) = {{20, 10, {top}, 0, 0, 3, 5}};\n\
         BooleanUnion{{ Volume{{1}}; Delete; }}{{ Volume{{2}}; Delete; }}\n",
        top - 3.0
    ));
    let end = FacetSelector::in_box(
        [40.0 - 1e-6, -1e-6, 10.001],
        [40.0 + 1e-6, 20.0 + 1e-6, top],
    );
    let case =
        LoadCase::new("press")
            .fix("root", plane_x(0.0))
            .force("end", end, [0.0, 0.0, -20.0]);
    let problem = AssemblyProblem {
        bodies: vec![
            Body {
                name: "base",
                geometry: &base,
                material: &m,
                print: &print,
            },
            Body {
                name: "plate",
                geometry: &lid,
                material: &m,
                print: &print,
            },
            Body {
                name: "screw",
                geometry: &screw,
                material: &m,
                print: &print,
            },
        ],
        case: &case,
        interface: InterfaceModel::Contact { friction: 0.3 },
        bonded: Vec::new(),
        fasteners: vec![Fastener {
            name: "screw-1".into(),
            kind: FastenerKind::PrintedScrew {
                screw: 2,
                receiver: 0,
            },
            origin: [20.0, 10.0, 10.0],
            axis: [0.0, 0.0, -1.0],
            engaged: 7.0,
            radius: 3.05,
            tie_tolerance: 0.6,
            preload: 65.0,
        }],
        contact_distance: 0.45,
    };
    engine()
        .keep_work_dirs(std::env::var_os("DATUM_FEM_KEEP").is_some())
        .analyze_assembly_with(&problem, &coarse(h), &mut NoClassifier)
}

// Value: protects=a printed screw's preload is applied under contact or nothing is
// reported as measured; fails_when=a free shank shorter than half an element skips the
// preload with a note only `datum simulate` prints, and the case still reports a
// measured safety factor / joint gap (check / verify PASS); why_new=review finding 2;
// seam=measure_shanks ↔ datum-occt map_error (W0809); no_claim=the preload's value.
#[test]
fn a_printed_screw_the_mesh_cannot_preload_is_no_measurement() {
    // A 2 mm plate: the free shank is 1.6 mm (the head face to the hole entry, less a
    // 10 % margin at each end), shorter than half of h = 4 mm.
    match screwed_plate(2.0, 4.0) {
        Err(FemError::PreloadNotApplied {
            name,
            detail,
            mesh_size,
        }) => {
            assert_eq!(name, "screw-1");
            assert_eq!(mesh_size, 4.0);
            assert!(
                detail.contains("shorter than half an element") && detail.contains("3.200 mm"),
                "{detail}"
            );
        }
        Ok(a) => {
            report("screwed 2 mm plate at h = 4", &a);
            panic!(
                "the unpreloaded screw was reported as a measurement: {:?}",
                a.refined.fasteners
            )
        }
        Err(e) => panic!("expected PreloadNotApplied, got {e}"),
    }
}

// Value: protects=the joint gap converges on its own scale; fails_when=its change is
// divided by the assembly's deflection, so a gap doubling from 0.02 to 0.04 mm on a 1 mm
// cantilever reads as a 2 % change and is reported as settled; why_new=review finding 4;
// seam=assembly_convergence; no_claim=the solver's gap values (they are set here).
#[test]
fn the_joint_gap_converges_on_its_own_scale() {
    let a = tied_split_cantilever(5.0);
    let (m, policy) = (pla(), coarse(5.0).convergence);
    // The same two levels, the split plane a CONTACT joint whose gap is set by hand.
    let with_gap = |gc: f64, gr: f64| {
        let (mut c, mut r) = (a.coarse.clone(), a.refined.clone());
        for (s, g) in [(&mut c, gc), (&mut r, gr)] {
            let i = &mut s.interfaces[0];
            i.tied = false;
            i.closed_points = i.closed_points.max(1);
            i.max_gap.value = g;
        }
        assembly_convergence(&c, &r, &policy, &[&m, &m])
    };
    let defl = a.refined.max_deflection().unwrap().1.value;
    assert!(defl > 1.0, "a compliant cantilever: {defl}");
    // 0.02 → 0.04 mm doubles: not converged, whatever the deflection.
    match with_gap(0.02, 0.04) {
        AssemblyConvergence::NonConverged { body: None, detail } => {
            assert_eq!(detail.quantity, Quantity::JointGap);
            assert!((detail.relative_change - 0.02 / JOINT_GAP_FLOOR).abs() < 1e-9);
        }
        other => panic!("a doubling gap converged: {other:?}"),
    }
    // A gap growing 10 % (0.20 → 0.22 mm) is no settled value either.
    assert!(matches!(
        with_gap(0.2, 0.22),
        AssemblyConvergence::NonConverged { body: None, .. }
    ));
    // Micrometre noise below the floor (0.0086 → 0.0095 mm, the bolted lap's levels) and
    // a gap that shrinks are converged, reported as the larger level.
    for (gc, gr) in [(0.0086, 0.0095), (0.1, 0.09)] {
        match with_gap(gc, gr) {
            AssemblyConvergence::Converged(rep) => {
                assert_eq!(rep.joint_gap.map(|g| g.value), Some(gc.max(gr)));
            }
            other => panic!("{gc} -> {gr}: {other:?}"),
        }
    }
}
