//! Assembly FEM (`datum_fem::assembly`): split cantilevers against beam theory and the
//! one-piece part, contact vs tied ordering, a bolted lap joint opening under a pull,
//! a printed screw's preload, and what is never reported as measured: a joint gap
//! where nothing touches, a preload the mesh cannot apply, a gap that grows under
//! refinement (also on a stiff assembly). Printed screws without a flat head on the
//! clamped member (a shoulder seated at the hole entry, a countersunk head) run under
//! `tied()` and are INDETERMINATE under a preloaded `contact()`; only a screw that
//! touches nothing is rejected.

mod common;

use std::time::Duration;

use common::{box_geo, engine, pla};
use datum_fem::assembly::{
    assembly_convergence, AssemblyAnalysis, AssemblyConvergence, AssemblyProblem, Body, Fastener,
    FastenerKind, InterfaceModel, JOINT_GAP_FLOOR,
};
use datum_fem::{
    CurvatureRefinement, FacetSelector, FemError, Geometry, Limits, LoadCase, NoClassifier,
    PrintModel, Problem, Quantity, Settings,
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
/// the contact solves small), and time enough for them on a machine shared with others.
fn coarse(h: f64) -> Settings {
    Settings {
        curvature: CurvatureRefinement::OFF,
        limits: Limits {
            timeout: Duration::from_secs(3000),
            ..Limits::default()
        },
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
    eprintln!("== {label}: {:?} ({})", a.elapsed, a.solver_work);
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

/// The cantilever split at mid-span, TIED (`L × B × H`, clamped at x = 0, loaded at
/// the tip), analysed at `h`.
fn tied_split_cantilever(h: f64, load: f64) -> AssemblyAnalysis {
    let case = LoadCase::new("cantilever").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(L),
        [0.0, 0.0, -load],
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
    let a = tied_split_cantilever(5.0, 10.0);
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

#[test]
fn tied_cantilever_deflection_scales_with_small_load() {
    let deflection = |load| {
        let assembly = tied_split_cantilever(5.0, load);
        assembly.result().unwrap().max_deflection.value
    };
    let expected = 1e-3 * deflection(1e-6);
    let measured = deflection(1e-9);
    assert!(expected > 0.0);
    assert!(
        rel(measured, expected) < 1e-6,
        "small load: {measured} vs {expected}"
    );
}

// Fix only the outward face on the fixture block (the loaded block has an
// opposing face at the same x). The loaded member must reach the fixture
// through the bond in either member order.
#[test]
fn tied_interface_transmits_a_fixture_in_either_member_order() {
    let (m, print) = (pla(), PrintModel::solid());
    let fixture = geo("Box(1) = {0, 0, 0, 10, 10, 10};");
    let loaded = geo("Box(1) = {10, 0, 0, 30, 10, 10};");
    let support = FacetSelector::predicate("fixture-facing-side", |f| {
        (f.centroid[0] - 10.0).abs() < 1e-6 && f.normal[0] > 0.99
    });
    let case = LoadCase::new("interface-fixture")
        .fix("support", support)
        .force("tip", plane_x(40.0), [30.0, 0.0, 0.0]);
    let run = |case: &LoadCase, order: [(&str, &Geometry); 2]| {
        let problem = AssemblyProblem {
            bodies: order
                .into_iter()
                .map(|(name, geometry)| Body {
                    name,
                    geometry,
                    material: &m,
                    print: &print,
                })
                .collect(),
            case,
            interface: InterfaceModel::Tied,
            bonded: Vec::new(),
            fasteners: Vec::new(),
            contact_distance: 0.3,
        };
        analyze(&problem, 4.0)
            .refined
            .max_deflection()
            .unwrap()
            .1
            .value
    };
    let fixture_first = run(&case, [("fixture", &fixture), ("loaded", &loaded)]);
    let fixture_second = run(&case, [("loaded", &loaded), ("fixture", &fixture)]);
    let axial_deflection = 30.0 * 30.0 / (100.0 * m.youngs_modulus);
    assert!(
        rel(fixture_first, axial_deflection) < 0.05,
        "{fixture_first}"
    );
    assert!(
        rel(fixture_second, fixture_first) < 0.02,
        "{fixture_second} vs {fixture_first}"
    );

    // Some nodes on the loaded side are now fixed directly. Their tie rows are
    // redundant because the fixture already holds the whole opposing face.
    let partial = case.fix(
        "partial support on the loaded face",
        FacetSelector::predicate("loaded-facing-side-partial", |f| {
            (f.centroid[0] - 10.0).abs() < 1e-6 && f.normal[0] < -0.99 && f.centroid[1] < 5.0
        }),
    );
    let both_sides = run(&partial, [("fixture", &fixture), ("loaded", &loaded)]);
    assert!(
        rel(both_sides, fixture_first) < 1e-8,
        "{both_sides} vs {fixture_first}"
    );
}

/// A bolted lap joint: block A (fixed at x = 0) under block B, overlapping on
/// x ∈ [40, 60]; an M5 bolt along −Z through B into A at x = 50. One piece ≈ tied ≤
/// contact; a pull on B's free end opens the joint at the lap's far edge, the bolt force
/// rises above its preload. Meshed at `h`: at 4 mm the pulled lap's stresses settle too, at
/// 5 mm its deflections and bolt forces do in less than half the time.
fn lap(interface: InterfaceModel, force: [f64; 3], preload: f64, h: f64) -> AssemblyAnalysis {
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
            preload,
        }],
        contact_distance: 0.3,
    };
    analyze(&problem, h)
}

#[test]
fn bolted_lap_joint_contact_vs_tied_vs_one_piece() {
    let down = [0.0, 0.0, -20.0];
    let tied = lap(InterfaceModel::Tied, down, 300.0, 5.0);
    report("lap tied", &tied);
    let contact = lap(InterfaceModel::Contact { friction: 0.3 }, down, 300.0, 5.0);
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
            &coarse(5.0),
        )
        .unwrap();
    // The one-piece step has a sharp re-entrant corner (its STRESS does not converge);
    // its deflection does: compare the refined levels.
    let d_one = single.refined.max_deflection.value;
    let d_tied = tied.refined.max_deflection().unwrap().1.value;
    let d_contact = contact.refined.max_deflection().unwrap().1.value;
    // (The contact case's stress grows at the square clearance hole's sharp corner under
    // the head — a singularity of this test geometry; its deflection settles.)
    let settled = tied.result().expect("the tied lap converges");
    assert!(settled.joint_gap.is_none(), "a tied lap measures no gap");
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
fn the_lap_joint_remains_in_equilibrium_under_a_negligible_service_load() {
    let assembly = lap(
        InterfaceModel::Contact { friction: 0.3 },
        [0.0, 0.0, -1e-12],
        300.0,
        5.0,
    );
    let fastener = &assembly.refined.fasteners[0];
    assert!(rel(fastener.preload.unwrap(), 300.0) < 1e-8);
    assert!(rel(fastener.force.unwrap(), 300.0) < 1e-8);
}

#[test]
fn a_passive_bolt_does_not_absorb_the_first_small_load() {
    let assembly = lap(
        InterfaceModel::Contact { friction: 0.3 },
        [0.0, 0.0, -1e-9],
        0.0,
        5.0,
    );
    let deflection = assembly.refined.max_deflection().unwrap().1.value;
    assert!(deflection > 0.0);
}

#[test]
fn a_pull_opens_the_lap_joint() {
    let up = lap(
        InterfaceModel::Contact { friction: 0.3 },
        [0.0, 0.0, 100.0],
        300.0,
        4.0,
    );
    report("lap pulled", &up);
    let r = up.result().expect("pulled lap converges");
    // The lap's far edge lifts off; the bolt picks up load above its preload.
    let gap = r.joint_gap.expect("the contact lap measures its gap");
    assert!(gap.value > 1e-3, "the joint should open: {}", gap.value);
    let f = &up.refined.fasteners[0];
    assert!(f.force.unwrap() > f.preload.unwrap(), "{f:?}");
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
    let a = tied_split_cantilever(5.0, 10.0);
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

// Value: protects=the joint gap's floor never makes the gate looser than the assembly's
// own displacement scale; fails_when=the change is divided by max(gap, 0.05 mm) even on a
// stiff assembly deflecting 0.02 mm, so a gap growing 0.010 -> 0.012 mm (a tenth of the
// deflection) reads as a 4 % change and is reported as settled; why_new=fix review
// finding 3; seam=assembly_convergence; no_claim=the solver's values (deflections and
// gaps are set here).
#[test]
fn the_joint_gap_floor_is_never_looser_than_a_stiff_assemblys_deflection() {
    let a = tied_split_cantilever(5.0, 10.0);
    let (m, policy) = (pla(), coarse(5.0).convergence);
    let defl = a.refined.max_deflection().unwrap().1.value;
    // The same two levels scaled to a stiff assembly (largest deflection 0.02 mm, the
    // same relative change between the levels), the split plane a CONTACT joint whose
    // gap is set by hand.
    let stiff = |gc: f64, gr: f64| {
        let (mut c, mut r) = (a.coarse.clone(), a.refined.clone());
        for (s, g) in [(&mut c, gc), (&mut r, gr)] {
            for b in &mut s.bodies {
                b.max_deflection.value *= 0.02 / defl;
            }
            let i = &mut s.interfaces[0];
            i.tied = false;
            i.closed_points = i.closed_points.max(1);
            i.max_gap.value = g;
        }
        assert!((r.max_deflection().unwrap().1.value - 0.02).abs() < 1e-12);
        assembly_convergence(&c, &r, &policy, &[&m, &m])
    };
    // 0.010 -> 0.012 mm: 10 % of the 0.02 mm deflection (the old scale), beyond the 5 %
    // tolerance — not 0.002 / 0.05 = 4 %.
    match stiff(0.010, 0.012) {
        AssemblyConvergence::NonConverged { body: None, detail } => {
            assert_eq!(detail.quantity, Quantity::JointGap);
            assert!(
                (detail.relative_change - 0.002 / 0.02).abs() < 1e-9,
                "{}",
                detail.relative_change
            );
        }
        other => panic!("a gap growing a tenth of the deflection converged: {other:?}"),
    }
    // A change within the tolerance of the deflection still converges (0.0005 / 0.02 =
    // 2.5 %), and two equal gaps are no change at all.
    for (gc, gr) in [(0.010, 0.0105), (0.004, 0.004)] {
        match stiff(gc, gr) {
            AssemblyConvergence::Converged(rep) => {
                assert_eq!(rep.joint_gap.map(|g| g.value), Some(gc.max(gr)));
            }
            other => panic!("{gc} -> {gr}: {other:?}"),
        }
    }
}

/// How a printed screw (r = 3 mm, threaded into the base's bore; axis −Z, the hole entry
/// at z = 10) meets the members above the base `[0, 40] × [0, 20] × [0, 10]`.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Seat {
    /// A shoulder (r = 6 mm, z 10–14) seated on the base AT the hole entry: the
    /// LANGUAGE.md shoulder-screw example. No plate.
    Shoulder,
    /// A 4 mm plate on the base with a 45° countersink (r = 3 at the hole entry to 7 mm
    /// at its top), the screw's conical head in it, flush.
    Countersunk,
    /// A flat head (r = 5 mm) 2 mm above the base, nothing in between: it touches no
    /// member. No plate.
    Floating,
}

/// The [`Seat`] assembly, the base clamped at x = 0 and pressed down 20 N (on the
/// screw's top for the shoulder, else at the free end of the top member), analysed at
/// `h` with a 65 N preload target.
fn seated_screw(
    seat: Seat,
    interface: InterfaceModel,
    h: f64,
) -> Result<AssemblyAnalysis, FemError> {
    let (m, print) = (pla(), PrintModel::solid());
    let base = geo("Box(1) = {0, 0, 0, 40, 20, 10};\n\
         Cylinder(2) = {20, 10, 2, 0, 0, 8, 3};\n\
         BooleanDifference{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n");
    let plate = geo("Box(1) = {0, 0, 10, 40, 20, 4};\n\
         Cone(2) = {20, 10, 10, 0, 0, 4, 3, 7};\n\
         BooleanDifference{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n");
    let screw = geo(match seat {
        Seat::Shoulder => {
            "Cylinder(1) = {20, 10, 3, 0, 0, 7, 3};\n\
             Cylinder(2) = {20, 10, 10, 0, 0, 4, 6};\n\
             BooleanUnion{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n"
        }
        Seat::Countersunk => {
            "Cylinder(1) = {20, 10, 3, 0, 0, 7, 3};\n\
             Cone(2) = {20, 10, 10, 0, 0, 4, 3, 7};\n\
             BooleanUnion{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n"
        }
        Seat::Floating => {
            "Cylinder(1) = {20, 10, 3, 0, 0, 9, 3};\n\
             Cylinder(2) = {20, 10, 12, 0, 0, 3, 5};\n\
             BooleanUnion{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n"
        }
    });
    let load = match seat {
        Seat::Shoulder => {
            FacetSelector::in_box([13.9, 3.9, 14.0 - 1e-6], [26.1, 16.1, 14.0 + 1e-6])
        }
        Seat::Countersunk => FacetSelector::in_box(
            [40.0 - 1e-6, -1e-6, 10.001],
            [40.0 + 1e-6, 20.0 + 1e-6, 14.0],
        ),
        Seat::Floating => plane_x(40.0),
    };
    let case =
        LoadCase::new("press")
            .fix("root", plane_x(0.0))
            .force("load", load, [0.0, 0.0, -20.0]);
    let mut bodies = vec![
        Body {
            name: "base",
            geometry: &base,
            material: &m,
            print: &print,
        },
        Body {
            name: "screw",
            geometry: &screw,
            material: &m,
            print: &print,
        },
    ];
    if seat == Seat::Countersunk {
        bodies.push(Body {
            name: "plate",
            geometry: &plate,
            material: &m,
            print: &print,
        });
    }
    let problem = AssemblyProblem {
        bodies,
        case: &case,
        interface,
        bonded: Vec::new(),
        fasteners: vec![Fastener {
            name: "screw-1".into(),
            kind: FastenerKind::PrintedScrew {
                screw: 1,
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

// Value: protects=a valid printed screw without a flat head on the clamped member is
// analysed, never rejected as touching nothing; fails_when=the head-bearing face is
// required to face along the axis (cos >= 0.9) strictly before the hole entry, so a
// shoulder seated on the receiver AT the entry (the LANGUAGE.md example) or a conical
// head (cos 45 deg) makes the whole case E0817 "touches no other member" — even under
// tied(), which applies no preload at all; why_new=fix review finding 1 (regression of
// the E0817 fix); seam=measure_shanks <-> datum-occt map_error; no_claim=the stresses.
#[test]
fn a_shoulder_or_countersunk_screw_runs_tied() {
    for seat in [Seat::Shoulder, Seat::Countersunk] {
        let a = match seated_screw(seat, InterfaceModel::Tied, 4.5) {
            Ok(a) => a,
            Err(e) => panic!("{seat:?} under tied() was rejected: {e}"),
        };
        report(&format!("{seat:?} screw, tied"), &a);
        for s in [&a.coarse, &a.refined] {
            let f = &s.fasteners[0];
            // Tied: no preload by design, and no free shank to measure a force on.
            assert_eq!((f.preload, f.force), (None, None), "{seat:?}: {f:?}");
            let note = f.note.as_deref().unwrap_or_default();
            assert!(
                note.contains("no flat head-bearing face"),
                "{seat:?}: {note}"
            );
            // The screw is in an interface with a member (its shoulder / cone).
            assert!(
                s.interfaces.iter().any(|i| i.a == 1 || i.b == 1),
                "{seat:?}: {:?}",
                s.interfaces
            );
        }
    }
}

// Value: protects=under a preloaded contact() a screw whose preload cannot be applied
// is INDETERMINATE (W0809), never a defect of the design (E0817) and never numbers
// without the clamping; fails_when=the missing flat bearing face is E0817 (exit 1 on a
// valid design) or a silent note; why_new=fix review finding 1; seam=measure_shanks <->
// datum-occt map_error (W0809); no_claim=the preload's value.
#[test]
fn a_shoulder_or_countersunk_screw_under_preloaded_contact_is_not_measured() {
    for seat in [Seat::Shoulder, Seat::Countersunk] {
        match seated_screw(seat, InterfaceModel::Contact { friction: 0.3 }, 3.0) {
            Err(FemError::PreloadNotApplied {
                name,
                detail,
                mesh_size,
            }) => {
                assert_eq!(name, "screw-1");
                assert_eq!(mesh_size, 3.0);
                assert!(
                    detail.contains("no flat head-bearing face"),
                    "{seat:?}: {detail}"
                );
            }
            Ok(a) => {
                report(&format!("{seat:?} screw, contact"), &a);
                panic!(
                    "{seat:?}: the unpreloaded screw was reported as a measurement: {:?}",
                    a.refined.fasteners
                )
            }
            Err(e) => panic!("{seat:?}: expected PreloadNotApplied (W0809), got {e}"),
        }
    }
}

// Value: protects=a screw that touches no member is still the case's defect;
// fails_when=the E0817 check is dropped or weakened to a note; why_new=fix review
// finding 1 (the floating head stays E0817 in every interface model);
// seam=measure_shanks; no_claim=anything solved (nothing is).
#[test]
fn a_screw_whose_head_floats_is_e0817_in_every_interface_model() {
    for interface in [
        InterfaceModel::Tied,
        InterfaceModel::Contact { friction: 0.3 },
    ] {
        match seated_screw(Seat::Floating, interface, 3.0) {
            Err(FemError::Fastener { name, detail }) => {
                assert_eq!(name, "screw-1");
                assert!(
                    detail.contains("touches no other member"),
                    "{interface:?}: {detail}"
                );
            }
            Ok(a) => {
                report("floating screw", &a);
                panic!("{interface:?}: a floating screw was analysed")
            }
            Err(e) => panic!("{interface:?}: expected Fastener (E0817), got {e}"),
        }
    }
}
