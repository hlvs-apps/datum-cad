//! `GeometryBackend::structural` through the REAL backend path (W4b, T8): OCCT solid →
//! deterministic STEP bytes → gmsh → CalculiX → convergence gate, with fixtures and
//! forces selected by REGION SOLIDS (OCCT classification of every boundary-facet
//! centroid; IN or ON ⇒ selected).
//!
//! These tests need gmsh and CalculiX (`ccx`). Decision D10: without them they FAIL
//! (never skip), and the failure carries the install hint.
//!
//! Beam-theory tolerances are datum-fem's (crates/datum-fem/tests/benchmarks.rs): tip
//! deflection 3 %; the reported max stress (the whole-part maximum, clamp rim
//! included) within [0.97, 1.25] × the root bending stress; the safety factor never
//! above the beam-theory one (3 % slack).

use std::path::PathBuf;
use std::time::Duration;

use datum_core::geom::{
    FemBound, FemCase, FemFixture, FemForce, FemIndeterminate, FemInvalid, FemLimits, FemMaterial,
    FemMeshSpec, FemOutcome, FemPrint, FemQuantity, FemRegionKind, FemReport, FemStressMode,
    FemTimings, FemTool, GeometryBackend, Handle, StubBackend,
};
use datum_occt::{FemConfig, OcctBackend};

const L: f64 = 100.0;
const B: f64 = 10.0;
const H: f64 = 10.0;
const P: f64 = 100.0;

/// Scratch + cache root under the cargo target dir (never the system temp dir).
fn tmp_root() -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("datum-occt-structural")
}

/// A backend with scratch under the target dir and NO result cache (every test
/// really runs gmsh + ccx).
fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_fem_config(
        FemConfig::from_env()
            .with_cache_dir(None)
            .with_work_root(tmp_root().join("work")),
    );
    b
}

fn pla() -> FemMaterial {
    FemMaterial {
        name: "PLA".into(),
        youngs_modulus: 3500.0,
        poisson_ratio: 0.35,
        tensile_strength_xy: 50.0,
        tensile_strength_z: 30.0,
    }
}

/// A slab region `[x0, x1] × [-5, 15] × [-5, 15]` around the beam's cross-section.
fn slab_x(b: &mut OcctBackend, x0: f64, x1: f64) -> Handle {
    let s = b.box3(x1 - x0, B + 10.0, H + 10.0).unwrap();
    b.translate(s, x0, -5.0, -5.0).unwrap()
}

/// The 100 × 10 × 10 mm beam `[0, 100] × [0, 10] × [0, 10]`, clamped at x = 0 (a
/// region slab x ∈ [-1, 0] whose face is flush with the end face: ON ⇒ selected) and
/// loaded with `P` N downward at x = 100 (slab x ∈ [100, 101]).
fn cantilever(b: &mut OcctBackend) -> FemCase {
    let part = b.box3(L, B, H).unwrap();
    let root = slab_x(b, -1.0, 0.0);
    let tip = slab_x(b, L, L + 1.0);
    FemCase {
        name: "cantilever".into(),
        part,
        fixtures: vec![FemFixture {
            name: "root".into(),
            region: root,
        }],
        forces: vec![FemForce {
            name: "tip".into(),
            region: tip,
            force: [0.0, 0.0, -P],
        }],
        material: pla(),
        print: FemPrint::solid(),
        mesh: FemMeshSpec::default(),
        limits: FemLimits::default(),
        vtu: None,
    }
}

/// The report, or a panic carrying the outcome (with the install hint when the tools
/// are missing — D10: fail, never skip).
fn measured(what: &str, outcome: FemOutcome) -> FemReport {
    match outcome {
        FemOutcome::Measured(r) => {
            let run = &r.run;
            eprintln!(
                "[fem] {what}: SF {:.3} ({}, rim {}) vM {:.2} MPa il {:.2} MPa (outside the \
                 rim: σn {:.2} τ {:.2}) defl {:.4} mm {:?} | \
                 h {:.3}/{:.3} mm, {}+{} tets, {:.2} s (cache {})",
                r.safety_factor.value,
                r.safety_factor.mode.label(),
                r.fixture_rim_governs,
                r.max_von_mises.value,
                r.max_interlayer.value,
                r.max_layer_normal.value,
                r.max_layer_shear.value,
                r.max_deflection.value,
                r.bound,
                run.coarse.mesh_size,
                run.refined.mesh_size,
                run.coarse.elements,
                run.refined.elements,
                run.elapsed.as_secs_f64(),
                run.from_cache
            );
            *r
        }
        FemOutcome::Indeterminate(i) => panic!(
            "{what}: expected a measurement, got INDETERMINATE: {i} (fix: {}). \
             FEM tests need gmsh and CalculiX (D10: fail, never skip)",
            i.hint()
        ),
        FemOutcome::Invalid(e) => panic!("{what}: expected a measurement, got INVALID: {e}"),
    }
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

#[test]
fn cantilever_matches_beam_theory_through_the_backend() {
    let mut b = backend();
    let case = cantilever(&mut b);
    let r = measured("cantilever", b.structural(&case).unwrap());

    // Automatic mesh size: V / A = 10000 / 4200 mm.
    assert!(r.run.auto_mesh_size);
    assert_eq!(r.run.coarse.mesh_size, 2.38);
    assert!((r.run.refined.mesh_size - 2.38 * 0.6).abs() < 1e-12);
    assert!(r.run.refined.elements > r.run.coarse.elements);

    // The regions selected exactly the two 10 × 10 end faces, and every newton arrived.
    assert_eq!(r.run.fixtures.len(), 1);
    assert!(
        (r.run.fixtures[0].area - B * H).abs() < 1e-6,
        "{:?}",
        r.run.fixtures
    );
    assert!(
        (r.run.forces[0].area - B * H).abs() < 1e-6,
        "{:?}",
        r.run.forces
    );
    // The exact overlap of each flush slab is the 10 × 10 end face.
    assert!((r.run.fixtures[0].exact_area - B * H).abs() < 1e-6);
    assert!((r.run.forces[0].exact_area - B * H).abs() < 1e-6);
    let applied = r.run.forces[0].applied;
    assert!(applied[0].abs() < 1e-9 && applied[1].abs() < 1e-9);
    assert!((applied[2] + P).abs() < 1e-9, "{applied:?}");

    // Tip deflection vs PL³/3EI (3 %).
    let i = B * H.powi(3) / 12.0;
    let tip = P * L.powi(3) / (3.0 * pla().youngs_modulus * i);
    assert!(
        rel(r.max_deflection.value, tip) < 0.03,
        "deflection {} vs PL³/3EI {tip}",
        r.max_deflection.value
    );
    assert!((r.max_deflection.location[0] - L).abs() < 1e-6);

    // Root stress vs 6PL/(b h²): never below (3 %), the clamp rim may raise it (25 %).
    let root = 6.0 * P * L / (B * H * H);
    let vm = r.max_von_mises.value;
    assert!(
        vm >= 0.97 * root && vm <= 1.25 * root,
        "max vM {vm} vs root {root}"
    );
    assert!(r.max_von_mises.location[0] <= r.run.coarse.mesh_size + 1e-9);
    // The safety factor is never above the beam-theory one. Printed along +Z the
    // bending stress lies in the layer plane; only the all-DOF clamp (its suppressed
    // Poisson contraction) puts tension across the layers at the root, so when an
    // interlayer check governs it must be the idealized clamp's rim — flagged.
    assert!(r.safety_factor.value <= pla().tensile_strength_xy / (0.97 * root));
    assert!(r.safety_factor.value <= pla().tensile_strength_xy / vm + 1e-12);
    if r.safety_factor.mode != FemStressMode::InPlane {
        assert!(
            r.safety_factor.at_fixture_rim && r.fixture_rim_governs,
            "{:?}",
            r.safety_factor
        );
        assert_eq!(r.safety_factor.strength, pla().tensile_strength_z);
    }
    assert!(!r.run.from_cache);
    assert!(!r.run.gmsh_version.is_empty() && !r.run.ccx_version.is_empty());
}

#[test]
fn sparse_infill_deflects_more_and_is_weaker_than_solid() {
    let mut b = backend();
    let mut case = cantilever(&mut b);
    let print = |infill| FemPrint {
        perimeters: 2,
        line_width: 0.45,
        infill,
        ..FemPrint::solid()
    };
    case.print = print(1.0);
    let solid = measured("infill 1.0", b.structural(&case).unwrap());
    case.print = print(0.2);
    let sparse = measured("infill 0.2", b.structural(&case).unwrap());
    // Same mesh sizes (auto from the part), only the interior stiffness differs.
    assert_eq!(solid.run.coarse.mesh_size, sparse.run.coarse.mesh_size);
    assert!(sparse.run.coarse.infill_elements + sparse.run.coarse.mixed_elements > 0);
    assert!(
        sparse.max_deflection.value > 1.02 * solid.max_deflection.value,
        "infill 0.2 {} vs 1.0 {}",
        sparse.max_deflection.value,
        solid.max_deflection.value
    );
    // The walls carry the bending: more strain at the outer fibre, a lower SF — but
    // far stiffer than the bare core (E·0.2² = E/25).
    assert!(sparse.safety_factor.value < solid.safety_factor.value);
    assert!(sparse.max_deflection.value < 5.0 * solid.max_deflection.value);
}

#[test]
fn layers_across_the_bending_stress_make_the_interlayer_check_govern() {
    let mut b = backend();
    let mut case = cantilever(&mut b);
    // ν = 0: the idealized all-DOF clamp then adds no Poisson (transverse) stress at
    // the root, so the beam's own stress field decides the governing check.
    case.material.poisson_ratio = 0.0;
    // Printed standing up along the beam axis: the bending stress σxx is normal to
    // the layers.
    case.print.build_axis = [1.0, 0.0, 0.0];
    let along = measured("build axis +X", b.structural(&case).unwrap());
    case.print.build_axis = [0.0, 0.0, 1.0];
    let across = measured("build axis +Z", b.structural(&case).unwrap());

    assert_eq!(across.safety_factor.mode, FemStressMode::InPlane);
    assert_eq!(along.safety_factor.mode, FemStressMode::LayerNormal);
    assert_eq!(along.safety_factor.strength, pla().tensile_strength_z);
    assert!(along.safety_factor.value < across.safety_factor.value);
    // Same stress field, so the ratio is the strength ratio S_z / S_xy (5 %).
    let ratio = along.safety_factor.value / across.safety_factor.value;
    let want = pla().tensile_strength_z / pla().tensile_strength_xy;
    assert!(rel(ratio, want) < 0.05, "SF ratio {ratio} vs {want}");
    // Printed flat (+Z), the layer plane only sees the small transverse shear.
    assert!(across.max_interlayer.value < 0.2 * across.max_von_mises.value);
    assert_eq!(along.max_interlayer.mode, FemStressMode::LayerNormal);
}

#[test]
fn an_empty_fixture_or_force_region_is_invalid_never_a_zero_load() {
    let mut b = backend();
    // The fixture region floats 10 mm off the part.
    let mut case = cantilever(&mut b);
    case.fixtures[0].region = slab_x(&mut b, -20.0, -10.0);
    assert_eq!(
        b.structural(&case).unwrap(),
        FemOutcome::Invalid(FemInvalid::EmptyRegion {
            kind: FemRegionKind::Fixture,
            name: "root".into()
        })
    );
    // …and the force region.
    let mut case = cantilever(&mut b);
    case.forces[0].region = slab_x(&mut b, 150.0, 160.0);
    let out = b.structural(&case).unwrap();
    assert_eq!(
        out,
        FemOutcome::Invalid(FemInvalid::EmptyRegion {
            kind: FemRegionKind::Force,
            name: "tip".into()
        })
    );
    if let FemOutcome::Invalid(e) = out {
        assert!(e.to_string().contains("force region `tip`"), "{e}");
    }
}

#[test]
fn a_load_on_the_support_is_invalid() {
    let mut b = backend();
    let mut case = cantilever(&mut b);
    case.forces[0].region = case.fixtures[0].region;
    match b.structural(&case).unwrap() {
        FemOutcome::Invalid(FemInvalid::LoadAbsorbedByFixture {
            name,
            applied_fraction,
        }) => {
            assert_eq!(name, "tip");
            assert!(applied_fraction < 0.95);
        }
        other => panic!("expected LoadAbsorbedByFixture, got {other:?}"),
    }
}

#[test]
fn defective_cases_are_invalid_before_any_tool_runs() {
    // A backend whose gmsh does not exist: these defects are reported anyway, so they
    // cannot depend on the tools.
    let mut b = OcctBackend::new();
    b.set_fem_config(
        FemConfig::default()
            .with_tool_env("DATUM_GMSH", "/nonexistent/gmsh")
            .with_work_root(tmp_root().join("work")),
    );
    let mut case = cantilever(&mut b);
    case.fixtures.clear();
    assert_eq!(
        b.structural(&case).unwrap(),
        FemOutcome::Invalid(FemInvalid::NoFixture)
    );
    let mut case = cantilever(&mut b);
    case.forces[0].force = [0.0; 3];
    assert_eq!(
        b.structural(&case).unwrap(),
        FemOutcome::Invalid(FemInvalid::NoLoad)
    );
    // A region that is a face, not a solid.
    let mut case = cantilever(&mut b);
    let face = b
        .profile(&[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)])
        .unwrap();
    case.forces[0].region = face;
    match b.structural(&case).unwrap() {
        FemOutcome::Invalid(FemInvalid::BadRegion { kind, name, detail }) => {
            assert_eq!(kind, FemRegionKind::Force);
            assert_eq!(name, "tip");
            assert!(detail.contains("not a solid"), "{detail}");
        }
        other => panic!("expected BadRegion, got {other:?}"),
    }
    // A region that does not touch the part is EMPTY on the exact geometry — no
    // tool, no mesh involved (review W4b #3).
    let mut case = cantilever(&mut b);
    case.forces[0].region = slab_x(&mut b, 150.0, 160.0);
    assert_eq!(
        b.structural(&case).unwrap(),
        FemOutcome::Invalid(FemInvalid::EmptyRegion {
            kind: FemRegionKind::Force,
            name: "tip".into()
        })
    );
    // Touching only along an edge has no area: EMPTY too.
    let mut case = cantilever(&mut b);
    let edge = b.box3(10.0, 10.0, 10.0).unwrap();
    case.forces[0].region = b.translate(edge, 100.0, 10.0, 0.0).unwrap();
    assert!(matches!(
        b.structural(&case).unwrap(),
        FemOutcome::Invalid(FemInvalid::EmptyRegion { .. })
    ));
    // A part without volume.
    let mut case = cantilever(&mut b);
    case.part = face;
    assert!(matches!(
        b.structural(&case).unwrap(),
        FemOutcome::Invalid(FemInvalid::InvalidInput { .. })
    ));
    // A stale handle is a backend error, never a panic.
    let mut case = cantilever(&mut b);
    case.part = Handle(1_000_000);
    assert!(b.structural(&case).is_err());
}

#[test]
fn missing_gmsh_is_indeterminate_with_the_install_hint() {
    let mut b = OcctBackend::new();
    b.set_fem_config(
        FemConfig::default()
            .with_tool_env("DATUM_GMSH", "/nonexistent/gmsh")
            .with_work_root(tmp_root().join("work")),
    );
    let case = cantilever(&mut b);
    for _ in 0..2 {
        // The failed lookup is remembered: the same answer, no second probe.
        match b.structural(&case).unwrap() {
            FemOutcome::Indeterminate(i) => {
                match &*i {
                    FemIndeterminate::ToolMissing {
                        tool,
                        searched,
                        hint,
                    } => {
                        assert_eq!(*tool, FemTool::Gmsh);
                        assert!(
                            searched.contains("DATUM_GMSH=/nonexistent/gmsh"),
                            "{searched}"
                        );
                        assert!(hint.contains("apt install gmsh calculix-ccx"), "{hint}");
                    }
                    other => panic!("expected ToolMissing, got {other:?}"),
                }
                assert!(i.to_string().contains("apt install gmsh calculix-ccx"));
            }
            other => panic!("expected Indeterminate, got {other:?}"),
        }
    }
    // A new configuration looks the tools up again (here: the real ones).
    b.set_fem_config(
        FemConfig::from_env()
            .with_cache_dir(None)
            .with_work_root(tmp_root().join("work")),
    );
    let mut case = case;
    case.mesh.size = Some(5.0);
    measured("after reconfiguring", b.structural(&case).unwrap());
}

#[test]
fn the_stub_backend_is_indeterminate_for_the_same_case() {
    let mut stub = StubBackend::new();
    let part = stub.box3(L, B, H).unwrap();
    let root = stub.box3(1.0, 20.0, 20.0).unwrap();
    let tip = stub.box3(1.0, 20.0, 20.0).unwrap();
    let mut b = backend();
    let mut case = cantilever(&mut b);
    case.part = part;
    case.fixtures[0].region = root;
    case.forces[0].region = tip;
    assert!(matches!(
        stub.structural(&case).unwrap(),
        FemOutcome::Indeterminate(ref i) if matches!(**i, FemIndeterminate::NoKernel { .. })
    ));
}

fn zero_timings(mut r: FemReport) -> FemReport {
    let zero = FemTimings {
        mesh: Duration::ZERO,
        setup: Duration::ZERO,
        solve: Duration::ZERO,
        post: Duration::ZERO,
    };
    r.run.coarse.timings = zero;
    r.run.refined.timings = zero;
    r.run.elapsed = Duration::ZERO;
    r
}

#[test]
fn two_runs_give_identical_numbers_and_a_cached_rerun_too() {
    let case_mesh = FemMeshSpec {
        size: Some(5.0),
        ..FemMeshSpec::default()
    };
    // Two independent backends, no cache: bit-identical numbers.
    let run = || {
        let mut b = backend();
        let mut case = cantilever(&mut b);
        case.mesh = case_mesh.clone();
        zero_timings(measured("determinism", b.structural(&case).unwrap()))
    };
    let (a, c) = (run(), run());
    assert_eq!(a, c);
    assert_eq!(
        a.safety_factor.value.to_bits(),
        c.safety_factor.value.to_bits()
    );

    // With a cache: the second call is a hit with the same numbers.
    let dir = tmp_root().join(format!("cache-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let mut b = OcctBackend::new();
    b.set_fem_config(
        FemConfig::from_env()
            .with_cache_dir(Some(dir.clone()))
            .with_work_root(tmp_root().join("work")),
    );
    let mut case = cantilever(&mut b);
    case.mesh = case_mesh;
    let first = measured("cache miss", b.structural(&case).unwrap());
    assert!(!first.run.from_cache);
    let second = measured("cache hit", b.structural(&case).unwrap());
    assert!(second.run.from_cache);
    let mut second_cmp = second.clone();
    second_cmp.run.from_cache = false;
    assert_eq!(first, second_cmp);
    assert_eq!(zero_timings(first), a, "cached and uncached agree");
    // Moving the force region off the end face is a different case (a miss), even
    // though the case data (names, handles' order) is the same.
    let moved = slab_x(&mut b, L - 0.5, L + 1.0);
    let mut case2 = case.clone();
    case2.forces[0].region = moved;
    let third = measured("moved region", b.structural(&case2).unwrap());
    assert!(!third.run.from_cache);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_sharp_reentrant_corner_is_not_converged_and_names_the_corner() {
    let mut b = backend();
    // An L bracket: arm A along X ([0,40]×[0,10]), arm B along Y ([0,10]×[0,40]),
    // 10 mm thick; the sharp 270° edge runs along Z at (10, 10).
    let a = b.box3(40.0, 10.0, 10.0).unwrap();
    let arm_b = b.box3(10.0, 40.0, 10.0).unwrap();
    let part = b.fuse(a, arm_b).unwrap();
    let fix = b.box3(20.0, 1.0, 20.0).unwrap();
    let fix = b.translate(fix, -5.0, 40.0, -5.0).unwrap();
    let load = b.box3(1.0, 20.0, 20.0).unwrap();
    let load = b.translate(load, 40.0, -5.0, -5.0).unwrap();
    let case = FemCase {
        name: "L bracket".into(),
        part,
        fixtures: vec![FemFixture {
            name: "arm B end".into(),
            region: fix,
        }],
        forces: vec![FemForce {
            name: "arm A end".into(),
            region: load,
            force: [0.0, -50.0, 0.0],
        }],
        material: pla(),
        print: FemPrint::solid(),
        mesh: FemMeshSpec {
            size: Some(4.0),
            ..FemMeshSpec::default()
        },
        limits: FemLimits::default(),
        vtu: Some(tmp_root().join("vtu").join("l-bracket.vtu")),
    };
    match b.structural(&case).unwrap() {
        FemOutcome::Indeterminate(i) => {
            let msg = i.to_string();
            let hint = i.hint();
            match *i {
                FemIndeterminate::NonConverged {
                    quantity,
                    coarse,
                    refined,
                    location,
                    peak_surface,
                    ref run,
                    ..
                } => {
                    eprintln!("[fem] L bracket: {msg}");
                    // A stress (von Mises or interlayer — both are singular at the
                    // sharp edge; the gate names the first that grows).
                    assert!(
                        matches!(
                            quantity,
                            FemQuantity::MaxVonMises | FemQuantity::MaxInterlayer
                        ),
                        "{quantity:?}"
                    );
                    assert!(refined > coarse);
                    let d = ((location[0] - 10.0).powi(2) + (location[1] - 10.0).powi(2)).sqrt();
                    assert!(d <= run.refined.mesh_size, "location {location:?}");
                    assert!(msg.contains("NOT CONVERGED"), "{msg}");
                    // The kernel sees the sharp re-entrant edge at the peak: the
                    // singularity hint, never mesh-size advice.
                    let surface = peak_surface.expect("the peak's surface is queried");
                    assert!(surface.sharp_reentrant_edge, "{surface:?}");
                    assert!(
                        hint.contains("a stress singularity") && hint.contains("fillet"),
                        "{hint}"
                    );
                    // The VTU of the refined mesh is written for inspection.
                    let vtu = run.vtu.as_ref().expect("a VTU was requested");
                    assert_eq!(vtu.error, None);
                    assert!(std::fs::metadata(&vtu.path).unwrap().len() > 1000);
                }
                ref other => panic!("expected NonConverged, got {other:?}"),
            }
        }
        other => panic!("expected INDETERMINATE (not converged), got {other:?}"),
    }
}

/// The L bracket of the test above: arm A along X, arm B along Y, 10 mm thick, the
/// re-entrant edge along Z at (10, 10).
fn l_bracket(b: &mut OcctBackend) -> Handle {
    let a = b.box3(40.0, 10.0, 10.0).unwrap();
    let arm_b = b.box3(10.0, 40.0, 10.0).unwrap();
    b.fuse(a, arm_b).unwrap()
}

/// The bracket with its re-entrant edge rounded at `r` (a concave fillet centred on the
/// axis x = y = 10 + r).
fn filleted_l_bracket(b: &mut OcctBackend, r: f64) -> Handle {
    let part = l_bracket(b);
    let region = b.box3(2.0, 2.0, 12.0).unwrap();
    let region = b.translate(region, 9.0, 9.0, -1.0).unwrap();
    b.fillet_in(part, region, r).unwrap()
}

#[test]
fn the_peak_surface_query_tells_a_small_fillet_from_a_sharp_corner() {
    let mut b = OcctBackend::new();
    // The sharp L: only planes near the re-entrant edge, and the edge itself is sharp
    // and re-entrant; a convex outer edge is no corner.
    let sharp = l_bracket(&mut b);
    assert_eq!(
        b.surface_curvature_near(sharp, [10.0, 10.0, 5.0], 1.0)
            .unwrap(),
        (None, true)
    );
    assert_eq!(
        b.surface_curvature_near(sharp, [40.0, 0.0, 5.0], 1.0)
            .unwrap(),
        (None, false)
    );
    // Rounded at 2 mm: the fillet's radius on its face (45° point), no sharp re-entrant
    // edge — the fillet is tangent to both arms, and where it meets the top face the
    // edge is CONVEX (90° of material).
    let round = filleted_l_bracket(&mut b, 2.0);
    let mid = 12.0 - 2.0 * std::f64::consts::FRAC_1_SQRT_2;
    for z in [5.0, 9.8] {
        let (radius, sharp_edge) = b.surface_curvature_near(round, [mid, mid, z], 1.0).unwrap();
        let radius = radius.expect("a curved face in reach");
        assert!((radius - 2.0).abs() < 1e-6, "z {z}: radius {radius}");
        assert!(!sharp_edge, "z {z}");
    }
    // Out of reach of everything curved: flat.
    assert_eq!(
        b.surface_curvature_near(round, [30.0, 0.0, 5.0], 1.0)
            .unwrap(),
        (None, false)
    );
    assert!(b
        .surface_curvature_near(round, [f64::NAN, 0.0, 0.0], 1.0)
        .is_err());
    assert!(b
        .surface_curvature_near(round, [0.0, 0.0, 0.0], 0.0)
        .is_err());
}

#[test]
fn a_fillet_below_the_refinement_floor_gets_mesh_size_advice() {
    let mut b = backend();
    // The L bracket of the sharp-corner test with its re-entrant edge rounded at 0.3 mm,
    // meshed at h = 4 mm: the curvature refinement's floor (h / 4 = 1 mm) is far above
    // 2π·0.3/12 = 0.157 mm, so the fillet is one element across and its peak grows.
    let part = filleted_l_bracket(&mut b, 0.3);
    let fix = b.box3(20.0, 1.0, 20.0).unwrap();
    let fix = b.translate(fix, -5.0, 40.0, -5.0).unwrap();
    let load = b.box3(1.0, 20.0, 20.0).unwrap();
    let load = b.translate(load, 40.0, -5.0, -5.0).unwrap();
    let case = FemCase {
        name: "small fillet".into(),
        part,
        fixtures: vec![FemFixture {
            name: "arm B end".into(),
            region: fix,
        }],
        forces: vec![FemForce {
            name: "arm A end".into(),
            region: load,
            force: [0.0, -50.0, 0.0],
        }],
        material: pla(),
        print: FemPrint::solid(),
        mesh: FemMeshSpec {
            size: Some(4.0),
            ..FemMeshSpec::default()
        },
        limits: FemLimits::default(),
        vtu: None,
    };
    match b.structural(&case).unwrap() {
        FemOutcome::Indeterminate(i) => {
            let (msg, hint) = (i.to_string(), i.hint());
            eprintln!("[fem] small fillet: {msg}; fix: {hint}");
            let FemIndeterminate::NonConverged { peak_surface, .. } = *i else {
                panic!("expected NonConverged, got {i:?}");
            };
            let surface = peak_surface.expect("the peak's surface is queried");
            let radius = surface.radius.expect("the peak sits on the fillet");
            assert!((radius - 0.3).abs() < 1e-6, "{surface:?}");
            assert!(!surface.sharp_reentrant_edge, "{surface:?}");
            assert_eq!(surface.elements_per_turn, 12, "{surface:?}");
            assert!((surface.min_element - 1.0).abs() < 1e-12, "{surface:?}");
            // 2π·0.3/12 · 4 / 1 = 0.628 mm lets the refinement reach the fillet.
            assert!(
                hint.contains("radius 0.300 mm")
                    && hint.contains("too small for the automatic curvature refinement")
                    && hint.contains("at most 0.628 mm"),
                "{hint}"
            );
        }
        other => panic!("expected INDETERMINATE (not converged), got {other:?}"),
    }
}

#[test]
fn a_requested_vtu_is_written_and_a_bad_path_is_reported_not_fatal() {
    let mut b = backend();
    let mut case = cantilever(&mut b);
    case.mesh.size = Some(5.0);
    let path = tmp_root().join("vtu").join("cantilever.vtu");
    let _ = std::fs::remove_file(&path);
    case.vtu = Some(path.clone());
    let r = measured("vtu", b.structural(&case).unwrap());
    let vtu = r.run.vtu.expect("requested");
    assert_eq!(vtu.error, None);
    assert_eq!(vtu.path, path);
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("UnstructuredGrid") && text.contains("safety_factor"));
    // A path without the .vtu extension: the measurement stands, the export says why.
    case.vtu = Some(tmp_root().join("vtu").join("cantilever.txt"));
    let r = measured("vtu bad path", b.structural(&case).unwrap());
    let vtu = r.run.vtu.expect("requested");
    assert!(
        vtu.error.as_deref().unwrap_or("").contains(".vtu"),
        "{vtu:?}"
    );
    assert!(matches!(
        r.bound,
        FemBound::Settled | FemBound::MeshLimitedUpperBound { .. }
    ));
}
