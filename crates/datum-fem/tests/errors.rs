//! Every typed failure path: missing tools, limits, and the no-false-PASS
//! rules for load cases (A8).

mod common;

use std::ffi::OsString;
use std::time::Duration;

use common::*;
use datum_fem::*;

fn bar() -> Geometry {
    box_geo(100.0, 10.0, 10.0)
}

fn good_case() -> LoadCase {
    LoadCase::new("tension").fix("root", plane_x(0.0)).force(
        "end",
        plane_x(100.0),
        [100.0, 0.0, 0.0],
    )
}

fn analyze(
    geometry: &Geometry,
    case: &LoadCase,
    settings: &Settings,
) -> Result<Analysis, FemError> {
    let (m, p) = (pla(), PrintModel::solid());
    engine().analyze(
        &Problem {
            geometry,
            case,
            material: &m,
            print: &p,
        },
        settings,
    )
}

fn fake_env(var: &'static str, value: &'static str) -> impl Fn(&str) -> Option<OsString> {
    move |k: &str| {
        if k == var {
            Some(OsString::from(value))
        } else {
            std::env::var_os(k)
        }
    }
}

#[test]
fn gmsh_override_to_nonexistent_path() {
    let err = Toolchain::discover_with(fake_env("DATUM_GMSH", "/nonexistent/gmsh")).unwrap_err();
    assert!(
        matches!(
            err,
            FemError::ToolNotFound {
                tool: ToolKind::Gmsh,
                ..
            }
        ),
        "{err:?}"
    );
    assert!(err.is_indeterminate());
    let msg = err.to_string();
    assert!(msg.contains("DATUM_GMSH=/nonexistent/gmsh"), "{msg}");
    assert!(msg.contains("apt install libgmsh-dev"), "{msg}");
}

#[test]
fn native_solver_does_not_require_a_ccx_executable() {
    let t = Toolchain::discover_with(fake_env("DATUM_CCX", "/nonexistent/ccx")).unwrap();
    assert!(t.solver_version.starts_with("FieldCraft"));
}

#[test]
fn tool_that_is_not_gmsh_is_unusable() {
    // An executable that runs but prints no version.
    use std::os::unix::fs::PermissionsExt;
    let dir = work_root().join("fake-tool");
    std::fs::create_dir_all(&dir).unwrap();
    let fake = dir.join("not-gmsh");
    std::fs::write(&fake, "#!/bin/sh\necho 'hello from a fake mesher'\n").unwrap();
    std::fs::set_permissions(&fake, std::fs::Permissions::from_mode(0o755)).unwrap();
    let path = fake.to_string_lossy().into_owned();
    let env = move |k: &str| {
        if k == "DATUM_GMSH" {
            Some(OsString::from(&path))
        } else {
            std::env::var_os(k)
        }
    };
    let err = Toolchain::discover_with(env).unwrap_err();
    assert!(
        matches!(
            err,
            FemError::ToolUnusable {
                tool: ToolKind::Gmsh,
                ..
            }
        ),
        "{err:?}"
    );
    assert!(err.to_string().contains("apt install libgmsh-dev"));
}

#[test]
fn real_tools_probe_versions() {
    let t = tools();
    assert!(t.gmsh.version.starts_with('4'), "gmsh {}", t.gmsh.version);
    assert!(t.solver_version.starts_with("FieldCraft"));
}

#[test]
fn tiny_timeout_kills_gmsh() {
    let mut s = Settings::with_mesh_size(0.5); // ~0.3 M tets: seconds of meshing
    s.limits.timeout = Duration::from_millis(200);
    let err = analyze(&bar(), &good_case(), &s).unwrap_err();
    assert_eq!(
        err,
        FemError::Timeout {
            stage: Stage::Mesh,
            limit: Duration::from_millis(200)
        }
    );
    assert!(err.is_indeterminate());
}

#[test]
fn element_cap_estimated_before_meshing() {
    let mut s = Settings::with_mesh_size(5.0);
    s.limits.element_cap = 100; // estimate 4·10000/125 = 320
    let err = analyze(&bar(), &good_case(), &s).unwrap_err();
    assert!(
        matches!(
            err,
            FemError::ElementCapExceeded {
                count: 320,
                cap: 100,
                estimated: true
            }
        ),
        "{err:?}"
    );
}

#[test]
fn element_cap_counted_on_the_mesh() {
    let mut s = Settings::with_mesh_size(5.0);
    s.limits.element_cap = 400; // estimate 320 passes, the real mesh has 433
    let err = analyze(&bar(), &good_case(), &s).unwrap_err();
    match err {
        FemError::ElementCapExceeded {
            count,
            cap: 400,
            estimated: false,
        } => assert!(count > 400),
        other => panic!("expected a counted cap error, got {other:?}"),
    }
}

// Value: protects=a refined mesh that cannot be made is an error of the analysis, though the base level solved; fails_when=the error of the mesh made during the base solve is dropped or a result is reported from the base level alone; why_new=the refined mesh is made beside the base solve; seam=none; no_claim=which of two errors is reported (a_failing_base_level_stops_the_refined_mesh)
#[test]
fn a_refined_mesh_over_the_element_cap_is_an_error() {
    let mut s = Settings::with_mesh_size(5.0);
    let whole = analyze(&bar(), &good_case(), &s).expect("both levels under the default cap");
    let (base, refined) = (whole.coarse.elements, whole.refined.elements);
    assert!(refined > base + 1, "{base} and {refined} elements");
    s.limits.element_cap = refined as u64 - 1;
    match analyze(&bar(), &good_case(), &s).unwrap_err() {
        FemError::ElementCapExceeded { count, cap, .. } => {
            assert!(count > cap && cap == refined as u64 - 1, "{count} of {cap}")
        }
        other => panic!("expected a cap error, got {other:?}"),
    }
}

#[test]
fn empty_force_selection() {
    let case = LoadCase::new("t").fix("root", plane_x(0.0)).force(
        "nowhere",
        plane_x(200.0),
        [100.0, 0.0, 0.0],
    );
    let err = analyze(&bar(), &case, &Settings::with_mesh_size(5.0)).unwrap_err();
    assert_eq!(
        err,
        FemError::EmptySelection {
            kind: RegionKind::Force,
            name: "nowhere".into()
        }
    );
    assert!(!err.is_indeterminate());
}

#[test]
fn empty_fixture_selection() {
    let case = LoadCase::new("t").fix("air", plane_x(-5.0)).force(
        "end",
        plane_x(100.0),
        [100.0, 0.0, 0.0],
    );
    let err = analyze(&bar(), &case, &Settings::with_mesh_size(5.0)).unwrap_err();
    assert_eq!(
        err,
        FemError::EmptySelection {
            kind: RegionKind::Fixture,
            name: "air".into()
        }
    );
}

#[test]
fn empty_predicate_selection() {
    let case = LoadCase::new("t").fix("root", plane_x(0.0)).force(
        "never",
        FacetSelector::predicate("never-v1", |_f| false),
        [100.0, 0.0, 0.0],
    );
    let err = analyze(&bar(), &case, &Settings::with_mesh_size(5.0)).unwrap_err();
    assert!(matches!(
        err,
        FemError::EmptySelection {
            kind: RegionKind::Force,
            ..
        }
    ));
}

#[test]
fn predicate_selector_sees_facet_geometry() {
    // Select the +X end face by its outward normal instead of a box.
    let case = LoadCase::new("t")
        .fix(
            "root",
            FacetSelector::predicate("normal -x", |f| f.normal[0] < -0.99),
        )
        .force(
            "end",
            FacetSelector::predicate("normal +x", |f| f.normal[0] > 0.99 && f.area > 0.0),
            [1000.0, 0.0, 0.0],
        );
    let a = analyze(&bar(), &case, &Settings::with_mesh_size(5.0)).unwrap();
    assert!(a.is_converged());
    let s = &a.refined;
    assert!((s.forces[0].area - 100.0).abs() < 1e-9);
    assert!((s.fixtures[0].area - 100.0).abs() < 1e-9);
}

#[test]
fn no_fixture() {
    let case = LoadCase::new("t").force("end", plane_x(100.0), [100.0, 0.0, 0.0]);
    let err = analyze(&bar(), &case, &Settings::with_mesh_size(5.0)).unwrap_err();
    assert_eq!(err, FemError::NoFixture);
    assert!(!err.is_indeterminate());
}

#[test]
fn no_load() {
    let case =
        LoadCase::new("t")
            .fix("root", plane_x(0.0))
            .force("zero", plane_x(100.0), [0.0, 0.0, 0.0]);
    let err = analyze(&bar(), &case, &Settings::with_mesh_size(5.0)).unwrap_err();
    assert_eq!(err, FemError::NoLoad);
    let case = LoadCase::new("t").fix("root", plane_x(0.0));
    assert_eq!(
        analyze(&bar(), &case, &Settings::with_mesh_size(5.0)).unwrap_err(),
        FemError::NoLoad
    );
}

#[test]
fn load_on_the_fixture_is_rejected() {
    let case = LoadCase::new("t").fix("root", plane_x(0.0)).force(
        "into the clamp",
        plane_x(0.0),
        [100.0, 0.0, 0.0],
    );
    let err = analyze(&bar(), &case, &Settings::with_mesh_size(5.0)).unwrap_err();
    assert!(
        matches!(&err, FemError::LoadAbsorbedByFixture { name, applied_fraction } if name == "into the clamp" && *applied_fraction == 0.0),
        "{err:?}"
    );
}

/// Reviewer probe (vanishing load): a force strip on the top face next to
/// the clamped root used to apply only part of its force (662 of 1000 N)
/// without an error. More than 5 % on fixed nodes is now an error; below
/// that the full force is applied.
#[test]
fn force_next_to_a_fixture_is_full_or_an_error() {
    let strip = |w: f64| {
        LoadCase::new("strip").fix("root", plane_x(0.0)).force(
            "top strip",
            FacetSelector::in_box([-1.0, -1.0, 10.0 - 1e-6], [w, 11.0, 10.0 + 1e-6]),
            [0.0, 0.0, -1000.0],
        )
    };
    let (m, p) = (pla(), PrintModel::solid());
    let g = bar();
    let solve = |case: &LoadCase| {
        engine().solve(
            &Problem {
                geometry: &g,
                case,
                material: &m,
                print: &p,
            },
            5.0,
            FixtureExclusion::MeshSize,
            &Limits::default(),
        )
    };
    for w in [2.5, 5.0] {
        match solve(&strip(w)) {
            Err(FemError::LoadAbsorbedByFixture {
                name,
                applied_fraction,
            }) => {
                assert_eq!(name, "top strip");
                assert!(
                    applied_fraction < 1.0 - MAX_FIXTURE_SHARE,
                    "w = {w}: {applied_fraction}"
                );
            }
            other => panic!("w = {w}: expected LoadAbsorbedByFixture, got {other:?}"),
        }
    }
    for w in [10.0, 20.0] {
        let s = solve(&strip(w)).unwrap();
        let fr = &s.forces[0];
        assert!(
            fr.fixture_share > 0.0 && fr.fixture_share <= MAX_FIXTURE_SHARE,
            "w = {w}"
        );
        assert!(fr.applied[0].abs() < 1e-9 && fr.applied[1].abs() < 1e-9);
        assert!(
            (fr.applied[2] + 1000.0).abs() < 1e-9,
            "w = {w}: applied {:?}",
            fr.applied
        );
    }
}

#[test]
fn unconstrained_second_piece() {
    // Two disjoint boxes; only the first is fixed.
    let g = Geometry::GeoScript(
        "SetFactory(\"OpenCASCADE\");\nBox(1) = {0, 0, 0, 20, 10, 10};\nBox(2) = {40, 0, 0, 20, 10, 10};\n"
            .to_string(),
    );
    let case = LoadCase::new("t").fix("first root", plane_x(0.0)).force(
        "first end",
        plane_x(20.0),
        [100.0, 0.0, 0.0],
    );
    let err = analyze(&g, &case, &Settings::with_mesh_size(5.0)).unwrap_err();
    match err {
        FemError::Unconstrained {
            elements, location, ..
        } => {
            assert!(elements > 0);
            assert!(location[0] >= 40.0 - 1e-9, "{location:?}");
        }
        other => panic!("expected Unconstrained, got {other:?}"),
    }
}

#[test]
fn exclusion_zone_covering_the_part() {
    let mut s = Settings::with_mesh_size(5.0);
    s.exclusion = FixtureExclusion::Distance(1000.0);
    let err = analyze(&bar(), &good_case(), &s).unwrap_err();
    assert_eq!(err, FemError::ExclusionCoversModel { distance: 1000.0 });
}

#[test]
fn geometry_without_a_volume() {
    let g =
        Geometry::GeoScript("SetFactory(\"OpenCASCADE\");\nPoint(1) = {0, 0, 0};\n".to_string());
    let err = analyze(&g, &good_case(), &Settings::with_mesh_size(5.0)).unwrap_err();
    assert!(matches!(err, FemError::MeshFailed { .. }), "{err:?}");
}

#[test]
fn garbage_step_is_a_mesh_failure() {
    let g = Geometry::Step(b"this is not a STEP file".to_vec());
    let err = analyze(&g, &good_case(), &Settings::with_mesh_size(5.0)).unwrap_err();
    assert!(matches!(err, FemError::MeshFailed { .. }), "{err:?}");
}

#[test]
fn invalid_inputs() {
    let g = bar();
    let case = good_case();
    let m = pla();
    let eng = engine();
    let bad_prints = [
        PrintModel {
            infill: 1.5,
            ..PrintModel::solid()
        },
        PrintModel {
            perimeters: 0,
            ..PrintModel::solid()
        },
        PrintModel {
            build_axis: [0.0, 0.0, 2.0],
            ..PrintModel::solid()
        },
        PrintModel {
            line_width: 0.0,
            ..PrintModel::solid()
        },
    ];
    for p in &bad_prints {
        let err = eng
            .analyze(
                &Problem {
                    geometry: &g,
                    case: &case,
                    material: &m,
                    print: p,
                },
                &Settings::with_mesh_size(5.0),
            )
            .unwrap_err();
        assert!(
            matches!(err, FemError::InvalidInput { .. }),
            "{p:?}: {err:?}"
        );
    }
    let p = PrintModel::solid();
    let bad_material = Material {
        poisson_ratio: 0.5,
        ..pla()
    };
    let err = eng
        .analyze(
            &Problem {
                geometry: &g,
                case: &case,
                material: &bad_material,
                print: &p,
            },
            &Settings::with_mesh_size(5.0),
        )
        .unwrap_err();
    assert!(matches!(err, FemError::InvalidInput { .. }));
    for h in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let err = eng
            .analyze(
                &Problem {
                    geometry: &g,
                    case: &case,
                    material: &m,
                    print: &p,
                },
                &Settings::with_mesh_size(h),
            )
            .unwrap_err();
        assert!(matches!(err, FemError::InvalidInput { .. }), "h = {h}");
    }
    let nan_force = LoadCase::new("t").fix("root", plane_x(0.0)).force(
        "end",
        plane_x(100.0),
        [f64::NAN, 0.0, 0.0],
    );
    let err = eng
        .analyze(
            &Problem {
                geometry: &g,
                case: &nan_force,
                material: &m,
                print: &p,
            },
            &Settings::with_mesh_size(5.0),
        )
        .unwrap_err();
    assert!(matches!(err, FemError::InvalidInput { .. }));
    let mut s = Settings::with_mesh_size(5.0);
    s.convergence.refinement = 1.0;
    let err = eng
        .analyze(
            &Problem {
                geometry: &g,
                case: &case,
                material: &m,
                print: &p,
            },
            &s,
        )
        .unwrap_err();
    assert!(matches!(err, FemError::InvalidInput { .. }));
}
