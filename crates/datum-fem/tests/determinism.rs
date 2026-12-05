//! Determinism (identical inputs ⇒ identical numbers), the result cache
//! (P4: a cached rerun returns identical numbers) and VTU export.

mod common;

use common::*;
use datum_fem::*;

fn case() -> LoadCase {
    LoadCase::new("cantilever").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(100.0),
        [0.0, 0.0, -10.0],
    )
}

fn print() -> PrintModel {
    PrintModel {
        perimeters: 2,
        line_width: 0.45,
        infill: 0.2,
        infill_exponent: DEFAULT_INFILL_STIFFNESS_EXPONENT,
        build_axis: [0.0, 0.0, 1.0],
    }
}

/// Everything but wall-clock timings.
fn without_timings(mut a: Analysis) -> Analysis {
    let zero = Timings {
        mesh: Default::default(),
        setup: Default::default(),
        solve: Default::default(),
        post: Default::default(),
    };
    a.coarse.timings = zero;
    a.refined.timings = zero;
    a.elapsed = Default::default();
    a
}

#[test]
fn identical_inputs_give_identical_numbers() {
    let g = box_geo(100.0, 10.0, 10.0);
    let (c, m, p) = (case(), pla(), print());
    let problem = Problem {
        geometry: &g,
        case: &c,
        material: &m,
        print: &p,
    };
    let s = Settings::with_mesh_size(5.0);
    let a = without_timings(engine().analyze(&problem, &s).unwrap());
    let b = without_timings(engine().analyze(&problem, &s).unwrap());
    // Bit-identical: meshes, every nodal field, every extremum.
    assert_eq!(a, b);
    assert_eq!(
        a.refined.max_von_mises.value.to_bits(),
        b.refined.max_von_mises.value.to_bits()
    );
}

#[test]
fn cached_rerun_returns_identical_numbers() {
    let dir = work_root().join(format!("cache-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let g = box_geo(100.0, 10.0, 10.0);
    let (c, m, p) = (case(), pla(), print());
    let problem = Problem {
        geometry: &g,
        case: &c,
        material: &m,
        print: &p,
    };
    let s = Settings::with_mesh_size(5.0);
    let eng = engine().with_cache(ResultCache::new(&dir));
    let first = eng.analyze(&problem, &s).unwrap();
    assert!(!first.from_cache);
    let t = std::time::Instant::now();
    let second = eng.analyze(&problem, &s).unwrap();
    let hit = t.elapsed();
    eprintln!(
        "[timing] uncached {:.3} s, cached {:.4} s",
        first.elapsed.as_secs_f64(),
        hit.as_secs_f64()
    );
    assert!(second.from_cache);
    assert_eq!(first.cache_warning, None);
    // Identical numbers, including the stored timings; a compact entry carries
    // no per-node fields (review W4b #2).
    let mut second_cmp = second.clone();
    second_cmp.from_cache = false;
    assert!(!second.refined.has_field() && !second.coarse.has_field());
    let mut first_cmp = first.clone();
    first_cmp.coarse = first.coarse.without_field();
    first_cmp.refined = first.refined.without_field();
    assert_eq!(first_cmp, second_cmp);

    // Any change of the case is a miss.
    let other = LoadCase::new("cantilever").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(100.0),
        [0.0, 0.0, -11.0],
    );
    let changed = Problem {
        case: &other,
        ..problem
    };
    assert!(!eng.analyze(&changed, &s).unwrap().from_cache);

    // The key covers tool versions: a changed solver identity misses.
    let mut tools = eng.tools().clone();
    let k1 = cache_key(&problem, &s, &tools);
    tools.solver_version.push_str("-next");
    let k2 = cache_key(&problem, &s, &tools);
    assert_ne!(k1.hex, k2.hex);
    // …and predicate keys (the integrator's region identity).
    let pc1 = LoadCase::new("p")
        .fix(
            "root",
            FacetSelector::predicate("region-a", |f| f.centroid[0] < 1e-6),
        )
        .force("tip", plane_x(100.0), [0.0, 0.0, -10.0]);
    let pc2 = LoadCase::new("p")
        .fix(
            "root",
            FacetSelector::predicate("region-b", |f| f.centroid[0] < 1e-6),
        )
        .force("tip", plane_x(100.0), [0.0, 0.0, -10.0]);
    let kp1 = cache_key(
        &Problem {
            case: &pc1,
            ..problem
        },
        &s,
        &tools,
    );
    let kp2 = cache_key(
        &Problem {
            case: &pc2,
            ..problem
        },
        &s,
        &tools,
    );
    assert_ne!(kp1.hex, kp2.hex);

    // A corrupt entry is a miss, never an error or a wrong answer.
    let key = cache_key(&problem, &s, eng.tools());
    std::fs::write(dir.join(format!("{}.bin", key.hex)), b"garbage").unwrap();
    let again = eng.analyze(&problem, &s).unwrap();
    assert!(!again.from_cache);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn vtu_export_round_trips() {
    let g = box_geo(100.0, 10.0, 10.0);
    let (c, m, p) = (case(), pla(), print());
    let sol = engine()
        .solve(
            &Problem {
                geometry: &g,
                case: &c,
                material: &m,
                print: &p,
            },
            5.0,
            FixtureExclusion::MeshSize,
            &Limits::default(),
        )
        .unwrap();
    let dir = work_root().join("vtu");
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join(format!("cantilever-{}.vtu", std::process::id()));
    write_vtu(&sol, &path).unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("UnstructuredGrid"));
    for name in [
        "displacement",
        "von_mises",
        "layer_normal_stress",
        "layer_shear_stress",
        "interlayer_stress",
        "safety_factor",
        "excluded",
        "zone",
        "shell_fraction",
    ] {
        assert!(
            text.contains(&format!("Name=\"{name}\"")),
            "missing array {name}"
        );
    }
    // Read it back with vtkio: same point and cell counts, quadratic tets.
    let vtk = vtkio::Vtk::import(&path).unwrap();
    let vtkio::model::DataSet::UnstructuredGrid { pieces, .. } = vtk.data else {
        panic!("not an unstructured grid");
    };
    let piece = pieces[0].load_piece_data(None).unwrap();
    assert_eq!(piece.num_points(), sol.nodes);
    assert_eq!(piece.cells.types.len(), sol.elements);
    assert!(piece
        .cells
        .types
        .iter()
        .all(|t| *t == vtkio::model::CellType::QuadraticTetra));
    // Writing twice gives identical bytes.
    let path2 = dir.join(format!("cantilever-{}-2.vtu", std::process::id()));
    write_vtu(&sol, &path2).unwrap();
    assert_eq!(
        std::fs::read(&path).unwrap(),
        std::fs::read(&path2).unwrap()
    );
    // Wrong extension is a typed error.
    assert!(matches!(
        write_vtu(&sol, &dir.join("x.vtk")),
        Err(FemError::Export { .. })
    ));
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(&path2);
}

#[test]
fn curvature_refined_meshes_are_identical_and_finer_on_a_small_hole() {
    // A 30 × 20 × 4 mm plate with a Ø2 mm hole at h = 2 mm: the curvature refinement
    // meshes the hole wall at 2π·1/12 ≈ 0.52 mm (the floor is h / 4 = 0.5 mm).
    let g = Geometry::GeoScript(
        "SetFactory(\"OpenCASCADE\");\n\
         Box(1) = {0, 0, 0, 30, 20, 4};\n\
         Cylinder(2) = {15, 10, -1, 0, 0, 6, 1};\n\
         BooleanDifference(3) = { Volume{1}; Delete; }{ Volume{2}; Delete; };\n"
            .to_string(),
    );
    let mesh = |curvature: Option<CurvatureSizing>, tag: &str| {
        let dir = work_root().join(format!("determinism-curvature-{tag}"));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let opts = MeshOptions {
            size: 2.0,
            local: Vec::new(),
            curvature,
            element_cap: 1_000_000,
            timeout: std::time::Duration::from_secs(120),
        };
        mesh_geometry(&tools(), &g, &opts, &dir).unwrap()
    };
    let on = CurvatureRefinement::default().at(2.0, 1.0);
    let (a, b) = (mesh(on, "a"), mesh(on, "b"));
    assert_eq!(
        a, b,
        "the curvature-refined mesh must be bit-identical run to run"
    );
    let plain = mesh(None, "off");
    eprintln!(
        "[timing] holed plate h = 2: {} tets with curvature refinement, {} without",
        a.elements.len(),
        plain.elements.len()
    );
    assert!(
        a.elements.len() > plain.elements.len(),
        "{} vs {}",
        a.elements.len(),
        plain.elements.len()
    );
}
