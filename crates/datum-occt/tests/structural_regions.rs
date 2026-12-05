//! Regressions from the independent review of the FEM kernel half (W4b): mesh
//! pieces, best-effort cache, geometric region emptiness and flush curved regions.
//! Real Gmsh + FieldCraft runs (D10: fail, never skip, without the tools).

use std::f64::consts::PI;
use std::path::PathBuf;

use datum_core::geom::{
    FemCase, FemFixture, FemForce, FemIndeterminate, FemLimits, FemMaterial, FemMeshSpec,
    FemOutcome, FemPrint, FemReport, GeometryBackend, Handle,
};
use datum_occt::{FemConfig, OcctBackend};

fn tmp_root() -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("datum-occt-structural-regions")
}

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_fem_config(
        FemConfig::from_env()
            .with_cache_dir(None)
            .with_work_root(tmp_root().join("work")),
    );
    b
}

fn case(part: Handle, fix: Handle, load: Handle, force: [f64; 3], h: Option<f64>) -> FemCase {
    FemCase {
        name: "probe".into(),
        part,
        fixtures: vec![FemFixture {
            name: "root".into(),
            region: fix,
        }],
        forces: vec![FemForce {
            name: "load".into(),
            region: load,
            force,
        }],
        material: FemMaterial {
            name: "PLA".into(),
            youngs_modulus: 3500.0,
            poisson_ratio: 0.35,
            tensile_strength_xy: 50.0,
            tensile_strength_z: 30.0,
        },
        print: FemPrint::solid(),
        mesh: FemMeshSpec {
            size: h,
            ..FemMeshSpec::default()
        },
        limits: FemLimits::default(),
        vtu: None,
    }
}

/// A box region `[x0,x1] × [y0,y1] × [z0,z1]`.
fn region(b: &mut OcctBackend, lo: [f64; 3], hi: [f64; 3]) -> Handle {
    let r = b.box3(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]).unwrap();
    b.translate(r, lo[0], lo[1], lo[2]).unwrap()
}

fn measured(what: &str, out: FemOutcome) -> FemReport {
    match out {
        FemOutcome::Measured(r) => {
            eprintln!(
                "[fem] {what}: SF {:.3} defl {:.4} | h {}/{} | fixture {:.2}/{:.2} mm² force \
                 {:.2}/{:.2} mm² (selected/exact) | {}+{} tets",
                r.safety_factor.value,
                r.max_deflection.value,
                r.run.coarse.mesh_size,
                r.run.refined.mesh_size,
                r.run.fixtures[0].area,
                r.run.fixtures[0].exact_area,
                r.run.forces[0].area,
                r.run.forces[0].exact_area,
                r.run.coarse.elements,
                r.run.refined.elements
            );
            *r
        }
        FemOutcome::Indeterminate(i) => panic!(
            "{what}: INDETERMINATE: {i} (fix: {}). FEM tests need Gmsh + FieldCraft (D10)",
            i.hint()
        ),
        FemOutcome::Invalid(e) => panic!("{what}: INVALID: {e}"),
    }
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

/// Review #1: a valid fused part (a block on a 1 mm plate, h = 2) came back INVALID
/// "Unconstrained" (a phantom mesh piece with 0 elements: the union-find re-parented
/// a stale root).
#[test]
fn a_fused_block_on_a_thin_plate_is_one_piece() {
    let mut b = backend();
    let block = b.box3(12.0, 12.0, 12.0).unwrap();
    let block = b.translate(block, 9.0, 9.0, 1.0).unwrap();
    let plate = b.box3(30.0, 30.0, 1.0).unwrap();
    let part = b.fuse(block, plate).unwrap();
    let fix = region(&mut b, [-1.0, -1.0, -1.0], [31.0, 31.0, 0.0]);
    let load = region(&mut b, [8.0, 8.0, 13.0], [22.0, 22.0, 14.0]);
    let c = case(part, fix, load, [20.0, 0.0, -50.0], Some(2.0));
    // The sharp block-on-plate edge may honestly be NOT CONVERGED; what must never
    // happen is a valid single piece reported as an unconstrained one.
    match b.structural(&c).unwrap() {
        FemOutcome::Measured(r) => {
            measured("fused block + plate", FemOutcome::Measured(r));
        }
        FemOutcome::Indeterminate(i) => {
            eprintln!("[fem] fused block + plate: {i}");
            assert!(matches!(*i, FemIndeterminate::NonConverged { .. }), "{i:?}");
        }
        FemOutcome::Invalid(e) => panic!("a valid fused part is never INVALID: {e}"),
    }
}

/// Review #1: a two-solid compound, both solids clamped and loaded, is two pieces
/// that each have a fixture — measured, never "Unconstrained".
#[test]
fn a_two_solid_compound_with_both_pieces_fixed_is_measured() {
    let mut b = backend();
    let left = b.box3(10.0, 10.0, 40.0).unwrap();
    let right = b.box3(10.0, 10.0, 40.0).unwrap();
    let right = b.translate(right, 20.0, 0.0, 0.0).unwrap();
    let part = b.compound(&[left, right]).unwrap();
    let fix = region(&mut b, [-1.0, -1.0, -1.0], [31.0, 11.0, 0.0]);
    let load = region(&mut b, [-1.0, -1.0, 40.0], [31.0, 11.0, 41.0]);
    let c = case(part, fix, load, [50.0, 0.0, 0.0], Some(3.0));
    let r = measured("two-solid compound", b.structural(&c).unwrap());
    assert!((r.run.fixtures[0].exact_area - 200.0).abs() < 1e-6);
}

/// Review #2: an unwritable cache must never cost a finished result.
#[test]
fn an_unwritable_cache_is_a_warning_not_an_indeterminate() {
    let mut b = OcctBackend::new();
    b.set_fem_config(
        FemConfig::from_env()
            .with_cache_dir(Some(PathBuf::from("/proc/datum-fem-cache-probe")))
            .with_work_root(tmp_root().join("work")),
    );
    let part = b.box3(100.0, 10.0, 10.0).unwrap();
    let fix = region(&mut b, [-1.0, -5.0, -5.0], [0.0, 15.0, 15.0]);
    let load = region(&mut b, [100.0, -5.0, -5.0], [101.0, 15.0, 15.0]);
    let c = case(part, fix, load, [0.0, 0.0, -10.0], Some(5.0));
    let r = measured("unwritable cache", b.structural(&c).unwrap());
    let w = r.run.cache_warning.expect("the failed store is reported");
    assert!(w.contains("/proc/datum-fem-cache-probe"), "{w}");
}

/// Review #2: compact entries; a VTU from a cached result still works (fields are
/// cached when a VTU is requested).
#[test]
fn cached_entries_are_small_and_a_cached_vtu_still_writes() {
    let dir = tmp_root().join(format!("cache-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let mut b = OcctBackend::new();
    b.set_fem_config(
        FemConfig::from_env()
            .with_cache_dir(Some(dir.clone()))
            .with_work_root(tmp_root().join("work")),
    );
    let part = b.box3(100.0, 10.0, 10.0).unwrap();
    let fix = region(&mut b, [-1.0, -5.0, -5.0], [0.0, 15.0, 15.0]);
    let load = region(&mut b, [100.0, -5.0, -5.0], [101.0, 15.0, 15.0]);
    let mut c = case(part, fix, load, [0.0, 0.0, -10.0], Some(5.0));
    measured("compact store", b.structural(&c).unwrap());
    let size = |d: &PathBuf| -> u64 {
        std::fs::read_dir(d)
            .unwrap()
            .filter_map(Result::ok)
            .map(|e| e.metadata().unwrap().len())
            .sum()
    };
    assert!(size(&dir) < 64 * 1024, "{} bytes", size(&dir));
    let vtu = tmp_root()
        .join("vtu")
        .join(format!("cached-{}.vtu", std::process::id()));
    c.vtu = Some(vtu.clone());
    for round in 0..2 {
        let _ = std::fs::remove_file(&vtu);
        let r = measured("vtu via cache", b.structural(&c).unwrap());
        assert_eq!(r.run.from_cache, round == 1, "round {round}");
        assert_eq!(r.run.vtu.unwrap().error, None);
        assert!(std::fs::metadata(&vtu).unwrap().len() > 1000);
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// Review #3: a 3 × 3 mm load patch on a 40 mm cube was INVALID "EmptyRegion" at
/// the automatic h = 6.67 (a mesh artefact). The region overlaps the part, so it is
/// resolved by a local mesh size — never INVALID.
#[test]
fn a_small_load_patch_is_resolved_never_invalid() {
    let mut b = backend();
    let part = b.box3(40.0, 40.0, 40.0).unwrap();
    let fix = region(&mut b, [-1.0, -1.0, -1.0], [41.0, 41.0, 0.0]);
    let load = region(&mut b, [18.5, 18.5, 40.0], [21.5, 21.5, 41.0]);
    let c = case(part, fix, load, [0.0, 0.0, -100.0], None);
    match b.structural(&c).unwrap() {
        FemOutcome::Measured(r) => {
            let r = measured("3x3 patch", FemOutcome::Measured(r));
            assert!((r.run.forces[0].exact_area - 9.0).abs() < 1e-9);
            assert!(rel(r.run.forces[0].area, 9.0) <= 0.5);
            assert_eq!(r.run.coarse.mesh_size, 6.67);
        }
        // A patch edge may be a (weak) singularity under refinement: honest, not a
        // region failure.
        FemOutcome::Indeterminate(i) => match *i {
            FemIndeterminate::NonConverged { ref run, .. } => {
                eprintln!("[fem] 3x3 patch: {i}");
                assert!(rel(run.forces[0].area, 9.0) <= 0.5, "{:?}", run.forces);
            }
            other => panic!("expected a measurement or NOT CONVERGED, got {other:?}"),
        },
        FemOutcome::Invalid(e) => panic!("a real region is never INVALID: {e}"),
    }
}

/// Review #4: a region flush with a CONVEX CURVED face (a tube around a d10 shaft)
/// selected nothing (chord centroids sit inside the part); a flush sleeve + top
/// plate silently loaded only the end face.
#[test]
fn a_flush_sleeve_on_a_shaft_selects_the_curved_face() {
    let mut b = backend();
    let shaft = b.cylinder(10.0, 40.0).unwrap();
    let fix = b.cylinder(14.0, 1.0).unwrap();
    let fix = b.translate(fix, 0.0, 0.0, -1.0).unwrap();
    let outer = b.cylinder(14.0, 10.0).unwrap();
    let inner = b.cylinder(10.0, 10.0).unwrap();
    let tube = b.cut(outer, inner).unwrap();
    let tube = b.translate(tube, 0.0, 0.0, 30.0).unwrap();
    let c = case(shaft, fix, tube, [20.0, 0.0, 0.0], None);
    let r = measured("flush tube", b.structural(&c).unwrap());
    let lateral = PI * 10.0 * 10.0;
    assert!((r.run.forces[0].exact_area - lateral).abs() < 1e-6);
    // Selected by the corner rule (was 0 mm²); one facet band at the sleeve's open
    // end straddles its edge, so the faceted area is a few % short.
    assert!(
        rel(r.run.forces[0].area, lateral) < 0.15,
        "selected {} of {lateral} mm²",
        r.run.forces[0].area
    );

    // Sleeve + top plate: the lateral strip AND the end disc carry the load.
    let plate = b.cylinder(14.0, 1.0).unwrap();
    let plate = b.translate(plate, 0.0, 0.0, 40.0).unwrap();
    let cap = b.fuse(tube, plate).unwrap();
    let c = case(shaft, fix, cap, [20.0, 0.0, 0.0], None);
    let r = measured("flush sleeve + plate", b.structural(&c).unwrap());
    let whole = lateral + PI * 25.0;
    assert!((r.run.forces[0].exact_area - whole).abs() < 1e-6);
    assert!(
        rel(r.run.forces[0].area, whole) < 0.15,
        "selected {} of {whole} mm²",
        r.run.forces[0].area
    );
}
