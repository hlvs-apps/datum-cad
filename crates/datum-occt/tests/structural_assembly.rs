//! `GeometryBackend::structural_assembly` through the REAL backend path: members as OCCT
//! solids → STEP → gmsh per member → CalculiX, regions selected on every member's
//! surface. What a region's coverage must hold for an assembly: every MEMBER's share of
//! it, not only the sum.
//!
//! These tests need gmsh and CalculiX (`ccx`). Decision D10: without them they FAIL
//! (never skip), and the failure carries the install hint.

use std::path::PathBuf;

use datum_core::geom::{
    FemAssemblyCase, FemFixture, FemForce, FemIndeterminate, FemInterfaceModel, FemLimits,
    FemMaterial, FemMember, FemMeshSpec, FemOutcome, FemPrint, FemRegionKind, GeometryBackend,
    Handle,
};
use datum_occt::{FemConfig, OcctBackend};

/// Scratch root under the cargo target dir (never the system temp dir).
fn tmp_root() -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("datum-occt-structural-assembly")
}

/// A backend with scratch under the target dir and NO result cache (every test really
/// runs gmsh + ccx).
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

/// The box `lo..hi`.
fn block(b: &mut OcctBackend, lo: [f64; 3], hi: [f64; 3]) -> Handle {
    let r = b
        .box3(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2])
        .expect("box");
    b.translate(r, lo[0], lo[1], lo[2]).expect("place box")
}

// Value: protects=a region's coverage is checked PER MEMBER on both mesh levels;
// fails_when=only the summed selected area is compared with the summed exact overlap, so a
// force region on a 20 × 20 mm end face of one member and a 0.002 mm strip of another
// (between the classifier's sample points) selects 400 + 0 mm² against 400 + 0.06 mm²,
// passes the 50 % check, and the second member's whole share of the load is silently
// dropped; why_new=review finding 3; seam=datum-fem RegionAreas ↔ datum-occt
// member_coverage; no_claim=how large a dropped share matters physically.
#[test]
fn a_member_s_share_of_a_region_the_mesh_misses_is_under_resolved() {
    let mut b = backend();
    // `low` [0, 80] × [0, 20] × [0, 20]; `up` [0, 60] × [0, 20] × [20, 30] on top of it.
    let low = block(&mut b, [0.0, 0.0, 0.0], [80.0, 20.0, 20.0]);
    let up = block(&mut b, [0.0, 0.0, 20.0], [60.0, 20.0, 30.0]);
    // The root clamps both members' x = 0 end faces.
    let root = block(&mut b, [-1.0, -5.0, -5.0], [0.0, 25.0, 35.0]);
    // The tip region: `low`'s whole 20 × 20 mm end face at x = 80 (`up` ends at x = 60)
    // and a 0.002 mm wide slab through `up`'s top at x = 30 — on `up` a strip of its top
    // face (0.002 × 20 mm) and of its two sides (0.002 × 5 mm each): 0.06 mm².
    let end = block(&mut b, [80.0, -5.0, -5.0], [81.0, 25.0, 25.0]);
    let strip = block(&mut b, [30.0, -5.0, 25.0], [30.002, 25.0, 35.0]);
    let tip = b.compound(&[end, strip]).expect("tip region");
    let member = |name: &str, part: Handle| FemMember {
        name: name.into(),
        part,
        material: pla(),
        print: FemPrint::solid(),
    };
    let case = FemAssemblyCase {
        name: "strip".into(),
        members: vec![member("low", low), member("up", up)],
        fixtures: vec![FemFixture {
            name: "root".into(),
            region: root,
        }],
        forces: vec![FemForce {
            name: "tip".into(),
            region: tip,
            force: [0.0, 0.0, -20.0],
        }],
        interface: FemInterfaceModel::Tied,
        bonded: Vec::new(),
        fasteners: Vec::new(),
        contact_distance: 0.3,
        mesh: FemMeshSpec {
            size: Some(4.0),
            ..FemMeshSpec::default()
        },
        limits: FemLimits::default(),
        vtu: None,
    };
    match b
        .structural_assembly(&case)
        .expect("the assembly case runs")
    {
        FemOutcome::Indeterminate(i) => match *i {
            FemIndeterminate::RegionUnderResolved {
                kind,
                ref name,
                ref member,
                exact_area,
                ..
            } => {
                assert_eq!(kind, FemRegionKind::Force, "{i}");
                assert_eq!(name, "tip", "{i}");
                assert_eq!(member.as_deref(), Some("up"), "{i}");
                assert!(
                    (exact_area - 0.06).abs() < 1e-3,
                    "up's exact share of the tip: {exact_area}"
                );
                let text = i.to_string();
                assert!(
                    text.contains("of member `up`") || text.contains("on member `up`"),
                    "{text}"
                );
                assert!(i.hint().contains("member `up`"), "{}", i.hint());
            }
            ref other => panic!(
                "expected RegionUnderResolved on member `up`, got: {other} (fix: {}). FEM \
                 tests need gmsh and CalculiX (D10: fail, never skip)",
                other.hint()
            ),
        },
        FemOutcome::Measured(r) => panic!(
            "`up`'s share of the tip region was dropped but the case was MEASURED: forces \
             {:?}",
            r.run.forces
        ),
        FemOutcome::Invalid(e) => panic!("expected RegionUnderResolved, got INVALID: {e}"),
    }
}
