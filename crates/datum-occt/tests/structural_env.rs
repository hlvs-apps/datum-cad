//! The REAL process-environment path of the FEM tool lookup (D10): `DATUM_GMSH_LIBRARY`
//! pointing at a nonexistent file makes `structural` INDETERMINATE with the install
//! hint — never a panic, never a number. One test in this binary: it mutates the
//! process environment.

use datum_core::geom::{
    FemCase, FemFixture, FemForce, FemIndeterminate, FemLimits, FemMaterial, FemMeshSpec,
    FemOutcome, FemPrint, FemTool, GeometryBackend,
};
use datum_occt::OcctBackend;

#[test]
fn datum_gmsh_pointing_nowhere_is_indeterminate_with_the_hint() {
    // SAFETY: this binary has exactly one test, so no other thread reads the
    // environment concurrently.
    unsafe {
        std::env::remove_var("DATUM_GMSH");
        std::env::set_var("DATUM_GMSH_LIBRARY", "/nonexistent/datum-test/gmsh");
    }
    let mut b = OcctBackend::new();
    let part = b.box3(100.0, 10.0, 10.0).unwrap();
    let root = b.box3(1.0, 20.0, 20.0).unwrap();
    let root = b.translate(root, -1.0, -5.0, -5.0).unwrap();
    let tip = b.box3(1.0, 20.0, 20.0).unwrap();
    let tip = b.translate(tip, 100.0, -5.0, -5.0).unwrap();
    let case = FemCase {
        name: "cantilever".into(),
        part,
        fixtures: vec![FemFixture {
            name: "root".into(),
            region: root,
        }],
        forces: vec![FemForce {
            name: "tip".into(),
            region: tip,
            force: [0.0, 0.0, -100.0],
        }],
        material: FemMaterial {
            name: "PLA".into(),
            youngs_modulus: 3500.0,
            poisson_ratio: 0.35,
            tensile_strength_xy: 50.0,
            tensile_strength_z: 30.0,
        },
        print: FemPrint::solid(),
        mesh: FemMeshSpec::default(),
        limits: FemLimits::default(),
        vtu: None,
    };
    let out = b.structural(&case);
    unsafe { std::env::remove_var("DATUM_GMSH_LIBRARY") };
    match out.expect("a missing tool is an outcome, not a backend error") {
        FemOutcome::Indeterminate(i) => {
            match &*i {
                FemIndeterminate::ToolMissing { tool, searched, .. } => {
                    assert_eq!(*tool, FemTool::Gmsh);
                    assert!(
                        searched.contains("/nonexistent/datum-test/gmsh"),
                        "{searched}"
                    );
                }
                other => panic!("expected ToolMissing, got {other:?}"),
            }
            let msg = i.to_string();
            assert!(msg.contains("apt install libgmsh-dev"), "{msg}");
            assert!(i.hint().contains("DATUM_GMSH_LIBRARY"), "{}", i.hint());
        }
        other => panic!("expected INDETERMINATE, got {other:?}"),
    }
}
