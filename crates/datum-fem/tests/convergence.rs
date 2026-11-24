//! The mesh-convergence gate: a sharp re-entrant corner is a stress
//! singularity and must come back NON-CONVERGED naming the corner, never a
//! number; a smooth case converges.

mod common;

use common::*;
use datum_fem::*;

#[test]
fn reentrant_corner_is_non_converged_at_the_corner() {
    let g = l_bracket_geo();
    // Fix the end of arm B, pull the end of arm A sideways: the inner corner
    // at (10, 10, z) carries the bending moment through a sharp 270° edge.
    let case = LoadCase::new("L bracket")
        .fix("arm B end", plane_y(40.0))
        .force("arm A end", plane_x(40.0), [0.0, -50.0, 0.0]);
    let (m, p) = (pla(), PrintModel::solid());
    let problem = Problem {
        geometry: &g,
        case: &case,
        material: &m,
        print: &p,
    };
    let a = engine()
        .analyze(&problem, &Settings::with_mesh_size(4.0))
        .unwrap();
    eprintln!(
        "[timing] L bracket total {:.3} s ({} + {} tets): {:?}",
        a.elapsed.as_secs_f64(),
        a.coarse.elements,
        a.refined.elements,
        a.convergence
    );
    assert!(!a.is_converged());
    let nc = a.result().unwrap_err();
    assert_eq!(nc.quantity, Quantity::MaxVonMises);
    assert!(
        nc.refined > nc.coarse,
        "a singular peak grows under refinement"
    );
    assert_eq!(
        a.result().err().map(|n| n.quantity),
        Some(Quantity::MaxVonMises)
    );
    assert!(nc.relative_change > DEFAULT_STRESS_TOLERANCE);
    // The location names the re-entrant edge (x = y = 10, any z).
    let d = ((nc.location[0] - 10.0).powi(2) + (nc.location[1] - 10.0).powi(2)).sqrt();
    assert!(d <= a.refined.mesh_size, "location {:?}", nc.location);
}

#[test]
fn filleted_corner_converges() {
    // The same bracket with a 5 mm inner fillet: no singularity.
    let g = Geometry::GeoScript(
        "SetFactory(\"OpenCASCADE\");\n\
         Box(1) = {0, 0, 0, 40, 10, 10};\n\
         Box(2) = {0, 0, 0, 10, 40, 10};\n\
         Box(3) = {10, 10, 0, 5, 5, 10};\n\
         Cylinder(4) = {15, 15, -1, 0, 0, 12, 5};\n\
         BooleanDifference(5) = { Volume{3}; Delete; }{ Volume{4}; Delete; };\n\
         BooleanUnion{ Volume{1}; Delete; }{ Volume{2}; Volume{5}; Delete; }\n"
            .to_string(),
    );
    let case = LoadCase::new("L bracket filleted")
        .fix("arm B end", plane_y(40.0))
        .force("arm A end", plane_x(40.0), [0.0, -50.0, 0.0]);
    let (m, p) = (pla(), PrintModel::solid());
    let problem = Problem {
        geometry: &g,
        case: &case,
        material: &m,
        print: &p,
    };
    let a = engine()
        .analyze(&problem, &Settings::with_mesh_size(3.0))
        .unwrap();
    eprintln!(
        "[timing] filleted L total {:.3} s ({} + {} tets): {:?}",
        a.elapsed.as_secs_f64(),
        a.coarse.elements,
        a.refined.elements,
        a.convergence
    );
    let s = a.result().expect("a filleted corner converges");
    assert!(s.max_von_mises.value > 0.0);
}
