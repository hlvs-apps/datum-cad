//! The mesh-convergence gate: a sharp re-entrant corner is a stress
//! singularity. Judged everywhere it comes back NON-CONVERGED naming the
//! corner, never a number; with the default edge zones its growing peak is a
//! listed edge peak and the safety factor is evaluated away from it. A smooth
//! case converges.

mod common;

use common::*;
use datum_fem::*;

/// The L bracket, arm B's end fixed, arm A's end pulled sideways: the inner
/// corner at (10, 10, z) carries the bending moment through a sharp 270° edge.
fn l_bracket_case() -> LoadCase {
    LoadCase::new("L bracket")
        .fix("arm B end", plane_y(40.0))
        .force("arm A end", plane_x(40.0), [0.0, -50.0, 0.0])
}

#[test]
fn reentrant_corner_is_non_converged_at_the_corner_when_judged_everywhere() {
    let g = l_bracket_geo();
    let case = l_bracket_case();
    let (m, p) = (pla(), PrintModel::solid());
    let problem = Problem {
        geometry: &g,
        case: &case,
        material: &m,
        print: &p,
    };
    // No edge zones: every stress is judged, the corner's included.
    let settings = Settings {
        exclusion: FixtureExclusion::Off,
        ..Settings::with_mesh_size(4.0)
    };
    let a = engine().analyze(&problem, &settings).unwrap();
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
fn reentrant_corner_peak_is_an_edge_peak_not_the_safety_factor() {
    let g = l_bracket_geo();
    let case = l_bracket_case();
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
    let corner = |s: &Solution| {
        s.edge_zones
            .iter()
            .find(|z| z.edge == SingularEdge::ReentrantCorner)
            .copied()
            .expect("the sharp inner edge is detected")
    };
    let (zc, zr) = (corner(&a.coarse), corner(&a.refined));
    eprintln!(
        "L bracket: corner zone {} → {} MPa (hot spot {:?} → {:?}); {:?}",
        zc.max_von_mises.value,
        zr.max_von_mises.value,
        zc.hot_spot_von_mises.map(|e| e.value),
        zr.hot_spot_von_mises.map(|e| e.value),
        a.convergence
    );
    let r = a.result().expect("away from the corner the stress settles");
    // The corner's peak grows under refinement (a singularity): listed, with its
    // growth, at the corner, implying a LOWER safety factor than the governing one.
    let peak = r
        .edge_peaks
        .iter()
        .find(|e| e.edge == SingularEdge::ReentrantCorner)
        .expect("the corner's peak is listed");
    assert!(peak.growth > DEFAULT_STRESS_TOLERANCE, "{peak:?}");
    assert!(peak.safety_factor.value < r.safety_factor.value);
    let at = peak.safety_factor.location;
    let d = ((at[0] - 10.0).powi(2) + (at[1] - 10.0).powi(2)).sqrt();
    assert!(d <= a.coarse.mesh_size, "peak at {at:?}");
    // The governing stress is no singular peak: at most the corner zone's
    // hot-spot stress (the outside field extrapolated to the corner), and never
    // below the stress just outside the zone.
    let hot = zc
        .hot_spot_von_mises
        .into_iter()
        .chain(zr.hot_spot_von_mises)
        .map(|e| e.value)
        .fold(0.0, f64::max);
    let outside = a
        .coarse
        .max_von_mises
        .value
        .max(a.refined.max_von_mises.value);
    assert!(r.max_von_mises.value >= outside);
    assert!(r.max_von_mises.value <= hot.max(outside) + 1e-12);
    assert!(r.max_von_mises.value < zr.max_von_mises.value);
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
