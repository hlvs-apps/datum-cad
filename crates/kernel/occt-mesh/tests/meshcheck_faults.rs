// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Shapes that are meshed wrong. The shapes are in goldens/meshcheck_faults.json (`meshcheck golden`).

mod common;
#[path = "common/check.rs"]
mod check;

use occt_mesh::STATUS_FAILURE;
use occt_topo::{brep_tools, Shape};

/// The shape after a mesh with these parameters, its status, and the triangles of each face.
fn mesh(file: &str, spec: &str) -> (Shape, i32, Vec<usize>) {
    let cases = occt_testkit::golden("meshcheck_faults");
    let case = cases.iter().find(|c| c["file"] == file && c["brep"].is_string()).unwrap();
    let mut s = brep_tools::read(case["brep"].as_str().unwrap()).unwrap().shape;
    let status = check::run(&mut s, spec);
    let triangles = common::faces(&s).map(|f| common::face(&f).1).collect();
    (s, status, triangles)
}

/// A block, and beside it a face on a plane whose edge, an ellipse, is known only by its curve in the plane.
/// OCCT meshes the block and says that the other face failed.
#[test]
#[ignore = "fault: one edge that has only an ellipse or a spline as its pcurve on a plane, and no face of the shape is meshed"]
fn an_edge_without_a_curve_in_space_spoils_its_own_face_only() {
    let (_, status, triangles) = mesh("bare-edge-beside-a-box-0", "D0.05A0.5");
    assert_eq!((status, triangles), (STATUS_FAILURE, vec![2, 2, 2, 2, 2, 2, 0]));
}

/// A face on a plane inside of an ellipse that was offset by 1. The edge has no pcurve, as on planes it often has none.
#[test]
#[ignore = "fault: a plane face whose edge is an offset curve without a pcurve gets no triangles"]
fn an_offset_curve_bounds_a_plane_face() {
    let (_, status, triangles) = mesh("tilted-0-3", "D0.05A0.5");
    // 33 in OCCT.
    assert!(status == 0 && triangles[0] > 20, "status {status}, {triangles:?}");
}

/// The number of triangles for a relative deflection goes with the box of the face.
#[test]
#[ignore = "fault: a relative deflection gives other meshes than OCCT's on spline, swept and offset faces"]
fn a_relative_deflection_on_a_spline_face() {
    let (_, status, triangles) = mesh("trimmed-1-net", "D0.005A0.5R");
    assert_eq!((status, triangles), (0, vec![83]));
}

/// A prism on a star of 83 corners.
#[test]
#[ignore = "fault: a star-shaped outline gets triangles that overlap, as in OCCT"]
fn the_ends_of_a_star_prism_are_covered_once() {
    let (s, status, _) = mesh("star-13", "D0.01A0.5");
    let m = check::measure(&s);
    let (volume, surface) = (24.084165623755393, 303.90547995574138);
    assert_eq!((status, m.open_sides), (0, 0));
    assert!((m.volume - volume).abs() < 1e-9 * volume && (m.surface - surface).abs() < 1e-9 * surface, "{m:?}");
}

/// The mantle of an elliptic cylinder is a surface of extrusion.
#[test]
#[ignore = "fault: Delabella leaves a surface of extrusion without triangles and says nothing, as in OCCT"]
fn delabella_meshes_a_surface_of_extrusion() {
    let (_, status, triangles) = mesh("ellipse-prism-0", "D0.05A0.5b");
    assert!(status != 0 || triangles.iter().all(|&n| n > 0), "status {status}, {triangles:?}");
}
