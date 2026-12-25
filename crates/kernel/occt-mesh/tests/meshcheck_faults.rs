// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Shapes that were meshed wrong once. The shapes are in goldens/meshcheck_faults.json (`meshcheck golden`).

mod common;
#[path = "common/check.rs"]
mod check;

use occt_mesh::STATUS_FAILURE;
use occt_topo::{brep_tools, Shape};
use std::f64::consts::PI;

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
fn an_edge_without_a_curve_in_space_spoils_its_own_face_only() {
    let (_, status, triangles) = mesh("bare-edge-beside-a-box-0", "D0.05A0.5");
    assert_eq!((status, triangles), (STATUS_FAILURE, vec![2, 2, 2, 2, 2, 2, 0]));
}

/// A face on a plane inside of an ellipse with the radii 5 and 3 that was offset by 1. The edge has no pcurve, as on
/// planes it often has none. Steiner's formula gives the area.
#[test]
fn an_offset_curve_bounds_a_plane_face() {
    let (s, status, triangles) = mesh("tilted-0-3", "D0.001A0.5");
    let n = 1000;
    let step = 2.0 * PI / n as f64;
    let length: f64 = (0..n).map(|i| (5.0 * (i as f64 * step).sin()).hypot(3.0 * (i as f64 * step).cos()) * step).sum();
    let area = PI * 5.0 * 3.0 + length + PI;
    let mesh = common::faces(&s).next().map(|f| check::measure(&f).surface).unwrap();
    // The corners lie on the edge, so the triangles lie inside of it.
    let lost = area - mesh;
    assert!(status == 0 && lost > 0.0 && lost < 0.001 * (length + 2.0 * PI), "status {status}, {triangles:?}, {mesh} for {area}");
}

/// The number of triangles for a relative deflection goes with the box of the face.
#[test]
fn a_relative_deflection_on_a_spline_face() {
    let (_, status, triangles) = mesh("trimmed-1-net", "D0.005A0.5R");
    assert_eq!((status, triangles), (0, vec![83]));
}

/// A prism on a star of 83 corners.
#[test]
fn the_ends_of_a_star_prism_are_covered_once() {
    let (s, status, _) = mesh("star-13", "D0.01A0.5");
    let m = check::measure(&s);
    let (volume, surface) = (24.084165623755393, 303.90547995574138);
    assert_eq!((status, m.open_sides), (0, 0));
    assert!((m.volume - volume).abs() < 1e-9 * volume && (m.surface - surface).abs() < 1e-9 * surface, "{m:?}");
}

/// The mantle of an elliptic cylinder is a surface of extrusion.
#[test]
fn delabella_meshes_a_surface_of_extrusion() {
    let (s, status, triangles) = mesh("ellipse-prism-0", "D0.001A0.5b");
    assert!(status == 0 && triangles.iter().all(|&n| n > 0), "status {status}, {triangles:?}");
    let m = check::measure(&s);
    let (volume, surface) = (1787.883701506239, 834.0818344590773);
    assert!(m.open_sides == 0 && volume - m.volume < 0.001 * surface && surface - m.surface < 0.001 * surface, "{m:?}");
}
