// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0
//! Bodies written as triangles, read, and sewn together again.

use std::f64::consts::PI;

use occt_check::Analyzer;
use occt_gprop::{surface_properties, volume_properties};
use occt_io::{
    read_stl, stl_to_shape, write_stl_ascii, write_stl_binary, StlTriangle,
};
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::{Shape, ShapeEnum};

fn shape_volume(shape: &Shape) -> f64 {
    volume_properties(shape, false, false)
        .expect("volume_properties")
        .mass()
}

fn shape_area(shape: &Shape) -> f64 {
    surface_properties(shape, false)
        .expect("surface_properties")
        .mass()
}

fn assert_brep_valid(shape: &Shape, label: &str) {
    let analyzer = Analyzer::new(shape, true).unwrap_or_else(|e| {
        panic!("{label}: BRepCheck_Analyzer::new failed: {e:?}");
    });
    let valid = analyzer.is_valid_shape().unwrap_or_else(|e| {
        panic!("{label}: BRepCheck_Analyzer::is_valid_shape failed: {e:?}");
    });
    if !valid {
        let mut diag = String::new();
        for i in 1..=analyzer.extent() {
            let k = analyzer.find_key(i);
            if let Some(res) = analyzer.result_at(i) {
                let st = res.status();
                if st.iter().any(|s| *s != occt_check::Status::NoError) {
                    diag.push_str(&format!("\n  {:?} {:?}: {st:?}", k.shape_type(), k.orientation()));
                }
                for (ctx, lst) in res.base().contexts() {
                    if lst.iter().any(|s| *s != occt_check::Status::NoError) {
                        diag.push_str(&format!(
                            "\n  {:?} {:?} in {:?}: {lst:?}",
                            k.shape_type(),
                            k.orientation(),
                            ctx.shape_type()
                        ));
                    }
                }
            }
        }
        panic!("{label}: BRepCheck_Analyzer reported invalid shape:{diag}");
    }
}

fn assert_close(actual: f64, expected: f64, rel_tol: f64, label: &str) {
    let abs_tol = rel_tol * expected.abs().max(1.0);
    assert!(
        (actual - expected).abs() <= abs_tol,
        "{label}: actual={actual}, expected={expected}, diff={}, tol={abs_tol}",
        (actual - expected).abs()
    );
}

// ============================================================================
// STL Tests
// ============================================================================

#[test]
fn stl_binary_and_ascii_roundtrip_box_and_cylinder() {
    // 1. Box 10 x 20 x 30 -> exact volume 6000, 12 triangles (2 per face).
    let box_shape = MakeBox::new(10.0, 20.0, 30.0).solid().unwrap().into_shape();

    let bin_bytes = write_stl_binary(&box_shape, 0.1, 0.5).expect("write_stl_binary box");
    let bin_mesh = read_stl(&bin_bytes).expect("read_stl binary box");
    assert_eq!(bin_mesh.triangles.len(), 12, "box should have 12 triangles");
    let (bmin, bmax) = bin_mesh.bounding_box().unwrap();
    assert_close(bmin[0], 0.0, 1e-5, "box bin xmin");
    assert_close(bmin[1], 0.0, 1e-5, "box bin ymin");
    assert_close(bmin[2], 0.0, 1e-5, "box bin zmin");
    assert_close(bmax[0], 10.0, 1e-5, "box bin xmax");
    assert_close(bmax[1], 20.0, 1e-5, "box bin ymax");
    assert_close(bmax[2], 30.0, 1e-5, "box bin zmax");
    assert_close(bin_mesh.signed_volume(), 6000.0, 1e-5, "box bin volume");

    let ascii_str = write_stl_ascii(&box_shape, "test_box", 0.1, 0.5).expect("write_stl_ascii box");
    assert!(ascii_str.starts_with("solid test_box"));
    assert!(ascii_str.trim_end().ends_with("endsolid test_box"));
    let ascii_mesh = read_stl(ascii_str.as_bytes()).expect("read_stl ascii box");
    assert_eq!(ascii_mesh.triangles.len(), bin_mesh.triangles.len());
    assert_close(ascii_mesh.signed_volume(), 6000.0, 1e-5, "box ascii volume");

    // 2. Binary STL whose 80-byte header starts with "solid " must STILL be detected as binary!
    let mut tricky_bin = bin_bytes.clone();
    tricky_bin[..6].copy_from_slice(b"solid ");
    let tricky_mesh = read_stl(&tricky_bin).expect("read_stl binary with 'solid ' header");
    assert_eq!(tricky_mesh.triangles.len(), 12);
    assert_close(tricky_mesh.signed_volume(), 6000.0, 1e-5, "tricky bin volume");

    // 3. Cylinder R=5, H=20 -> volume = PI * 25 * 20 = 500*PI.
    let cyl_shape = MakeOneAxis::cylinder(5.0, 20.0).solid().unwrap().into_shape();
    let cyl_bin = write_stl_binary(&cyl_shape, 0.05, 0.2).expect("write_stl_binary cyl");
    let cyl_ascii = write_stl_ascii(&cyl_shape, "cyl", 0.05, 0.2).expect("write_stl_ascii cyl");
    let cyl_bin_mesh = read_stl(&cyl_bin).expect("read_stl bin cyl");
    let cyl_ascii_mesh = read_stl(cyl_ascii.as_bytes()).expect("read_stl ascii cyl");

    assert!(cyl_bin_mesh.triangles.len() >= 24);
    assert_eq!(cyl_bin_mesh.triangles.len(), cyl_ascii_mesh.triangles.len());
    let (cmin, cmax) = cyl_bin_mesh.bounding_box().unwrap();
    assert_close(cmin[0], -5.0, 0.01, "cyl xmin");
    assert_close(cmax[0], 5.0, 0.01, "cyl xmax");
    assert_close(cmin[2], 0.0, 1e-5, "cyl zmin");
    assert_close(cmax[2], 20.0, 1e-5, "cyl zmax");
    let expected_cyl_vol = PI * 25.0 * 20.0;
    assert_close(cyl_bin_mesh.signed_volume(), expected_cyl_vol, 0.02, "cyl bin volume");
    assert_close(cyl_ascii_mesh.signed_volume(), expected_cyl_vol, 0.02, "cyl ascii volume");
}

#[test]
fn stl_skips_degenerate_triangles_and_sews_box_to_solid() {
    // Build a 10x10x10 cube STL + inject a zero-area degenerate triangle, verify read_stl skips it
    // and stl_to_shape builds a valid closed Solid of exact volume 1000.0.
    let cube = MakeBox::new(10.0, 10.0, 10.0).solid().unwrap().into_shape();
    let mut ascii = write_stl_ascii(&cube, "cube10", 0.1, 0.5).unwrap();
    let degen_facet = "\
  facet normal 0 0 1
    outer loop
      vertex 1 1 1
      vertex 1 1 1
      vertex 2 2 2
    endloop
  endfacet
";
    let insert_pos = ascii.rfind("endsolid").unwrap();
    ascii.insert_str(insert_pos, degen_facet);

    let mesh = read_stl(ascii.as_bytes()).expect("read_stl with degenerate triangle");
    assert_eq!(mesh.triangles.len(), 12, "degenerate triangle must be skipped");

    let sewn = stl_to_shape(&mesh, 1e-3).expect("stl_to_shape cube10");
    assert_eq!(sewn.shape_type(), ShapeEnum::Solid, "closed STL should produce a Solid");
    assert_close(shape_volume(&sewn), 1000.0, 1e-5, "stl_to_shape cube10 volume");
    assert_close(shape_area(&sewn), 600.0, 1e-5, "stl_to_shape cube10 area");
    assert_brep_valid(&sewn, "stl_to_shape cube10");

    // Also test direct manual StlMesh with a degenerate triangle passed directly to stl_to_shape.
    let mut mesh2 = mesh.clone();
    mesh2.triangles.push(StlTriangle {
        normal: [0.0, 0.0, 0.0],
        v: [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
    });
    let sewn2 = stl_to_shape(&mesh2, 1e-3).expect("stl_to_shape skipping collinear tri");
    assert_eq!(sewn2.shape_type(), ShapeEnum::Solid);
    assert_close(shape_volume(&sewn2), 1000.0, 1e-5, "stl_to_shape cube10 #2 volume");
}

// ============================================================================
// STEP AP214/AP242 Round-Trip Tests
// ============================================================================
