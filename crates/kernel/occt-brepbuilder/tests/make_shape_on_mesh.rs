// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBuilderAPI_MakeShapeOnMesh: the text of the shape is OCCT's. Answers from oracle/mesh_onmesh.cpp.

use occt_brepbuilder::make_shape_on_mesh;
use occt_topo::brep_tools;
use occt_gp::Pnt;
use occt_testkit::{fa, golden};
use occt_topo::poly::Triangulation;

#[test]
fn the_shape_on_a_mesh() {
    for c in golden("mesh_onmesh") {
        let nodes = c["nodes"].as_array().unwrap().iter().map(|p| {
            let [x, y, z]: [f64; 3] = fa(p);
            Pnt::new(x, y, z)
        });
        let triangles = c["triangles"].as_array().unwrap().iter().map(|t| [0, 1, 2].map(|k| t[k].as_u64().unwrap() as usize));
        let mesh = Triangulation::from_nodes(nodes.collect(), triangles.collect());
        let text = match make_shape_on_mesh(&mesh) {
            Ok(Some(s)) => brep_tools::write(&s),
            Ok(None) => "not done".into(),
            Err(_) => "raised".into(),
        };
        let theirs = c["brep"].as_str().unwrap();
        let first = text.lines().zip(theirs.lines()).find(|(a, b)| a != b);
        assert!(text == theirs, "{}: {first:?}, {} lines for {}", c["name"], text.lines().count(), theirs.lines().count());
    }
}
