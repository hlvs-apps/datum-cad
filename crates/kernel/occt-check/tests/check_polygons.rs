// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepCheck_Edge::CheckPolygonOnTriangulation on meshed bodies, whole and spoiled, against OCCT
//! (oracle/check_polygons.cpp).
use occt_check::{Analyzer, Status};
use occt_gp::Pnt;
use occt_testkit::{f, fs, golden};
use occt_topo::brep::tool as bt;
use occt_topo::poly::{HTriangulation, PolygonOnTriangulation, Triangulation};
use occt_topo::{top_exp, Builder, Edge, Face, IndexedMapOfShape, ShapeEnum};
use serde_json::Value;
use std::sync::Arc;

fn whole(v: &Value) -> Vec<usize> {
    fs(v).iter().map(|x| *x as usize).collect()
}

#[test]
fn polygons_on_triangulations() {
    let mut bad_edges = 0;
    for c in golden("check_polygons") {
        let s = occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
        let mut m = IndexedMapOfShape::new();
        top_exp::map_shapes_all(&s, &mut m, true, true);
        let shape = |v: &Value| m.find_key(v.as_u64().unwrap() as usize).clone();
        for t in c["mesh"].as_array().unwrap() {
            let nodes = fs(&t[2]).chunks(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect();
            let triangles = whole(&t[3]).chunks(3).map(|t| [t[0], t[1], t[2]]).collect();
            let mut mesh = Triangulation::from_nodes(nodes, triangles);
            mesh.deflection = f(&t[1]);
            Builder.update_face_triangulation(&Face::from_shape_unchecked(shape(&t[0])), Some(HTriangulation::new(mesh)), true).unwrap();
        }
        for p in c["polygons"].as_array().unwrap() {
            let polygon = |nodes: &Value| {
                Some(Arc::new(PolygonOnTriangulation { nodes: whole(nodes), parameters: fs(&p[4]), deflection: f(&p[2]) }))
            };
            let e = Edge::from_shape_unchecked(shape(&p[0]));
            let (mesh, at) = bt::triangulation(&Face::from_shape_unchecked(shape(&p[1])));
            if fs(&p[5]).is_empty() {
                Builder.update_edge_polygon_on_triangulation(&e, polygon(&p[3]), mesh.as_ref(), &at).unwrap();
            } else {
                Builder.update_edge_polygons_on_triangulation(&e, polygon(&p[3]), polygon(&p[5]), mesh.as_ref(), &at).unwrap();
            }
        }
        let a = Analyzer::new(&s, true).unwrap();
        let is_bad = |i: &usize| {
            let x = m.find_key(*i);
            x.shape_type() == ShapeEnum::Edge && a.result(x).unwrap().status().contains(&Status::InvalidPolygonOnTriangulation)
        };
        let bad: Vec<usize> = (1..=m.extent()).filter(is_bad).collect();
        bad_edges += bad.len();
        assert_eq!(bad, whole(&c["bad"]), "{}", c["name"]);
        assert_eq!(a.is_valid_shape(), Ok(f(&c["valid"]) == 1.), "{}", c["name"]);
    }
    assert!(bad_edges > 10);
}
