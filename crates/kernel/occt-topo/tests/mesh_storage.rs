// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Triangulations on faces and polygons on edges: BRep_Builder::UpdateFace / UpdateEdge, BRep_Tool, BRepTools::Clean.

use occt_geom::{HCurve, Line, Plane, Surface};
use occt_gp::{Ax3, Dir, Pnt, Trsf, Vec3};
use occt_topo::brep::tool as bt;
use occt_topo::poly::{mesh_purpose, HTriangulation, Polygon3D, PolygonOnTriangulation, Triangulation};
use occt_topo::{brep_tools, Builder, Edge, Face, Location};
use std::sync::Arc;

fn line() -> HCurve {
    Arc::new(Line::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::new(1.0, 0.0, 0.0).unwrap()).into())
}

fn triangle() -> HTriangulation {
    let p = |x, y| Pnt::new(x, y, 0.0);
    HTriangulation::new(Triangulation::from_nodes(vec![p(0.0, 0.0), p(1.0, 0.0), p(0.0, 1.0)], vec![[1, 2, 3]]))
}

fn polygon(nodes: &[usize]) -> Option<Arc<PolygonOnTriangulation>> {
    Some(Arc::new(PolygonOnTriangulation { nodes: nodes.to_vec(), ..Default::default() }))
}

fn face_with_edge() -> (Face, Edge) {
    let b = Builder;
    let f = b.make_face(Some(Arc::new(Surface::Plane(Plane::new(Ax3::default())))), 1e-7);
    let e = b.make_edge(Some(line()), 1e-7);
    let w = b.make_wire();
    b.add(&w, &e).unwrap();
    b.add(&f, &w).unwrap();
    (f, e)
}

#[test]
fn a_moved_edge_finds_its_polygon() {
    let b = Builder;
    let (f, e) = face_with_edge();
    let mut t = Trsf::default();
    t.set_translation(&Vec3::new(1.0, 2.0, 3.0));
    let at = Location::new(&t);
    let (moved_f, moved_e) = (f.moved(&at), e.moved(&at));
    let mesh = triangle();
    b.update_face_triangulation(&moved_f, Some(mesh.clone()), true).unwrap();
    let (found, l) = bt::triangulation(&moved_f);
    assert!(found.as_ref().is_some_and(|x| x.same(&mesh)));
    assert_eq!(l, at);
    b.update_edge_polygon_on_triangulation(&moved_e, polygon(&[1, 2]), found.as_ref(), &l).unwrap();
    // The same edge and face where they were made.
    let (found, l) = bt::triangulation(&f);
    let nodes = bt::polygon_on_triangulation(&e, found.as_ref(), &l).unwrap().nodes.clone();
    assert_eq!(nodes, [1, 2]);
    // Another triangulation has no polygon there, nor has the edge alone.
    assert!(bt::polygon_on_triangulation(&e, Some(&triangle()), &l).is_none());
    assert!(bt::polygon_on_triangulation(&moved_e, found.as_ref(), &l).is_none());
    // A seam has two, told apart by the orientation of the edge.
    b.update_edge_polygons_on_triangulation(&e, polygon(&[1, 2]), polygon(&[3, 2]), found.as_ref(), &l).unwrap();
    assert!(bt::is_closed_on_face(&e, &f));
    assert_eq!(bt::polygon_on_triangulation(&e.reversed(), found.as_ref(), &l).unwrap().nodes, [3, 2]);
    assert_eq!(bt::polygon_on_triangulation(&e, found.as_ref(), &l).unwrap().nodes, [1, 2]);
}

#[test]
fn a_face_keeps_a_list() {
    let b = Builder;
    let (f, _) = face_with_edge();
    let (one, two, three) = (triangle(), triangle(), triangle());
    two.write().purpose = mesh_purpose::PRESENTATION;
    let f2 = b.make_face_triangulations(vec![one.clone(), two.clone()], None).unwrap();
    let active = |f: &Face| bt::triangulation(f).0.unwrap();
    assert!(active(&f2).same(&one));
    assert!(bt::triangulation_for(&f2, mesh_purpose::PRESENTATION).0.unwrap().same(&two));
    assert!(bt::triangulation_for(&f2, mesh_purpose::USER).0.is_none());
    assert!(bt::triangulation_for(&f2, mesh_purpose::USER | mesh_purpose::ANY_FALLBACK).0.unwrap().same(&one));
    // One that is in the list becomes the active one, a new one takes its place.
    b.update_face_triangulation(&f2, Some(two.clone()), false).unwrap();
    assert!(active(&f2).same(&two) && one.read().purpose == 0);
    b.update_face_triangulation(&f2, Some(three.clone()), false).unwrap();
    assert!(active(&f2).same(&three) && bt::triangulations(&f2).0.len() == 2);
    assert!(b.make_face_triangulations(vec![one], Some(triangle())).is_err());
    // A face with none takes none that is not to replace the list, as in OCCT.
    b.update_face_triangulation(&f, Some(triangle()), false).unwrap();
    assert!(bt::triangulation(&f).0.is_none());
}

#[test]
fn clean_takes_all_off() {
    let b = Builder;
    let (f, e) = face_with_edge();
    let free = b.make_edge(Some(line()), 1e-7);
    let bare = b.make_face_triangulation(Some(triangle()));
    let all = b.make_compound();
    for s in [f.as_shape(), free.as_shape(), bare.as_shape()] {
        b.add(&all, s).unwrap();
    }
    let (mesh, other) = (triangle(), triangle());
    let none = Location::default();
    b.update_face_triangulation(&f, Some(mesh.clone()), true).unwrap();
    for t in [&mesh, &other] {
        b.update_edge_polygon_on_triangulation(&e, polygon(&[1, 2]), Some(t), &none).unwrap();
    }
    b.update_edge_polygon3d(&free, Some(Arc::new(Polygon3D::default())), &none).unwrap();
    assert!(brep_tools::triangulation(&f, 0.0, false));
    assert!(brep_tools::triangulation(&all, 0.0, true));
    brep_tools::clean(&all, false).unwrap();
    assert!(bt::triangulation(&f).0.is_none());
    assert!(bt::polygon_on_triangulation(&e, Some(&mesh), &none).is_none());
    assert!(bt::polygon3d(&free).0.is_none());
    // A face without a surface has nothing else.
    assert!(bt::triangulation(&bare).0.is_some());
    // A polygon on a triangulation that the shape does not have stays, unless it is forced.
    assert!(bt::polygon_on_triangulation(&e, Some(&other), &none).is_some());
    brep_tools::clean(&all, true).unwrap();
    assert!(bt::polygon_on_triangulation_index(&e, 1).is_none());
    assert!(!brep_tools::triangulation(&f, 1.0, false));
}

#[test]
fn a_copy_without_children_has_no_mesh() {
    let b = Builder;
    let (f, e) = face_with_edge();
    let t = triangle();
    b.update_face_triangulation(&f, Some(t.clone()), true).unwrap();
    b.update_edge_polygon_on_triangulation(&e, polygon(&[1, 2]), Some(&t), &Location::default()).unwrap();
    assert!(bt::triangulation(&f.empty_copied()).0.is_none());
    assert!(bt::polygon_on_triangulation_index(&e.empty_copied(), 1).is_none());
    assert!(bt::curve(&e.empty_copied()).0.is_some());
}

#[test]
fn threads_share_a_face() {
    let (f, e) = face_with_edge();
    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| {
                let none = Location::default();
                for _ in 0..2000 {
                    let t = triangle();
                    Builder.update_face_triangulation(&f, Some(t.clone()), true).unwrap();
                    Builder.update_edge_polygon_on_triangulation(&e, polygon(&[1, 2]), Some(&t), &none).unwrap();
                    assert!(bt::polygon_on_triangulation(&e, Some(&t), &none).is_some());
                    assert_eq!(bt::triangulation(&f).0.unwrap().read().nb_triangles(), 1);
                    Builder.update_edge_polygon_on_triangulation(&e, None, Some(&t), &none).unwrap();
                }
            });
        }
    });
    assert!(bt::polygon_on_triangulation_index(&e, 1).is_none());
}

#[test]
fn normals_are_the_sum_of_the_triangles() {
    let mut t = triangle().read().clone();
    t.compute_normals().unwrap();
    assert_eq!(t.normals, [[0.0, 0.0, 1.0]; 3]);
    t.update_cached_min_max();
    assert_eq!(t.cached_min_max, Some((Pnt::new(0.0, 0.0, 0.0), Pnt::new(1.0, 1.0, 0.0))));
    t.triangles.push([1, 2, 7]);
    assert!(t.compute_normals().is_err());
}
