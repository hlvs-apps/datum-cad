// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBuilderAPI_MakeShapeOnMesh (ModelingAlgorithms/TKTopAlgo/BRepBuilderAPI/BRepBuilderAPI_MakeShapeOnMesh.cxx): the
//! triangles of a mesh as plane faces that share their edges and vertices.

use crate::error::{Error, Result};
use crate::{MakeEdge, MakeFace, MakeVertex, MakeWire};
use occt_geom::Curve;
use occt_gp::{gp, precision, Dir, Pln, Pnt};
use occt_topo::brep::tool as bt;
use occt_topo::poly::Triangulation;
use occt_topo::{Builder, Compound, Edge, Orientation};
use std::collections::HashMap;

/// The three sides of a triangle, each as its two nodes in the order in which they come.
fn sides([a, b, c]: [usize; 3]) -> [[usize; 2]; 3] {
    [[a, b], [b, c], [c, a]]
}

/// The direction of the line that the edge lies on.
fn direction(e: &Edge) -> Result<Dir> {
    match bt::curve(e).0.as_deref() {
        Some(Curve::Line(l)) => Ok(*l.position().direction()),
        _ => Err(Error::Failure("BRepBuilderAPI_MakeShapeOnMesh: an edge without a line")),
    }
}

/// BRepBuilderAPI_MakeShapeOnMesh: a compound of the faces, without those whose corners lie together or in a line. None
/// for a mesh without nodes or triangles.
pub fn make_shape_on_mesh(mesh: &Triangulation) -> Result<Option<Compound>> {
    if mesh.nodes.is_empty() || mesh.triangles.is_empty() {
        return Ok(None);
    }
    let node = |i: usize| mesh.node(i).ok_or(Error::Failure("BRepBuilderAPI_MakeShapeOnMesh: no such node"));
    let vertices: Vec<_> = mesh.nodes.iter().map(MakeVertex::new).collect();
    // By the nodes of each edge, the lower one first. The edge runs from there to the higher one.
    let mut edges: HashMap<[usize; 2], Edge> = HashMap::new();
    let key = |[a, b]: [usize; 2]| [a.min(b), a.max(b)];
    for &t in &mesh.triangles {
        if t[0] == t[1] || t[0] == t[2] || t[1] == t[2] {
            continue;
        }
        let p: [Pnt; 3] = [node(t[0])?, node(t[1])?, node(t[2])?];
        if sides([0, 1, 2]).iter().any(|&[a, b]| p[a].square_distance(&p[b]) < gp::resolution()) {
            continue;
        }
        for side in sides(t) {
            if edges.contains_key(&key(side)) {
                continue;
            }
            // Made as the triangle runs, so that the normals stay as they are.
            let [a, b] = side;
            let e = MakeEdge::from_vertices(&vertices[a - 1], &vertices[b - 1])?.edge()?.clone();
            edges.insert(key(side), if b < a { e.reversed() } else { e });
        }
    }
    let result = Builder.make_compound();
    for &t in &mesh.triangles {
        // Triangles that were left out have no edges, unless others have them all.
        let [Some(e1), Some(e2), Some(e3)] =
            sides(t).map(|s| edges.get(&key(s)).map(|e| if s[1] < s[0] { e.reversed() } else { e.clone() }))
        else {
            continue;
        };
        let mut wire = MakeWire::new();
        for e in [&e1, &e2, &e3] {
            wire.add_edge(e)?;
        }
        let mut n = direction(&e1)?.xyz().crossed(direction(&e2)?.xyz());
        if n.square_modulus() < precision::square_confusion() {
            continue;
        }
        for e in [&e1, &e2] {
            if e.orientation() == Orientation::Reversed {
                n.reverse();
            }
        }
        let plane = Pln::from_pnt_dir(node(t[0])?, Dir::from_xyz(n)?);
        let face = MakeFace::surface_wire(&crate::make_face::plane(&plane), wire.wire()?, true)?;
        Builder.add(&result, face.face_result()?)?;
    }
    Ok(Some(result))
}
