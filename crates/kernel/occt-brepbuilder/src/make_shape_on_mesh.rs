// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBuilderAPI_MakeShapeOnMesh (TKTopAlgo/BRepBuilderAPI/BRepBuilderAPI_MakeShapeOnMesh.cxx): a plane face for each
//! triangle of a mesh, with the vertices and edges shared as the mesh shares them.

use crate::make_face::plane;
use crate::{MakeEdge, MakeFace, MakeVertex, MakeWire, Result};
use occt_brepadaptor::BRepAdaptorCurve;
use occt_gp::{gp, precision, Dir, Pln, Pnt};
use occt_topo::{Builder, Edge, Orientation, Shape, Vertex};
use std::collections::HashMap;

/// A mesh edge does not know its direction.
fn key(a: usize, b: usize) -> (usize, usize) {
    (a.min(b), a.max(b))
}

/// Build and Shape: the triangles name the nodes from 1. None for an empty mesh, as OCCT is then not done.
/// Triangles with two equal corners, or with corners on a line, make no face.
pub fn make_shape_on_mesh(nodes: &[Pnt], triangles: &[[usize; 3]]) -> Result<Option<Shape>> {
    if nodes.is_empty() || triangles.is_empty() {
        return Ok(None);
    }
    let vertices: Vec<Vertex> = nodes.iter().map(MakeVertex::new).collect();
    let mut edges: HashMap<(usize, usize), Edge> = HashMap::new();
    let sides = |t: &[usize; 3]| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
    for t in triangles {
        let [p1, p2, p3] = t.map(|i| nodes[i - 1]);
        if t[0] == t[1] || t[0] == t[2] || t[1] == t[2] {
            continue;
        }
        let least = gp::resolution();
        if p1.square_distance(&p2) < least || p1.square_distance(&p3) < least || p2.square_distance(&p3) < least {
            continue;
        }
        for (a, b) in sides(t) {
            // An edge goes from the lower to the higher node.
            let made = MakeEdge::from_vertices(&vertices[a - 1], &vertices[b - 1])?;
            let mut e = made.edge()?.clone();
            if b < a {
                e.reverse();
            }
            edges.entry(key(a, b)).or_insert(e);
        }
    }
    let b = Builder;
    let result = b.make_compound();
    for t in triangles {
        let found = sides(t).map(|(a, b)| {
            edges.get(&key(a, b)).cloned().map(|mut e| {
                if b < a {
                    e.reverse();
                }
                e
            })
        });
        let [Some(e1), Some(e2), Some(e3)] = found else { continue };
        let mut wire = MakeWire::new();
        for e in [&e1, &e2, &e3] {
            wire.add_edge(e)?;
        }
        let wire = wire.wire()?;
        let direction = |e: &Edge| -> Result<_> { Ok(BRepAdaptorCurve::new(e)?.line()?.direction().xyz()) };
        let mut n = direction(&e1)?.crossed(direction(&e2)?);
        if n.square_modulus() < precision::square_confusion() {
            continue;
        }
        for e in [&e1, &e2] {
            if e.orientation() == Orientation::Reversed {
                n = n.reversed();
            }
        }
        let pln = Pln::from_pnt_dir(nodes[t[0] - 1], Dir::from_xyz_no_check(n));
        let face = MakeFace::surface_wire(&plane(&pln), wire, true)?;
        b.add(&result, face.face_result()?)?;
    }
    Ok(Some(result.into()))
}
