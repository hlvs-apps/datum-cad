// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The mesh on a shape as text, line for line as oracle/mesh_corpus.cpp writes it.
#![allow(dead_code)]

use occt_mesh::{IncrementalMesh, MeshAlgoType, Parameters};
use occt_topo::brep::tool as bt;
use occt_topo::poly::PolygonOnTriangulation;
use occt_topo::{Edge, Explorer, Face, Shape, ShapeEnum};
use std::fmt::Write;

/// The parameters by their letter in oracle/mesh_corpus.cpp.
pub fn preset(k: char) -> Parameters {
    let mut p = Parameters { deflection: 0.05, angle: 0.5, in_parallel: false, ..Parameters::default() };
    if matches!(k, 'c' | 'B') {
        p.deflection = 0.02;
        p.deflection_interior = 0.02;
        p.angle_interior = 0.5;
        p.enable_control_surface_deflection_all_surfaces = true;
    }
    if k == 'f' {
        p.deflection = 0.004;
    }
    if k == 'r' {
        p.relative = true;
        p.deflection = 0.01;
    }
    p.internal_vertices_mode = k != 'v';
    p.mesh_algo = if matches!(k, 'b' | 'B') { MeshAlgoType::Delabella } else { MeshAlgoType::Watson };
    p
}

fn bits(v: f64) -> String {
    format!(" {:016x}", v.to_bits())
}

fn polygon(p: Option<&PolygonOnTriangulation>, out: &mut String) {
    let Some(p) = p else {
        out.push_str("  none\n");
        return;
    };
    let nodes: String = p.nodes.iter().map(|n| format!(" {n}")).collect();
    let _ = writeln!(out, "  polygon{}{nodes}", bits(p.deflection));
    if p.has_parameters() {
        let _ = writeln!(out, "  at{}", p.parameters.iter().map(|t| bits(*t)).collect::<String>());
    }
}

/// The mesh of a face, and the number of its triangles.
pub fn face(f: &Face) -> (String, usize) {
    let (Some(handle), l) = bt::triangulation(f) else { return (" bare\n".into(), 0) };
    let t = handle.read();
    let mut out = format!(" mesh {} {}{}\n", t.nb_nodes(), t.nb_triangles(), bits(t.deflection));
    for (i, p) in t.nodes.iter().enumerate() {
        let uv = t.uv_nodes.get(i).map_or(String::new(), |uv| bits(uv.x()) + &bits(uv.y()));
        let _ = writeln!(out, "  n{}{}{}{uv}", bits(p.x()), bits(p.y()), bits(p.z()));
    }
    for [a, b, c] in &t.triangles {
        let _ = writeln!(out, "  t {a} {b} {c}");
    }
    for e in Explorer::new(f, ShapeEnum::Edge, ShapeEnum::Shape) {
        polygon(bt::polygon_on_triangulation(&Edge::from_shape_unchecked(e), Some(&handle), &l).as_deref(), &mut out);
    }
    (out, t.nb_triangles())
}

/// The polygon of an edge that is on no face.
pub fn free_edge(e: &Edge) -> String {
    let (Some(p), _) = bt::polygon3d(e) else { return "  none\n".into() };
    let mut out = format!("  line {}{}\n", p.nodes.len(), bits(p.deflection));
    for (i, q) in p.nodes.iter().enumerate() {
        let t = p.parameters.get(i).map_or(String::new(), |t| bits(*t));
        let _ = writeln!(out, "  n{}{}{}{t}", bits(q.x()), bits(q.y()), bits(q.z()));
    }
    out
}

pub fn faces(s: &Shape) -> impl Iterator<Item = Face> {
    Explorer::new(s, ShapeEnum::Face, ShapeEnum::Shape).map(Face::from_shape_unchecked)
}

pub fn free_edges(s: &Shape) -> impl Iterator<Item = Edge> {
    Explorer::new(s, ShapeEnum::Edge, ShapeEnum::Face).map(Edge::from_shape_unchecked)
}

/// Meshes the shape once for each letter and gives the last status, -1 where the mesher raises.
pub fn mesh(s: &Shape, presets: &str) -> i32 {
    presets.chars().fold(0, |_, k| IncrementalMesh::perform(s, preset(k)).map_or(-1, |m| m.status_flags()))
}

/// The parts of the mesh: a hash and the number of triangles for each face and then for each free edge.
pub fn parts(s: &Shape) -> Vec<(String, usize)> {
    let hash = |t: &str| {
        let h = t.bytes().fold(0xcbf29ce484222325u64, |h, b| (h ^ b as u64).wrapping_mul(0x100000001b3));
        format!("{h:016x}")
    };
    let mut v: Vec<_> = faces(s).map(|f| face(&f)).map(|(t, n)| (hash(&t), n)).collect();
    v.extend(free_edges(s).map(|e| (hash(&free_edge(&e)), 0)));
    v
}

/// Compares with the answers of `mesh_corpus list`: the lines that tell what differs, and how many parts agree.
pub fn compare(case: &serde_json::Value, s: &Shape) -> (Vec<String>, usize) {
    let (file, k) = (case["file"].as_str().unwrap(), case["preset"].as_str().unwrap());
    let status = mesh(s, k);
    let (ours, theirs) = (parts(s), case["parts"].as_array().unwrap());
    let mut bad = Vec::new();
    if status as i64 != case["status"].as_i64().unwrap() || ours.len() != theirs.len() {
        bad.push(format!("{file} {k}: status {status} for {}, {} parts for {}", case["status"], ours.len(), theirs.len()));
    }
    let mut good = 0;
    for (i, (a, b)) in ours.iter().zip(theirs).enumerate() {
        if a.0 == b[0].as_str().unwrap() {
            good += 1;
        } else {
            bad.push(format!("{file} {k}: part {i}, {} triangles for {}", a.1, b[1]));
        }
    }
    (bad, good)
}
