// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The steps of BRepMesh on their own, as datum's viewer runs them: a model of all faces up to the points on the edges, and
//! then each face in a model of its own that is built by hand. Answers from oracle/mesh_steps.cpp, for the shapes in
//! goldens/mesh_small.json.

use occt_mesh::edge_discret::discretize_edges;
use occt_mesh::model_builder::ShapeVisitor;
use occt_mesh::model_healer::heal_model;
use occt_mesh::model_pre_processor::pre_process_model;
use occt_mesh::{MeshAlgo, Meshed, ModelData, Parameters, STATUS_FAILURE};
use occt_topo::brep::tool as bt;
use occt_topo::{brep_tools, Builder, Edge, Explorer, Face, Orientation, Shape, ShapeEnum};
use std::collections::HashMap;
use std::sync::atomic::Ordering;

struct Hash(u64);

impl Hash {
    fn put(&mut self, v: u64) {
        self.0 = v.to_le_bytes().into_iter().fold(self.0, |h, b| (h ^ b as u64).wrapping_mul(0x100000001b3));
    }
}

/// The model of one face of another model.
fn model_of(model: &ModelData, k: usize) -> ModelData {
    let from = &model.faces[k];
    let mut one = ModelData::new(from.face.as_shape().clone());
    let face = one.add_face(from.face.clone());
    let mut known: HashMap<usize, usize> = HashMap::new();
    for wire in &from.wires {
        let to = one.faces[face].add_wire(Builder.make_wire());
        one.faces[face].wires[to].set_status(wire.status);
        for &(e, orientation) in &wire.edges {
            let at = *known.entry(e).or_insert_with(|| {
                // The algorithms look at the points of an edge and its sides, not at the edge itself.
                let at = one.add_edge(Builder.make_edge_empty());
                let (edge, copy) = (&model.edges[e], &mut one.edges[at]);
                edge.curve.points.iter().enumerate().for_each(|(i, p)| copy.curve.add_point(*p, i as f64));
                for side in edge.pcurves.iter().filter(|p| p.face_idx == k) {
                    let to = copy.add_pcurve(face, side.orientation);
                    side.points.iter().enumerate().for_each(|(i, p)| copy.pcurves[to].add_point(*p, i as f64));
                }
                at
            });
            one.faces[face].wires[to].add_edge(at, orientation);
        }
    }
    one.faces[face].deflection = from.deflection;
    one
}

fn faces_one_by_one(s: &Shape) -> Vec<String> {
    let params = Parameters {
        deflection: 0.02,
        deflection_interior: 0.02,
        angle: 0.5,
        angle_interior: 0.5,
        enable_control_surface_deflection_all_surfaces: true,
        min_size: 0.002,
        ..Parameters::default()
    };
    let mut model = ModelData::new(s.clone());
    let mut visitor = ShapeVisitor::new(&mut model);
    for f in Explorer::new(s, ShapeEnum::Face, ShapeEnum::Shape) {
        for e in Explorer::new(&f, ShapeEnum::Edge, ShapeEnum::Shape) {
            visitor.visit_edge(&Edge::from_shape_unchecked(e));
        }
        visitor.visit_face(&Face::from_shape_unchecked(f.oriented(Orientation::Forward))).unwrap();
    }
    assert!(discretize_edges(&mut model, &params));
    assert!(heal_model(&mut model, &params));
    assert!(pre_process_model(&mut model, &params).unwrap());
    // All faces at the same time, from one model.
    let (model, params) = (&model, &params);
    let of_face = |k: usize| {
        let mut one = model_of(model, k);
        let mut meshed = None;
        if !model.faces[k].is_set(STATUS_FAILURE) {
            let kind = one.faces[0].surface.as_ref().unwrap().get_type();
            let ModelData { faces, edges, .. } = &mut one;
            meshed = Some(MeshAlgo::get_algo(kind, params).perform(&mut faces[0], 0, edges, params));
        }
        (one, meshed)
    };
    let done: Vec<_> = std::thread::scope(|scope| {
        let all: Vec<_> = (0..model.faces.len()).map(|k| scope.spawn(move || of_face(k))).collect();
        all.into_iter().map(|t| t.join().unwrap()).collect()
    });
    // Stored and read one face after the other: faces of one shape that is placed several times share their triangulation.
    let hash = |(k, (mut one, meshed)): (usize, (ModelData, Option<Meshed>))| {
        let ModelData { faces, edges, .. } = &mut one;
        if let Some(meshed) = meshed {
            meshed.store(&mut faces[0], edges);
        }
        let mut h = Hash(0xcbf29ce484222325);
        h.put(model.faces[k].status as u64);
        h.put(one.faces[0].status as u64);
        h.put(one.faces[0].deflection.to_bits());
        one.edges.iter().flat_map(|e| &e.pcurves).flat_map(|p| &p.indices).for_each(|&i| h.put(i as u64));
        if let (Some(t), _) = bt::triangulation(&one.faces[0].face) {
            let t = t.read();
            t.nodes.iter().flat_map(|p| [p.x(), p.y(), p.z()]).for_each(|v| h.put(v.to_bits()));
            t.triangles.iter().flatten().for_each(|&n| h.put(n as u64));
        }
        format!("{:016x}", h.0)
    };
    done.into_iter().enumerate().map(hash).collect()
}

#[test]
fn faces_meshed_one_by_one() {
    occt_mesh::AS_OCCT.store(true, Ordering::Relaxed);
    let shapes = occt_testkit::golden("mesh_small");
    for c in occt_testkit::golden("mesh_steps") {
        let file = shapes.iter().find(|s| s["file"] == c["file"] && s["brep"].is_string()).unwrap();
        let shape = brep_tools::read(file["brep"].as_str().unwrap()).unwrap().shape;
        let theirs: Vec<_> = c["faces"].as_array().unwrap().iter().map(|h| h.as_str().unwrap()).collect();
        assert_eq!(faces_one_by_one(&shape), theirs, "{}", c["file"]);
    }
}
