// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_ModelPostProcessor (ModelingAlgorithms/TKMesh/BRepMesh), and BRepLib::UpdateDeflection
//! (ModelingAlgorithms/TKTopAlgo/BRepLib/BRepLib.cxx): puts the polygons on the edges and measures the triangulations.

use crate::cells::CellHasher;
use crate::data::{EdgeData, FaceData, MeshResult, ModelData, PCurveData, Parameters, STATUS_FAILURE, STATUS_REUSED};
use crate::error::Result;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_gp::{Pnt, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::poly::{Polygon3D, PolygonOnTriangulation, TriangulationParameters};
use occt_topo::top_abs::ShapeEnum;
use occt_topo::top_exp::Explorer;
use occt_topo::topods::{Edge, Face, Shape};
use occt_topo::{Builder, Location};
use std::collections::HashSet;
use std::hash::BuildHasherDefault;
use occt_topo::poly::HTriangulation;
use std::sync::Arc;

/// PolygonCommitter::collectPolygon
fn collect_polygon(side: &PCurveData, deflection: f64) -> Arc<PolygonOnTriangulation> {
    Arc::new(PolygonOnTriangulation { nodes: side.indices.clone(), parameters: side.parameters.clone(), deflection })
}

/// PolygonCommitter: a free edge gets a polygon in space, another one a polygon on the triangulation of each of its faces.
fn commit_polygons(edge: &EdgeData, faces: &[FaceData]) -> Result<()> {
    if edge.curve.is_empty() {
        return Ok(());
    }
    if edge.is_free() {
        if !edge.is_set(STATUS_REUSED) {
            let polygon =
                Polygon3D { nodes: edge.curve.points.clone(), parameters: edge.curve.parameters.clone(), deflection: edge.deflection };
            Builder.update_edge_polygon3d(&edge.edge, Some(Arc::new(polygon)), &Location::default())?;
        }
        return Ok(());
    }
    for (i, first) in edge.pcurves.iter().enumerate() {
        let face_idx = first.face_idx;
        let is_known = edge.pcurves[..i].iter().any(|p| p.face_idx == face_idx);
        if is_known || faces[face_idx].is_set(STATUS_FAILURE | STATUS_REUSED) {
            continue;
        }
        let (Some(t), l) = bt::triangulation(&faces[face_idx].face) else { continue };
        let polygon = Some(collect_polygon(first, edge.deflection));
        let mut others = edge.pcurves[i + 1..].iter().filter(|p| p.face_idx == face_idx);
        match (others.next(), others.next()) {
            (Some(second), None) => {
                let second = Some(collect_polygon(second, edge.deflection));
                Builder.update_edge_polygons_on_triangulation(&edge.edge, polygon, second, Some(&t), &l)?;
            }
            _ => Builder.update_edge_polygon_on_triangulation(&edge.edge, polygon, Some(&t), &l)?,
        }
    }
    Ok(())
}

/// BRepLib::UpdateDeflection: sets the deflection of each triangulation to the greatest distance of its triangles and inner
/// sides, at their middles, from the surface.
pub fn update_deflection(shape: &Shape) -> Result<()> {
    deflections(shape)?.into_iter().for_each(|(t, deflection)| t.write().deflection = deflection);
    Ok(())
}

/// What `update_deflection` writes, computed without writing.
fn deflections(shape: &Shape) -> Result<Vec<(HTriangulation, f64)>> {
    let mut found = Vec::new();
    for f in Explorer::new(shape, ShapeEnum::Face, ShapeEnum::Shape) {
        let f = Face::from_shape_unchecked(f);
        let (Some(handle), l) = bt::triangulation(&f) else { continue };
        if !bt::is_geometric_face(&f) || !handle.read().has_uv_nodes() {
            continue;
        }
        // Triangles at an edge without length are distorted.
        let mut is_deg_node = vec![false; handle.read().nb_nodes() + 1];
        for e in Explorer::new(&f, ShapeEnum::Edge, ShapeEnum::Shape) {
            let e = Edge::from_shape_unchecked(e);
            if bt::degenerated(&e) {
                if let Some(p) = bt::polygon_on_triangulation(&e, Some(&handle), &l) {
                    p.nodes.iter().for_each(|&n| is_deg_node[n] = true);
                }
            }
        }
        let surface = BRepAdaptorSurface::new(&f, true)?;
        let eval = |uv: Pnt2d, p: Pnt| -> Result<f64> { Ok(p.square_distance(&surface.d0(uv.x(), uv.y())?)) };
        let t = handle.read();
        let mut links: HashSet<u64, BuildHasherDefault<CellHasher>> = HashSet::default();
        links.reserve(2 * t.nb_triangles());
        let trsf = l.transformation();
        let mut sq_deflection = 0.0_f64;
        for nodes in &t.triangles {
            if nodes.iter().any(|&n| is_deg_node[n]) {
                continue;
            }
            let p3 = nodes.map(|n| t.nodes[n - 1].transformed(trsf).xyz());
            let p2 = nodes.map(|n| t.uv_nodes[n - 1].xy());
            let mid3 = p3[0].added(p3[1]).added(p3[2]).divided(3.0);
            let mid2 = p2[0].added(p2[1]).added(p2[2]).divided(3.0);
            sq_deflection = sq_deflection.max(eval(Pnt2d::from_xy(mid2), Pnt(mid3))?);
            for i in 0..3 {
                let j = (i + 1) % 3;
                let (a, b) = (nodes[i].min(nodes[j]) as u64, nodes[i].max(nodes[j]) as u64);
                if !links.insert((a << 32) | b) {
                    // Only an inner side comes twice. One at the border may be distorted.
                    let (mid3, mid2) = (p3[i].added(p3[j]).divided(2.0), p2[i].added(p2[j]).divided(2.0));
                    sq_deflection = sq_deflection.max(eval(Pnt2d::from_xy(mid2), Pnt(mid3))?);
                }
            }
        }
        drop(t);
        found.push((handle, sq_deflection.sqrt()));
    }
    Ok(found)
}

/// BRepMesh_ModelPostProcessor::performInternal
pub fn post_process_model(model: &mut ModelData, params: &Parameters) -> Result<bool> {
    let ModelData { faces, edges, .. } = model;
    for edge in edges.iter() {
        commit_polygons(edge, faces)?;
    }
    // DeflectionEstimator: when both the triangulations and the polygons are there.
    let parameters =
        Arc::new(TriangulationParameters { deflection: params.deflection, angle: params.angle, min_size: params.min_size });
    // Stored in the order of the faces: those of one shape that is placed several times share their triangulation, and each
    // of the places has a deflection that differs in the last digits.
    let done = occt_parallel::map_mut(params.in_parallel, false, faces, &mut (), || (), |_, _, face| {
        let meshed = !face.is_set(STATUS_FAILURE | STATUS_REUSED);
        meshed.then(|| deflections(&face.face))
    });
    for (face, found) in faces.iter().zip(done) {
        let Some(found) = found else { continue };
        found?.into_iter().for_each(|(t, deflection)| t.write().deflection = deflection);
        if let (Some(t), _) = bt::triangulation(&face.face) {
            t.write().parameters = Some(parameters.clone());
        }
    }
    Ok(true)
}

/// What the shape has now on the faces and edges of the model.
pub fn collect_result(model: &ModelData, status: i32) -> MeshResult {
    let mut r = MeshResult { status, edge_polys_by_face: vec![Vec::new(); model.faces.len()], ..MeshResult::default() };
    let handles: Vec<_> = model.faces.iter().map(|f| bt::triangulation(&f.face)).collect();
    r.faces = model.faces.iter().zip(&handles).map(|(f, (t, _))| (f.face.clone(), t.as_ref().map(|t| t.read().clone()))).collect();
    for (e, edge) in model.edges.iter().enumerate() {
        if edge.is_free() {
            if let (Some(p), _) = bt::polygon3d(&edge.edge) {
                r.free_edge_polys.push((edge.edge.clone(), (*p).clone()));
            }
        }
        for (i, side) in edge.pcurves.iter().enumerate() {
            let f = side.face_idx;
            if edge.pcurves[..i].iter().any(|p| p.face_idx == f) {
                continue;
            }
            let (t, l) = &handles[f];
            let polygon = |edge: &Edge| bt::polygon_on_triangulation(edge, t.as_ref(), l).map(|p| (*p).clone());
            let forward = edge.edge.oriented(occt_topo::Orientation::Forward);
            let mut polygons: Vec<_> = polygon(&forward).into_iter().collect();
            if bt::is_closed_on_triangulation(&forward, t.as_ref(), l) {
                polygons.extend(polygon(&forward.reversed()));
            }
            if !polygons.is_empty() {
                r.edge_polys_by_face[f].push((edge.edge.clone(), polygons.clone()));
                r.face_edge_polygons.insert((f, e), polygons);
            }
        }
    }
    r
}
