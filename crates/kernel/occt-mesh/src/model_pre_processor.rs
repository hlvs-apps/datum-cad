// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_ModelPreProcessor (ModelingAlgorithms/TKMesh/BRepMesh): more points on the seam of a cone, and which of the
//! triangulations that the faces have will do. The others are taken off.

use crate::data::{EdgeData, FaceData, ModelData, Parameters, STATUS_FAILURE, STATUS_OUTDATED, STATUS_REUSED};
use crate::error::{Error, Result};
use crate::range_splitter::{RangeSplitter, SplitterKind};
use crate::shape_tool::is_consistent;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomCurve, SurfaceType};
use occt_gp::{gp, precision};
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::Orientation;
use occt_topo::{Builder, Location};

/// TriangulationConsistency
fn check_triangulation(face: &mut FaceData, params: &Parameters) {
    if face.is_set(STATUS_OUTDATED) || face.face.is_null() {
        return;
    }
    let (Some(t), _) = bt::triangulation(&face.face) else { return };
    let t = t.read();
    // What it was asked for says more than its deflection, which is an estimate and may be less or more.
    let deflection = t.parameters.as_ref().filter(|p| p.has_deflection()).map_or(t.deflection, |p| p.deflection);
    let nodes = 1..=t.nb_nodes();
    if is_consistent(deflection, face.deflection, params.allow_quality_decrease)
        && t.triangles.iter().flatten().all(|n| nodes.contains(n))
    {
        face.set_status(STATUS_REUSED);
        face.deflection = t.deflection;
    } else {
        face.set_status(STATUS_OUTDATED);
    }
}

/// SeamEdgeAmplifier::getConeStep: the step along the axis.
fn cone_step(face: &FaceData, face_idx: usize, edges: &[EdgeData], params: &Parameters) -> Result<f64> {
    let mut splitter = RangeSplitter::new(SplitterKind::Cone, face, params)?;
    for &(e, orientation) in &face.wires[0].edges {
        if let Some(p) = edges[e].find_pcurve_index(face_idx, orientation) {
            edges[e].pcurves[p].points.iter().for_each(|p| splitter.add_point(p));
        }
    }
    Ok(splitter.cone_split_steps(params)?.0 .1)
}

/// splitCurve: the parameters `step` apart from each other between the first and the last one.
fn inner_parameters(parameters: &[f64], step: f64) -> Result<Vec<f64>> {
    let (Some(&first), Some(&last)) = (parameters.first(), parameters.last()) else { return Ok(Vec::new()) };
    let (sign, length) = if first > last { (-1.0, first - last) } else { (1.0, last - first) };
    // Other than OCCT (DEPARTURES.md), which goes on until the memory is full. (A step that is no number gives no points.)
    if length / step >= 1e6 {
        return Err(Error::Failure("the seam of a cone needs more than a million points"));
    }
    Ok((1..)
        .map(|i| first + i as f64 * step * sign)
        .take_while(|t| {
            if first > last {
                t - last >= precision::p_confusion()
            } else {
                t - last < -precision::p_confusion()
            }
        })
        .collect())
}

/// SeamEdgeAmplifier::splitEdge: new points on the seam in space and on both its sides.
fn split_seam(edge: &mut EdgeData, face: &FaceData, step: f64) -> Result<bool> {
    let (Some(curve), first, last) = bt::curve_transformed(&edge.edge)? else { return Ok(false) };
    let [side1, _, ..] = &edge.pcurves[..] else { return Ok(false) };
    let (Some(&uv_first), Some(&uv_last)) = (side1.points.first(), side1.points.last()) else { return Ok(false) };
    let modulus = (uv_first.y() - uv_last.y()).abs();
    if modulus < gp::resolution() {
        return Ok(false);
    }
    let dt = (last - first).abs() / modulus * step;
    let inner = inner_parameters(&edge.curve.parameters, dt)?;
    if inner.is_empty() {
        return Ok(false);
    }
    for t in inner {
        edge.curve.insert_point(edge.curve.len() - 1, curve.d0(t)?, t);
    }
    let pcurve = |o| bt::curve_on_surface(&edge.edge.oriented(o), &face.face).0;
    let (Some(mut pc1), Some(mut pc2)) = (pcurve(Orientation::Forward), pcurve(Orientation::Reversed)) else {
        return Ok(false);
    };
    // Which one belongs to which side?
    if (uv_last.x() - pc1.d0(pc1.first_parameter())?.x()).abs() > precision::confusion() {
        std::mem::swap(&mut pc1, &mut pc2);
    }
    for (side, pc) in edge.pcurves.iter_mut().zip([pc1, pc2]) {
        for t in inner_parameters(&side.parameters, dt)? {
            side.insert_point(side.len() - 1, pc.d0(t)?, t);
        }
    }
    Ok(true)
}

/// SeamEdgeAmplifier
fn amplify_seam(face: &mut FaceData, face_idx: usize, edges: &mut [EdgeData], params: &Parameters) -> Result<()> {
    let is_cone = face.surface.as_ref().is_some_and(|s| s.get_type() == SurfaceType::Cone);
    if !is_cone || face.is_set(STATUS_FAILURE) || face.wires.is_empty() {
        return Ok(());
    }
    let wire = &face.wires[0].edges;
    let side = |e: usize, o| edges[e].find_pcurve_index(face_idx, o);
    let seam = wire[..wire.len().saturating_sub(1)]
        .iter()
        .map(|&(e, _)| e)
        .find(|&e| side(e, Orientation::Forward) != side(e, Orientation::Reversed));
    let Some(seam) = seam else { return Ok(()) };
    if edges[seam].curve.len() == 2 {
        let step = cone_step(face, face_idx, edges, params)?.abs();
        if split_seam(&mut edges[seam], face, step)? && bt::triangulation(&face.face).0.is_some() {
            face.set_status(STATUS_OUTDATED);
        }
    }
    Ok(())
}

/// Takes the polygon in space off an edge (BRepMesh_ShapeTool::NullifyEdge).
fn nullify_free_edge(edge: &EdgeData) -> Result<()> {
    Ok(Builder.update_edge_polygon3d(&edge.edge, None, &Location::default())?)
}

/// Takes the triangulation off a face, and the polygons on it off its edges (NullifyEdge, NullifyFace).
fn nullify_face(face: &FaceData, edges: &[EdgeData]) -> Result<()> {
    let (t, l) = bt::triangulation(&face.face);
    for &(e, _) in face.wires.iter().flat_map(|w| &w.edges) {
        Builder.update_edge_polygon_on_triangulation(&edges[e].edge, None, t.as_ref(), &l)?;
    }
    Ok(Builder.update_face_triangulation(&face.face, None, true)?)
}

/// BRepMesh_ModelPreProcessor::performInternal
pub fn pre_process_model(model: &mut ModelData, params: &Parameters) -> Result<bool> {
    let ModelData { faces, edges, .. } = model;
    for (i, face) in faces.iter_mut().enumerate() {
        match amplify_seam(face, i, edges, params) {
            Err(Error::Failure(_)) => face.set_status(STATUS_FAILURE),
            r => r?,
        }
    }
    for face in faces.iter_mut() {
        check_triangulation(face, params);
    }
    // Clean edges and faces from outdated polygons.
    let mut is_used = vec![false; faces.len()];
    for edge in edges.iter() {
        if edge.is_free() {
            if edge.is_set(STATUS_OUTDATED) {
                nullify_free_edge(edge)?;
            }
            continue;
        }
        for side in &edge.pcurves {
            let face = &faces[side.face_idx];
            if !std::mem::replace(&mut is_used[side.face_idx], true) && face.is_set(STATUS_OUTDATED) {
                nullify_face(face, edges)?;
            }
        }
    }
    Ok(true)
}
