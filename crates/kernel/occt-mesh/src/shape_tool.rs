// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_ShapeTool and BRepMesh_Deflection (ModelingAlgorithms/TKMesh/BRepMesh).

use crate::data::{EdgeData, FaceData, Parameters, WireData};
use crate::error::Result;
use occt_bnd::{brep_bnd_lib, BndBox};
use occt_brepadaptor::BRepAdaptorCurve;
use occt_geom::{GeomCurve, HCurve};
use occt_gp::{precision, Pnt};
use occt_topo::brep::tool as bt;
use occt_topo::poly::Triangulation;
use occt_topo::top_abs::ShapeEnum;
use occt_topo::top_exp::{self, Explorer};
use occt_topo::topods::{Edge, Face, Shape, Vertex};
use occt_topo::Location;
use std::sync::Arc;

/// BRepMesh_ShapeTool::MaxFaceTolerance
pub fn max_face_tolerance(face: &Face) -> f64 {
    let edges = Explorer::new(face, ShapeEnum::Edge, ShapeEnum::Shape).map(|e| bt::tolerance_edge(&Edge::from_shape_unchecked(e)));
    let vertices =
        Explorer::new(face, ShapeEnum::Vertex, ShapeEnum::Shape).map(|v| bt::tolerance_vertex(&Vertex::from_shape_unchecked(v)));
    edges.chain(vertices).fold(bt::tolerance_face(face), f64::max)
}

/// BRepMesh_ShapeTool::BoxMaxDimension: None for an empty box.
pub fn box_max_dimension(b: &BndBox) -> Option<f64> {
    let (x1, y1, z1, x2, y2, z2) = b.get().ok()?;
    Some((x2 - x1).max((y2 - y1).max(z2 - z1)))
}

/// BRepMesh_ShapeTool::Range(Edge, Curve, First, Last): ShapeAnalysis_Edge::Curve3d, without the orientation. The scale
/// of the location, which may be off 1 in the last digits, goes into the parameters.
pub fn edge_range_3d(edge: &Edge) -> Result<Option<(HCurve, f64, f64)>> {
    let (curve, location, first, last) = bt::curve(edge);
    let Some(curve) = curve else { return Ok(None) };
    if location.is_identity() {
        return Ok(Some((curve, first, last)));
    }
    let trsf = location.transformation();
    let curve = curve.transformed(trsf)?;
    let (first, last) = (curve.transformed_parameter(first, trsf), curve.transformed_parameter(last, trsf));
    Ok(Some((Arc::new(curve), first, last)))
}

/// BRepMesh_ShapeTool::UseLocation
#[inline]
pub fn use_location(p: &Pnt, loc: &Location) -> Pnt {
    if loc.is_identity() {
        *p
    } else {
        p.transformed(loc.transformation())
    }
}

/// BRepMesh_ShapeTool::CheckAndUpdateFlags: whether the edge has the same range on the face as in space, and whether it
/// is no longer than its vertex.
pub fn check_and_update_flags(edge_data: &mut EdgeData, face: &Face) -> Result<()> {
    if !edge_data.same_param && !edge_data.same_range && edge_data.degenerated {
        return Ok(());
    }
    let Some((curve, first_param, last_param)) = edge_range_3d(&edge_data.edge)? else {
        edge_data.degenerated = true;
        return Ok(());
    };
    let curve_on_surf = BRepAdaptorCurve::on_face(&edge_data.edge, face)?;
    if edge_data.same_range {
        edge_data.same_range = (curve_on_surf.first_parameter() - first_param).abs() < precision::p_confusion()
            && (curve_on_surf.last_parameter() - last_param).abs() < precision::p_confusion();
        if !edge_data.same_range {
            edge_data.same_param = false;
        }
    }
    if edge_data.degenerated {
        return Ok(());
    }
    let (start, end) = top_exp::vertices(&edge_data.edge, false);
    if start.is_null() || end.is_null() {
        edge_data.degenerated = true;
        return Ok(());
    }
    if start.is_same(&end) {
        const POINTS_NB: i32 = 20;
        let tolerance = bt::tolerance_vertex(&start);
        let du = (last_param - first_param) / POINTS_NB as f64;
        let mut prev = curve.d0(first_param)?;
        let mut length = 0.0;
        for i in 1..=POINTS_NB {
            let p = curve.d0(first_param + i as f64 * du)?;
            length += prev.distance(&p);
            if length > tolerance {
                break;
            }
            prev = p;
        }
        edge_data.degenerated = length < tolerance;
    }
    Ok(())
}

/// BRepMesh_ShapeTool::AddInFace: puts a triangulation, whose nodes are where the face is, on the face.
pub fn add_in_face(face: &Face, mut t: Triangulation) -> Result<()> {
    let loc = face.location();
    if !loc.is_identity() {
        let mut trsf = *loc.transformation();
        trsf.invert()?;
        for p in &mut t.nodes {
            p.transform(&trsf);
        }
    }
    Ok(occt_topo::Builder.update_face_triangulation(face, Some(occt_topo::poly::HTriangulation::new(t)), true)?)
}

/// BRepMesh_Deflection::ComputeAbsoluteDeflection: a part of the size of the shape.
pub fn compute_absolute_deflection(shape: &Shape, relative_deflection: f64, max_shape_size: f64) -> Result<f64> {
    if shape.is_null() {
        return Ok(relative_deflection);
    }
    let mut b = BndBox::new();
    brep_bnd_lib::add(shape, &mut b, false)?;
    let (x1, y1, z1, x2, y2, z2) = b.get()?;
    let size = (x2 - x1).max((y2 - y1).max(z2 - z1));
    let max_size = if max_shape_size > 0.0 { max_shape_size } else { size };
    let coefficient = max_size / (2.0 * size);
    let coefficient = if coefficient < 0.5 {
        0.5
    } else if coefficient > 2.0 {
        2.0
    } else {
        coefficient
    };
    Ok(coefficient * size * relative_deflection)
}

/// BRepMesh_Deflection::ComputeDeflection for an edge: not less than its curve is away from its vertices.
pub fn compute_edge_deflection(edge_data: &mut EdgeData, max_shape_size: f64, params: &Parameters) -> Result<()> {
    let mut deflection = if params.relative {
        compute_absolute_deflection(&edge_data.edge, params.deflection, max_shape_size)?
    } else {
        params.deflection
    };
    let (first, last) = top_exp::vertices(&edge_data.edge, false);
    if let Some((curve, f, l)) = edge_range_3d(&edge_data.edge)? {
        let distance = |v: &Vertex, t: f64| -> Result<f64> {
            Ok(if v.is_null() { -1.0 } else { bt::pnt(v).distance(&curve.d0(t)?) })
        };
        deflection = distance(&first, f)?.max(distance(&last, l)?).max(deflection);
    }
    edge_data.deflection = deflection;
    edge_data.ang_deflection = params.angle;
    Ok(())
}

/// BRepMesh_Deflection::ComputeDeflection for a wire: the mean of its edges.
pub fn compute_wire_deflection(wire: &mut WireData, edges: &[EdgeData], params: &Parameters) {
    wire.deflection = if wire.edges.is_empty() {
        params.deflection
    } else {
        wire.edges.iter().fold(0.0, |sum, &(e, _)| sum + edges[e].deflection) / wire.edges.len() as f64
    };
}

/// BRepMesh_Deflection::ComputeDeflection for a face: not less than the mean of its wires, nor than twice its largest
/// tolerance, unless it is forced.
pub fn compute_face_deflection(face: &mut FaceData, params: &Parameters) -> Result<()> {
    let mut deflection = params.deflection_interior;
    if params.relative {
        deflection = compute_absolute_deflection(&face.face, deflection, -1.0)?;
    }
    let mut face_deflection = 0.0;
    if !params.force_face_deflection {
        if !face.wires.is_empty() {
            face_deflection = face.wires.iter().fold(0.0, |sum, w| sum + w.deflection) / face.wires.len() as f64;
        }
        face_deflection = (2.0 * max_face_tolerance(&face.face)).max(face_deflection);
    }
    face.deflection = deflection.max(face_deflection);
    Ok(())
}

/// BRepMesh_Deflection::IsConsistent: whether a mesh made for one deflection does for another. OCCT's ratio is 0.1.
pub fn is_consistent(current: f64, required: f64, allow_decrease: bool) -> bool {
    const RATIO: f64 = 0.1;
    current < (1.0 + RATIO) * required && (!allow_decrease || current > (1.0 - RATIO) * required)
}
