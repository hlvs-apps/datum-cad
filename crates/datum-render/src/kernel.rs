//! The meshes of the geometry kernel as a scene has them.

use datum_core::geom::display::{DisplayEdge, DisplayMesh, EdgeCurve, FaceSurface, PlacedMesh};
use datum_view_proto::{BBox, Curve, Edge, FaceShape, Mesh, Placement, Shape, Surface};

/// A mesh in its own frame.
pub fn shape(mesh: &DisplayMesh) -> Shape {
    let mut out = Shape {
        faces: (mesh.faces.iter())
            .map(|f| FaceShape {
                surface: surface(&f.surface),
                area: f.area,
                centroid: f.centroid,
                bbox: BBox {
                    min: f.bbox_min,
                    max: f.bbox_max,
                },
            })
            .collect(),
        mesh: Mesh {
            positions: mesh.positions.clone(),
            normals: mesh.normals.clone(),
            triangles: mesh.tris.clone(),
            triangle_face: mesh.tri_face.clone(),
            ..Default::default()
        },
        edges: Vec::with_capacity(mesh.edges.len()),
    };
    for e in &mesh.edges {
        let points = out.mesh.edge_points.len() as u32;
        out.mesh.edge_points.extend(&e.points);
        out.mesh.edge_ends.push(e.ends);
        out.edges.push(edge(e, points));
    }
    out
}

/// Where a mesh stands, and the boxes of its faces there if they do not follow from that
/// ([`datum_view_proto::Placed::boxes`]).
pub fn placement(mesh: &PlacedMesh) -> (Placement, Vec<BBox>) {
    let placement = Placement {
        turn: mesh.at.rot,
        shift: mesh.at.trans,
    };
    let boxes = mesh.boxes.iter().map(|b| BBox {
        min: b.min,
        max: b.max,
    });
    let boxes = boxes.filter(|_| !placement.keeps_boxes()).collect();
    (placement, boxes)
}

fn edge(e: &DisplayEdge, points: u32) -> Edge {
    Edge {
        curve: match &e.curve {
            EdgeCurve::Line { direction } => Curve::Line {
                direction: *direction,
            },
            EdgeCurve::Circle {
                center,
                axis,
                radius,
                full,
            } => Curve::Circle {
                center: *center,
                axis: *axis,
                radius: *radius,
                full: *full,
            },
            EdgeCurve::Other { kind } => Curve::Other { name: kind.clone() },
        },
        length: e.length,
        points,
        count: e.points.len() as u32,
        faces: e.faces.clone(),
        smooth: e.smooth,
    }
}

fn surface(s: &FaceSurface) -> Surface {
    match s {
        FaceSurface::Plane { origin, normal } => Surface::Plane {
            origin: *origin,
            normal: *normal,
        },
        FaceSurface::Cylinder {
            origin,
            axis,
            radius,
            internal,
        } => Surface::Cylinder {
            origin: *origin,
            axis: *axis,
            radius: *radius,
            internal: *internal,
        },
        FaceSurface::Cone {
            origin,
            axis,
            radius,
            semi_angle,
            internal,
        } => Surface::Cone {
            origin: *origin,
            axis: *axis,
            radius: *radius,
            half_angle_deg: semi_angle.to_degrees(),
            internal: *internal,
        },
        FaceSurface::Sphere {
            center,
            radius,
            internal,
        } => Surface::Sphere {
            center: *center,
            radius: *radius,
            internal: *internal,
        },
        FaceSurface::Torus {
            center,
            axis,
            major_radius,
            minor_radius,
        } => Surface::Torus {
            center: *center,
            axis: *axis,
            major_radius: *major_radius,
            minor_radius: *minor_radius,
        },
        FaceSurface::Other { kind } => Surface::Other { name: kind.clone() },
    }
}
