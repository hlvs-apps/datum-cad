//! What the viewer draws and measures: a mesh whose triangles know their FACE, the exact
//! facts of every face and edge, and the sub-shape references exact queries take.
//!
//! The index of a face or edge is its ordinal in the kernel's face / edge map of the shape
//! (deterministic for a given shape). [`super::origin::FaceOrigin`] tables and
//! [`SubShape`] references use the same ordinals.

use std::sync::Arc;

use serde::{Deserialize, Serialize};

use super::{BBox, Handle};
use crate::assembly::Transform;

/// The exact surface of a face, in the coordinates of its mesh (mm, unit directions).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum FaceSurface {
    /// `normal` points out of the material.
    Plane { origin: [f64; 3], normal: [f64; 3] },
    /// `internal`: the material is outside the cylinder (a bore wall).
    Cylinder {
        origin: [f64; 3],
        axis: [f64; 3],
        radius: f64,
        internal: bool,
    },
    /// `radius` at `origin`; `semi_angle` in rad, negative where the cone narrows along
    /// `axis`.
    Cone {
        origin: [f64; 3],
        axis: [f64; 3],
        radius: f64,
        semi_angle: f64,
        internal: bool,
    },
    Sphere {
        center: [f64; 3],
        radius: f64,
        internal: bool,
    },
    Torus {
        center: [f64; 3],
        axis: [f64; 3],
        major_radius: f64,
        minor_radius: f64,
    },
    /// Any other surface: `bezier`, `b-spline`, `revolution`, `extrusion`, `offset`, `other`.
    Other { kind: String },
}

/// One face of a [`DisplayMesh`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DisplayFace {
    pub surface: FaceSurface,
    /// Exact area, mm².
    pub area: f64,
    /// Exact centroid of the area, mm.
    pub centroid: [f64; 3],
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
}

/// The exact curve of an edge.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum EdgeCurve {
    Line {
        direction: [f64; 3],
    },
    /// A full circle or an arc of one.
    Circle {
        center: [f64; 3],
        axis: [f64; 3],
        radius: f64,
        full: bool,
    },
    /// `ellipse`, `hyperbola`, `parabola`, `bezier`, `b-spline`, `offset`, `other`, or `point`
    /// for an edge that is a single point (the tip of a cone).
    Other {
        kind: String,
    },
}

/// One edge of a [`DisplayMesh`] (seams and degenerate edges are kept as entries with no
/// points, so ordinals stay the kernel's).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DisplayEdge {
    pub curve: EdgeCurve,
    /// Exact length, mm.
    pub length: f64,
    /// Where the curve begins and ends, exactly. An arc runs counter-clockwise about its
    /// circle's axis from the first to the second.
    pub ends: [[f64; 3]; 2],
    /// The polyline that draws it; it lies on the mesh of the faces it bounds.
    pub points: Vec<[f32; 3]>,
    /// The ordinals of the faces that meet here (one for a free edge).
    pub faces: Vec<u32>,
    /// The two faces meet tangentially (a fillet's border): drawn lighter.
    pub smooth: bool,
}

/// A shape's triangles tagged with their face, with the facts of every face and edge. What is
/// drawn is in single precision, as graphics hardware takes it; the facts are exact.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DisplayMesh {
    /// Vertices, mm. A vertex is never shared by two faces, so a viewer can shade each
    /// face with its own normals.
    pub positions: Vec<[f32; 3]>,
    /// Unit outward normal per vertex, from the exact surface (its triangle's where the
    /// surface has none, at the tip of a cone).
    pub normals: Vec<[f32; 3]>,
    /// Counter-clockwise seen from outside.
    pub tris: Vec<[u32; 3]>,
    /// The face ordinal of each triangle.
    pub tri_face: Vec<u32>,
    pub faces: Vec<DisplayFace>,
    pub edges: Vec<DisplayEdge>,
}

/// The mesh of a body in the body's OWN frame, and where the body stands. A body that is only
/// moved keeps its `mesh` and `key` and gets another `at`, and equal parts of a machine share
/// one mesh: who has seen `key` before needs no more than `at` and `boxes`.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedMesh {
    pub mesh: Arc<DisplayMesh>,
    /// Names what `mesh` holds: two meshes with the same key are equal bit for bit, in every
    /// process and whatever was built before.
    pub key: [u8; 32],
    /// Takes the own frame to where the body stands.
    pub at: Transform,
    /// The box of each face where the body stands. Not to be had from the box in the own frame:
    /// a box turned with its face is no longer the smallest one.
    pub boxes: Vec<BBox>,
}

impl DisplayFace {
    /// Move the surface and the centroid by `at`. The box stays: under a rotation it has to be
    /// found anew.
    pub fn move_by(&mut self, at: &Transform) {
        self.centroid = at.apply(self.centroid);
        match &mut self.surface {
            FaceSurface::Plane {
                origin,
                normal: axis,
            }
            | FaceSurface::Cylinder { origin, axis, .. }
            | FaceSurface::Cone { origin, axis, .. }
            | FaceSurface::Torus {
                center: origin,
                axis,
                ..
            } => {
                *origin = at.apply(*origin);
                *axis = at.apply_dir(*axis);
            }
            FaceSurface::Sphere { center, .. } => *center = at.apply(*center),
            FaceSurface::Other { .. } => {}
        }
    }
}

impl DisplayEdge {
    /// Move the curve, its ends and its line by `at`.
    pub fn move_by(&mut self, at: &Transform) {
        for p in &mut self.points {
            *p = at.apply(p.map(f64::from)).map(|v| v as f32);
        }
        match &mut self.curve {
            EdgeCurve::Line { direction } => *direction = at.apply_dir(*direction),
            EdgeCurve::Circle { center, axis, .. } => {
                *center = at.apply(*center);
                *axis = at.apply_dir(*axis);
            }
            // The kernel tells no ends of an edge that is a point.
            EdgeCurve::Other { kind } if kind == "point" => return,
            EdgeCurve::Other { .. } => {}
        }
        self.ends = self.ends.map(|p| at.apply(p));
    }
}

impl PlacedMesh {
    /// The mesh with its facts where the body stands.
    pub fn placed(&self) -> DisplayMesh {
        let mut mesh = DisplayMesh::clone(&self.mesh);
        for (face, b) in mesh.faces.iter_mut().zip(&self.boxes) {
            (face.bbox_min, face.bbox_max) = (b.min, b.max);
        }
        if self.at == Transform::IDENTITY {
            return mesh;
        }
        for p in &mut mesh.positions {
            *p = self.at.apply(p.map(f64::from)).map(|v| v as f32);
        }
        for n in &mut mesh.normals {
            *n = self.at.apply_dir(n.map(f64::from)).map(|v| v as f32);
        }
        mesh.faces.iter_mut().for_each(|f| f.move_by(&self.at));
        mesh.edges.iter_mut().for_each(|e| e.move_by(&self.at));
        mesh
    }
}

/// One side of an exact measurement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SubShape {
    /// The whole shape. A solid is its material: what lies wholly inside it is at distance 0.
    Whole(Handle),
    /// Face `1` (ordinal) of shape `0`.
    Face(Handle, u32),
    /// Edge `1` (ordinal) of shape `0`.
    Edge(Handle, u32),
    /// A fixed point, mm.
    Point([f64; 3]),
}

/// The smallest exact distance between two sub-shapes and where it is taken.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClosestPoints {
    pub distance: f64,
    pub a: [f64; 3],
    pub b: [f64; 3],
}

/// Which exact point of an edge or a face is wanted ([`super::GeometryBackend::point_on`]).
/// Of several the one nearest to a given point is meant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PointRule {
    /// Half way along an edge.
    Middle,
    /// Where an edge goes through the plane `normal · p = offset`, or the nearest place of the
    /// line along which the plane cuts a face.
    OnPlane { normal: [f64; 3], offset: f64 },
    /// The foot of a perpendicular from `from` on an edge or a face.
    Foot { from: [f64; 3] },
    /// The foot of one on the line along which the plane cuts a face.
    FootOnPlane {
        from: [f64; 3],
        normal: [f64; 3],
        offset: f64,
    },
    /// Where an edge meets another one.
    Crossing(SubShape),
}

/// A shape to draw in [`super::GeometryBackend::render_ids`], with one colour per face
/// ordinal (a single entry colours the whole shape, cut surfaces too).
#[derive(Clone, Debug, PartialEq)]
pub struct IdColored {
    pub shape: Handle,
    pub colors: Vec<[u8; 3]>,
}

/// Where a render looks from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RenderView {
    /// Direction the camera looks along.
    pub direction: [f64; 3],
    /// Page-up.
    pub up: [f64; 3],
    /// Orthographic framing: the point at the picture's centre and the picture's height in
    /// mm. `None` fits everything drawn.
    pub frame: Option<([f64; 3], f64)>,
    /// Material on the positive side of the plane `normal · p = offset` is cut away. The cut
    /// surface of a closed body is filled: with the shape's colour when it has just one, else
    /// (no face is there) with the background when `flat`, grey when shaded. `frame: None`
    /// still fits the uncut shapes.
    pub clip: Option<([f64; 3], f64)>,
    /// Flat: every pixel has exactly its face's colour (no light, no anti-aliasing), so a
    /// legend can be matched to pixels. Otherwise shaded, with black face borders. The
    /// background is white.
    pub flat: bool,
}
