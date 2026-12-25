//! What the viewer asks: meshes that know their faces, distances between sub-shapes and points of them.
//! (The second bridge, `viewer.h` of the C++ side.)
//!
//! A shape's OWN FRAME is that of its geometry, without its location.

pub(crate) mod display;
mod points;

pub use crate::context::OcctCtx;
pub use display::{
    display_body, face_keys, face_part, new_display_model, own_frame, turned_face_boxes,
    DisplayModel,
};
pub use points::{closest_points, point_on};

/// One face. `kind`: 0 plane, 1 cylinder, 2 cone, 3 sphere, 4 torus, 5 Bezier, 6 B-spline, 7 revolution, 8
/// extrusion, 9 offset, 10 other.
#[derive(Clone, Copy, Debug, Default)]
pub struct FaceRaw {
    pub kind: u8,
    /// A point of a plane, the middle of a sphere or torus, a point on the axis.
    pub origin: [f64; 3],
    /// The normal of a plane, out of the material; else the axis.
    pub axis: [f64; 3],
    /// Of a torus that of the ring.
    pub radius: f64,
    /// The half angle of a cone (rad), the radius of the tube of a torus.
    pub second: f64,
    pub internal: bool,
    pub area: f64,
    pub centroid: [f64; 3],
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
}

/// One edge. `kind`: 0 line, 1 circle, 2 ellipse, 3 hyperbola, 4 parabola, 5 Bezier, 6 B-spline, 7 offset, 8
/// other.
#[derive(Clone, Copy, Debug, Default)]
pub struct EdgeRaw {
    /// A single point in space, as the tip of a cone.
    pub degenerate: bool,
    /// Neither that nor a seam.
    pub drawn: bool,
    pub kind: u8,
    /// The direction of a line, the axis of a circle.
    pub axis: [f64; 3],
    pub center: [f64; 3],
    pub radius: f64,
    pub full: bool,
    /// Where the curve begins and ends.
    pub first: [f64; 3],
    pub last: [f64; 3],
    pub length: f64,
    /// How many entries of `edge_points` and `edge_faces` are this edge's, in the order of the edges.
    pub points: u32,
    pub faces: u32,
    pub smooth: bool,
}

/// Where a shape stands (row-major 3x4), and the diagonal of its box in its own frame.
#[derive(Clone, Copy, Debug, Default)]
pub struct OwnFrameRaw {
    pub pose: [f64; 12],
    pub diagonal: f64,
}

/// The mesh and the facts of a face as seen from its anchor, the point it is moved with. Three numbers to a
/// point or a triangle.
#[derive(Clone, Debug, Default)]
pub struct FacePartRaw {
    /// How many points the edges around the face have.
    pub border: u32,
    /// By corner: which of these it is, or `border` and the number of a point of `inner`.
    pub nodes: Vec<u32>,
    pub inner: Vec<f32>,
    pub normals: Vec<f32>,
    pub tris: Vec<u32>,
    pub facts: FaceRaw,
}

/// What a body has besides the parts of its faces.
#[derive(Clone, Debug, Default)]
pub struct BodyRaw {
    /// By face, three numbers.
    pub anchors: Vec<f64>,
    /// How many entries of `border_edges` are a face's, in the order of the faces: the edges around it, each
    /// once. Their points in this order are the points of its border.
    pub border_counts: Vec<u32>,
    pub border_edges: Vec<u32>,
    pub edges: Vec<EdgeRaw>,
    pub edge_points: Vec<f32>,
    pub edge_faces: Vec<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SubKindRaw {
    Whole,
    Face,
    Edge,
    Point,
}

/// A shape, one of its faces or edges by its place in the map of these, or a point.
#[derive(Clone, Copy, Debug)]
pub struct SubShapeRaw {
    pub kind: SubKindRaw,
    pub handle: usize,
    pub ordinal: u32,
    pub point: [f64; 3],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ClosestRaw {
    pub distance: f64,
    pub a: [f64; 3],
    pub b: [f64; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PointKindRaw {
    Middle,
    Plane,
    Foot,
    FootOnPlane,
    Crossing,
}

/// Which point of a sub-shape is meant. Only the fields that its kind is about are read.
#[derive(Clone, Copy, Debug)]
pub struct PointRuleRaw {
    pub kind: PointKindRaw,
    pub from: [f64; 3],
    pub normal: [f64; 3],
    pub offset: f64,
    pub other: SubShapeRaw,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PointRaw {
    pub at: [f64; 3],
}
