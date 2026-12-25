// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ChFi2d and ChFi2d_ConstructionError.

use occt_topo::top_exp;
use occt_topo::top_tools::IndexedDataMapOfShapeListOfShape;
use occt_topo::topods::{Edge, Face, Vertex};
use occt_topo::ShapeEnum;

/// ChFi2d_ConstructionError: what the construction of a fillet or a chamfer on a plane face came to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConstructionError {
    /// The face is not plane.
    NotPlanar,
    /// The face is null.
    NoFace,
    /// The two faces the builder was given do not belong together.
    InitialisationError,
    /// A distance or an angle of a chamfer is not above zero.
    ParametersError,
    /// The builder has its face.
    Ready,
    IsDone,
    /// No fillet of this radius fits.
    ComputationError,
    /// The vertex does not join two edges.
    ConnexionError,
    /// The two edges run into each other without a corner.
    TangencyError,
    /// Nothing is left of the first edge.
    FirstEdgeDegenerated,
    /// Nothing is left of the last edge.
    LastEdgeDegenerated,
    /// Nothing is left of the two edges.
    BothEdgesDegenerated,
    /// One of the edges is a fillet or a chamfer, or neither a line nor a circle.
    NotAuthorized,
}

/// ChFi2d::CommonVertex: the first vertex of `e1`, else its last one, that is also a vertex of `e2`.
pub fn common_vertex(e1: &Edge, e2: &Edge) -> Option<Vertex> {
    let (first1, last1) = top_exp::vertices(e1, false);
    let (first2, last2) = top_exp::vertices(e2, false);
    [first1, last1]
        .into_iter()
        .find(|v| v.is_same(&first2) || v.is_same(&last2))
}

/// ChFi2d::FindConnectedEdges: the first two edges of the face at the vertex. ConnexionError when there are not just
/// two; the edges that are missing are null.
pub fn find_connected_edges(f: &Face, v: &Vertex) -> (ConstructionError, Edge, Edge) {
    let mut vertex_map = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(f.as_shape(), ShapeEnum::Vertex, ShapeEnum::Edge, &mut vertex_map);
    let edges = vertex_map.seek(v.as_shape()).map_or(&[][..], |l| l.as_slice());
    let edge = |i: usize| {
        edges
            .get(i)
            .map_or_else(Edge::default, |e| Edge::from_shape_unchecked(e.clone()))
    };
    let status = if edges.len() == 2 {
        ConstructionError::IsDone
    } else {
        ConstructionError::ConnexionError
    };
    (status, edge(0), edge(1))
}
