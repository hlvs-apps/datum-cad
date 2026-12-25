// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Tool.{hxx,cxx}`: what the offset algorithms share: intersection of two faces, larger faces, larger
//! edges.
//!
//! The static functions of the class `BRepOffset_Tool` are free functions here, among those of the file.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_bopds::DS;
use occt_brepalgo::{HAsDes, Image};
use occt_classify::fclass2d::FClass2d;
use occt_geom::geom2d::HCurve2d;
use occt_geom::{Geom2dAdaptorCurve, HCurve, HSurface};
use occt_topo::{
    top_exp, Edge, Explorer, Face, IndexedMapOfShape, MapOfShape, Orientation, Shape, ShapeEnum, State, Vertex, Wire,
};

use crate::analyse::Analyse;
use crate::error::{Error::NotImplemented, Result};
use crate::shape_maps::{DataMapOfShapeListOfShape, DataMapOfShapeShape};

/// TheInfini
pub const THE_INFINI: f64 = 1.0e7;

/// `BRepOffset_Tool::EdgeVertices`: the first and the last vertex, taking the orientation of the edge into account.
pub fn edge_vertices(e: &Edge) -> (Vertex, Vertex) {
    if e.orientation() == Orientation::Reversed {
        let (v2, v1) = top_exp::vertices(e, false);
        (v1, v2)
    } else {
        top_exp::vertices(e, false)
    }
}

/// `BRepOffset_Tool::OrientSection`: the orientations of the section edge in `f1` and in `f2`.
pub fn orient_section(e: &Edge, f1: &Face, f2: &Face) -> Result<(Orientation, Orientation)> {
    Err(NotImplemented("BRepOffset_Tool::OrientSection"))
}

/// `FindPeriod`: (umin, umax, vmin, vmax)
pub fn find_period(f: &Face) -> Result<(f64, f64, f64, f64)> {
    Err(NotImplemented("FindPeriod"))
}

/// `PutInBounds`
pub fn put_in_bounds(f: &Face, e: &Edge, c2d: &mut HCurve2d) -> Result<()> {
    Err(NotImplemented("PutInBounds"))
}

/// `BRepOffset_Tool::Gabarit`
pub fn gabarit(a_curve: &HCurve) -> Result<f64> {
    Err(NotImplemented("BRepOffset_Tool::Gabarit"))
}

/// `BuildPCurves`
pub fn build_pcurves(e: &Edge, f: &Face) -> Result<()> {
    Err(NotImplemented("BuildPCurves"))
}

/// `ToSmall`
pub fn to_small(c: &HCurve) -> Result<bool> {
    Err(NotImplemented("ToSmall"))
}

/// `IsOnSurface`: whether it is, and the largest distance seen.
pub fn is_on_surface(c: &HCurve, s: &HSurface, tol_conf: f64) -> Result<(bool, f64)> {
    Err(NotImplemented("IsOnSurface"))
}

/// `BRepOffset_Tool::PipeInter`
pub fn pipe_inter(f1: &Face, f2: &Face, l1: &mut Vec<Shape>, l2: &mut Vec<Shape>, side: State) -> Result<()> {
    Err(NotImplemented("BRepOffset_Tool::PipeInter"))
}

/// `IsAutonomVertex`
pub fn is_autonom_vertex_of_faces(
    the_vertex: &Shape,
    the_pds: &DS,
    the_face1: &Face,
    the_face2: &Face,
) -> Result<bool> {
    Err(NotImplemented("IsAutonomVertex"))
}

/// `IsAutonomVertex`
pub fn is_autonom_vertex(a_vertex: &Shape, p_ds: &DS) -> Result<bool> {
    Err(NotImplemented("IsAutonomVertex"))
}

/// `AreConnex`
pub fn are_connex(w1: &Wire, w2: &Wire) -> Result<bool> {
    Err(NotImplemented("AreConnex"))
}

/// `AreClosed`
pub fn are_closed(e1: &Edge, e2: &Edge) -> Result<bool> {
    Err(NotImplemented("AreClosed"))
}

/// `BSplineEdges`: whether both curves are B-splines, and the angle between them at `par1`, `par2`.
pub fn bspline_edges(e1: &Edge, e2: &Edge, par1: i32, par2: i32) -> Result<(bool, f64)> {
    Err(NotImplemented("BSplineEdges"))
}

/// `AngleWireEdge`
pub fn angle_wire_edge(a_wire: &Wire, an_edge: &Edge) -> Result<f64> {
    Err(NotImplemented("AngleWireEdge"))
}

/// `ReconstructPCurves`
pub fn reconstruct_pcurves(an_edge: &Edge) -> Result<()> {
    Err(NotImplemented("ReconstructPCurves"))
}

/// `ConcatPCurves`: the pcurve of both edges in one, with its first and last parameter.
pub fn concat_pcurves(e1: &Edge, e2: &Edge, f: &Face, after: bool) -> Result<(Option<HCurve2d>, f64, f64)> {
    Err(NotImplemented("ConcatPCurves"))
}

/// `Glue`
pub fn glue(
    e1: &Edge,
    e2: &Edge,
    vfirst: &Vertex,
    vlast: &Vertex,
    after: bool,
    f1: &Face,
    add_pcurve1: bool,
    f2: &Face,
    add_pcurve2: bool,
    the_glue_tol: f64,
) -> Result<Edge> {
    Err(NotImplemented("Glue"))
}

/// `CheckIntersFF`
pub fn check_inters_ff(p_ds: &DS, ref_edge: &Edge, true_edges: &mut IndexedMapOfShape) -> Result<()> {
    Err(NotImplemented("CheckIntersFF"))
}

/// `AssembleEdge`
pub fn assemble_edge(
    p_ds: &DS,
    f1: &Face,
    f2: &Face,
    add_pcurve1: bool,
    add_pcurve2: bool,
    edges_for_concat: &[Shape],
) -> Result<Edge> {
    Err(NotImplemented("AssembleEdge"))
}

/// `BRepOffset_Tool::FindCommonShapes`: the edges and the vertices that both faces have. True when there are any.
pub fn find_common_shapes(the_f1: &Face, the_f2: &Face, the_le: &mut Vec<Shape>, the_lv: &mut Vec<Shape>) -> bool {
    let found_edges = find_common_shapes_of_type(the_f1, the_f2, ShapeEnum::Edge, the_le);
    let found_verts = find_common_shapes_of_type(the_f1, the_f2, ShapeEnum::Vertex, the_lv);
    found_edges || found_verts
}

/// `BRepOffset_Tool::FindCommonShapes` with a type: the list is emptied first.
pub fn find_common_shapes_of_type(
    the_s1: &Shape,
    the_s2: &Shape,
    the_type: ShapeEnum,
    the_lsc: &mut Vec<Shape>,
) -> bool {
    the_lsc.clear();
    let mut ms = MapOfShape::new();
    for s in Explorer::find(the_s1, the_type) {
        ms.add(&s);
    }
    if ms.is_empty() {
        return false;
    }
    let mut fence = MapOfShape::new();
    for s2 in Explorer::find(the_s2, the_type) {
        if ms.contains(&s2) && fence.add(&s2) {
            the_lsc.push(s2);
        }
    }
    !the_lsc.is_empty()
}

/// `BRepOffset_Tool::Inter3D`: `ref_edge`, `ref_face1`, `ref_face2` may be null shapes.
pub fn inter_3d(
    f1: &Face,
    f2: &Face,
    l_int1: &mut Vec<Shape>,
    l_int2: &mut Vec<Shape>,
    side: State,
    ref_edge: &Edge,
    ref_face1: &Face,
    ref_face2: &Face,
) -> Result<()> {
    Err(NotImplemented("BRepOffset_Tool::Inter3D"))
}

/// `BRepOffset_Tool::TryProject`
pub fn try_project(
    f1: &Face,
    f2: &Face,
    edges: &[Shape],
    l_int1: &mut Vec<Shape>,
    l_int2: &mut Vec<Shape>,
    side: State,
    tol_conf: f64,
) -> Result<bool> {
    Err(NotImplemented("BRepOffset_Tool::TryProject"))
}

/// `BRepOffset_Tool::InterOrExtent`
pub fn inter_or_extent(f1: &Face, f2: &Face, l1: &mut Vec<Shape>, l2: &mut Vec<Shape>, side: State) -> Result<()> {
    Err(NotImplemented("BRepOffset_Tool::InterOrExtent"))
}

/// `ExtentEdge`: the new edge.
pub fn extent_edge(f: &Face, ef: &Face, e: &Edge) -> Result<Edge> {
    Err(NotImplemented("ExtentEdge"))
}

/// `ProjectVertexOnEdge`
pub fn project_vertex_on_edge(v: &Vertex, e: &Edge, tol_conf: f64) -> Result<bool> {
    Err(NotImplemented("ProjectVertexOnEdge"))
}

/// `BRepOffset_Tool::Inter2d`
pub fn inter2d(f: &Face, e1: &Edge, e2: &Edge, lv: &mut Vec<Shape>, tol_conf: f64) -> Result<()> {
    Err(NotImplemented("BRepOffset_Tool::Inter2d"))
}

/// `SelectEdge`
pub fn select_edge(_: &Face, _: &Face, e: &Edge, l_int: &mut Vec<Shape>) -> Result<()> {
    Err(NotImplemented("SelectEdge"))
}

/// `MakeFace`
pub fn make_face(
    s: &HSurface,
    um: f64,
    u_max: f64,
    vm: f64,
    v_max: f64,
    uclosed: bool,
    vclosed: bool,
    is_vmin_degen: bool,
    is_vmax_degen: bool,
) -> Result<Face> {
    Err(NotImplemented("MakeFace"))
}

/// `EnlargeGeometry`: true when the surface was made larger. `is_v1degen` and `is_v2degen` are set when a side is a
/// point.
pub fn enlarge_geometry(
    s: &mut HSurface,
    u1: &mut f64,
    u2: &mut f64,
    v1: &mut f64,
    v2: &mut f64,
    is_v1degen: &mut bool,
    is_v2degen: &mut bool,
    uf1: f64,
    uf2: f64,
    vf1: f64,
    vf2: f64,
    coeff: f64,
    the_global_enlarge_u: bool,
    the_global_enlarge_vfirst: bool,
    the_global_enlarge_vlast: bool,
    the_len_before_ufirst: f64,
    the_len_after_ulast: f64,
    the_len_before_vfirst: f64,
    the_len_after_vlast: f64,
) -> Result<bool> {
    Err(NotImplemented("EnlargeGeometry"))
}

/// `UpdatePCurves`
pub fn update_pcurves(f: &Face, bf: &Face) -> Result<()> {
    Err(NotImplemented("UpdatePCurves"))
}

/// `CompactUVBounds`: (umin, umax, vmin, vmax)
pub fn compact_uv_bounds(f: &Face) -> Result<(f64, f64, f64, f64)> {
    Err(NotImplemented("CompactUVBounds"))
}

/// `BRepOffset_Tool::CheckBounds`: (enlarge_u, enlarge_vfirst, enlarge_vlast)
pub fn check_bounds(f: &Face, analyse: &Analyse) -> Result<(bool, bool, bool)> {
    Err(NotImplemented("BRepOffset_Tool::CheckBounds"))
}

/// `BRepOffset_Tool::EnLargeFace`: whether the surface was changed, and the new face. C++ defaults: `update_pcurve`
/// false, `enlarge_*` true, `the_extension_mode` 1, `the_len_*` -1.
pub fn enlarge_face(
    f: &Face,
    change_geom: bool,
    update_pcurve: bool,
    enlarge_u: bool,
    enlarge_vfirst: bool,
    enlarge_vlast: bool,
    the_extension_mode: i32,
    the_len_before_ufirst: f64,
    the_len_after_ulast: f64,
    the_len_before_vfirst: f64,
    the_len_after_vlast: f64,
) -> Result<(bool, Face)> {
    Err(NotImplemented("BRepOffset_Tool::EnLargeFace"))
}

/// `TryParameter`
pub fn try_parameter(oe: &Edge, v: &Vertex, ne: &Edge, tol_conf: f64) -> Result<bool> {
    Err(NotImplemented("TryParameter"))
}

/// `BRepOffset_Tool::MapVertexEdges`
pub fn map_vertex_edges(s: &Shape, mev: &mut DataMapOfShapeListOfShape) -> Result<()> {
    Err(NotImplemented("BRepOffset_Tool::MapVertexEdges"))
}

/// `BRepOffset_Tool::BuildNeighbour`
pub fn build_neighbour(
    w: &Wire,
    f: &Face,
    n_on_v1: &mut DataMapOfShapeShape,
    n_on_v2: &mut DataMapOfShapeShape,
) -> Result<()> {
    Err(NotImplemented("BRepOffset_Tool::BuildNeighbour"))
}

/// `BRepOffset_Tool::ExtentFace`: the larger face. `const_shapes`: edges that stay, and their images; `to_build`: edges
/// to be made again, and the face to meet there.
pub fn extent_face(
    f: &Face,
    const_shapes: &mut DataMapOfShapeShape,
    to_build: &mut DataMapOfShapeShape,
    side: State,
    tol_conf: f64,
) -> Result<Face> {
    Err(NotImplemented("BRepOffset_Tool::ExtentFace"))
}

/// `BRepOffset_Tool::Deboucle3D`
pub fn deboucle_3d(s: &Shape, boundary: &MapOfShape) -> Result<Shape> {
    Err(NotImplemented("BRepOffset_Tool::Deboucle3D"))
}

/// `IsInOut`
pub fn is_in_out(fc: &FClass2d, ac: &Geom2dAdaptorCurve, s: State) -> Result<bool> {
    Err(NotImplemented("IsInOut"))
}

/// `BRepOffset_Tool::CorrectOrientation`
pub fn correct_orientation(
    si: &Shape,
    new_edges: &IndexedMapOfShape,
    as_des: &HAsDes,
    init_offset: &mut Image,
    offset: f64,
) -> Result<()> {
    Err(NotImplemented("BRepOffset_Tool::CorrectOrientation"))
}

/// `BRepOffset_Tool::CheckPlanesNormals`: C++ default: `the_tol_ang` = 1.0e-8.
pub fn check_planes_normals(the_face1: &Face, the_face2: &Face, the_tol_ang: f64) -> Result<bool> {
    Err(NotImplemented("BRepOffset_Tool::CheckPlanesNormals"))
}

/// `PerformPlanes`
pub fn perform_planes(
    the_face1: &Face,
    the_face2: &Face,
    the_side: State,
    the_l1: &mut Vec<Shape>,
    the_l2: &mut Vec<Shape>,
) -> Result<()> {
    Err(NotImplemented("PerformPlanes"))
}

/// `IsInf`: whether the value is close to `THE_INFINI`.
pub fn is_inf(the_val: f64) -> bool {
    the_val > THE_INFINI * 0.9
}

/// `UpdateVertexTolerances`
pub fn update_vertex_tolerances(the_face: &Face) -> Result<()> {
    Err(NotImplemented("UpdateVertexTolerances"))
}
