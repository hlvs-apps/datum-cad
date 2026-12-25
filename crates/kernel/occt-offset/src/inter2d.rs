// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Inter2d.{hxx,cxx}`: intersection of the edges of an offset face with each other, in the face.
//!
//! The static functions of the class `BRepOffset_Inter2d` are free functions here, among those of the file.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_brepadaptor::{BRepAdaptorSurface, CurveOnSurface};
use occt_brepalgo::{HAsDes, Image};
use occt_geom::geom2d::HCurve2d;
use occt_topo::{
    top_exp, Edge, Face, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape, Orientation, Shape, Vertex,
};

use crate::analyse::Analyse;
use crate::error::{Error::NotImplemented, Result};
use crate::offset::Offset;
use crate::shape_maps::{DataMapOfShapeListOfShape, DataMapOfShapeShape};

/// `CommonVertex`: the vertex both edges have, the last one of `e1` first. Null when there is none.
pub fn common_vertex(e1: &Edge, e2: &Edge) -> Vertex {
    let v1 = top_exp::vertices(e1, true);
    let v2 = top_exp::vertices(e2, true);
    if v1.1.is_same(&v2.0) || v1.1.is_same(&v2.1) {
        return v1.1;
    }
    if v1.0.is_same(&v2.0) || v1.0.is_same(&v2.1) {
        return v1.0;
    }
    Vertex::default()
}

/// `DefineClosedness`: 0: no seam; 1: the seam runs along V; 2: along U.
pub fn define_closedness(the_face: &Face) -> Result<i32> {
    Err(NotImplemented("DefineClosedness"))
}

/// `GetEdgesOrientedInFace`
pub fn get_edges_oriented_in_face(
    the_shape: &Shape,
    the_face: &Face,
    the_as_des: &HAsDes,
    the_seq_edges: &mut Vec<Shape>,
) -> Result<()> {
    Err(NotImplemented("GetEdgesOrientedInFace"))
}

/// `Store`: stores the vertices of one edge.
pub fn store_vertices(
    the_edge: &Edge,
    the_lv: &[Shape],
    the_tol: f64,
    is_to_update: bool,
    the_as_des2d: &HAsDes,
    the_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<()> {
    Err(NotImplemented("Store"))
}

/// `Store`
pub fn store(
    the_e1: &Edge,
    the_e2: &Edge,
    the_lv1: &[Shape],
    the_lv2: &[Shape],
    the_tol: f64,
    the_as_des2d: &HAsDes,
    the_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<()> {
    Err(NotImplemented("Store"))
}

/// `EdgeInter`
pub fn edge_inter(
    f: &Face,
    b_asurf: &BRepAdaptorSurface,
    e1: &Edge,
    e2: &Edge,
    as_des: &HAsDes,
    tol: f64,
    with_ori: bool,
    a_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<()> {
    Err(NotImplemented("EdgeInter"))
}

/// `RefEdgeInter`: whether the edges coincide.
pub fn ref_edge_inter(
    f: &Face,
    ba_surf: &BRepAdaptorSurface,
    e1: &Edge,
    e2: &Edge,
    the_or1: Orientation,
    the_or2: Orientation,
    as_des: &HAsDes,
    tol: f64,
    with_ori: bool,
    the_vref: &Vertex,
    the_image_vv: &mut Image,
    a_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<bool> {
    Err(NotImplemented("RefEdgeInter"))
}

/// `evaluateMaxSegment`
pub fn evaluate_max_segment(a_curve_on_surface: &CurveOnSurface) -> Result<i32> {
    Err(NotImplemented("evaluateMaxSegment"))
}

/// `ExtendPCurve`: the longer pcurve, or nothing when it cannot be made longer.
pub fn extend_pcurve(a_pcurve: &HCurve2d, an_ef: f64, an_el: f64, a2_offset: f64) -> Result<Option<HCurve2d>> {
    Err(NotImplemented("ExtendPCurve"))
}

/// `BRepOffset_Inter2d::ExtentEdge`: whether it was made longer, and the new edge, which is there in both cases.
pub fn extent_edge(e: &Edge, the_offset: f64) -> Result<(bool, Edge)> {
    Err(NotImplemented("BRepOffset_Inter2d::ExtentEdge"))
}

/// `UpdateVertex`
pub fn update_vertex(v: &Vertex, oe: &Edge, ne: &Edge, tol_conf: f64) -> Result<bool> {
    Err(NotImplemented("UpdateVertex"))
}

/// `BRepOffset_Inter2d::Compute`
pub fn compute(
    as_des: &HAsDes,
    f: &Face,
    new_edges: &IndexedMapOfShape,
    tol: f64,
    the_edge_int_edges: &DataMapOfShapeListOfShape,
    the_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<()> {
    Err(NotImplemented("BRepOffset_Inter2d::Compute"))
}

/// `BRepOffset_Inter2d::ConnexIntByInt`
pub fn connex_int_by_int(
    fi: &Face,
    ofi: &mut Offset,
    mes: &mut DataMapOfShapeShape,
    build: &DataMapOfShapeShape,
    the_as_des: &HAsDes,
    as_des2d: &HAsDes,
    offset: f64,
    tol: f64,
    analyse: &Analyse,
    faces_with_verts: &mut IndexedMapOfShape,
    the_image_vv: &mut Image,
    the_edge_int_edges: &mut DataMapOfShapeListOfShape,
    the_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<bool> {
    Err(NotImplemented("BRepOffset_Inter2d::ConnexIntByInt"))
}

/// `BRepOffset_Inter2d::ConnexIntByIntInVert`
pub fn connex_int_by_int_in_vert(
    fi: &Face,
    ofi: &mut Offset,
    mes: &mut DataMapOfShapeShape,
    build: &DataMapOfShapeShape,
    as_des: &HAsDes,
    as_des2d: &HAsDes,
    tol: f64,
    analyse: &Analyse,
    the_dmvv: &mut IndexedDataMapOfShapeListOfShape,
) -> Result<()> {
    Err(NotImplemented("BRepOffset_Inter2d::ConnexIntByIntInVert"))
}

/// `MakeChain`
pub fn make_chain(
    the_v: &Shape,
    the_dmvv: &IndexedDataMapOfShapeListOfShape,
    the_m_done: &mut MapOfShape,
    the_chain: &mut Vec<Shape>,
) -> Result<()> {
    Err(NotImplemented("MakeChain"))
}

/// `BRepOffset_Inter2d::FuseVertices`
pub fn fuse_vertices(
    the_dmvv: &IndexedDataMapOfShapeListOfShape,
    the_as_des: &HAsDes,
    the_image_vv: &mut Image,
) -> Result<bool> {
    Err(NotImplemented("BRepOffset_Inter2d::FuseVertices"))
}
