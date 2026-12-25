// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_ShapeToHLR`: the edges and faces of one shape with its outlines, as numbered lists.

use super::data::HlrData;
use super::edge_data::{EdgeData, EdgeEnd, FaceData};
use crate::brep_top_adaptor::MapOfShapeTool;
use crate::hlralgo::{EdgesBlock, Projector, WiresBlock};
use crate::hlrtopobrep::OutLiner;
use crate::{Error, Result};
use occt_brepbuilder::tools::is_really_closed;
use occt_geom::{GeomCurve, Shape as Continuity};
use occt_gp::precision;
use occt_math::epsilon;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::Orientation;
use occt_topo::{top_exp, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape, Shape, ShapeEnum, Vertex};

/// Load(S, P, MST, nbIso)
pub fn load(s: &mut OutLiner, p: &Projector, mst: &mut MapOfShapeTool, nb_iso: i32) -> Result<HlrData> {
    s.fill(p, mst, nb_iso)?;
    let top_ds = s.data_structure();
    let outlined = s.outlined_shape();
    let mut fm = IndexedMapOfShape::new();
    let mut em = IndexedMapOfShape::new();
    let mut vertices_to_edges = IndexedDataMapOfShapeListOfShape::new();
    let mut edges_to_faces = IndexedDataMapOfShapeListOfShape::new();
    for shell in Explorer::find(outlined, ShapeEnum::Shell) {
        for f in Explorer::find(&shell, ShapeEnum::Face) {
            fm.add(&f);
        }
    }
    for f in Explorer::new(outlined, ShapeEnum::Face, ShapeEnum::Shell) {
        fm.add(&f);
    }
    top_exp::map_shapes(outlined, ShapeEnum::Edge, &mut em);
    let nb_edge = em.extent();
    for i in 1..=nb_edge {
        top_exp::map_shapes_and_ancestors(em.find_key(i), ShapeEnum::Vertex, ShapeEnum::Edge, &mut vertices_to_edges);
    }
    let nb_face = fm.extent();
    for i in 1..=nb_face {
        top_exp::map_shapes_and_ancestors(fm.find_key(i), ShapeEnum::Edge, ShapeEnum::Face, &mut edges_to_faces);
    }

    let mut ds = HlrData::new(vertices_to_edges.extent(), nb_edge, nb_face);
    for i in 1..=nb_edge {
        let edge = Edge::from_shape_unchecked(em.find_key(i).clone());
        let (vf, vl) = top_exp::vertices(&edge, false);
        let (pf, pl) = brep_tool::range(&edge);
        let (mut reg1, mut regn) = (false, false);
        if let Some([f1, f2]) = edges_to_faces.seek(&edge).map(|l| l.as_slice()) {
            let face = |f: &Shape| Face::from_shape_unchecked(f.clone());
            let rg = brep_tool::continuity_faces(&edge, &face(f1), &face(f2));
            reg1 = rg >= Continuity::G1;
            regn = rg >= Continuity::G2;
        }
        let end = |v: &Vertex, own_vertex: usize, parameter: f64, far: f64| {
            if v.is_null() {
                let none = EdgeEnd { vertex: 0, out_l: false, cut: false, parameter: far, tolerance: epsilon(far) as f32 };
                if precision::is_infinite(parameter) {
                    return none;
                }
                // OCCT takes this edge for endless too, and goes round a circle for ever to find its crossings. It ends
                // where its range ends, at a vertex of its own.
                return EdgeEnd { vertex: own_vertex as i32, parameter, tolerance: brep_tool::tolerance_edge(&edge) as f32, ..none };
            }
            EdgeEnd {
                vertex: vertices_to_edges.find_index(v) as i32,
                out_l: top_ds.is_out_v(v),
                cut: top_ds.is_int_v(v),
                parameter,
                tolerance: brep_tool::tolerance_vertex(v) as f32,
            }
        };
        let sta = end(&vf, ds.nb_vertices + 1, pf, -f64::MAX);
        let one_point = match brep_tool::curve(&edge).0 {
            Some(c) if vf.is_null() && vl.is_null() && !precision::is_infinite(pf) && !precision::is_infinite(pl) => {
                c.d0(pf)?.distance(&c.d0(pl)?) <= brep_tool::tolerance_edge(&edge)
            }
            _ => false,
        };
        let end = end(&vl, ds.nb_vertices + if one_point { 1 } else { 2 }, pl, f64::MAX);
        ds.nb_vertices = ds.nb_vertices.max(sta.vertex as usize).max(end.vertex as usize);
        ds.edges[i] = EdgeData::new(reg1, regn, &edge, sta, end)?;
        ds.edge_map.add(&edge);
    }
    explore_shape(s, &mut ds, &fm, &em)?;
    Ok(ds)
}

/// ExploreShape(S, DS, FM, EM)
fn explore_shape(s: &OutLiner, ds: &mut HlrData, fm: &IndexedMapOfShape, em: &IndexedMapOfShape) -> Result<()> {
    let mut shape_map = MapOfShape::new();
    let mut i = 0;
    for shell in Explorer::find(s.original_shape(), ShapeEnum::Shell) {
        let mut closed = shell.closed();
        if !closed {
            // Closed all the same when every edge is run through as often forward as reversed.
            let mut flag = vec![0; em.extent() + 1];
            for e in Explorer::find(&shell, ShapeEnum::Edge) {
                let e = Edge::from_shape_unchecked(e);
                if !brep_tool::degenerated(&e) {
                    match e.orientation() {
                        Orientation::Forward => flag[em.find_index(&e)] += 1,
                        Orientation::Reversed => flag[em.find_index(&e)] -= 1,
                        _ => {}
                    }
                }
            }
            closed = flag[1..].iter().all(|n| *n == 0);
        }
        for f in Explorer::find(&shell, ShapeEnum::Face) {
            if shape_map.add(&f) {
                i += 1;
                explore_face(s, ds, fm, em, i, &Face::from_shape_unchecked(f), closed)?;
            }
        }
    }
    for f in Explorer::new(s.original_shape(), ShapeEnum::Face, ShapeEnum::Shell) {
        if shape_map.add(&f) {
            i += 1;
            explore_face(s, ds, fm, em, i, &Face::from_shape_unchecked(f), false)?;
        }
    }
    Ok(())
}

/// ExploreFace(S, DS, FM, EM, i, F, closed)
fn explore_face(
    s: &OutLiner,
    ds: &mut HlrData,
    fm: &IndexedMapOfShape,
    em: &IndexedMapOfShape,
    i: usize,
    f: &Face,
    closed: bool,
) -> Result<()> {
    if i > fm.extent() {
        return Err(Error::OutOfRange("HLRBRep_ShapeToHLR::ExploreFace: a face without its outlined copy"));
    }
    let top_ds = s.data_structure();
    let orient = fm.find_key(i).orientation();
    let the_face = Face::from_shape_unchecked(fm.find_key(i).oriented(Orientation::Forward));
    let wires: Vec<Shape> = Explorer::find(&the_face, ShapeEnum::Wire).collect();
    let mut blocks = WiresBlock::new(wires.len());
    for (nw, w) in wires.iter().enumerate() {
        let edges: Vec<Edge> = Explorer::find(w, ShapeEnum::Edge)
            .map(Edge::from_shape_unchecked)
            .filter(|e| !brep_tool::degenerated(e))
            .collect();
        let mut eb = EdgesBlock::new(edges.len());
        for (ne, e) in edges.iter().enumerate() {
            let ne = ne + 1;
            let number = em.find_index(e);
            eb.set_edge(ne, number as i32);
            eb.set_orientation(ne, e.orientation());
            eb.set_out_line(ne, top_ds.is_out_l_face_edge(f, e));
            let internal = top_ds.is_int_l_face_edge(f, e);
            eb.set_internal(ne, internal);
            ds.edges[number].outline |= internal;
            eb.set_double(ne, is_really_closed(e, &the_face));
            eb.set_iso_line(ne, top_ds.is_iso_l_face_edge(f, e));
        }
        blocks.set(nw + 1, eb);
    }
    ds.faces[i] = Some(FaceData::new(&the_face, orient, closed, blocks)?);
    ds.face_map.add(&the_face);
    Ok(())
}
