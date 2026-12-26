// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The static functions of the class ShapeFix.

use occt_bnd::BndBox;
use occt_brepadaptor::curve_on_surface::CurveOnSurface;
use occt_brepadaptor::{Curve2dAdaptor, SurfaceAdaptor};
use occt_brepbuilder2::brep_lib::regularity;
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorSurface};
use occt_shapeanalysis::prelude::*;
use occt_topo::IndexedDataMapOfShapeListOfShape;

use crate::edge::ShapeFixEdge;
use crate::shape::ShapeFixShape;
use crate::{Error, Result};

/// The plane under a face, also when it is trimmed.
fn plane_of(face: &Face) -> Option<HSurface> {
    let s = surface_of(face)?;
    match &*s {
        Surface::Plane(_) => Some(s),
        Surface::RectangularTrimmed(t) if matches!(&**t.basis_surface(), Surface::Plane(_)) => Some(t.basis_surface().clone()),
        _ => None,
    }
}

/// ShapeFix::SameParameter: makes all pcurves run with the 3D curves. `false` when that failed for an edge.
/// With `enforce` the flags of all edges are taken down first. The edges that were changed are told to `messages`.
pub fn same_parameter(shape: &Shape, enforce: bool, _preci: f64, messages: Option<&HMessages>) -> Result<bool> {
    let b = Builder;
    let mut status = true;
    let mut map_ef = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(shape, ShapeEnum::Edge, ShapeEnum::Face, &mut map_ef);
    let mut sfe = ShapeFixEdge::new();
    for x in Explorer::find(shape, ShapeEnum::Edge) {
        let e = as_e(&x);
        if enforce {
            b.same_range(&e, false)?;
            b.same_parameter(&e, false)?;
        }
        match map_ef.seek(&e) {
            Some(faces) if !faces.is_empty() => {
                for f in faces {
                    sfe.fix_same_parameter_face(&e, &as_f(f), 0.)?;
                }
            }
            _ => {
                sfe.fix_same_parameter(&e, 0.)?;
            }
        }
        if !bt::same_parameter(&e) {
            status = false;
            b.same_range(&e, false)?;
            b.same_parameter(&e, false)?;
        } else if let (Some(m), false) = (messages, sfe.status(Status::Ok)) {
            m.send(&e, "FixEdge.SameParameter.MSG0");
        }
    }

    // On planes the tolerance of the edges is brought to what the pcurves really are away.
    for x in Explorer::find(shape, ShapeEnum::Face) {
        let face = as_f(&x);
        let Some(plane) = plane_of(&face) else { continue };
        let gas = GeomAdaptorSurface::new(&plane)?;
        for y in Explorer::find(&face, ShapeEnum::Edge) {
            let edge = as_e(&y);
            let (Some(crv), _, _) = curve3d(&edge) else { continue };
            let (Some(c2d), f, l) = pcurve(&edge, &face) else { continue };
            let mut ghpc = Geom2dAdaptorCurve::new(&c2d)?;
            ghpc.load_with_bounds(&c2d, f, l)?;
            let acs = CurveOnSurface::new(Curve2dAdaptor::Geom(ghpc), SurfaceAdaptor::Geom(gas.clone()))?;
            let tol0 = bt::tolerance_edge(&edge);
            let mut tol2 = tol0 * tol0;
            let mut is_changed = false;
            const NCONTROL: i32 = 23;
            for i in 0..NCONTROL {
                let par = (f * f64::from(NCONTROL - 1 - i) + l * f64::from(i)) / f64::from(NCONTROL - 1);
                let dist = crv.value(par)?.square_distance(&acs.value(par)?);
                if tol2 < dist {
                    tol2 = dist;
                    is_changed = true;
                }
            }
            if is_changed {
                let tol = 1.00005 * tol2.sqrt();
                if tol >= tol0 {
                    b.update_edge_tol(&edge, tol)?;
                    for v in TIter::new(&edge, true, true) {
                        b.update_vertex_tol(&as_v(&v), tol)?;
                    }
                }
            }
        }
    }
    Ok(status)
}

/// ShapeFix::EncodeRegularity: BRepLib::EncodeRegularity.
pub fn encode_regularity(shape: &Shape, tolang: f64) -> Result<()> {
    regularity::encode_regularity(shape, tolang)?;
    Ok(())
}

/// ShapeFix::RemoveSmallEdges: the shape without edges shorter than the tolerance, and the context of the change.
pub fn remove_small_edges(shape: &Shape, tolerance: f64) -> Result<(Shape, Option<HReShape>)> {
    let mut sfs = ShapeFixShape::new();
    sfs.init(shape);
    sfs.set_precision(tolerance);
    let face_modes = &mut sfs.fix_face_tool().modes;
    face_modes.fix_missing_seam = 0;
    face_modes.fix_orientation = 0;
    face_modes.fix_small_area_wire = 0;
    let modes = &mut sfs.fix_wire_tool().modes;
    modes.modify_topology = true;
    modes.fix_connected = 0;
    modes.fix_edge_curves = 0;
    modes.fix_degenerated = 0;
    modes.fix_self_intersection = 0;
    modes.fix_lacking = 0;
    modes.fix_small = 1;
    sfs.perform()?;
    Ok((sfs.shape(), sfs.context()))
}

/// ReplaceVertex: the edge with a new vertex at one end.
fn replace_vertex(edge: &Edge, p: &Pnt, fwd: bool) -> Edge {
    let v = Builder.make_vertex(p, CONFUSION);
    let (mut v1, mut v2) = (Shape::default(), Shape::default());
    if fwd {
        v1 = v.as_shape().oriented(Orientation::Forward);
    } else {
        v2 = v.as_shape().oriented(Orientation::Reversed);
    }
    let e1 = as_e(&edge.oriented(Orientation::Forward));
    let mut e = ShapeBuildEdge.copy_replace_vertices(&e1, &v1, &v2);
    e.set_orientation(edge.orientation());
    e
}

/// getNearPoint: the smallest distance between two sets of points and the middle there.
fn near_point(seq1: &[Pnt], seq2: &[Pnt], acent: &mut XYZ) -> f64 {
    let mut mindist = precision::REAL_LAST;
    let mut best = None;
    for p1 in seq1 {
        for p2 in seq2 {
            let d = p1.distance(p2);
            if (d - mindist).abs() <= CONFUSION {
                continue;
            }
            if d < mindist {
                mindist = d;
                best = Some((p1, p2));
            }
        }
    }
    if let Some((p1, p2)) = best {
        *acent = p1.xyz().added(p2.xyz()).divided(2.);
    }
    mindist
}

/// The edges at a vertex, by whether their ends meet within the tolerance.
#[derive(Default)]
struct NearestEdges {
    suit: Vec<Shape>,
    reject: Vec<Shape>,
}

/// getNearestEdges: which edges of a list end near the first one.
fn nearest_edges(ledges: &mut Vec<Shape>, vert: &Vertex, out: &mut NearestEdges, tolerance: f64, center_suit: &mut XYZ) -> Result<bool> {
    let Some(first) = ledges.first() else { return Ok(false) };
    let edge1 = as_e(first);
    let mut map_edges = MapOfShape::new();
    let mut list = ledges.clone();
    let (v11, v12) = top_exp::vertices(&edge1, false);
    map_edges.add(&edge1);
    let (Some(c1), f1, l1) = curve3d(&edge1) else { return Ok(false) };
    let is_first1 = vert.is_same(&v11);
    let is_same1 = v11.is_same(&v12);
    let p11 = if is_first1 {
        c1.value(f1)?
    } else if !is_same1 {
        c1.value(l1)?
    } else {
        Pnt::default()
    };
    let p12 = if is_same1 { c1.value(l1)? } else { Pnt::default() };

    let mut seq_reject = Vec::new();
    let mut seq_suit = Vec::new();
    let mut num_loop = 0;
    let at = 1;
    while at < list.len() {
        occt_parallel::tick();
        let edge = as_e(&list[at]);
        if map_edges.contains(&edge) {
            list.remove(at);
            continue;
        }
        let (va, vb) = top_exp::vertices(&edge, false);
        let is_first = vert.is_same(&va);
        let is_same = va.is_same(&vb);
        let is_loop = (va.is_same(&v11) && vb.is_same(&v12)) || (va.is_same(&v12) && vb.is_same(&v11));
        // Edges between the same two vertices come last.
        if is_loop && list.len() > num_loop {
            let e = list.remove(at);
            list.push(e);
            num_loop += 1;
            continue;
        }
        map_edges.add(&edge);
        if let (Some(c), f, l) = curve3d(&edge) {
            let p1 = c.value(if is_first { f } else { l })?;
            let mut acent = XYZ::new(0., 0., 0.);
            let min_dist = if !is_same && !is_same1 {
                acent = p1.xyz().added(p11.xyz()).divided(2.);
                p1.distance(&p11)
            } else {
                let mut seq1 = vec![p11];
                if is_same1 {
                    seq1.push(p12);
                }
                let mut seq2 = vec![p1];
                if is_same {
                    seq2.push(c.value(l)?);
                }
                near_point(&seq1, &seq2, &mut acent)
            };
            if min_dist > tolerance {
                seq_reject.push(list[at].clone());
            } else if seq_suit.is_empty() {
                *center_suit = acent;
                seq_suit.push(list[at].clone());
            } else if !is_same1 || center_suit.subtracted(acent).modulus() < tolerance {
                seq_suit.push(list[at].clone());
            } else {
                seq_reject.push(list[at].clone());
            }
        }
        list.remove(at);
    }

    let is_done = !seq_suit.is_empty() || !seq_reject.is_empty();
    if !is_done {
        out.reject.push(edge1.as_shape().clone());
    } else if seq_suit.is_empty() {
        out.reject.push(edge1.as_shape().clone());
        ledges.remove(0);
        nearest_edges(ledges, vert, out, tolerance, center_suit)?;
    } else {
        out.suit.push(edge1.as_shape().clone());
        out.suit.append(&mut seq_suit);
        out.reject.append(&mut seq_reject);
    }
    Ok(is_done)
}

/// ShapeFix::FixVertexPosition: vertices with a tolerance above the given one get a new place, or are parted when the
/// edges do not meet there.
pub fn fix_vertex_position(shape: &mut Shape, tolerance: f64, context: &HReShape) -> Result<bool> {
    let mut map_vert_edges: IndexedDataMapOfShape<Vec<Shape>> = IndexedDataMapOfShape::new();
    for e in Explorer::find(shape, ShapeEnum::Edge) {
        let mut first: Option<Shape> = None;
        for v in TIter::new(&e, true, true) {
            match &first {
                None => first = Some(v.clone()),
                Some(v1) if v1.is_same(&v) => continue,
                _ => {}
            }
            bound_list(&mut map_vert_edges, &v).push(e.clone());
        }
    }

    let b = Builder;
    let mut is_done = false;
    for i in 1..=map_vert_edges.extent() {
        let vert = as_v(map_vert_edges.find_key(i));
        if tol_of(&vert)? <= tolerance {
            continue;
        }
        b.update_vertex_tol(&vert, tolerance)?;
        let pvert = point_of(&vert)?;
        let mut center = pvert.xyz();
        let mut ledges = map_vert_edges.find_from_index(i).clone();
        if ledges.len() == 1 {
            continue;
        }
        let mut near = NearestEdges::default();
        if !nearest_edges(&mut ledges, &vert, &mut near, tolerance, &mut center)? {
            continue;
        }

        let mut is_add = false;
        for (k, old) in near.suit.iter().enumerate() {
            let (v1, v2) = top_exp::vertices(&as_e(old), false);
            let is_first = v1.is_same(&vert);
            if !is_first && !v2.is_same(&vert) {
                continue;
            }
            let edge = applied_edge(context, old)?;
            let (v1n, v2n) = top_exp::vertices(&edge, false);
            let (Some(c), f, l) = curve3d(&edge) else { continue };
            let (p1, p2) = (c.value(f)?, c.value(l)?);
            let is_replace = v1n.is_same(&v2n) && p1.distance(&p2) > tolerance;
            if k >= 2 {
                center = center.added(if is_first { p1.xyz() } else { p2.xyz() }).divided(2.);
            }
            if is_replace {
                let cp = Pnt::from_xyz(center);
                let enew = if p1.distance(&cp) < p2.distance(&cp) { replace_vertex(&edge, &p2, false) } else { replace_vertex(&edge, &p1, true) };
                context.replace(&edge, &enew);
                is_done = true;
            }
            is_add = true;
        }
        let cp = Pnt::from_xyz(center);
        if is_add && pvert.distance(&cp) > tolerance {
            is_done = true;
            context.replace(&vert, &b.make_vertex(&cp, CONFUSION).oriented(vert.orientation()));
        }

        for old in &near.reject {
            let (v1, v2) = top_exp::vertices(&as_e(old), false);
            let is_first = v1.is_same(&vert);
            if !is_first && !v2.is_same(&vert) {
                continue;
            }
            let is_same = v1.is_same(&v2);
            let edge = applied_edge(context, old)?;
            let (Some(c), f, l) = curve3d(&edge) else { continue };
            let (p1, p2) = (c.value(f)?, c.value(l)?);
            let mut enew = if is_first { replace_vertex(&edge, &p1, true) } else { replace_vertex(&edge, &p2, false) };
            if is_same {
                enew = if is_first { replace_vertex(&enew, &p2, false) } else { replace_vertex(&enew, &p1, true) };
            }
            context.replace(&edge, &enew);
            is_done = true;
        }
    }
    if is_done {
        *shape = context.apply(shape);
    }
    Ok(is_done)
}

fn applied_edge(context: &HReShape, e: &Shape) -> Result<Edge> {
    let s = context.apply(e);
    if s.is_null() || s.shape_type() != ShapeEnum::Edge {
        return Err(Error::NullObject("ShapeFix::FixVertexPosition: an edge became something else"));
    }
    Ok(as_e(&s))
}

/// ShapeFix::LeastEdgeSize: the smallest extent of an edge, from its ends and its middle.
pub fn least_edge_size(shape: &Shape) -> Result<f64> {
    let mut res = precision::REAL_LAST;
    for e in Explorer::find(shape, ShapeEnum::Edge) {
        let (Some(c), first, last) = curve3d(&as_e(&e)) else { continue };
        let mut bb = BndBox::new();
        bb.add_pnt(&c.value(first)?);
        bb.add_pnt(&c.value(last)?);
        bb.add_pnt(&c.value((last + first) / 2.)?);
        let (x1, y1, z1, x2, y2, z2) = bb.get()?;
        let size = (x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1) + (z2 - z1) * (z2 - z1);
        if size < res {
            res = size;
        }
    }
    Ok(res.sqrt())
}
