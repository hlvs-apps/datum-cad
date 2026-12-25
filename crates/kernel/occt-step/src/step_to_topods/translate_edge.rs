// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateEdge`.

use std::sync::Arc;

use super::geometric_tool::update_param3d;
use super::translate_vertex::translate_vertex;
use super::{NmTool, Tool};
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::{EntityClass, Handle, Ref};
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_geom;
use crate::transfer::TransientProcess;
use occt_brepbuilder::{EdgeError, MakeEdge};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{Curve, GeomAdaptorCurve, GeomCurve, HCurve, Line, Surface};
use occt_gp::{precision, Dir, Pnt, Vec3};
use occt_shapeanalysis::prelude::{as_e, as_v, point_of};
use occt_shapeanalysis::shape_analysis::ShapeAnalysisCurve;
use occt_shapeanalysis::shape_construct::curve::adjust_curve;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Orientation, Shape, Vertex};

/// `StepToTopoDS_TranslateEdge::Init`. A null shape: the edge has no length and is left out.
pub fn translate_edge(
    model: &StepModel,
    edge: Ref<ss::Edge>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let oriented = model.get::<ss::OrientedEdge>(edge);
    let element = oriented.map_or(Some(edge), |oe| oe.edge_element);
    let Some(ec) = model.cast::<ss::EdgeCurve>(element) else { return Ok(None) };
    if let Some(found) = tool.find(ec) {
        if found.is_null() || !bt::degenerated(&as_e(found)) {
            return Ok(Some(found.clone()));
        }
        tp.add_warning(ec, "Degenerated Edge in several faces : transferred for each face");
    }

    let e = &model[ec];
    let turned = |found: &Shape| if oriented.is_some_and(|oe| !oe.orientation) { found.reversed() } else { found.clone() };
    if nm_tool.active {
        if let Some(found) = nm_tool.shapes.get(&ec.into()) {
            return Ok(Some(turned(found)));
        }
    }
    let name = e.name.as_deref().filter(|n| nm_tool.ideas_case && !n.is_empty());
    if let Some(found) = name.and_then(|n| nm_tool.shapes_by_name.get(n)) {
        let found = turned(found);
        nm_tool.register_nm_edge(&found);
        return Ok(Some(found));
    }

    let Some(geometry) = e.edge_geometry else {
        tp.add_fail(ec, " Geom Curve in EdgeCurve is equal to 0");
        return Ok(None);
    };
    // The ends along the curve.
    let (start, end) = if e.same_sense { (e.edge_start, e.edge_end) } else { (e.edge_end, e.edge_start) };
    let mut vertex = |v: Handle<ss::Vertex>| match v {
        Some(v) => translate_vertex(model, v, tool, nm_tool, tp, factors),
        None => Ok(None),
    };
    let (v1, v2) = (vertex(start)?, vertex(end)?);
    let v2 = if start == end { v1.clone() } else { v2 };
    // Null vertices are an exception where they are used, after the curve.
    let mut v1 = v1.map_or_else(Vertex::default, |v| as_v(&v.oriented(Orientation::Forward)));
    let mut v2 = v2.map_or_else(Vertex::default, |v| as_v(&v.oriented(Orientation::Reversed)));

    let made = if model.is_kind(geometry, sg::Pcurve::CLASS) {
        let made = Builder.make_edge_empty();
        Builder.add(&made, &v1)?;
        Builder.add(&made, &v2)?;
        made
    } else {
        let curve = model.get::<sg::SurfaceCurve>(geometry).map_or(Some(geometry), |sc| sc.curve3d);
        let made = match curve {
            Some(curve) => make_from_curve3d(model, curve, ec, end, preci, &mut v1, &mut v2, tool, tp, factors)?,
            None => {
                tp.add_fail(geometry, " Make Geom_Curve (3D) failed");
                None
            }
        };
        let Some(made) = made else { return Ok(None) };
        made
    };
    let made = made.into_shape();
    tool.bind(ec, &made, tp)?;
    if nm_tool.active {
        nm_tool.shapes.insert(ec.into(), made.clone());
        if let Some(name) = name {
            nm_tool.shapes_by_name.insert(name.into(), made.clone());
        }
    }
    Ok(Some(made))
}

/// The curve that was made of a curve of the file, or a new one, which is kept.
pub(super) fn shared_curve(
    model: &StepModel,
    curve: Ref<sg::Curve>,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<HCurve>> {
    if let Some(found) = tp.find_curve(curve) {
        return Ok(Some(found.clone()));
    }
    let Some(made) = step_to_geom::make_curve(model, curve, factors)? else { return Ok(None) };
    let made = Arc::new(made);
    tp.bind_curve(curve, made.clone())?;
    Ok(Some(made))
}

/// `StepToTopoDS_TranslateEdge::MakeFromCurve3D`. The vertices may be made anew. A null edge has no length and is left out.
pub fn make_from_curve3d(
    model: &StepModel,
    curve: Ref<sg::Curve>,
    edge_curve: Ref<ss::EdgeCurve>,
    end: Handle<ss::Vertex>,
    preci: f64,
    v1: &mut Vertex,
    v2: &mut Vertex,
    tool: &mut Tool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Edge>> {
    let Some(mut c) = shared_curve(model, curve, tp, factors)? else {
        tp.add_fail(curve, " Make Geom_Curve (3D) failed");
        return Ok(None);
    };
    tool.curves3d.add(c.continuity());
    let b = Builder;
    let (pv1, pv2) = (point_of(v1)?, point_of(v2)?);
    let (mut pnt1, mut pnt2) = (pv1, pv2);
    if v1.is_same(v2) {
        get_cartesian_points(model, edge_curve, factors, &mut pnt1, &mut pnt2)?;
    }
    let sac = ShapeAnalysisCurve::new();
    let (_, _, mut u1) = sac.project(&c, &pnt1, preci, false)?;
    let (_, _, mut u2) = sac.project(&c, &pnt2, preci, false)?;
    let before = c.clone();
    if !update_param3d(&mut c, &mut u1, &mut u2, preci)? {
        tp.add_warning(curve, "Update of 3D-Parameters has failed");
    }
    keep_changed(curve, &before, &c, tp)?;

    // The edge is made with points from an adaptor, too, and those are not the same to the last digit.
    let on_curve = GeomAdaptorCurve::new(&c)?;
    let (dist1, dist2) = (on_curve.d0(u1)?.distance(&pv1), on_curve.d0(u2)?.distance(&pv2));
    if dist1 > preci || dist2 > preci {
        // A line that only lies beside its vertices is moved.
        let same = (dist1 - dist2).abs() < preci && (u2 - u1 - pnt1.distance(&pnt2)).abs() < precision::confusion();
        let line = if let Curve::Line(line) = &*c { Some(line.lin()) } else { None };
        if let Some(mut lin) = line.filter(|_| same) {
            let d = *lin.position().direction();
            lin.set_location(Pnt::new(pnt1.x() - d.x() * u1, pnt1.y() - d.y() * u1, pnt1.z() - d.z() * u1));
            c = Arc::new(Curve::Line(Line::from_lin(&lin)));
            tp.add_warning(curve, "Poor result from projection vertex / line 3d, line shifted");
        } else {
            tp.add_warning(curve, "Poor result from projection vertex / curve 3d");
        }
    }
    b.update_vertex_tol(v1, 1.000001 * dist1)?;
    b.update_vertex_tol(v2, 1.000001 * dist2)?;

    let made = MakeEdge::curve_vertices_params(&c, v1, v2, u1, u2)?;
    if made.is_done() {
        let edge = made.edge()?.clone();
        b.range(&edge, u1, u2, false)?;
        return Ok(Some(edge));
    }
    if made.error() == EdgeError::DifferentPointsOnClosedCurve {
        if c.is_closed() {
            // A closed edge with two vertices gets a single one.
            if let Some(end) = end {
                tool.bind(end, v1, tp)?;
            }
            *v2 = v1.reversed();
            let again = MakeEdge::curve_vertices_params(&c, v1, v2, u1, u2)?;
            if again.is_done() {
                tp.add_warning(edge_curve, "Wrong topology corrected : Closed Edge with TWO different Vertices");
                return Ok(Some(again.edge()?.clone()));
            }
            decode_make_edge_error(&again, curve, &mut c, v1, v2, tp)?;
            return Ok(Some(make_edge(&c, v1, v2, u1, u2)?));
        }
        if v1.is_same(v2) {
            tp.add_fail(edge_curve, "NULL EDGE, SKIPPED");
            return Ok(Some(Edge::default()));
        }
        tp.add_fail(edge_curve, "This edge has null arc length");
        let (p1, p2) = (point_of(v1)?, point_of(v2)?);
        let c = Arc::new(Curve::Line(Line::from_pnt_dir(p1, direction(&p1, &p2))));
        return Ok(Some(make_edge(&c, v1, v2, 0., p1.distance(&p2))?));
    }
    decode_make_edge_error(&made, curve, &mut c, v1, v2, tp)?;
    Ok(Some(make_edge(&c, v1, v2, u1, u2)?))
}

/// The direction from one point to another. OCCT gets one that is no number where both are at the same place. An edge without
/// length keeps its place in the wire with any, and the healing takes it away.
pub(super) fn direction(from: &Pnt, to: &Pnt) -> Dir {
    Dir::from_vec(Vec3::from_points(from, to)).unwrap_or(Dir::DX)
}

/// The C++ changes a curve where it lies, so that later edges get the changed one.
fn keep_changed(curve: Ref<sg::Curve>, before: &HCurve, now: &HCurve, tp: &mut TransientProcess) -> Result<()> {
    if Arc::ptr_eq(before, now) {
        return Ok(());
    }
    tp.bind_curve(curve, now.clone())
}

/// `StepToTopoDS_TranslateEdge::MakePCurve`: the curve in the units of the kernel.
pub fn make_pcurve(
    model: &StepModel,
    pcurve: Ref<sg::Pcurve>,
    surface: &Surface,
    factors: &StepFactors,
) -> Result<Option<HCurve2d>> {
    let Some(representation) = model[pcurve].reference_to_curve else { return Ok(None) };
    let Some(curve) = model[representation].items.first().and_then(|&i| model.cast::<sg::Curve>(i)) else { return Ok(None) };
    let Some(made) = step_to_geom::caught(step_to_geom::make_curve2d(model, curve, factors))? else { return Ok(None) };
    let turned = occt_convert::units::degree_to_radian(&made, surface, factors.length_factor, factors.factor_degree_radian);
    // Where that fails OCCT keeps the curve in the units of the file.
    Ok(Some(Arc::new(turned.unwrap_or(made))))
}

/// `StepToTopoDS_TranslateEdge.cxx DecodeMakeEdgeError`.
fn decode_make_edge_error(
    made: &MakeEdge,
    orig: Ref<sg::Curve>,
    curve: &mut HCurve,
    v1: &Vertex,
    v2: &Vertex,
    tp: &mut TransientProcess,
) -> Result<()> {
    match made.error() {
        EdgeError::EdgeDone => {}
        EdgeError::PointProjectionFailed => tp.add_fail(orig, " Point Projection failed"),
        EdgeError::ParameterOutOfRange => tp.add_fail(orig, " Parameter Out Of Range"),
        EdgeError::DifferentPointsOnClosedCurve => tp.add_fail(orig, " Different Points on Closed Curve"),
        EdgeError::PointWithInfiniteParameter => tp.add_fail(orig, " Point with infinite Parameter"),
        EdgeError::DifferentsPointAndParameter => {
            let before = curve.clone();
            if adjust_curve(curve, &point_of(v1)?, &point_of(v2)?, true, true)? {
                keep_changed(orig, &before, curve, tp)?;
                tp.add_warning(orig, "Different Points and Parameters, adjusted");
            } else {
                tp.add_fail(orig, " Different Points and Parameters");
            }
        }
        EdgeError::LineThroughIdenticPoints => tp.add_fail(orig, " Line through identic Points"),
    }
    Ok(())
}

/// `StepToTopoDS_TranslateEdge.cxx MakeEdge`.
fn make_edge(curve: &HCurve, v1: &Vertex, v2: &Vertex, u1: f64, u2: f64) -> Result<Edge> {
    let b = Builder;
    let edge = b.make_edge(Some(curve.clone()), precision::confusion());
    b.add(&edge, v1)?;
    b.add(&edge, v2)?;
    b.update_vertex_on_edge(v1, u1, &edge, 0.)?;
    b.update_vertex_on_edge(v2, u2, &edge, 0.)?;
    Ok(edge)
}

/// `StepToTopoDS_TranslateEdge.cxx GetCartesianPoints`: the points of the two ends along the curve, where they have some.
pub(super) fn get_cartesian_points(
    model: &StepModel,
    edge_curve: Ref<ss::EdgeCurve>,
    factors: &StepFactors,
    p1: &mut Pnt,
    p2: &mut Pnt,
) -> Result<()> {
    let e = &model[edge_curve];
    let (start, end) = if e.same_sense { (e.edge_start, e.edge_end) } else { (e.edge_end, e.edge_start) };
    for (v, p) in [(start, p1), (end, p2)] {
        let Some(v) = model.get::<ss::VertexPoint>(v) else { continue };
        let point = model.cast::<sg::CartesianPoint>(v.vertex_geometry).ok_or(StepError::Null("the point of a vertex"))?;
        *p = step_to_geom::make_cartesian_point(model, point, factors)?.ok_or(StepError::Null("the point of a vertex"))?;
    }
    Ok(())
}
