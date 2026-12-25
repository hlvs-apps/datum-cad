// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateEdgeLoop`.

use super::geometric_tool::{is_like_seam, is_seam_curve, pcurve};
use super::translate_edge::{make_pcurve, shared_curve, translate_edge};
use super::translate_vertex::translate_vertex;
use super::{NmTool, Tool};
use crate::destep::SurfaceCurveMode;
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::{Handle, Ref};
use crate::error::{OrNull, Result, StepError};
use crate::step_to_geom::is_too_deep;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::{ShapeProcessor, TransientProcess};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_gp::{elclib, precision};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{ShapeAnalysisCurve, ShapeAnalysisEdge};
use occt_shapefix::ShapeFixEdgeProjAux;

/// The edge of a loop that counts: an oriented edge may hold another one.
fn oriented_edge(model: &StepModel, edge: Handle<ss::OrientedEdge>) -> Option<(Ref<ss::OrientedEdge>, Ref<ss::Edge>)> {
    let edge = edge?;
    let element = model[edge].edge_element?;
    match model.cast::<ss::OrientedEdge>(element) {
        Some(inner) => Some((inner, model[inner].edge_element?)),
        None => Some((edge, element)),
    }
}

/// `StepToTopoDS_TranslateEdgeLoop::Init`.
pub fn translate_edge_loop(
    model: &StepModel,
    bound: Ref<ss::FaceBound>,
    face: &Face,
    geom_surface: &HSurface,
    step_surface: Ref<sg::Surface>,
    same_sense: bool,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let el = model.cast::<ss::EdgeLoop>(model[bound].bound).or_null("the loop of a bound")?;
    if let Some(found) = tool.find(el) {
        return Ok(Some(found.clone()));
    }
    let edges = &model[el].edge_list;
    if edges.is_empty() {
        tp.add_warning(el, "Wire not done. EdgeLoop does not contain edges.");
        return Ok(None);
    }
    let is_plane = matches!(**geom_surface, Surface::Plane(_));
    let basis = match &**geom_surface {
        Surface::RectangularTrimmed(t) => t.basis_surface().clone(),
        _ => geom_surface.clone(),
    };
    tool.compute_pcurve = false;
    let b = Builder;
    let wire = b.make_wire();

    // Not in OCCT: an oriented edge that holds itself is left out there like any that holds no curve, and the face
    // without a border that remains has a volume of 1e202.
    let inner = |oe: Ref<ss::OrientedEdge>| model.cast::<ss::OrientedEdge>(model[oe].edge_element?);
    if edges.iter().any(|&edge| edge.is_some_and(|edge| is_too_deep(edge, inner))) {
        return Err(StepError::raised("an oriented edge holds itself"));
    }

    // Vertices and curves in space. Two vertices in the same place become one.
    for &listed in edges {
        let Some((edge, element)) = oriented_edge(model, listed) else {
            let text = "Incorrect Oriented_Edge is not translated. Oriented_Edge definition is not correct";
            match listed {
                Some(edge) => tp.add_warning(edge, text),
                None => tp.add_warning(el, text),
            }
            continue;
        };
        let Some(ec) = model.cast::<ss::EdgeCurve>(element) else {
            tp.add_warning(edge, "Edge does not contain EDGE_CURVE, skipped");
            continue;
        };
        let e = &model[ec];
        let curve = match model.get::<sg::SurfaceCurve>(e.edge_geometry) {
            Some(sc) => sc.curve3d,
            None => e.edge_geometry,
        };
        let mut c1: Option<HCurve> = None;
        if let Some(curve) = curve {
            match shared_curve(model, curve, tp, factors) {
                Ok(Some(made)) => c1 = Some(made),
                Ok(None) => tp.add_warning(curve, "Could not convert a curve. Curve definition is incorrect"),
                Err(e) if e.is_unported() => return Err(e),
                Err(_) => tp.add_fail(curve, "Exception was raised. Curve geometry definition is incorrect"),
            }
        }

        let (start, end) = if e.same_sense { (e.edge_start, e.edge_end) } else { (e.edge_end, e.edge_start) };
        let was_bound = |v: Handle<ss::Vertex>, tool: &Tool| v.is_some_and(|v| tool.find(v).is_some());
        let (start_was_bound, end_was_bound) = (was_bound(start, tool), was_bound(end, tool));
        let v1 = vertex(model, start, tool, nm_tool, tp, factors)?;
        let v2 = vertex(model, end, tool, nm_tool, tp, factors)?;
        let (Some(v2), Some(end)) = (v2, end) else { continue };
        // Without the first point there is no edge and no solid.
        let v1 = v1.unwrap_or_default();
        let near = point_of(&v1)?.distance(&point_of(&v2)?) <= precision::confusion();
        if let Some(start) = start.filter(|_| near) {
            if end_was_bound && !start_was_bound {
                tool.bind(start, &v2, tp)?;
            } else {
                tool.bind(end, &v1, tp)?;
            }
            if let Some(edge) = listed.filter(|_| c1.is_some_and(|c| !c.is_closed())) {
                tp.add_warning(edge, "Vertex of same coordinates, set confused");
            }
        }
    }

    // Edges that follow each other share a vertex, if one of them is not translated yet.
    for (j, &first) in edges.iter().enumerate() {
        let next = edges[(j + 1) % edges.len()];
        let (Some(first), Some(next)) = (first, next) else { continue };
        let (o1, o2) = (&model[first], &model[next]);
        let (Some(ec1), Some(ec2)) = (model.cast::<ss::EdgeCurve>(o1.edge_element), model.cast::<ss::EdgeCurve>(o2.edge_element))
        else {
            continue;
        };
        let ends = |ec: Ref<ss::EdgeCurve>, forward: bool| {
            let e = &model[ec];
            if forward { (e.edge_start, e.edge_end) } else { (e.edge_end, e.edge_start) }
        };
        let (vs11, vs1) = ends(ec1, o1.orientation);
        let (vs2, vs22) = ends(ec2, o2.orientation);
        if vs1 == vs2 || vs1 == vs22 || vs2 == vs11 || vs22 == vs11 {
            continue;
        }
        let v1 = vertex(model, vs1, tool, nm_tool, tp, factors)?;
        let v2 = vertex(model, vs2, tool, nm_tool, tp, factors)?;
        let (Some(v1), Some(v2), Some(vs1), Some(vs2)) = (v1, v2, vs1, vs2) else { continue };
        if v1.is_same(&v2) {
            continue;
        }
        let mut fixed = point_of(&v1)?.distance(&point_of(&v2)?) <= preci;
        if fixed {
            if tool.find(ec1).is_none() {
                tool.bind(vs1, &v2, tp)?;
            } else if tool.find(ec2).is_none() {
                tool.bind(vs2, &v1, tp)?;
            } else {
                fixed = false;
            }
        }
        if fixed {
            tp.add_warning(el, "Adjacent edges do not have common vertex; set confused");
        } else {
            tp.add_warning(el, "Adjacent edges are not connected");
        }
    }

    // These keep what the edge before left, as in the C++.
    let mut done = true;
    let mut has_pcurve = true;
    let (mut c2d, mut c2d1, mut c2d2): (Option<HCurve2d>, Option<HCurve2d>, Option<HCurve2d>) = (None, None, None);
    for &listed in edges {
        let Some((oriented, element)) = oriented_edge(model, listed) else { continue };
        let Some(ec) = model.cast::<ss::EdgeCurve>(element) else { continue };
        let mut e = Edge::default();
        if let Some(made) = translate_edge(model, oriented.into(), tool, nm_tool, tp, preci, factors)? {
            if made.is_null() {
                continue;
            }
            let forward = model[oriented].orientation == model[ec].same_sense;
            e = as_e(&made.oriented(if forward { Orientation::Forward } else { Orientation::Reversed }));

            // The curves on the surface that the file gives.
            let geometry = model[ec].edge_geometry;
            let (mut is_seam, mut is_like) = (false, false);
            if let Some(on_surface) = model.cast::<sg::Pcurve>(geometry) {
                c2d = make_pcurve(model, on_surface, &basis, factors)?;
                if let Some(c) = &c2d {
                    tool.curves2d.add(c.continuity());
                }
            } else if let Some(sc) = model
                .cast::<sg::SurfaceCurve>(geometry)
                .filter(|_| model.parameters.read_surface_curve_mode != SurfaceCurveMode::Prefer3d)
            {
                let (mut last, mut step_pcurve) = pcurve(model, sc, step_surface, 0);
                // On a plane they are computed again anyway.
                has_pcurve = step_pcurve.is_some() && !is_plane;
                is_like = is_like_seam(model, sc, step_surface, ec.into(), el);
                is_seam = is_seam_curve(model, sc, step_surface, ec.into(), el);
                if is_seam || is_like {
                    let geometries = &model[sc].associated_geometry;
                    let at = |i: usize| geometries.get(i).and_then(|&g| model.cast::<sg::Pcurve>(g));
                    if let (Some(p1), Some(p2)) = (at(0), at(1)) {
                        c2d1 = make_pcurve(model, p1, &basis, factors)?;
                        c2d2 = make_pcurve(model, p2, &basis, factors)?;
                        has_pcurve = c2d1.is_some() && c2d2.is_some();
                    } else {
                        has_pcurve = false;
                    }
                    if is_like {
                        has_pcurve = true;
                    }
                } else if has_pcurve {
                    while let Some(p) = step_pcurve {
                        occt_parallel::tick();
                        c2d1 = make_pcurve(model, p, &basis, factors)?;
                        let Some(c) = &c2d1 else {
                            tp.add_warning(ec, "Incorrect pcurve is not translated. Pcurve definition is not correct");
                            has_pcurve = false;
                            break;
                        };
                        tool.curves2d.add(c.continuity());
                        c2d = c2d1.clone();
                        (last, step_pcurve) = pcurve(model, sc, step_surface, last);
                    }
                }
                if !has_pcurve {
                    tool.compute_pcurve = true;
                }
            } else {
                tool.compute_pcurve = true;
                has_pcurve = false;
            }

            if has_pcurve && (is_seam || is_like) {
                let forward_pcurve = match (&c2d1, &c2d2) {
                    (Some(c1), Some(c2)) => ShapeAnalysisCurve::new().select_forward_seam(c1, c2),
                    _ => 0,
                };
                if forward_pcurve == 0 {
                    tp.add_fail(ec, " Seam curve not mapped");
                    done = false;
                    continue;
                }
                let turned = [e.orientation() == Orientation::Forward, model[bound].orientation, same_sense];
                let is_forward = turned.iter().filter(|&&t| !t).count() % 2 == 0;
                let first = (forward_pcurve == 1) == is_forward;
                let (c1, c2) = if first { (c2d1.clone(), c2d2.clone()) } else { (c2d2.clone(), c2d1.clone()) };
                if is_seam {
                    b.update_edge_pcurves_face(&e, c1, c2, face, 0.)?;
                } else {
                    b.update_edge_pcurve_face(&e, c1, face, 0.)?;
                }
            } else if has_pcurve {
                if c2d.is_some() && !is_like {
                    b.update_edge_pcurve_face(&e, c2d.clone(), face, 0.)?;
                } else {
                    tp.add_fail(ec, " Edge: Trimming of 2D curve failed");
                    done = false;
                    continue;
                }
            }
        } else {
            tp.add_fail(ec, " an Edge not mapped");
            done = false;
        }

        if done {
            b.add(&wire, &e)?;
        } else if model[ec].edge_start.is_some() && model[ec].edge_start == model[ec].edge_end {
            done = true;
            tp.add_fail(el, " Edge with equal vertices failed, scipped");
        }
    }
    if !done {
        tp.add_fail(el, "At least one edge failed : wire not done");
        return Ok(None);
    }
    wire.set_closed(bt::is_closed(&wire));
    tool.bind(el, &wire, tp)?;

    // Where the vertices lie on the curves on the surface.
    if !tool.compute_pcurve {
        for edge in TIter::of(&wire) {
            let edge = as_e(&edge);
            let mut projection = ShapeFixEdgeProjAux::new();
            projection.init(face, &edge);
            projection.compute(preci)?;
            if projection.is_first_done() && projection.is_last_done() {
                let (first, last) = (projection.first_param(), projection.last_param());
                if (first - last).abs() >= precision::p_confusion() {
                    b.range_face(&edge, face, first, last)?;
                }
            } else {
                remove_single_pcurve(&edge, face);
            }
        }
    }
    check_pcurves(&wire, face, is_plane, preci, model.parameters.read_same_param_mode)?;
    Ok(Some(wire.into_shape()))
}

fn vertex(
    model: &StepModel,
    vertex: Handle<ss::Vertex>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Vertex>> {
    let Some(vertex) = vertex else { return Ok(None) };
    Ok(translate_vertex(model, vertex, tool, nm_tool, tp, factors)?.filter(|v| !v.is_null()).map(|v| as_v(&v)))
}

/// `StepToTopoDS_TranslateEdgeLoop.cxx RemoveSinglePCurve`.
fn remove_single_pcurve(edge: &Edge, face: &Face) {
    ShapeBuildEdge::new().remove_pcurve_face(edge, face);
}

/// `StepToTopoDS_TranslateEdgeLoop.cxx CheckPCurves` with `RemovePCurves`: curves on the surface whose ends are wrong or
/// that are too far from the curve in space are mended or taken away. A plane needs none.
fn check_pcurves(wire: &Wire, face: &Face, is_plane: bool, preci: f64, is_never_same: bool) -> Result<()> {
    if is_plane {
        for edge in Explorer::find(wire, ShapeEnum::Edge) {
            remove_single_pcurve(&as_e(&edge), face);
        }
        return Ok(());
    }
    let surface = bt::surface_transformed(face)?.or_null("the surface of a face")?;
    let (mut data, _) = WireData::from_wire(wire, true, true);
    for i in 1..=data.nb_edges() {
        let edge = data.edge(i);
        let (Some(c), mut w1, mut w2) = ShapeAnalysisEdge::new().pcurve_face(&edge, face, false) else { continue };
        let (cf, cl) = (c.first_parameter(), c.last_parameter());
        if w1 == w2 {
            remove_single_pcurve(&edge, face);
            continue;
        }
        if !c.is_periodic() {
            if w1 < cf {
                Builder.range_face(&edge, face, cf, w2)?;
                w1 = cf;
            }
            if w2 > cl {
                Builder.range_face(&edge, face, w1, cl)?;
                w2 = cl;
            }
        }
        if w1 > w2 && surface.is_u_periodic() {
            let (u1, u2, _, _) = surface.bounds();
            let (half, conf) = ((w2 - w1).abs() / 2., precision::p_confusion());
            (w1, w2) = elclib::adjust_periodic(u1, u2, if conf < half { conf } else { half }, w1, w2);
            Builder.range_face(&edge, face, w1, w2)?;
        }
        let is_seam = data.is_seam(i);
        ShapeProcessor::check_pcurve(&edge, face, preci, is_seam, is_never_same)?;
    }
    Ok(())
}
