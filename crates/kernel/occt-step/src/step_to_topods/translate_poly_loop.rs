// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslatePolyLoop`.

use std::sync::Arc;

use super::translate_edge::direction;
use super::{PointPair, Tool};
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{OrNull, Result};
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_geom::make_cartesian_point;
use crate::transfer::TransientProcess;
use occt_geom::geom2d::{Curve2d, Line2d};
use occt_geom::{Curve, HSurface, Line, Surface};
use occt_gp::{gp, precision, Dir2d, Vec2d};
use occt_shapeanalysis::shape_analysis::ShapeAnalysisSurface;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Face, Orientation, Shape};

/// `StepToTopoDS_TranslatePolyLoop::Init`: a wire of straight edges.
pub fn translate_poly_loop(
    model: &StepModel,
    poly_loop: Ref<ss::PolyLoop>,
    tool: &mut Tool,
    surface: &HSurface,
    face: &Face,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    if let Some(found) = tool.find(poly_loop) {
        return Ok(Some(found.clone()));
    }
    let b = Builder;
    if !matches!(**surface, Surface::Plane(_)) {
        tp.add_fail(poly_loop, "Surface not planar in a FacetedBRep !");
    }
    let mut on_surface = ShapeAnalysisSurface::new(surface.clone())?;
    let polygon = &model[poly_loop].polygon;
    let mut p1 = polygon.first().copied().flatten().or_null("the first point of a loop")?;
    let mut gp1 = make_cartesian_point(model, p1, factors)?.or_null("a point of a loop")?;
    let mut v1 = tool.vertices.entry(p1).or_insert_with(|| b.make_vertex(&gp1, precision::confusion())).clone();
    let wire = b.make_wire();
    for &p2 in polygon.iter().skip(1).chain(polygon.first()) {
        let p2 = p2.or_null("a point of a loop")?;
        if p1 == p2 {
            continue;
        }
        let pair = PointPair::new(p1, p2);
        let gp2 = make_cartesian_point(model, p2, factors)?.or_null("a point of a loop")?;
        let bound = tool.edges.get(&pair).cloned();
        let is_bound = bound.is_some();
        let v2 = tool.vertices.entry(p2).or_insert_with(|| b.make_vertex(&gp2, precision::confusion())).clone();
        let edge = match bound {
            None => {
                let line = Curve::Line(Line::from_pnt_dir(gp1, direction(&gp1, &gp2)));
                let edge = b.make_edge(Some(Arc::new(line)), precision::confusion());
                let (first, last) = (v1.oriented(Orientation::Forward), v2.oriented(Orientation::Reversed));
                b.add(&edge, &first)?;
                b.add(&edge, &last)?;
                b.update_vertex_on_edge(&first, 0., &edge, 0.)?;
                b.update_vertex_on_edge(&last, gp1.distance(&gp2), &edge, 0.)?;
                edge
            }
            // Seen from its second face it goes the other way.
            Some(edge) if face.orientation() == Orientation::Forward => edge.reversed(),
            Some(edge) => edge,
        };
        let uv1 = on_surface.value_of_uv(gp1, preci)?;
        let uv2 = on_surface.value_of_uv(gp2, preci)?;
        let (from, to) = if edge.orientation() == Orientation::Forward { (uv1, uv2) } else { (uv2, uv1) };
        // An edge that stands upright on the plane has no line there.
        let along = Dir2d::from_vec(&Vec2d::from_points(&from, &to));
        if let Some(along) = along.ok().or((gp1.distance(&gp2) <= gp::resolution()).then_some(Dir2d::DX)) {
            let line = Line2d::from_pnt_dir(from, along);
            b.update_edge_pcurve_face(&edge, Some(Arc::new(Curve2d::Line(line))), face, 0.)?;
        }
        if !is_bound {
            tool.edges.insert(pair, edge.oriented(face.orientation()));
        }
        b.add(&wire, &edge)?;
        (p1, gp1, v1) = (p2, gp2, v2);
    }
    wire.set_closed(bt::is_closed(&wire));
    tool.bind(poly_loop, &wire, tp)?;
    Ok(Some(wire.into_shape()))
}
