// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateVertex`.

use super::{NmTool, Tool};
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_geom;
use crate::transfer::TransientProcess;
use occt_gp::precision;
use occt_topo::{Builder, Shape};

/// `StepToTopoDS_TranslateVertex::Init`. `None` also for a vertex without a point in space, which OCCT does not survive.
pub fn translate_vertex(
    model: &StepModel,
    vertex: Ref<ss::Vertex>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    if let Some(found) = tool.find(vertex) {
        return Ok(Some(found.clone()));
    }
    let name = model[vertex].name.as_deref().filter(|n| !n.is_empty());
    if nm_tool.active {
        if let Some(found) = nm_tool.shapes.get(&vertex.into()) {
            return Ok(Some(found.clone()));
        }
        if let Some(found) = name.filter(|_| nm_tool.ideas_case).and_then(|n| nm_tool.shapes_by_name.get(n)) {
            return Ok(Some(found.clone()));
        }
    }
    let point = model.get::<ss::VertexPoint>(vertex).and_then(|v| model.cast::<sg::CartesianPoint>(v.vertex_geometry));
    let Some(point) = point else { return Ok(None) };
    let Some(point) = step_to_geom::make_cartesian_point(model, point, factors)? else { return Ok(None) };
    let made = Builder.make_vertex(&point, precision::confusion()).into_shape();
    tool.bind(vertex, &made, tp)?;
    if nm_tool.active {
        nm_tool.shapes.insert(vertex.into(), made.clone());
        if let Some(name) = name.filter(|_| nm_tool.ideas_case) {
            nm_tool.shapes_by_name.insert(name.into(), made.clone());
        }
    }
    Ok(Some(made))
}
