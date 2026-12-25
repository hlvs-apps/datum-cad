// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateVertexLoop`.

use super::translate_vertex::translate_vertex;
use super::{NmTool, Tool};
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_topo::{Builder, Orientation, Shape};

/// `StepToTopoDS_TranslateVertexLoop::Init`: a wire of one edge without length.
pub fn translate_vertex_loop(
    model: &StepModel,
    vertex_loop: Ref<ss::VertexLoop>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    if let Some(found) = tool.find(vertex_loop) {
        return Ok(Some(found.clone()));
    }
    let vertex = match model[vertex_loop].loop_vertex {
        Some(v) => translate_vertex(model, v, tool, nm_tool, tp, factors)?,
        None => None,
    };
    let Some(vertex) = vertex else {
        tp.add_warning(vertex_loop, "VertexLoop not mapped to TopoDS ");
        return Ok(None);
    };
    let b = Builder;
    let edge = b.make_edge_empty();
    b.add(&edge, &vertex.oriented(Orientation::Forward))?;
    b.add(&edge, &vertex.oriented(Orientation::Reversed))?;
    b.degenerated(&edge, true)?;
    let wire = b.make_wire();
    wire.set_closed(true);
    b.add(&wire, &edge)?;
    tool.bind(vertex_loop, &wire, tp)?;
    Ok(Some(wire.into_shape()))
}
