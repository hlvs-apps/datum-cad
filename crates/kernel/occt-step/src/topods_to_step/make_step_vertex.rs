// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeStepVertex`.

use super::{topological_item, Tool};
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{OrNull, Result, StepError};
use crate::geom_to_step::make_cartesian_point::make_cartesian_point;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::brep::tool as bt;
use occt_topo::Vertex;

/// `TopoDSToStep_MakeStepVertex::Init`. It always gives a result; without a vertex it is an error.
pub fn make_step_vertex(
    model: &mut StepModel,
    v: &Vertex,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<Ref<ss::TopologicalRepresentationItem>> {
    if v.is_null() {
        return Err(StepError::raised("BRep_Tool:: TopoDS_Vertex hasn't gp_Pnt"));
    }
    if model.parameters.write_nonmanifold {
        if let Some(point) = fp.find_typed::<ss::VertexPoint>(model, v) {
            return Ok(point.into());
        }
    }
    if tool.is_bound(v) {
        return tool.find(model, v).or_null("the entity of a vertex");
    }
    let point = make_cartesian_point(model, &bt::pnt(v), factors.length_factor);
    let base = ss::Vertex { base: topological_item() };
    let vertex = model.make(ss::VertexPoint { base, vertex_geometry: Some(point.into()) });
    tool.bind(v, vertex);
    Ok(vertex.into())
}
