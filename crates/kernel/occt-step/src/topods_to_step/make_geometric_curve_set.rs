// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeGeometricCurveSet`.

use super::wireframe_builder::build_wireframe;
use crate::entities::step_shape::{GeometricCurveSet, GeometricSet, GeometricSetSelect};
use crate::entities::{Handle, Ref};
use crate::error::Result;
use crate::geom_to_step::item;
use crate::step_data::{StepFactors, StepModel};
use occt_topo::Shape;

pub(crate) fn curve_set(model: &mut StepModel, elements: Vec<GeometricSetSelect>) -> Ref<GeometricCurveSet> {
    model.make(GeometricCurveSet { base: GeometricSet { base: item(), elements } })
}

/// `TopoDSToStep_MakeGeometricCurveSet`. `None`: the shape has no edges that can be written. What became of the single edges
/// is not noted, as in OCCT.
pub fn make_geometric_curve_set(model: &mut StepModel, s: &Shape, factors: &StepFactors) -> Result<Handle<GeometricCurveSet>> {
    let list = build_wireframe(model, s, factors)?;
    if list.is_empty() {
        return Ok(None);
    }
    let elements = list.into_iter().map(|curve| GeometricSetSelect(Some(curve.into()))).collect();
    Ok(Some(curve_set(model, elements)))
}
