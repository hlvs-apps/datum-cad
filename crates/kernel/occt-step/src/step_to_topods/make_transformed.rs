// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_MakeTransformed`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::step_repr as sr;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_gp::Trsf;
use occt_topo::Shape;

/// `Compute` for two placements, then `Transformation`. `None`: one of the two cannot be read.
/// `StepToTopoDS_MakeTransformed::Compute`.
pub fn between(
    model: &StepModel,
    origin: Ref<sg::Axis2Placement3d>,
    target: Ref<sg::Axis2Placement3d>,
    factors: &StepFactors,
) -> Result<Option<Trsf>> {
    Err(StepError::NotImplemented("StepToTopoDS_MakeTransformed::Compute"))
}

/// `Compute` for a transformation operator.
/// `StepToTopoDS_MakeTransformed::Compute(CartesianTransformationOperator3d)`.
pub fn by_operator(
    model: &StepModel,
    operator: Ref<sg::CartesianTransformationOperator3d>,
    factors: &StepFactors,
) -> Result<Option<Trsf>> {
    Err(StepError::NotImplemented("StepToTopoDS_MakeTransformed::Compute(CartesianTransformationOperator3d)"))
}

/// `StepToTopoDS_MakeTransformed::Transform`.
pub fn transform(trsf: &Trsf, shape: &Shape) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_MakeTransformed::Transform"))
}

/// `StepToTopoDS_MakeTransformed::TranslateMappedItem`.
pub fn translate_mapped_item(
    model: &StepModel,
    item: Ref<sr::MappedItem>,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_MakeTransformed::TranslateMappedItem"))
}
