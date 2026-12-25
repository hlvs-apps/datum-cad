// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_MakeTransformed`.

use crate::entities::step_geom as sg;
use crate::entities::step_repr as sr;
use crate::entities::Ref;
use crate::error::{OrNull, Result};
use crate::step_control::ActorRead;
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_geom::{make_axis2_placement, make_transformation3d};
use crate::transfer::TransientProcess;
use occt_gp::{Ax3, Trsf, TrsfForm};
use occt_topo::{Location, Shape};

/// `StepToTopoDS_MakeTransformed::Compute` for two placements, then `Transformation`. `None`: one of the two cannot be read.
pub fn between(
    model: &StepModel,
    origin: Ref<sg::Axis2Placement3d>,
    target: Ref<sg::Axis2Placement3d>,
    factors: &StepFactors,
) -> Result<Option<Trsf>> {
    let Some(origin) = make_axis2_placement(model, origin, factors)? else { return Ok(None) };
    let Some(target) = make_axis2_placement(model, target, factors)? else { return Ok(None) };
    let mut trsf = Trsf::new();
    trsf.set_transformation(&Ax3::from_ax2(&target), &Ax3::from_ax2(&origin));
    Ok(Some(trsf))
}

/// `StepToTopoDS_MakeTransformed::Compute` for a transformation operator.
pub fn by_operator(
    model: &StepModel,
    operator: Ref<sg::CartesianTransformationOperator3d>,
    factors: &StepFactors,
) -> Result<Option<Trsf>> {
    make_transformation3d(model, operator, factors)
}

/// `StepToTopoDS_MakeTransformed::Transform`. Whether there was anything to do.
pub fn transform(trsf: &Trsf, shape: &mut Shape) -> bool {
    if trsf.form() == TrsfForm::Identity {
        return false;
    }
    shape.move_(&Location::from_trsf(trsf));
    true
}

/// `StepToTopoDS_MakeTransformed::TranslateMappedItem`. The C++ finds the actor in the process.
pub fn translate_mapped_item(
    model: &StepModel,
    item: Ref<sr::MappedItem>,
    actor: &mut ActorRead,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let source = &model[model[item].mapping_source.or_null("the source of a mapped item")?];
    let target = model[item].mapping_target;
    let axes = (model.cast(source.mapping_origin), model.cast(target));
    let trsf = if let (Some(origin), Some(target)) = axes {
        between(model, origin, target, factors)?
    } else if let Some(operator) = model.cast(target) {
        by_operator(model, operator, factors)?
    } else {
        None
    };
    if trsf.is_none() {
        tp.add_warning(item, "Mapped Item, case not recognized, location ignored");
    }
    let mapped = source.mapped_representation.or_null("the representation of a mapped item")?;
    let binder = match tp.find(mapped) {
        Some(found) => Some(found.clone()),
        None => actor.transferring(model, mapped.any(), tp)?,
    };
    let Some(mut shape) = binder.and_then(|b| b.own_shape().cloned()) else {
        tp.add_warning(item, "No Shape Produced");
        return Ok(None);
    };
    if let Some(trsf) = trsf {
        transform(&trsf, &mut shape);
    }
    Ok(Some(shape))
}
