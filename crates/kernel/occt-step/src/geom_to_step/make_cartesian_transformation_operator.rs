// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeCartesianTransformationOperator`.

use super::item;
use super::make_cartesian_point::make_cartesian_point;
use super::make_direction::make_direction;
use crate::entities::step_geom::{CartesianTransformationOperator, CartesianTransformationOperator3d};
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Dir, Pnt, Trsf};

pub fn make_cartesian_transformation_operator(
    model: &mut StepModel,
    t: &Trsf,
    factors: &StepFactors,
) -> Result<Ref<CartesianTransformationOperator3d>> {
    let inverse = t.inverted()?;
    let scale = inverse.scale_factor();
    let axes = inverse.h_vectorial_part();
    let mut translation = inverse.translation_part().multiplied_mat(t.h_vectorial_part());
    translation.reverse();

    let local_origin = make_cartesian_point(model, &Pnt::from_xyz(translation), factors.length_factor);
    let mut axis = |row| -> Result<_> { Ok(Some(make_direction(model, &Dir::from_xyz(axes.row(row)?)?))) };
    let (axis1, axis2, axis3) = (axis(1)?, axis(2)?, axis(3)?);
    Ok(model.make(CartesianTransformationOperator3d {
        base: CartesianTransformationOperator {
            base: item(),
            axis1,
            axis2,
            local_origin: Some(local_origin),
            scale: Some(scale),
        },
        axis3,
    }))
}
