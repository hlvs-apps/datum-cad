// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeAxis2Placement3d`.

use super::make_cartesian_point::make_cartesian_point;
use super::make_direction::make_direction;
use super::placement;
use crate::entities::step_geom::Axis2Placement3d;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{gp, Ax2, Ax3, Dir, Pnt, Trsf};

fn make(model: &mut StepModel, o: &Pnt, d: &Dir, x: &Dir, factors: &StepFactors) -> Ref<Axis2Placement3d> {
    let location = make_cartesian_point(model, o, factors.length_factor);
    let axis = make_direction(model, d);
    let ref_direction = make_direction(model, x);
    model.make(Axis2Placement3d { base: placement(location), axis: Some(axis), ref_direction: Some(ref_direction) })
}

/// The axes at the origin. The constructor gives the direction in X a negative zero, which can be seen in the file.
fn origin() -> Result<Ax2> {
    Ok(Ax2::new(gp::ORIGIN, Dir::DZ, Dir::DX)?)
}

/// The placement at the origin.
pub fn make_axis2_placement3d_at_origin(model: &mut StepModel, factors: &StepFactors) -> Result<Ref<Axis2Placement3d>> {
    Ok(make_axis2_placement3d(model, &origin()?, factors))
}

pub fn make_axis2_placement3d(model: &mut StepModel, a: &Ax2, factors: &StepFactors) -> Ref<Axis2Placement3d> {
    make(model, a.location(), a.direction(), a.x_direction(), factors)
}

/// A left-handed system becomes a right-handed one.
pub fn make_axis2_placement3d_of_ax3(model: &mut StepModel, a: &Ax3, factors: &StepFactors) -> Ref<Axis2Placement3d> {
    make(model, a.location(), a.direction(), a.x_direction(), factors)
}

/// Where a transformation puts the origin with its axes. A scale is lost.
pub fn make_axis2_placement3d_of_trsf(
    model: &mut StepModel,
    t: &Trsf,
    factors: &StepFactors,
) -> Result<Ref<Axis2Placement3d>> {
    let mut a = origin()?;
    a.transform(t);
    Ok(make_axis2_placement3d(model, &a, factors))
}
