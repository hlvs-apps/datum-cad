// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeCartesianPoint`.

use crate::entities::step_geom::CartesianPoint;
use crate::entities::Ref;
use crate::step_data::StepModel;
use occt_gp::{Pnt, Pnt2d};

/// `factor`: how many millimetres the unit of the file has.
pub fn make_cartesian_point(model: &mut StepModel, p: &Pnt, factor: f64) -> Ref<CartesianPoint> {
    model.make(CartesianPoint::new3d("", p.x() / factor, p.y() / factor, p.z() / factor))
}

/// Points in the parameters of a surface have no unit.
pub fn make_cartesian_point2d(model: &mut StepModel, p: &Pnt2d) -> Ref<CartesianPoint> {
    model.make(CartesianPoint::new2d("", p.x(), p.y()))
}
