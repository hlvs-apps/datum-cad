// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeDirection`.

use crate::entities::step_geom::Direction;
use crate::entities::Ref;
use crate::step_data::StepModel;
use occt_gp::{Dir, Dir2d};

pub fn make_direction(model: &mut StepModel, d: &Dir) -> Ref<Direction> {
    model.make(Direction::new3d("", d.x(), d.y(), d.z()))
}

pub fn make_direction2d(model: &mut StepModel, d: &Dir2d) -> Ref<Direction> {
    model.make(Direction::new2d("", d.x(), d.y()))
}
