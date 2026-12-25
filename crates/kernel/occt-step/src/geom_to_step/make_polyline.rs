// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakePolyline`.

use super::bounded_curve;
use super::make_cartesian_point::{make_cartesian_point, make_cartesian_point2d};
use crate::entities::step_geom::Polyline;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Pnt, Pnt2d};

pub fn make_polyline(model: &mut StepModel, points: &[Pnt], factors: &StepFactors) -> Ref<Polyline> {
    let points = points.iter().map(|p| Some(make_cartesian_point(model, p, factors.length_factor))).collect();
    model.make(Polyline { base: bounded_curve(), points })
}

pub fn make_polyline2d(model: &mut StepModel, points: &[Pnt2d]) -> Ref<Polyline> {
    let points = points.iter().map(|p| Some(make_cartesian_point2d(model, p))).collect();
    model.make(Polyline { base: bounded_curve(), points })
}
