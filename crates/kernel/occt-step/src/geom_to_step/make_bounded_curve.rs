// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeBoundedCurve`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Curve2d;
use occt_geom::Curve;

/// `GeomToStep_MakeBoundedCurve(Geom_BoundedCurve)`.
pub fn make_bounded_curve(model: &mut StepModel, c: &Curve, factors: &StepFactors) -> Result<Option<Ref<sg::BoundedCurve>>> {
    Err(StepError::NotImplemented("GeomToStep_MakeBoundedCurve(Geom_BoundedCurve)"))
}

/// `GeomToStep_MakeBoundedCurve(Geom2d_BoundedCurve)`.
pub fn make_bounded_curve2d(model: &mut StepModel, c: &Curve2d, factors: &StepFactors) -> Result<Option<Ref<sg::BoundedCurve>>> {
    Err(StepError::NotImplemented("GeomToStep_MakeBoundedCurve(Geom2d_BoundedCurve)"))
}
