// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeCurve`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Curve2d;
use occt_geom::Curve;

/// `GeomToStep_MakeCurve(Geom_Curve)`.
pub fn make_curve(model: &mut StepModel, c: &Curve, factors: &StepFactors) -> Result<Option<Ref<sg::Curve>>> {
    Err(StepError::NotImplemented("GeomToStep_MakeCurve(Geom_Curve)"))
}

/// `GeomToStep_MakeCurve(Geom2d_Curve)`.
pub fn make_curve2d(model: &mut StepModel, c: &Curve2d, factors: &StepFactors) -> Result<Option<Ref<sg::Curve>>> {
    Err(StepError::NotImplemented("GeomToStep_MakeCurve(Geom2d_Curve)"))
}
