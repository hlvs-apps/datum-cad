// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeParabola`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Parabola2d;
use occt_geom::Parabola;

/// `GeomToStep_MakeParabola(Geom_Parabola)`.
pub fn make_parabola(model: &mut StepModel, c: &Parabola, factors: &StepFactors) -> Result<Ref<sg::Parabola>> {
    Err(StepError::NotImplemented("GeomToStep_MakeParabola(Geom_Parabola)"))
}

/// `GeomToStep_MakeParabola(Geom2d_Parabola)`.
pub fn make_parabola2d(model: &mut StepModel, c: &Parabola2d, factors: &StepFactors) -> Result<Ref<sg::Parabola>> {
    Err(StepError::NotImplemented("GeomToStep_MakeParabola(Geom2d_Parabola)"))
}
