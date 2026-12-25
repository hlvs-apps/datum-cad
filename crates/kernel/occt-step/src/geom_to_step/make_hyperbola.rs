// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeHyperbola`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Hyperbola2d;
use occt_geom::Hyperbola;

/// `GeomToStep_MakeHyperbola(Geom_Hyperbola)`.
pub fn make_hyperbola(model: &mut StepModel, c: &Hyperbola, factors: &StepFactors) -> Result<Ref<sg::Hyperbola>> {
    Err(StepError::NotImplemented("GeomToStep_MakeHyperbola(Geom_Hyperbola)"))
}

/// `GeomToStep_MakeHyperbola(Geom2d_Hyperbola)`.
pub fn make_hyperbola2d(model: &mut StepModel, c: &Hyperbola2d, factors: &StepFactors) -> Result<Ref<sg::Hyperbola>> {
    Err(StepError::NotImplemented("GeomToStep_MakeHyperbola(Geom2d_Hyperbola)"))
}
