// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeLine`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Lin, Lin2d};

/// `GeomToStep_MakeLine(gp_Lin)`.
pub fn make_line(model: &mut StepModel, c: &Lin, factors: &StepFactors) -> Result<Ref<sg::Line>> {
    Err(StepError::NotImplemented("GeomToStep_MakeLine(gp_Lin)"))
}

/// `GeomToStep_MakeLine(gp_Lin2d)`.
pub fn make_line2d(model: &mut StepModel, c: &Lin2d, factors: &StepFactors) -> Result<Ref<sg::Line>> {
    Err(StepError::NotImplemented("GeomToStep_MakeLine(gp_Lin2d)"))
}
