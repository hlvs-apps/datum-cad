// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeEllipse`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::Ellipse2d;
use occt_geom::Ellipse;

/// `GeomToStep_MakeEllipse(Geom_Ellipse)`.
pub fn make_ellipse(model: &mut StepModel, c: &Ellipse, factors: &StepFactors) -> Result<Ref<sg::Ellipse>> {
    Err(StepError::NotImplemented("GeomToStep_MakeEllipse(Geom_Ellipse)"))
}

/// `GeomToStep_MakeEllipse(Geom2d_Ellipse)`.
pub fn make_ellipse2d(model: &mut StepModel, c: &Ellipse2d, factors: &StepFactors) -> Result<Ref<sg::Ellipse>> {
    Err(StepError::NotImplemented("GeomToStep_MakeEllipse(Geom2d_Ellipse)"))
}
