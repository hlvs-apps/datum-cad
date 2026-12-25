// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakePolyline`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_gp::{Pnt, Pnt2d};

/// `GeomToStep_MakePolyline(gp_Pnt)`.
pub fn make_polyline(model: &mut StepModel, points: &[Pnt], factors: &StepFactors) -> Result<Ref<sg::Polyline>> {
    Err(StepError::NotImplemented("GeomToStep_MakePolyline(gp_Pnt)"))
}

/// `GeomToStep_MakePolyline(gp_Pnt2d)`.
pub fn make_polyline2d(model: &mut StepModel, points: &[Pnt2d], factors: &StepFactors) -> Result<Ref<sg::Polyline>> {
    Err(StepError::NotImplemented("GeomToStep_MakePolyline(gp_Pnt2d)"))
}
