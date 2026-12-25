// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateCurveBoundedSurface`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_topo::Face;

/// `StepToTopoDS_TranslateCurveBoundedSurface::Init`.
pub fn translate_curve_bounded_surface(
    model: &StepModel,
    surface: Ref<sg::CurveBoundedSurface>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Face>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateCurveBoundedSurface::Init"))
}
