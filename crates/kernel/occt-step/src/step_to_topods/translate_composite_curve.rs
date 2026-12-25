// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateCompositeCurve`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_geom::HSurface;
use occt_topo::Wire;

/// The wire, and whether a segment goes to infinity.
/// `StepToTopoDS_TranslateCompositeCurve::Init`.
pub fn translate_composite_curve(
    model: &StepModel,
    curve: Ref<sg::CompositeCurve>,
    on: Option<(Ref<sg::Surface>, &HSurface)>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<(Option<Wire>, bool)> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateCompositeCurve::Init"))
}
