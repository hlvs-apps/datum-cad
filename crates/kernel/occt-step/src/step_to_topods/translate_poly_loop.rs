// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslatePolyLoop`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::Tool;
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_geom::HSurface;
use occt_topo::Face;
use occt_topo::Shape;

/// `StepToTopoDS_TranslatePolyLoop::Init`.
pub fn translate_poly_loop(
    model: &StepModel,
    poly_loop: Ref<ss::PolyLoop>,
    tool: &mut Tool,
    surface: &HSurface,
    face: &Face,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslatePolyLoop::Init"))
}
